/* Model side intermediary board to sample force data and
   log for offline analysis onto (micro) SD card.
   
   Code targets Teensy 4.1 and WaveShare ST3020 serial protocol servo (with ID 1).
   RadioMaster XR2 serves as ExpressLRS (CRSF protocol) transceiver.
   Use 500 Hz packet rate with 1:2 telemetry ratio in ExpressLRS.
   
   Connectivity:
   Pin 14 (A0) - analog [0..+3.3V] signal of the reference force sensor (idle +1.65V),
                 Daysensor DYZ-100 +/-100N load cell with INA333 (Gain = 500).
   Pin 28      - CRSF RX (connect to ExpressLRS receiver TX pin)
   Pin 29      - CRSF TX (connect to ExpressLRS receiver RX pin)
   Pin 34      - serial servo RX (connect to WaveShare serial servo board RX)
   Pin 35      - serial servo TX (connect to WaveShare serial servo board TX)
   
   Built-in LED (pin 13):
   - OFF: Normal operation & SD logging active
   - ON:  Error state (init failure, SD missing/full card, or write error)
   
   The following examples were used as templates:
   * https://github.com/tsandmann/freertos-teensy/blob/master/example/sdfat/
   * https://github.com/greiman/SdFat/blob/master/examples/TeensySdioLogger/
   * https://github.com/ftservo/FTServo_Arduino/blob/main/examples/SMS_STS/FeedBack/
   * https://github.com/ftservo/FTServo_Arduino/blob/main/examples/SMS_STS/WritePos/
   * https://github.com/ZZ-Cat/CRSFforArduino/blob/Main-Trunk/examples/platformio/
   * https://github.com/ZZ-Cat/CRSFforArduino/blob/Main-Trunk/examples/telemetry/
*/

#include "arduino_freertos.h"

#ifndef DISABLE_FS_H_WARNING
#define DISABLE_FS_H_WARNING  // Disable warning for type File not defined.
#endif                        // DISABLE_FS_H_WARNING

#include "queue.h"			  // Uses FreeRTOS queues
#include "RingBuf.h"		  // Uses std. Arduino ring buffer library
#include "SdFat.h"			  // Uses "SdFat" library by Paul Stoffregen
#include "CRSFforArduino.hpp" // Uses "CRSFforArduino" library by Cassandra Robinson
#include <SCServo.h>		  // Uses "FTServo" library by Feetech

#define CRSFFAILSAFEVALUE 1500

// Sample rate: 1 kHz (1000 us interval)
#define LOG_INTERVAL_USEC    1000                           // 1 kHz ADC & SD logging
#define SAMPLES_PER_SECOND   (1000000 / LOG_INTERVAL_USEC)
#define SERVO_LOOP_PERIOD_MS 2                              // 2 ms = 500 Hz (use 4 for 250 Hz)
#define CRSF_TELEM_DIVIDER   2                              // 500 Hz RC / 2 = 250 Hz telemetry

#define SD_CONFIG SdioConfig(FIFO_SDIO)

// RingBuf space for ~1 second of ~48-byte CSV lines in 512-byte sectors
#define RING_BUF_SECTORS ((48 * SAMPLES_PER_SECOND) + 511) / 512

// Pre-allocate 10 minutes per file (~24 MB at 40 bytes/sample * 1000 Hz)
#define LOG_FILE_SIZE (40ULL * SAMPLES_PER_SECOND * 600ULL)
#define LOG_FILE_PREFIX "ffb_"
#define LOG_FILE_EXT ".csv"
#define MAX_LOG_FILES 10000

typedef struct {
    uint16_t steering;
    uint16_t throttle;
} RcCommand_t;

typedef struct {
    int16_t load;
    uint16_t current;
    uint16_t steering;
    uint16_t throttle;
} InfoPacket_t;

typedef struct {
    uint32_t timestampMs;
    uint16_t adcRaw;
    InfoPacket_t servoInfo;
} LogRecord_t;

SdFs sd;
FsFile file;
RingBuf<FsFile, 512 * RING_BUF_SECTORS> rb;

CRSFforArduino *crsf = nullptr;
SMS_STS sms_sts;

QueueHandle_t xRCtoServoQueue   = nullptr;
QueueHandle_t xSerialToLogQueue = nullptr;
QueueHandle_t xADCtoCRSFQueue   = nullptr;
QueueHandle_t xLogRecordQueue   = nullptr;

volatile bool g_sdLoggingActive = false;

void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels);

// Helper: Find next available filename ffb_0000.csv .. ffb_9999.csv
static bool openNextLogFile(uint16_t &fileIndex) {
    char filename[24];
    while (fileIndex < MAX_LOG_FILES) {
        snprintf(filename, sizeof(filename), "%s%04u%s", LOG_FILE_PREFIX, fileIndex, LOG_FILE_EXT);
        if (!sd.exists(filename)) {
            if (!file.open(filename, O_RDWR | O_CREAT | O_TRUNC)) {
                return false;
            }
            if (!file.preAllocate(LOG_FILE_SIZE)) {
                file.close();
                sd.remove(filename);
                return false;
            }
            if (Serial) {
                Serial.print("Opened new log file: ");
                Serial.println(filename);
            }
            fileIndex++; // Advance index for next rollover
            return true;
        }
        fileIndex++;
    }
    return false;
}

// High-priority CRSF RX parser & Telemetry dispatcher (Priority 7)
// Polls Serial7 continuously whenever bytes are buffered to minimize slot latency
static void CRSFRxTask(void*) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (true) {
        crsf->update();
        if (Serial7.available() > 0) {
            taskYIELD();
        } else {
            vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
        }
    }
}

// Deterministic 1 kHz ADC & Telemetry feeder (Priority 5)
static void ADCSamplingTask(void*) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    InfoPacket_t latestServoData = {0, 0, CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};
    LogRecord_t record;

    while (true) {
        uint16_t adc1 = analogRead(A0);
        xQueueOverwrite(xADCtoCRSFQueue, &adc1);

        // Peek latest servo/RC data without blocking
        xQueuePeek(xSerialToLogQueue, &latestServoData, 0);

        if (g_sdLoggingActive) {
            record.timestampMs = millis();
            record.adcRaw      = adc1;
            record.servoInfo   = latestServoData;
            // Non-blocking send; 1024-entry queue absorbs ~1 s of file rollovers
            xQueueSend(xLogRecordQueue, &record, 0);
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

// Deterministic 500 Hz Serial Servo Control & Feedback Task (Priority 4)
// Isolates blocking half-duplex UART transactions from high-priority CRSF RX
static void ServoControlTask(void*) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    RcCommand_t rcCmd = {CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};
    InfoPacket_t dataToSend = {0, 0, CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};

    while (true) {
        // Grab latest RC command (defaults to failsafe until first valid packet arrives)
        xQueuePeek(xRCtoServoQueue, &rcCmd, 0);

        // Convert from CRSF to ST servo units
        // (CRSF center 1500, ST servo center 2047 -> offset with +547).
        // ST3020 range matches for 90° perfectly using +/- 512 steps.
        sms_sts.WritePosEx(1, static_cast<int16_t>(rcCmd.steering + 547), 0, 0);

        // Poll servo feedback (safe to block here without stalling CRSF RX)
        // Get all data, although we are only interested in load and current
        if (sms_sts.FeedBack(1) != -1 && !sms_sts.getLastError()) {
            // Load: -1000 to +1000 (-100.0% to +100.0% internal motor PWM duty cycle)
            dataToSend.load = sms_sts.ReadLoad(-1);
            // Current: unsigned H-bridge motor current in 6.5 mA units
            dataToSend.current = sms_sts.ReadCurrent(-1);
        }
        dataToSend.steering = rcCmd.steering;
        dataToSend.throttle = rcCmd.throttle;
        xQueueOverwrite(xSerialToLogQueue, &dataToSend);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SERVO_LOOP_PERIOD_MS));
    }
}

// Background SD writer with clean startup file & automatic file rollover (Priority 2)
static void SDLoggingTask(void*) {
    // Initialize the SD.
    if (!sd.begin(SD_CONFIG)) {
        if (Serial) Serial.println("SD init failed - continuing without logging.");
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        vTaskDelete(nullptr);
        return;
    }

    uint16_t nextFileIndex = 0;
    LogRecord_t rec;

    while (true) {
        // Open next unused file on boot or after previous file fills up
        if (!openNextLogFile(nextFileIndex)) {
            if (Serial) Serial.println("SD open/preAllocate failed (card full?) - stopping logging.");
            digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
            break;
        }

        // Initialize RingBuf for the newly opened file
        rb.begin(&file);
        rb.println("Time[ms],RefSensor[12bitADC],Current[6.5mA],Load[0.1Perc],Steering[us],Throttle[us]");

        g_sdLoggingActive = true;
        bool rolloverNeeded = false;
        bool fatalWriteError = false;

        while (true) {
            if (xQueueReceive(xLogRecordQueue, &rec, pdMS_TO_TICKS(10)) == pdTRUE) {
                size_t n = rb.bytesUsed();

                // Check if pre-allocated file is nearly full (leave margin for current line + sector)
                if ((n + file.curPosition()) > (LOG_FILE_SIZE - 512)) {
                    if (Serial) Serial.println("SD log file full - rolling over to next file.");
                    rolloverNeeded = true;
                    break;                    
                }

                if (n >= 512 && !file.isBusy()) {
                    if (rb.writeOut(512) != 512) {
                        if (Serial) Serial.println("SD writeOut failed.");
                        fatalWriteError = true;
                        break;
                    }
                }

                rb.print(rec.timestampMs);
                rb.write(',');
                rb.print(rec.adcRaw);
                rb.write(',');
                rb.print(rec.servoInfo.current);
                rb.write(',');
                rb.print(rec.servoInfo.load);
                rb.write(',');
                rb.print(rec.servoInfo.steering);
                rb.write(',');
                rb.println(rec.servoInfo.throttle);

                if (rb.getWriteError()) {
                    if (Serial) Serial.println("SD RingBuf overrun.");
                    fatalWriteError = true;
                    break;
                }
            }
        }

        // Flush remaining buffered bytes, truncate pre-allocated tail to exact size, and close
        // Keep g_sdLoggingActive = true during brief rollover so xLogRecordQueue buffers samples
        if (!rolloverNeeded) {
            g_sdLoggingActive = false;
        }

        rb.sync();
        file.truncate();
        file.close();

        if (fatalWriteError || !rolloverNeeded) {
            digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
            break;
        }
    }

    g_sdLoggingActive = false;
    vTaskDelete(nullptr);
}

FLASHMEM __attribute__((noinline)) void setup() {
    ::Serial.begin(921600);
    ::pinMode(arduino::LED_BUILTIN, arduino::OUTPUT);
    ::digitalWriteFast(arduino::LED_BUILTIN, arduino::LOW);
    delay(1500);

    // Disable digital Schmitt trigger on A0 for lower analog noise
    ::pinMode(A0, arduino::INPUT_DISABLE);
    analogReadResolution(12);
    analogReadAveraging(4);

    xRCtoServoQueue   = xQueueCreate(1, sizeof(RcCommand_t));
    xSerialToLogQueue = xQueueCreate(1, sizeof(InfoPacket_t));
    xADCtoCRSFQueue   = xQueueCreate(1, sizeof(uint16_t));
    xLogRecordQueue   = xQueueCreate(1024, sizeof(LogRecord_t)); // Buffer up to ca. 1 second

    if (!xRCtoServoQueue || !xSerialToLogQueue || !xADCtoCRSFQueue || !xLogRecordQueue) {
        ::digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): Queue creation failed!");
        while (1) { delay(10); }
    }

    RcCommand_t initRc = {CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};
    xQueueOverwrite(xRCtoServoQueue, &initRc);

    InfoPacket_t initPacket = {0, 0, CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};
    xQueueOverwrite(xSerialToLogQueue, &initPacket);

    // Initialize serial servo port
    Serial8.begin(1000000);
    sms_sts.pSerial = &Serial8;
    sms_sts.IOTimeOut = 1; // 1 ms

    // Initialise CRSF for Arduino library
    crsf = new CRSFforArduino(&Serial7);
    if (!crsf->begin()) {
        crsf->end();
        delete crsf;
        crsf = nullptr;
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): CRSF library initialisation failed!");
        while (1) { delay(10); }
    }

    crsf->setRcChannelsCallback(onReceiveRcChannels); 

    if (::xTaskCreate(CRSFRxTask, "Receive_CRSF", 1024, nullptr, 7, nullptr) != pdPASS)	{
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): CRSF task creation failed!");
        while (1) { delay(10); }
    }
    if (::xTaskCreate(ADCSamplingTask, "ADC_1kHz", 1024, nullptr, 5, nullptr) != pdPASS)	{
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): ADC sampling task creation failed!");
        while (1) { delay(10); }
    }
    if (::xTaskCreate(ServoControlTask, "Servo_500Hz", 1024, nullptr, 4, nullptr) != pdPASS) {
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): Servo task creation failed!");
        while (1) { delay(10); }
    }
    if (::xTaskCreate(SDLoggingTask, "SD_Logging", 4096, nullptr, 2, nullptr) != pdPASS) {
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): Logging task creation failed!");
        while (1) { delay(10); }
    }

    ::Serial.println("setup(): starting scheduler...");
    ::Serial.flush();

    ::vTaskStartScheduler();
}

void loop() {}

// Fast, non-blocking CRSF callback function
void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels) {
    RcCommand_t rcCmd = {CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};
    if (!rcChannels->failsafe) {
        rcCmd.steering = crsf->rcToUs(crsf->getChannel(1));
        rcCmd.throttle = crsf->rcToUs(crsf->getChannel(2));
    }

    // Publish latest RC command immediately for ServoControlTask
    xQueueOverwrite(xRCtoServoQueue, &rcCmd);

    // Send 0x09 telemetry on every 2nd RC packet (500 Hz / 2 = 250 Hz locked to ELRS 1:2 slot)
    static uint8_t rxFrameDivider = 0;
    if (++rxFrameDivider >= CRSF_TELEM_DIVIDER) {
        rxFrameDivider = 0;

        uint16_t adc1 = 2047; // Midpoint of 12-bit ADC
        InfoPacket_t latestServo = {0, 0, CRSFFAILSAFEVALUE, CRSFFAILSAFEVALUE};
        xQueuePeek(xADCtoCRSFQueue, &adc1, 0);
        xQueuePeek(xSerialToLogQueue, &latestServo, 0);

        int16_t serialServoLoad = static_cast<int16_t>(latestServo.current);
        // Use sign from Feetech/WaveShare load for current data:
        if (latestServo.load < 0) {
            serialServoLoad = -serialServoLoad;
        }
        // Misuse CRSF BaroAltitude telemetry for force feedback
        // baroAltitude = adc1 (2047 centered), verticalSpeed = SerialServoLoad (signed)
        crsf->telemetryWriteBaroAltitude(adc1, serialServoLoad);
    }
}
