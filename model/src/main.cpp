/* Model side intermediary board to sample force data and
   log for offline analysis onto (micro) SD card.
   
   Code targets and is tested with Teensy 4.1 and
   WaveShare ST3020 serial protocol servo (with ID 1).
   
   Connectivity:
   Pin 14 - analog [0..+3.3V] signal of the reference force sensor (idle +1.65V),
            e.g. a load cell with INA333 or similar instrumentation amplifier.
   Pin 28 - CRSF RX (connect to ExpressLRS receiver TX pin)
   Pin 29 - CRSF TX (connect to ExpressLRS receiver TX pin)
   Pin 34 - serial servo RX (connect to WaveShare serial servo board RX
                             (not a typo, yes RX, as RX is the boards output))
   Pin 35 - serial servo TX (connect to WaveShare serial servo board TX)
   
   The build in LED (at pin 13) is used to signal an error state.
   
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

// The driver writes to the uSDHC controller's FIFO then returns
// while the controller writes the data to the SD.  The first sector
// puts the controller in write mode and takes about 11 usec on a
// Teensy 4.1. About 5 usec is required to write a sector when the
// controller is in write mode.
// Read ADC0 - about 17 usec on Teensy 4
#define LOG_INTERVAL_USEC 1000
#define SD_CONFIG SdioConfig(FIFO_SDIO)

// Sample rate 1 kHz
#define SAMPLES_PER_SECOND (1000000 / LOG_INTERVAL_USEC)

// Space to hold 32 byte lines for 1/5 second in 512 byte sectors.
// This is far larger than is needed for most modern SD cards.
#define RING_BUF_SECTORS ((32 * SAMPLES_PER_SECOND) / 5 + 511) / 512

// Size to log 32 byte lines for ten minutes.
#define LOG_FILE_SIZE 32 * SAMPLES_PER_SECOND * 600
#define LOG_FILENAME "ffb.csv"

typedef struct {
    int16_t load;
    uint16_t current;
    uint16_t steering;
    uint16_t throttle;
} InfoPacket_t;

SdFs sd;
FsFile file;

// RingBuf for File type FsFile.
RingBuf<FsFile, 512 * RING_BUF_SECTORS> rb;

CRSFforArduino *crsf = nullptr;
SMS_STS sms_sts;

QueueHandle_t xSerialToLogQueue, xADCtoCRSFQueue;

int rcChannelCount = crsfProtocol::RC_CHANNEL_COUNT;

void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels);

static void CRSFRxTask(void*) {
    while (true) {
        crsf->update();
        ::vTaskDelay(pdMS_TO_TICKS(1));
    }
	// Execution should never reach here
	digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
    vTaskDelete(nullptr);
}

static void LoggingTask(void*) {
    InfoPacket_t receivedData;

    // Initialize the SD.
    if (!sd.begin(SD_CONFIG)) {
        sd.initErrorHalt(&Serial);
    }
    // Open or create file - truncate existing file.
    if (!file.open(LOG_FILENAME, O_RDWR | O_CREAT | O_TRUNC)) {
		// File open failed
		digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        return;
    }
    // File must be pre-allocated to avoid huge
    // delays searching for free clusters.
    if (!file.preAllocate(LOG_FILE_SIZE)) {
		// File pre-allocation failed
		digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        file.close();
        return;
    }

    // initialize the RingBuf.
    rb.begin(&file);

    // Max RingBuf used bytes. Useful to understand RingBuf overrun.
    size_t maxUsed = 0;

    receivedData.current = 0;
    receivedData.load = 0;
    receivedData.steering = CRSFFAILSAFEVALUE;
    receivedData.throttle = CRSFFAILSAFEVALUE;

    rb.println("Time[ms],RefSensor[12bitADC],Current[6.5mA],Load[0.1Perc],Steering[us],Throttle[us]");

    while(true) {
        // Amount of data in ringBuf.
        size_t n = rb.bytesUsed();
        if ((n + file.curPosition()) > (LOG_FILE_SIZE - 32)) {
            // File full - quitting
			digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
            break;
        }
        if (n > maxUsed) {
            maxUsed = n;
        }
        if (n >= 512 && !file.isBusy()) {
            // Not busy only allows one sector before possible busy wait.
            // Write one sector from RingBuf to file.
            if (512 != rb.writeOut(512)) {
				// writeOut failed
				digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
                break;
            }
        }

        // Read ADC0
        uint16_t adc1 = analogRead(A0);

        xQueueOverwrite(xADCtoCRSFQueue, &adc1);
        xQueueReceive(xSerialToLogQueue, &receivedData, 0);
        
        // Print spareMicros into the RingBuf as test data.
        rb.print(millis());
        rb.write(',');
        // Print adc1 into RingBuf.
        rb.print(adc1);
        rb.write(',');
        rb.print(receivedData.current);
        rb.write(',');
        rb.print(receivedData.load);
        rb.write(',');
        rb.print(receivedData.steering);
        rb.write(',');
        rb.println(receivedData.throttle);

        if (rb.getWriteError()) {
            // Error caused by too few free bytes in RingBuf.
			digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
            break;
        }
        ::vTaskDelay(pdMS_TO_TICKS(1));
    }
	// Execution should never reach here
	digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
    vTaskDelete(nullptr);
}

FLASHMEM __attribute__((noinline)) void setup() {
    ::Serial.begin(921600);
    ::pinMode(arduino::LED_BUILTIN, arduino::OUTPUT);
    ::digitalWriteFast(arduino::LED_BUILTIN, arduino::LOW);

    ::Serial.print("\nSAMPLES_PER_SECOND: ");
    ::Serial.println(SAMPLES_PER_SECOND);
    ::Serial.print("RING_BUF_SECTORS: ");
    ::Serial.println(RING_BUF_SECTORS);
    ::Serial.print("LOG_FILE_SIZE: ");
    ::Serial.println(LOG_FILE_SIZE);

    analogReadResolution(12);
    analogReadAveraging(1);

    xSerialToLogQueue = xQueueCreate(1, sizeof(InfoPacket_t));
    xADCtoCRSFQueue = xQueueCreate(1, sizeof(uint16_t));

    if (( xSerialToLogQueue == NULL ) || (xADCtoCRSFQueue == NULL)) {
		::digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): Queue creation failed!");
        while (1)
        {
            delay(10);
        }
    }

    // Initialize serial servo port
    Serial8.begin(1000000);
    sms_sts.pSerial = &Serial8;
    delay(1000);

    // Initialise CRSF for Arduino library
    crsf = new CRSFforArduino(&Serial7, 29, 28);
    if (!crsf->begin())
    {
        crsf->end();

        delete crsf;
        crsf = nullptr;

		digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): CRSF for Arduino initialisation failed!");
        while (1)
        {
            delay(10);
        }
    }

    rcChannelCount = rcChannelCount > crsfProtocol::RC_CHANNEL_COUNT ? crsfProtocol::RC_CHANNEL_COUNT : rcChannelCount;
    crsf->setRcChannelsCallback(onReceiveRcChannels); 

    if (::xTaskCreate(CRSFRxTask, "Receive_CRSF", 1024, nullptr, 7, nullptr) != pdPASS)	{
		digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): CRSF task creation failed!");
        while (1)
        {
            delay(10);
        }
	}
    if (::xTaskCreate(LoggingTask, "Logging", 2048, nullptr, 2, nullptr) != pdPASS) {
		digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        ::Serial.println("setup(): Logging task creation failed!");
        while (1)
        {
            delay(10);
        }
	}
	
    ::Serial.println("setup(): starting scheduler...");
    ::Serial.flush();

    ::vTaskStartScheduler();
}

void loop() {}

// CRSF callback function
void onReceiveRcChannels(serialReceiverLayer::rcChannels_t *rcChannels)
{
    uint16_t steering = CRSFFAILSAFEVALUE;
    uint16_t throttle = CRSFFAILSAFEVALUE;
    static uint16_t adc1 = 2047; // Midpoint of 12-bit ADC
    InfoPacket_t dataToSend;

    unsigned long thisTime = millis();
    static unsigned long lastTime = millis();

    if (rcChannels->failsafe)
    {
        steering = CRSFFAILSAFEVALUE;
        throttle = CRSFFAILSAFEVALUE;
    }
    else
    {
        // Normal state - no failsafe
        steering = crsf->rcToUs(crsf->getChannel(1));
        throttle = crsf->rcToUs(crsf->getChannel(2));
    }

    // Compensate for millis() overflow
    thisTime = millis();
    if (thisTime < lastTime)
    {
        lastTime = thisTime;
    }

    // Limit to updating the servo at 10ms intervals
    if (thisTime - lastTime >= 10)
    {
        lastTime = thisTime;
            
        // Convert from CRSF to ST servo units
		// (CRSF center 1500, ST servo center 2047 -> offset with +547).
		// ST3020 range matches for 90° perfectly using +/- 512 steps.
        sms_sts.WritePosEx(1, (steering + 547), 0, 0); // Max speed and acceleration

		// Get all data, although we are only interested in load and current
        sms_sts.FeedBack(1);
        if(!sms_sts.getLastError()) {
            dataToSend.load = sms_sts.ReadLoad(-1);
            dataToSend.current = sms_sts.ReadCurrent(-1);
            dataToSend.steering = steering;
            dataToSend.throttle = throttle;
            xQueueOverwrite(xSerialToLogQueue, &dataToSend);
        }

        // Misuse CRSF BaroAltitude telemetry for force feedback
        xQueuePeek(xADCtoCRSFQueue, &adc1, 0);
        int16_t SerialServoLoad = (int16_t)dataToSend.current;
		// Use sign from Feetech/WaveShare load for current data:
        if (dataToSend.load < 0) SerialServoLoad = -SerialServoLoad;
		// baroAltitude = adc1 (2047 centered), verticalSpeed = SerialServoLoad (signed)
        crsf->telemetryWriteBaroAltitude(adc1, SerialServoLoad);
    }

}
