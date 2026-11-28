/* Force feedback code for the radio side.

   Tested with SimpleFOC Mini v2.3 board, attached to Teensy 4.0.
   iFlight iMotor GM3506 with iFlight AS5048A SPI encoder.
   RadioMaster MT12 with EdgeTX v2.12.6 and
   internal ExpressLRS RF module (V4.1.0) at 921600 baud.
   
   - Centers the wheel on startup.
   - Provides continuous viscous weight and subtle return-to-center spring.
   - Enforces firm virtual walls.
   - Monitors supply voltage (Vin/11).
   - Parses incoming CRSFv3 Baro altitude and drives the steering wheel
     torque with this data. 
     Expects 204.7 meter height as zero, 0 to 409.5m "force" range.

   Teensy 4.0 I/O connectivity:
	* (optional) Micro-USB -> PC for serial debug
	* Pin  0 in  (RX1)  - CRSF stream input (tap to TX line from ELRS RF module)
	* Pin  4 out (PWM1) - SimpleFOC Mini v2.3 IN1
	* Pin  5 out (PWM2) - SimpleFOC Mini v2.3 IN2
	* Pin  6 out (PWM3) - SimpleFOC Mini v2.3 IN3
	* Pin  7 out (EN)   - SimpleFOC Mini v2.3 enable pin
	* Pin  8 out (TX2)  - inverted S.BUS trainer signal (connect to MT12 AUX1 RX)
	* Pin 10 out (CS)   - AS5048A encoder CS
	* Pin 11 out (MOSI) - AS5048A encoder MOSI
	* Pin 12 in  (MISO) - AS5048A encoder MISO
	* Pin 13 out (SCK)  - AS5048A encoder SCLK
	* Pin 17 in  (A3)   - SimpleFOC Mini v2.3 Vin/11 (analog)

  If flashing this on a new hw setup, be sure to comment out the two calibration values
  on first run, marked below with "FIRST RUN TODO".

  Steps to setup steering from AS5048A encoder under EdgeTX:
  1) SYSTEM -> HARWARE -> AUX1 -> SBUS Trn Inv.
  2) MODEL -> SETUP -> Trainer mode -> Master/Serial
  3) MODEL -> INPUTS -> ST -> Edit -> Source -> TR1
*/

#include <Arduino.h>
#include <SimpleFOC.h>

// Pins
const int VIN_SENSE_PIN = A3; // Samples supply voltage (divided with 11)

// Constants (in Volts — direct voltage torque mode)
const float MAX_ANGLE_RAD  = 50.0f * (PI / 180.0f); // +/-50° = ~0.87 rad
const float MAX_VOLTAGE    = 6.0f;  // ~1.1A on 5.6 Ohm GM3506
const float WALL_STIFFNESS = 45.0f; // Volts per radian past limit
const float WALL_DAMPING   = 0.40f; // Volts per rad/s at the wall
const float WHEEL_DAMPING  = 0.08f; // Continuous viscous "weight" (Volts per rad/s)
const float CENTER_SPRING  = 1.2f;  // Subtle return-to-center spring (Volts per rad)

// Soft stiction-overcoming boost near center (smoothly ramps to +/-0.25V within ~6 deg)
const float CENTER_BOOST      = 0.25f; // Volts to overcome static cogging near 0°
const float CENTER_BOOST_GAIN = 15.0f; // Steepness around 0 rad

// Voltage divider scaling: 3.3V ADC ref / 1023 counts (10-bit ADC) * 11 (Vin/11 divider)
const float VIN_SCALE      = (3.3f / 1023.0f) * 11.0f;
const float LOW_BATT_VOLTS = 6.6f;  // 2S LiPo low-voltage warning threshold

// CRSF Telemetry Config
const uint32_t CRSF_BAUD          = 921600;  // Tapping directly onto ExpressLRS module's TX pin
const float    ZERO_FORCE_DM      = 2047.0f; // Fixed 204.7 m no-load center (12-bit ADC midpoint)
const float    MAX_FFB_VOLTAGE    = 3.5f;    // Max steering force from car telemetry (Volts)
const float    FFB_POLARITY       = 1.0f;    // Set to -1.0f to invert the force direction
const uint32_t TELEM_TIMEOUT_MS   = 150;     // Timeout to zero out telemetry force, if signal loss > 150 ms

// S.BUS Trainer Output Config (Teensy 4.0 Pin 8 TX2 -> MT12 AUX1 RX)
const uint32_t SBUS_BAUD          = 100000;
const uint32_t SBUS_INTERVAL_MS   = 7;      // ~143 Hz trainer update rate
const float    STEER_POLARITY     = -1.0f;  // remove negation to invert steering direction

float supply_voltage = 7.4f;    // Variable to hold sampled battery voltage, initialized to nominal 2 LiPo voltage
float crsf_ffb_voltage = 0.0f;  // Incoming force feedback value, normalized to -MAX_FFB_VOLTAGE..+MAX_FFB_VOLTAGE
elapsedMillis last_telem_ms;    // time from last incoming force feedback value [ms]

// Motor & driver
BLDCMotor motor = BLDCMotor(11); // iFlight iMotor GM3506 (22 poles, 11 pole pairs)
                                 // Explicitly not specifying further arguments, such as
                                 // 2.8f line-to-line resistance and 135 KV
                                 // to keep control value unit in Volts
BLDCDriver3PWM driver = BLDCDriver3PWM(4, 5, 6, 7); // set PWM pins 
// Note that all 3 PWM outputs (IN1 to IN3) need to be on same FlexPWM on Teensy 4
// https://docs.simplefoc.com/choosing_pwm_pins#teensy4

// AS5048A Magnetic Encoder on SPI (CS = Pin 10)
MagneticSensorSPI sensor = MagneticSensorSPI(AS5048_SPI, 10);

Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

float readSupplyVoltage() {
  return analogRead(VIN_SENSE_PIN) * VIN_SCALE;
}

// Standard CRSF CRC8 (polynomial 0xD5)
uint8_t crsfCrc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? ((crc << 1) ^ 0xD5) : (crc << 1);
    }
  }
  return crc;
}

// Non-blocking byte-by-byte CRSF parser for Serial1 (Teensy 4.0 pin 0, RX1)
void pollCRSFtelemetry() {
  static uint8_t buf[64];
  static uint8_t idx = 0;
  static uint8_t expected_len = 0;
  static elapsedMicros byte_gap_us;

  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    // Reset parser if gap between bytes exceeds 1.5 ms (prevents mid-frame misalignment)
    if (idx > 0 && byte_gap_us > 1500) {
      idx = 0;
    }
    byte_gap_us = 0;

    if (idx == 0) {
      // CRSF sync/address byte (0xC8 from RX/module, 0xEA from EdgeTX Telem Mirror)
      if (b == 0xC8 || b == 0xEA) {
        buf[idx++] = b;
      }
    } else if (idx == 1) {
      // Frame length byte (type + payload + crc): valid range 2..62
      if (b >= 2 && b <= 62) {
        buf[idx++] = b;
        expected_len = b + 2; // total frame bytes including sync and length
      } else {
        idx = 0;
      }
    } else {
      buf[idx++] = b;
      if (idx >= expected_len) {
        // Verify CRC8 over [type .. payload] (excludes sync, len, and trailing crc)
        uint8_t crc_calc = crsfCrc8(&buf[2], expected_len - 3);
        uint8_t crc_recv = buf[expected_len - 1];

        if (crc_calc == crc_recv && buf[2] == 0x09 && expected_len >= 6) {
          // Unpack 16-bit big-endian CRSF Barometric Altitude
          uint16_t packed = ((uint16_t)buf[3] << 8) | buf[4];
          int32_t alt_dm = (packed & 0x8000)
                             ? ((packed & 0x7FFF) * 10)
                             : ((int32_t)packed - 10000);

          // Convert 0..4095 decimeters (2047 = center) to normalized [-1.0 .. +1.0]
          float normalized = ((float)alt_dm - ZERO_FORCE_DM) / 2047.5f;
          normalized = _constrain(normalized, -1.0f, 1.0f);

          crsf_ffb_voltage = normalized * MAX_FFB_VOLTAGE * FFB_POLARITY;
          last_telem_ms = 0;
        }
        idx = 0;
      }
    }
  }
}

// Pack 16 channels (11-bit each, 172..1811, center 992) into a 25-byte SBUS frame
void sendSbusFrame(uint16_t ch1_steering) {
  static uint16_t ch[16] = {
    992, 992, 992, 992, 992, 992, 992, 992,
    992, 992, 992, 992, 992, 992, 992, 992
  };
  ch[0] = _constrain(ch1_steering, 172, 1811);

  uint8_t pkt[25];
  pkt[0] = 0x0F; // SBUS header

  // Bit-pack 16 x 11-bit channels into bytes 1..22
  pkt[1]  = (uint8_t)((ch[0] & 0x07FF));
  pkt[2]  = (uint8_t)((ch[0] & 0x07FF) >> 8 | (ch[1] & 0x07FF) << 3);
  pkt[3]  = (uint8_t)((ch[1] & 0x07FF) >> 5 | (ch[2] & 0x07FF) << 6);
  pkt[4]  = (uint8_t)((ch[2] & 0x07FF) >> 2);
  pkt[5]  = (uint8_t)((ch[2] & 0x07FF) >> 10 | (ch[3] & 0x07FF) << 1);
  pkt[6]  = (uint8_t)((ch[3] & 0x07FF) >> 7 | (ch[4] & 0x07FF) << 4);
  pkt[7]  = (uint8_t)((ch[4] & 0x07FF) >> 4 | (ch[5] & 0x07FF) << 7);
  pkt[8]  = (uint8_t)((ch[5] & 0x07FF) >> 1);
  pkt[9]  = (uint8_t)((ch[5] & 0x07FF) >> 9 | (ch[6] & 0x07FF) << 2);
  pkt[10] = (uint8_t)((ch[6] & 0x07FF) >> 6 | (ch[7] & 0x07FF) << 5);
  pkt[11] = (uint8_t)((ch[7] & 0x07FF) >> 3);
  pkt[12] = (uint8_t)((ch[8] & 0x07FF));
  pkt[13] = (uint8_t)((ch[8] & 0x07FF) >> 8 | (ch[9] & 0x07FF) << 3);
  pkt[14] = (uint8_t)((ch[9] & 0x07FF) >> 5 | (ch[10] & 0x07FF) << 6);
  pkt[15] = (uint8_t)((ch[10] & 0x07FF) >> 2);
  pkt[16] = (uint8_t)((ch[10] & 0x07FF) >> 10 | (ch[11] & 0x07FF) << 1);
  pkt[17] = (uint8_t)((ch[11] & 0x07FF) >> 7 | (ch[12] & 0x07FF) << 4);
  pkt[18] = (uint8_t)((ch[12] & 0x07FF) >> 4 | (ch[13] & 0x07FF) << 7);
  pkt[19] = (uint8_t)((ch[13] & 0x07FF) >> 1);
  pkt[20] = (uint8_t)((ch[13] & 0x07FF) >> 9 | (ch[14] & 0x07FF) << 2);
  pkt[21] = (uint8_t)((ch[14] & 0x07FF) >> 6 | (ch[15] & 0x07FF) << 5);
  pkt[22] = (uint8_t)((ch[15] & 0x07FF) >> 3);

  pkt[23] = 0x00; // Flags byte (no failsafe, no frame lost)
  pkt[24] = 0x00; // SBUS footer

  Serial2.write(pkt, 25);
}

void setup() { 
  Serial.begin(921600);
  Serial1.begin(CRSF_BAUD);
  Serial2.begin(SBUS_BAUD, SERIAL_8E2);
  SimpleFOCDebug::enable(&Serial);

  // Read initial battery voltage
  pinMode(VIN_SENSE_PIN, INPUT);
  supply_voltage = readSupplyVoltage();
  Serial.print(F("Initial Vin: "));
  Serial.print(supply_voltage, 2);
  Serial.println(F(" V"));
  
  // Initialize AS5048A SPI sensor
  sensor.init();
  motor.linkSensor(&sensor);

  // Driver init
  driver.voltage_power_supply = supply_voltage;
  driver.voltage_limit = supply_voltage;
  driver.pwm_frequency = 25000;
  // Only when using current sensing with Teensy 4, would need to limit to 20 kHz:
  // https://docs.simplefoc.com/low_side_current_sense#current-sensing-support-per-mcu-architecture
  if(!driver.init()){
    Serial.println("Driver init failed!");
    return;
  }
  motor.linkDriver(&driver);
  
  // Motor config & init
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::torque;
  motor.voltage_limit = MAX_VOLTAGE;
  motor.LPF_velocity.Tf = 0.01f; // Smoothen velocity reading for better damping

  // Monitoring
  motor.useMonitoring(Serial);
  motor.monitor_downsample = 5000;
  motor.monitor_variables = _MON_VOLT_Q | _MON_ANGLE;

  // Init motor
  if(!motor.init()){
    Serial.println("Motor init failed!");
    return;
  }
  
  // Use measured calibration values
  // FIRST RUN TODO: comment those two lines out to re-calibrate:
  motor.sensor_direction = Direction::CW;
  motor.zero_electric_angle = 5.10f;

  // Start FOC
  if(!motor.initFOC()){
    Serial.println("FOC init failed!");
    return;
  }

  // Center the steering wheel
  motor.controller = MotionControlType::angle;
  motor.velocity_limit = 6.3f; // Gentle homing speed (rad/s)
  unsigned long start_time = millis();
  while (millis() - start_time < 1000) { // Limit the movement to 1 second
    motor.loopFOC();
    motor.move(0.0f);
  }

  // Switch back to torque mode for force feedback
  motor.controller = MotionControlType::torque;
  motor.target = 0;

  command.add('M', doMotor, "Motor");
  Serial.println(F("Motor ready!"));
}

void loop() {
  motor.loopFOC();

  // Poll incoming CRSF telemetry
  pollCRSFtelemetry();

  // Periodically sample and low-pass filter Vin (every 100 ms)
  static elapsedMillis vin_timer;
  static bool low_battery = false;
  if (vin_timer >= 100) {
    vin_timer = 0;
    float measured_v = readSupplyVoltage();
    // Add some filtering
    supply_voltage = 0.9f * supply_voltage + 0.1f * measured_v;
    driver.voltage_power_supply = supply_voltage;
    driver.voltage_limit = supply_voltage;
    if (measured_v > LOW_BATT_VOLTS) {
      low_battery = false;
    } else {
      low_battery = true;
    }
  }

  if (low_battery)
  {
	// Stop force feedback if battery is low,
	// to keep more important parts still running
    motor.move(0.0f);
    // Print supply voltage warning/status every 2 seconds
    static elapsedMillis status_timer;
    if (status_timer >= 2000) {
      status_timer = 0;
      Serial.print(F("Vin: "));
      Serial.print(supply_voltage, 2);
      Serial.println(F(" V [LOW BATTERY - MOTOR DISABLED]"));
    }
  } else {
    // Get current position and filtered shaft velocity
    float current_angle = motor.shaft_angle;
    float current_vel   = motor.shaft_velocity;

    // Failsafe: stop FFB motor, if telemetry packets stop arriving
    float telemetry_ffb = (last_telem_ms < TELEM_TIMEOUT_MS) ? crsf_ffb_voltage : 0.0f;

    // Clamp external FFB telemetry from pushing past the +/- angle limits
    if (current_angle >= MAX_ANGLE_RAD && telemetry_ffb > 0.0f) {
      telemetry_ffb = 0.0f;
    } else if (current_angle <= -MAX_ANGLE_RAD && telemetry_ffb < 0.0f) {
      telemetry_ffb = 0.0f;
    }

    // Add continuous virtual "weight" (damping)
    float total_voltage = telemetry_ffb;
    total_voltage -= (WHEEL_DAMPING * current_vel);

    // Soft end-stop wall forces past +/- angle limits
    if (current_angle > MAX_ANGLE_RAD) {
      float penetration = current_angle - MAX_ANGLE_RAD;
      total_voltage -= (WALL_STIFFNESS * penetration) + (WALL_DAMPING * current_vel);
    } else if (current_angle < -MAX_ANGLE_RAD) {
      float penetration = current_angle - (-MAX_ANGLE_RAD);
      total_voltage -= (WALL_STIFFNESS * penetration) + (WALL_DAMPING * current_vel);
    }

	// Add centering spring
    float center_force = (CENTER_SPRING * current_angle) 
                       + (CENTER_BOOST * tanhf(CENTER_BOOST_GAIN * current_angle));
    total_voltage -= center_force;

    // Clamp total current to protect the GM3506 and SimpleFOC Mini v2.3
    total_voltage = _constrain(total_voltage, -MAX_VOLTAGE, MAX_VOLTAGE);
    motor.move(total_voltage);
  }

  static elapsedMillis sbus_timer;
  if (sbus_timer >= SBUS_INTERVAL_MS) {
    sbus_timer = 0;
    // Map [-MAX_ANGLE_RAD .. +MAX_ANGLE_RAD] -> [-1.0 .. +1.0] to SBUS range [172 .. 1811]
    float norm_steer = _constrain(motor.shaft_angle / MAX_ANGLE_RAD, -1.0f, 1.0f) * STEER_POLARITY;
    uint16_t steering_val = (uint16_t)(992.0f + norm_steer * 819.0f);
    sendSbusFrame(steering_val);
  }

  motor.monitor();
  command.run();
}
