/* Force feedback haptic tester.

   Tested with SimpleFOC Mini v2.3 board, attached to Teensy 4.0.
   iFlight iMotor GM3506 with iFlight AS5048A SPI encoder.
   
   - Centers the wheel on startup.
   - Provides continuous viscous weight and subtle return-to-center spring.
   - Enforces firm virtual walls.
   - Monitors supply voltage (Vin/11) on Teensy A3 (pin 17).
*/

#include <Arduino.h>
#include <SimpleFOC.h>

// Pins
const int VIN_SENSE_PIN = A3; // Connected to SimpleFOC Mini 2.3 Vin/11

// Constants (in Volts — direct voltage torque mode)
const float MAX_ANGLE_RAD  = 50.0f * (PI / 180.0f); // +/-50° = ~0.87266 rad
const float MAX_VOLTAGE    = 6.0f;  // ~1.1A on 5.6 Ohm GM3506
const float WALL_STIFFNESS = 45.0f; // Volts per radian past limit
const float WALL_DAMPING   = 0.40f; // Volts per rad/s at the wall
const float WHEEL_DAMPING  = 0.08f; // Continuous viscous "weight" (Volts per rad/s)
const float CENTER_SPRING  = 1.2f;  // Subtle return-to-center spring (Volts per rad)

// Soft stiction-overcoming boost near center (smoothly ramps to +/-0.25V within ~6 deg)
const float CENTER_BOOST      = 0.25f; // Volts to overcome static cogging near 0°
const float CENTER_BOOST_GAIN = 15.0f; // Steepness around 0 rad

// Voltage divider scaling: 3.3V ADC ref / 1023 counts * 11 (Vin/11 divider)
const float VIN_SCALE      = (3.3f / 1023.0f) * 11.0f;
const float LOW_BATT_VOLTS = 6.6f;  // 2S LiPo low-voltage warning threshold

float supply_voltage = 7.4f;

// Motor & driver
BLDCMotor motor = BLDCMotor(11); // iFlight iMotor GM3506 (22 poles, 11 pole pairs)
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

void setup() { 
  Serial.begin(921600);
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
  
  // Use measured calibration values (comment those two lines out to re-calibrate)
  motor.sensor_direction = Direction::CW;
  motor.zero_electric_angle = 5.10f;

  // Start FOC
  if(!motor.initFOC()){
    Serial.println("FOC init failed!");
    return;
  }

  // Center the steering wheel
  motor.controller = MotionControlType::angle;
  motor.velocity_limit = 6.0f; // Gentle homing speed (rad/s)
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

    // Driven force feedback value (in Volts)
    float telemetry_ffb = 0.0f; // TODO! Read in from ExpressLRS telemetry

    // Clamp external FFB telemetry from pushing past the +/- angle limits
    if (current_angle >= MAX_ANGLE_RAD && telemetry_ffb > 0.0f) {
      telemetry_ffb = 0.0f;
    } else if (current_angle <= -MAX_ANGLE_RAD && telemetry_ffb < 0.0f) {
      telemetry_ffb = 0.0f;
    }

    // Add continuous virtual "weight" (damping) and centering spring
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

    float center_force = (CENTER_SPRING * current_angle) 
                       + (CENTER_BOOST * tanhf(CENTER_BOOST_GAIN * current_angle));
    total_voltage -= center_force;

    // Clamp total current to protect the GM3506 and SimpleFOC Mini v2.3
    total_voltage = _constrain(total_voltage, -MAX_VOLTAGE, MAX_VOLTAGE);
    motor.move(total_voltage);
  }

  motor.monitor();
  command.run();
}
