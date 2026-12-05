/* Force feedback haptic tester.

   Tested with SimpleFOC Mini v2.3 board, attached to Teensy 4.0.
   iFlight iMotor GM3506 with iFlight AS5048A SPI encoder.
   
   How-to use:
   hook Teensy via USB up to computer and issue from a terminal:
   M<value>CR+LF
   where value is from 0 up to +/- 1.0 (for motor/torque current +/- 1 Amps)
   while holding the motor (=steering wheel) with your fingers.
   
   I would suggest not to go above +/- 1 Amps, while testing this.
*/

#include <Arduino.h>
#include <SimpleFOC.h>

// Motor & driver
BLDCMotor motor = BLDCMotor(11); // iFlight iMotor GM3506 (22 poles, 11 pole pairs)
BLDCDriver3PWM driver = BLDCDriver3PWM(4, 5, 6, 7); // set PWM pins 
// Note that all 3 PWM outputs (IN1 to IN3) need to be on same FlexPWM on Teensy 4
// https://docs.simplefoc.com/choosing_pwm_pins#teensy4

// AS5048A Magnetic Encoder on SPI (CS = Pin 10)
MagneticSensorSPI sensor = MagneticSensorSPI(AS5048_SPI, 10);

// SimpleFOC Mini v2.3 Low-Side Current Sense: 150 mV/A gain on ADC1 pins A0, A1, A2
// Do note that (on original!) SimpleFOC Mini v2.3 there is a slight mixup with labelling:
// CS1 measures current of phase of IN2 and CS2 measures the current of phase controlled by IN1...
// Thus, best to attach those lines physically crossed.
// Alternatively use the following argument order instead: LowsideCurrentSense(150.0f, A1, A0, A2)
LowsideCurrentSense current_sense = LowsideCurrentSense(150.0f, A0, A1, A2);

Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

void setup() { 
  Serial.begin(921600);

  SimpleFOCDebug::enable(&Serial);
  
  // Initialize AS5048A SPI sensor
  sensor.init();
  motor.linkSensor(&sensor);

  // Driver init
  driver.voltage_power_supply = 7.4f; // 2-cell LiPo
  driver.voltage_limit = 7.4f;
  driver.pwm_frequency = 20000; // Max limit on Teensy 4, see:
  // https://docs.simplefoc.com/low_side_current_sense#current-sensing-support-per-mcu-architecture
  if(!driver.init()){
    Serial.println("Driver init failed!");
    return;
  }
  
  motor.linkDriver(&driver);
  
  // Link driver to current sense for synchronization
  current_sense.linkDriver(&driver);

  // Motor config & init
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller = MotionControlType::torque;
  // Monitoring
  motor.useMonitoring(Serial);
  motor.monitor_downsample = 100000;
  motor.monitor_variables = _MON_CURR_Q | _MON_CURR_D;

  motor.current_limit = 1.5f; // Amps (do not go over this for GM3506)
  // Filter time constant: 5ms-10ms smooths out the rare ~50mA switching spikes
  motor.LPF_current_q.Tf = 0.008f;
  motor.LPF_current_d.Tf = 0.008f;

  // Gentle starting PI gains for GM3506 (~5.6 Ohm line-to-line)
  motor.PID_current_q.P = 1.0f;
  motor.PID_current_q.I = 40.0f;
  motor.PID_current_q.D = 0.0f;

  motor.PID_current_d.P = 1.0f;
  motor.PID_current_d.I = 40.0f;
  motor.PID_current_d.D = 0.0f;

  // Init motor
  if(!motor.init()){
    Serial.println("Motor init failed!");
    return;
  }
  _delay(10); // Give DRV8316 CSAs a moment to settle at mid-voltage 1.65V (=zero current)

  // Current sense init (this needs to be called after motor.init() so zero-offset calibrates at 1.65V)
  if(!current_sense.init()){
    Serial.println("Current sense init failed!");
    return;
  }
  
  motor.linkCurrentSense(&current_sense);

  // Skip physical alignment routines using cached calibration values
  motor.sensor_direction = Direction::CW;
  motor.zero_electric_angle = 0.0f;
  current_sense.skip_align = true;

  // Start FOC
  if(!motor.initFOC()){
    Serial.println("FOC init failed!");
    return;
  }

  motor.target = 0;
  command.add('M', doMotor, "Motor");

  Serial.println(F("Motor ready - Current sensing active."));
}

void loop() {
  static elapsedMicros foc_timer;
  if (foc_timer >= 100) { // 100 us = limit to 10 kHz FOC rate for smoother ADC
    foc_timer = 0;
    motor.loopFOC();
    motor.move();
  }  
  motor.monitor();
  command.run();
}
