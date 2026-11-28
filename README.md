# Force-Feedback R/C

Inspired by the work of `Indeterminate Design`, I am trying to replicate what the original author did with dual ESP32 setup, but in my case using an <a href="https://www.expresslrs.org/">ExpressLRS</a> RF-wireless link and an <a href="https://edgetx.org/">EdgeTX</a> radio. Please see the following video about the original work by `Indeterminate Design`:

[![Realistic Force Feedback in an RC Car?](https://img.youtube.com/vi/758vn4TrJ9U/0.jpg)](https://www.youtube.com/watch?v=758vn4TrJ9U)

Although here, the original example shown targets a R/C car, the force-feedback (FFB) idea in R/C models is by no means limited to cars only. FFB would be interesting for many more types of R/C models, such as gliders, planes, sailing boats or other types, where being able to feel the forces acting on the control surfaces of the model would enhance the controllability.

In order to add FFB to a normal R/C model, modifications are needed on the model side, as well as on the radio side. The model needs sensors to measure the forces and the radio needs actuators in order to generate the feedback forces at the fingertips of the user. The following text splits the discussion into model and radio side.

## Model side setup

There are various options to sample the forces acting on the model control surfaces, such as using a load cell based force sensor or a force sensitive resistor (FSR) between the actuator (usually a R/C servo) and the control surface (e.g. steering wheels of the R/C car or control flaps on an aerial model). An even cleverer way would be to use just a servo that internally is able to provide info about the force or torque it currently generates to hold or drive into the targeted position.

Typical R/C servos (usually with a 3-pin Futaba or JR servo plug) do not provide any feedback. Although internally, all use closed-loop-controllers to keep the targeted position, the details about the internal activity, are not provided in any means back to the receiver or flight controller, driving the servos. DroneCAN servos usually also do not provide force/torque/load info.

But luckily, Feetech/Waveshare ST/STS series serial protocol servos offer load output via their custom digital protocol. Their API offers two values interesting for FFB - the bidirectional load value and the positive only current value. The load value offered is the internal PWM value used to drive the servo motor and goes from -1000 to +1000 and represents -100.0% to +100.0% (whereas sign is indicated at bit 10). Even more interesting is the current value, which is physically measured over a 0.01 Ohm shunt and amplified and digitized. The shunt is before the output stage MOSFETs, which is why it is always positive, irrespective, which way the motor is being turned at. The resolution is 6.5 mA per step. Combining the value from load with the current reading, we get the motor torque reading digitally out from Feetech/Waveshare ST/STS series serial protocol servos. The servos are controlled via 3.3V logic level half-duplex 1,000,000 baud serial communication protocol. The protocol is well documented (https://ftservo.github.io/ftservo-wiki/en/reference/protocol/) and a ready to use library is provided (https://github.com/ftservo/FTServo_Arduino/).

### Waveshare ST3020 serial protocol servo

Below some pictures of the internal of <a href="https://www.waveshare.com/st3020-servo.htm">Waveshare ST3020 serial protocol servo</a>:

<a href="/docs/assets/ST3020_01.jpg"><img src="/docs/assets/ST3020_01.jpg" height="200"></a> 
<a href="/docs/assets/ST3020_02.jpg"><img src="/docs/assets/ST3020_02.jpg" height="200"></a> 
<a href="/docs/assets/ST3020_03.jpg"><img src="/docs/assets/ST3020_03.jpg" height="200"></a>

<a href="/docs/assets/ST3020_04.jpg"><img src="/docs/assets/ST3020_04.jpg" height="200"></a> 
<a href="/docs/assets/ST3020_05.jpg"><img src="/docs/assets/ST3020_05.jpg" height="200"></a>

As you can see, Waveshare ST3020 uses <a href="https://www.gigadevice.com/product/mcu/entry-level-mcus/gd32f1x0-series/gd32f130">GD32F130</a> as it's main MCU. The brushed servo motor is driven using dual <a href="https://semic-boutique.com/wp-content/uploads/2021/01/EG2104.pdf">EG2104</a> MOSFET half-bridge drivers with <a href="https://www.fetek.com.tw/datasheet/FKBA3202.pdf">FETek FKBA3202</a> dual N-channel MOSFETs. Gainsil <a href="https://uploadcdn.oneyac.com/attachments/files/brand_pdf/gainsil/GS8592-MR.pdf">GS8591</a> Rail-to-Rail Op-Amp (U6) is used to amplifiy the 0.01 Ohm motor H-bridge shunt signal. You can also see a 6V 78L06 linear voltage regulator and (possibly, not 100% sure) a Torex <a href="https://product.torexsemi.com/system/files/series/xc6115.pdf">XC6115C229MR</a> 2.9V voltage regulator (U5).

Power filtering (100µF/25V capacitor) and power plus serial bus pass-through board:

<a href="/docs/assets/ST3020_06.jpg"><img src="/docs/assets/ST3020_06.jpg" height="200"></a>
<a href="/docs/assets/ST3020_10.jpg"><img src="/docs/assets/ST3020_10.jpg" height="200"></a>

Infineon/AMS 12-bit <a href="https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5600-datasheet-en.pdf">AS5600</a> hall rotary encoder:

<a href="/docs/assets/ST3020_07.jpg"><img src="/docs/assets/ST3020_07.jpg" height="200"></a>
<a href="/docs/assets/ST3020_08.jpg"><img src="/docs/assets/ST3020_08.jpg" height="200"></a>
<a href="/docs/assets/ST3020_09.jpg"><img src="/docs/assets/ST3020_09.jpg" height="200"></a>

### Load cell reference sensor

A reference sensor is needed to verify the usability of the load/current signal output from the Feetech/Waveshare serial protocol servos for force feedback applications. From sensor signal quality perspective, a promising candidate is a strain-gauge based load cell. After some consideration, I picked <a href="https://www.7sensor.com/DYZ-100-DAYSENSOR-High-precision-Mini-small-size-Tension-Compression-pressure-Force-sensor-miniature-Button-column-type-load-cell-pd513485868.html">Daysensor DYZ-100</a>, a tiny 15 mm diameter +/- 100 Newton push/pull sensor puck, as a reference sensor. Designed and lathed appropriate mounts for M2.5 ball-heads out of stainless steel (technical drawing below) and the result can be seen below:

<a href="/docs/assets/BallLinkAdapter.png"><img src="/docs/assets/BallLinkAdapter.png" height="200"></a> 
<a href="/docs/assets/servo_and_forcesensor.jpg"><img src="/docs/assets/servo_and_forcesensor.jpg" height="200"></a>

The DYZ-100 Wheatstone bridge is connected to a simple <a href="https://de.aliexpress.com/item/1005006230563668.html">INA333</a> based load cell instrumentation amplifier and initially only rudimentary dual resistor based voltage divider offset bias schem. With this, I get nice 0 to 3.3V analog output, with 1.65V no load/center value.

### R/C car for testing

In comparison to more complex models, such as gliders or planes, a typical R/C car, as also used by original author `Indeterminate Design`, is a good testing bed for FFB, as only a single steering servo FFB channel is used. After some time to select among a sheer amount of R/C car options, I picked a <a href="http://www.mjxrc.net/goodshow/10210-hyper-go-10210.html">MJX 10210 buggy</a>, as it is of decent size (1:10 scale) and originally comes with a steering servo that closely resembles the targeted WaveShare ST3020 from size and specs perspective and also has by default a 3S battery, which perfectly matches the voltage requirements/specs of ST3020.

Due to my desire to add the load cell based reference sensor in between the steering control rod, had to somewhat rework the body and the order of components, but it looks like, I was able to find a nicely fitting solution (just millimeters of additional space on all sides, but still a good fit). Some pics:

<a href="/docs/assets/car_01.jpg"><img src="/docs/assets/car_01.jpg" height="200"></a>
<a href="/docs/assets/car_02.jpg"><img src="/docs/assets/car_02.jpg" height="200"></a>
<a href="/docs/assets/car_03.jpg"><img src="/docs/assets/car_03.jpg" height="200"></a>

Note the <a href="https://de.aliexpress.com/item/1005006230563668.html">INA333 based load cell instrumentation amplifier board</a> (in violet) embedded on a rail of the side of the 3D printed housing:

<a href="/docs/assets/car_04.jpg"><img src="/docs/assets/car_04.jpg" height="200"></a>

You can find the 3D printable ST3020 servo mount in 3MF format under: <a href="/docs/assets/ST3020_mount.3mf">/docs/assets/ST3020_mount.3mf</a>

The MJX 10210 buggy came with a proprietary R/C controller and receiver. But as this was closed-source and also the underlying technical details are not well known, I replaced the original MJX R/C system against the open-source ExpressLRS RF link. Going with ExpressLRS RF link system has the added benefit of a very high telemetry update rate, which is beneficial for forwarding the sampled force values to the radio. I remember reading a while ago that for human tele-haptics, ideally the latency should be not much more than a millisecond, cannot find the reference anymore though. With current highest frequency ExpressLRS settings (F1000 update rate), the telemetry is transferred at 500 Hz. Due to open-source nature of the project, this could be changed with some effort to be even faster.

At present day, ExpressLRS codebase does not yet support talking natively with Feetech/Waveshare serial protocol servos, so I created a man-in-the-middle board, based around <a href="https://www.pjrc.com/store/teensy41.html">Teensy 4.1</a> to sample the reference sensor, talk bi-directionally with the ExpressLRS receiver (using CRSF protocol), talk bi-directionally using the Feetech serial servo protocol with the ST3020 serial servo and also log at approx. 1 kHz the sampled data to the connected microSD card for later analysis. As an interface between Teensy 4.1 and ST3020, I am using a <a href="https://www.waveshare.com/bus-servo-adapter-a.htm">WaveShare Serial Servo Bus driver board</a>. The WaveShare serial bus driver board is converting the full-duplex serial stream from Teensy to the half-duplex serial signal, in addition to acting as a 5V BEC for the Teensy and the ExpressLRS receiver.

Designed and 3D-printed (black PETG) an electronics box, containing Teendy 4.1, Waveshare serial servo bus driver board and <a href="https://radiomasterrc.com/products/xr2-nano-2-4ghz-expresslrs-receiver">RadioMaster XR2 2.4 GHz ExpressLRS receiver</a>. Some pics:

<a href="/docs/assets/car_05.jpg"><img src="/docs/assets/car_05.jpg" height="200"></a>
<a href="/docs/assets/car_06.jpg"><img src="/docs/assets/car_06.jpg" height="200"></a>
<a href="/docs/assets/car_07.jpg"><img src="/docs/assets/car_07.jpg" height="200"></a>

The case is made out of two halves, whereas the bottom half slides into the center brace bar. The top cap is held down using a M4x10 screw and it fixates all 3 electronics boards. Even though, threading a M4 screw into PETG plastics works quite well, I opted for a <a href="https://cnckitchen.store/de/products/heat-set-insert-m4-x-8-1-50-pieces">CNC-Kitchen M4 thread insert</a> for longevity reasons.

You can find the 3D printable two halves of the electronics center bar mount in 3MF format under:

* <a href="/docs/assets/CenterBraceElectronicsClampBottom.3mf">/docs/assets/CenterBraceElectronicsClampBottom.3mf</a> and  
* <a href="/docs/assets/CenterBraceElectronicsClampTop.3mf">/docs/assets/CenterBraceElectronicsClampTop.3mf</a>

Under `/model` you can find a short <a href="https://code.visualstudio.com/">Visual Studio Code</a> + <a href="https://platformio.org/">PlatformIO</a> project for the Teensy 4.1. Internally, it uses <a href="https://www.freertos.org/">FreeRTOS</a> and spans two tasks - one task for logging (<- writing data to microSD card) and analog reference load cell gathering and the other task for CRSF and communicating with the Waveshare/Feetech serial servo.

As currently the latest <a href="https://github.com/tbs-fpv/tbs-crsf-spec/">CRSF protocol</a>, <a href="https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md">CRSFv3</a>, does not yet support force feedback, the current code misuses <a href="https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#0x09-barometric-altitude--vertical-speed">CRSF barometric altitude telemetry message</a> and packs the sampled force data as a barometric altitude message, with center around 204.7 meters (internal middle point of 12-bit ADC).

## Radio side setup

Discovered that <a href="https://radiomasterrc.com/products/mt12-surface-radio-controller">RadioMaster MT12</a> pistol grip radio targeting mostly surface R/C models, can be easily modified to include <a href="https://iflight-rc.eu/en/products/ipower-gm3506-gimbal-motor-with-encoder">iFlight iPower GM3506 motor with encoder</a>. Below an image, where from left to right you can see: iFlight iPower GM3506 motor, iFlight iPower AS5048A Magnetic Encoder attached to MT12 steering wheel plastic, 3D printed custom wheel (silver PETG), MT12 steering wheel grip foam:

<a href="/docs/assets/steering_wheel.jpg"><img src="/docs/assets/steering_wheel.jpg" width="720"></a>

Here couple of further pics, showing the setup in a more assembled state:

<a href="/docs/assets/mt12_steering_01.jpg"><img src="/docs/assets/mt12_steering_01.jpg" height="200"></a>
<a href="/docs/assets/mt12_steering_02.jpg"><img src="/docs/assets/mt12_steering_02.jpg" height="200"></a>
<a href="/docs/assets/mt12_steering_03.jpg"><img src="/docs/assets/mt12_steering_03.jpg" height="200"></a>

<a href="/docs/assets/mt12_steering_04.jpg"><img src="/docs/assets/mt12_steering_04.jpg" height="200"></a>
<a href="/docs/assets/mt12_steering_05.jpg"><img src="/docs/assets/mt12_steering_05.jpg" height="200"></a>
<a href="/docs/assets/mt12_steering_06.jpg"><img src="/docs/assets/mt12_steering_06.jpg" height="200"></a>

You can find the 3D printable RadioMaster MT12 steering wheel grip rubber mount onto GM3506 motor in 3MF format under: <a href="/docs/assets/GM3506_MT12_steering_wheel_hub.3mf">/docs/assets/GM3506_MT12_steering_wheel_hub.3mf</a>

Plan to use <a href="https://www.makerfabs.com/simplefocmini.html">SimpleFOC Mini v2.3</a> board to control the motor. There are two major benefits of this newer version, in comparison to the  original setup by `Indeterminate Design`, where a <a href="https://docs.simplefoc.com/mini_v1_connect_hardware">SimpleFOC Mini v1.0</a> board was used. The newer v2.3 board has support to sense the motor phase currents (<a href="https://docs.simplefoc.com/low_side_current_sense">low-side current sensing</a>) and also can operate down to 5V, meaning does not need in EdgeTX radios unusual 3S setup, but can use the std. 2S LiPo as the power source.

Initial <a href="https://github.com/simplefoc/Arduino-FOC">SimpleFOC library</a> tests on a <a href="https://www.pjrc.com/store/teensy40.html">Teensy 4.0</a> radio side control board and <a href="https://iflight-rc.eu/en/products/as5048a-magnetic-encoder?variant=49185000685833">iFlight iPower AS5048A encoder</a>, look promising.

Further work is still in progress.
