# Scylla robot wiring

Open the [Altium Designer project](Scylla.PrjPcb) to edit the three sheets, or view the [printable wiring diagram](Scylla-Wiring.pdf). The drawing describes connections between the modules on the robot. The pin identifiers follow module markings and firmware GPIO names. Read matching net labels as one electrical connection across sheets.

| Sheet | What it shows |
| --- | --- |
| [1. Power and controller](01-Power-and-controller.SchDoc) | The 2S pack, main switch, regulator branches, DIYMORE STM32F407VGT6, and PCA9685 |
| [2. Sensors and controls](02-Sensors-and-controls.SchDoc) | Three VL53L0X modules, eight-channel IR array, TCS34725 and LED control, SH1106 OLED, and the PE3 task button |
| [3. Servo drive](03-Servo-drive.SchDoc) | Signal, regulated 6 V, and ground for the four sets of leg servos and the gripper |

## Power wiring and build evidence

- The team reported a main switch and measured the servo buck at 6 V. The earlier XL4015 was rated 5 A. Later project records give different ratings for its replacement, so REG1 is specified by its output voltage. The switch position and branch point on sheet 1 follow the documented power plan.
- The team listed an L7805CV during assembly and discussed a regulated 5 V feed to the STM32 board's VCC pin. REG2 represents that planned feed. The final regulator part and its input wiring still need a chassis check. Keep the 6 V servo rail separate from MCU VCC.
- The IR array's supply and emitter-enable connection were both reported at 3.3 V. The ToF supply measured 3.3 V in the reported bench configuration. The colour breakout's documented hookup used 3.3 V at VIN. The final OLED supply was never recorded, so OLED_VCC is an open supply boundary on sheet 2.
- PCA9685 OE goes to PD5. The external OE pull-up, bus pull-up values, and fuse fitment were not established. Check the installed hardware before using this drawing to rebuild the power harness.
- The battery ADC on PC0 was disabled in the reported runs. The optional divider is omitted. The removable HC-05 console uses PA10 (STM32 RX) and PA9 (STM32 TX) with common ground when fitted. The competition diagram shows the onboard button controls.

The GPIO and PWM mapping follows [RobotConfig.h](../firmware/VoltVision_STM32_Serial/RobotConfig.h). Altium Designer 26.3 opened and saved the native sheets and compiled 38 named nets. All 127 component-pin assignments matched the wiring model, including the single-pin OLED supply boundary. Physical continuity on the robot remains unverified.
