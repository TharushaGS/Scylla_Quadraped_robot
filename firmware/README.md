# Competition firmware

Open [VoltVision_STM32_Serial.ino](VoltVision_STM32_Serial/VoltVision_STM32_Serial.ino) in Arduino IDE. Keep the sketch folder and its source files together.

## Build for the competition board

1. Install **STM32 MCU based boards by STMicroelectronics** version **3.0.0** using Boards Manager.
2. In Library Manager, install the Adafruit libraries listed below and accept their dependencies.
3. Select **Generic STM32F4 series** and board part number **DIYMORE STM32F407VGT**. Set USB support to **None** and upload method to **STM32CubeProgrammer (DFU)**.
4. Click **Verify** to compile.

| Library | Version |
| --- | --- |
| Adafruit PWM Servo Driver Library | 3.0.3 |
| Adafruit BusIO | 1.17.4 |
| Adafruit VL53L0X | 1.2.5 |
| Adafruit TCS34725 | 1.4.4 |
| Adafruit SSD1306 | 2.5.17 |
| Adafruit SH110X | 2.1.15 |
| Adafruit GFX Library | 1.12.6 |

## Running from the onboard button

Hold PE3 to cycle through the five menu options. Options 1–4 select the first task in the sequence. Release on your choice, tap once to initialize the sensors and move to HOME, then tap again to start. Press during a run to stop. Option 5 displays live IR and corrected distance readings with a single tap. The button sequence works with the Bluetooth module disconnected.

The leg gait and servo calibration are specific to the team's robot. Pin assignments and PWM settings are in [RobotConfig.h](VoltVision_STM32_Serial/RobotConfig.h).
