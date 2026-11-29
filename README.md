# Sideboard-Arduino

### Why yet another repository ?
There are custom firmwares available for Hoverboards [sideboards](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Sideboards).<br>
The challenge is that there is a separate firmware for different chip brand/families using different drivers (SPL for GD32F130C8/C6 or STM32 Hal for STM32F103C8/C6 and GD32F103C8/C6).<br> This duplicates the effort for any enhancement.<br>
This firmware is a tentative to unify the code, using the Arduino platform on Platformio thanks to projects like [STM32duino](https://github.com/stm32duino) and [CommunityGD32Cores](https://github.com/CommunityGD32Cores/ArduinoCore-GD32).<br>

### Benefits
* Being able to run the same firmware on most of the sideboards, and potentially on Arduino boards/ESP8288/ESP32 with small changes
* Arduino code would make this firmware more inclusive for contributions, and would leverage a bigger community
* Many available librairies that can help extend the support of new IMUs,sensors,encoders,displays,....
* Possibility to later extend this firmware with SimpleFOC motor control for [splitboards](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Firmware-Compatibility#splitboards) ( Can be GD32F130C8/C6, STM32F103C8/C6, GD32F103C8/C6, GD32F130K6, GD32E230K6 )

### How to use
I am only using Platformio, I cannot support other IDEs.<br>
* Install [Vscode](https://code.visualstudio.com/download)
* Install [Platformio](https://platformio.org/platformio-ide) from the website or from VSCODE's extensions
* Download the project or use git to clone this repository in VSCODE
* Select the environment that matches with your chip in platformio's bottom bar (For GD32F108C8 and STM32FEBK chips, STM32F103 should work) <br>
* [Unlock](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/How-to-Unlock-MCU-Flash) the chip
* Press the 'PlatformIO:Upload' button (bottom left in vscode) to build and upload the firmwware

### Debug
Enable debug with DEBUG_RTT in the [features] section of platformio.ini.<br>
[SEGGER RTT](https://www.segger.com/products/debug-probes/j-link/technology/about-real-time-transfer/) let's you debug without the need for an USART to USB bridge. It uses the STLINK and the programming pins.<br>
Only downside is that you need to make sure you stop the rtt connection before flashing.<br>
[This](https://www.youtube.com/watch?v=_vNCye_IlYU) video shows how to use it for monitoring in Platformio.<br>
The debug menu options depend on what features are enabled in platformio.ini.<br>
Type ? and enter in the serial monitor.

### RTT monitor (live plot)
`tools/rtt_monitor.py` plots the sideboard values live over SEGGER RTT with the same ST-Link, no USB-UART adapter needed.<br>
It needs a build with DEBUG_RTT, and the debug command `p` (telemetry: `p1` on, `p0` off), which the tool sends by itself.<br>
```
pip install -r tools/requirements.txt
python tools/rtt_monitor.py --env GD32F130C8          # RTT address read from .pio/build/<env>/firmware.elf
python tools/rtt_monitor.py --env GD32F130C8 --csv log.csv
python tools/rtt_console.py --env GD32F130C8 :1.5 w:1  # text only: boot output, then the IMU IDs
python tools/board_id.py                                # which MCU / env is this board? read protection?
```
Lines typed in the console are sent to the board (`?`, `i`, `o`...). Only one program can use the ST-Link at a time: stop the PlatformIO RTT task/monitor first.<br>

### Remote
Some of the sideboards have a 433Mhz receiver and a remote.<br>
You can enable this feature by uncommenting REMOTE in the [features] section of platformio.ini.<br>
To identify the code of each remote button, enable [DEBUG](https://github.com/Candas1/Sideboard-Arduino#debug) and use the r command to see the remote output.<br>
Update the button codes in the config.h file.<br>

```
#define REMOTE_BUTTON1 6637793        // Switch to FOC control type
#define REMOTE_BUTTON2 6637794        // Switch to SIN control type
#define REMOTE_BUTTON3 6637796        // Switch to COM control type
#define REMOTE_BUTTON4 6637800        // Does nothing for now
```

### IMUs
I aim with this firmware to support more IMUs by only retrieving raw data and doing the angle calculation on the MCU, so no DMP features will be supported. This should be enough for balancing use cases.<br>
I also would like to implement a test mode to identify the IMU like [this](https://github.com/Levi--G/IMU-WhoAmIVerifier) project does as the writing on the chip is not always accurate.

### Testing
The hardware test checklist and results are in [docs/TESTING.md](docs/TESTING.md).<br>

### Status:
This is a very early development so it requires more testing and documentation.<br>
|                          |STM32F103C8|GD32F130C6| Comment                  |  
|--------------------------|-----------|----------|--------------------------| 
| Leds                     |✔️        |✔️       |                          |
| Sensors                  |✔️        |✔️       |                          |
| Segger RTT debug         |✔️        |✔️       |                          |
| Debug commands           |✔️        |✔️       |                          |
| Usart command send       |✔️        |✔️       |                          |
| Usart feedback receive   |✔️        |✔️       |                          |
| 433mhz remote            |✔️        |✔️       |                          |
| MPU6050 raw data         |✔️        |✔️       | Own raw-register driver (no repeated start, which GD32 Wire does not handle). IMU chip detected at boot from WHO_AM_I |
| MPU6050A raw data        |          |✔️       | ICM-20689 (WHO_AM_I 0x98), same driver, MPU-6500 temperature formula |
| MPU6050C raw data        |✔️        |          |                          |
| MPU6052C raw data        |✔️        |          | Same driver (WHO_AM_I 0x72), MPU-6500 temperature formula. Tested on a GD32F103C8 board with the STM32F103C8 env |
| ICM-20618 raw data       |          |✔️       | Marked "IC2618", ICM-20x48 register family (WHO_AM_I 0xA0 at 0x00). ICM-20948 (0xEA) in the same family, not tested |
| Pitch/Roll angle calculation    | ✔️          | ✔️         | Complementary filter (accelerometer + gyro, no magnetometer, no yaw), see TiltFilter.h |
| SimpleFOC trapezoidal    |        |          | Needs a new GD32 driver (work in progress [here](https://github.com/Candas1/Arduino-FOC/tree/master/src))<br> Should already work on STM32 splitboards                         |
| SimpleFOC Sinusoidal     |        |          | Needs [sensor smoothing](https://community.simplefoc.com/t/smoothingsensor-experimental-sensor-angle-extrapoltion/3105), already in dev branch of SimpleFOC |
| SimpleFOC FOC            |        |          | Needs a new GD32 driver for current sensing       |
