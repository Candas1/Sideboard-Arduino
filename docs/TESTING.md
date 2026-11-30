# Hardware test plan (dev branch)

Everything on `dev` builds in CI, but **nothing has been tested on hardware yet**.
This file is the checklist for the first test session, and the place to write the
results down (fill the tables, commit them). It is written so that someone, or a
Claude session, without the history of the earlier work can follow it.

## Setup

- PlatformIO (VS Code), an ST-Link V2 with a working driver, the sideboard on SWD
  (3.3 V, SWCLK, SWDIO, GND).
- **Power:** SWD 3.3 V only for the first tests. On a hoverboard the sideboard
  connector also carries **15 V (max. 200 mA, shared with the board itself)**: connect
  only GND/TX/RX to anything else. Motors only with someone present.
- RTT monitor: `pip install -r tools/requirements.txt` (pyOCD, matplotlib).
- Only one program can use the ST-Link at a time: close the PlatformIO RTT task /
  serial monitor before `rtt_monitor.py`, and the other way round.

Features are enabled in `platformio.ini`, section `[features]` (comment a line to
disable). Default: `DEBUG_RTT`, `HOVER_SERIAL`. `TEST` is off on purpose: it makes the
mainboard's motors move (±50).

## Debug console (RTT)

PlatformIO: run the "RTT Start" task, then the serial monitor (`socket://localhost:9090`),
or use `python tools/rtt_monitor.py --env <env>` (it forwards typed lines).

| Command | Effect |
|---|---|
| `?` | list the commands |
| `p` / `p1` / `p0` | telemetry toggle / on / off (`$H,...` header, then `$T,...` every 20 ms) |
| `i` / `o` | print hoverserial frames received / sent (with `HOVER_SERIAL`) |
| `r` | print remote codes (with `REMOTE`) |
| `w` | read the IMU WHO_AM_I registers (with an IMU) |

## Tests

Write the env (`GD32F130C6`, `GD32F130C8`, `STM32F103C6`, `STM32F103C8`), the result
(✅ / ❌ / ⚠️) and notes. Board markings (MCU, IMU chip) help.

### 1. Boot, LEDs, console (default features)

1. Flash with the default `[features]`.
2. At power-up all 5 LEDs are on for 0.5 s, then off.
3. No mainboard connected: **yellow LED blinks** (no feedback, ~5 Hz).
4. Console: `?` lists the commands; the boot message `Hoverboard Serial v1.0` is in the RTT buffer.

### 2. RTT monitor

1. `python tools/rtt_monitor.py --env <env>` (reads the RTT address from `.pio/build/<env>/firmware.elf`).
2. Expected: "RTT connected", a plot window with "Sent: commands", "Sensors"...
3. Press the optical sensors: `s1` / `s2` change in the plot.
4. Type `?` in the terminal: the command list is printed.
5. Close the window: telemetry stops (`p0` sent).
6. If it fails on GD32 with the generic target, note the error (try `--target stm32f103rc` on STM32).
7. If the plot stutters / lines are dropped: note it (fix: raise `TIME_TELEMETRY` or `BUFFER_SIZE_UP`).

### 3. Mainboard link (HOVER_SERIAL)

Mainboard with hoverboard-firmware-hack-FOC, sideboard on its sideboard connector.

1. Yellow stops blinking; LEDs follow the mainboard (`cmdLed`).
2. Telemetry: `rx_frames` increases, `rx_bat` / `rx_temp` plausible.
3. Unplug the cable (or power the mainboard off): within ~0.6 s yellow blinks again.
4. `o`: frames sent every 100 ms; `tx_sensors` bit 0/1 follow the optical sensors.

### 4. IMU identification (most important for the next steps)

Enable `-D IMU_MPU` and `-D IMU_ICM20X48` (keep `DEBUG_RTT`). Flash and read the boot output, or type `w`.
Repeat for **every board / IMU variant you have**.

- `IMU @0x68: reg 0x75=0x?? reg 0x00=0x??` → note both values.
- `no ACK` at both addresses → bus/pin problem (e.g. Wire not on PB6/PB7 on GD32), not the chip.
- Then: `IMU found!` or `Failed to find IMU chip` (Adafruit only accepts WHO_AM_I 0x68).

| Env | IMU marking | Addr | reg 0x75 | reg 0x00 | `begin()` | Notes |
|---|---|---|---|---|---|---|
| GD32F130C6 | MPU6050 | 0x68 | 0x68 | 0xFD | ❌ Adafruit, ✅ raw driver (#20) | Needs `-D PIN_WIRE_SDA=PB7 -D PIN_WIRE_SCL=PB6` (the C6 variant defaults Wire to PF6/PF7: `no ACK` at both addresses without it). `begin()` then fails because of GD32 core Wire bugs, see results log. |
| STM32F103C6 | MPU6050 | 0x68 | 0x68 | 0x81 | ✅ raw driver (#20) | |
| STM32F103C8 env (GD32F103C8 board) | MPU6052C | 0x68 | 0x72 | 0x85 | ✅ raw driver with 0x72 (#20) | |
| GD32F130C6 | MPU6050A (ICM-20689) | 0x68 | 0x98 | 0xC0 | ✅ raw driver with 0x98 (#20) | |
| GD32F130C6, GD32F130C8 (x3) | ICM-20618 ("IC2618") | 0x68 | 0x00 | 0xA0 | ✅ ICM-20x48 family (#22) | WHO_AM_I is reg 0x00 (bank 0) |
| GD32F130C6 (Bluetooth board) | MPU6050 | 0x68 | 0x68 | 0x81 | ✅ (#22) | |
| STM32F103C8 | MPU6050C | 0x68 | 0x68 | 0x83 | ✅ (#22) | same WHO_AM_I as MPU6050 |

### 5. IMU data and pitch (IMU + AHRS)

Enable the IMU families and `-D AHRS` (C8 boards; on STM32F103C6 this does not fit in flash yet).

1. `rtt_monitor.py`: tilt the board, `pitch` / `roll` follow, `gx..gz` react to rotation, `az` ≈ 9.8 at rest.
2. `tx_pitch` = pitch × 100, `tx_dpitch` follows the rotation speed, `tx_sensors` bit 2 = 1 (IMU OK).
3. IMU not found: green off, **red blinks** (with no mainboard link).
4. Optional: measure the filter cost (time `filter.updateIMU()` with `micros()`).

### 6. Remote (REMOTE, boards with a 433 MHz receiver)

1. Enable `-D REMOTE`, type `r`, press the remote buttons: codes are printed.
2. Update `REMOTE_BUTTON1..4` in `include/config.h` if needed.

### 7. Risk from PR #16 (libraries linked as archives)

Unused library code is no longer linked. If something silently stopped working
compared with older builds (LEDs, UART, remote interrupt, IMU, RTT), note it here.

## Hardware checks (multimeter)

| Check | How | Result |
|---|---|---|
| LED transistors, marked "G1" | diode test (NPN?), look up the marking (maybe MMBT5551, not verified) | |
| LED supply voltage | measure at the LED side (expected ~15 V from the sideboard connector) | |
| 78M05 input | measure | |
| CC2541 board only: UART to the MCU | continuity from the CC2541 TX/RX to MCU pins | |

## Results log

| Date | Env | Test | Result | Notes |
|---|---|---|---|---|
| 2026-11-29 | GD32F130C6 (GD32F130C6T6, MPU6050 board) | 0. Flash | ✅ | SWD wiring of this board differed from what was expected; after rewiring, OpenOCD upload + verify OK. Build: 8836 B flash / 1732 B RAM. |
| 2026-11-29 | GD32F130C6 | 1. Boot LEDs | ⚠️ | Red, green, yellow on for 0.5 s at power-up; **both blue LEDs (PB4 UP, PB5 DOWN) stay off**. Hardware, not firmware: with the core halted, PB4/PB5 are push-pull outputs (CTL=01), forced high via GPIOB_BOP, ISTAT reads 1, LEDs still off. Check LED/transistor/resistor and the blue LEDs' supply on this board. |
| 2026-11-29 | GD32F130C6 | 1. No-feedback blink | ✅ | Yellow alone blinks fast with no mainboard. |
| 2026-11-29 | GD32F130C6 | 1. Console | ✅ | `Hoverboard Serial v1.0` in the RTT buffer; `?` lists p/i/o; `p1` header + `$T` every 20 ms; `p0` stops. `rx_frames`=0 (no mainboard). |
| 2026-11-29 | GD32F130C6 | Optical sensors | — | Not testable: sensors removed from this board. `s1`=`s2`=1 at rest. |
| 2026-11-29 | GD32F130C6 | 4. IMU pins | ❌ | Variant `GD32F130C6_GENERIC` puts Wire on PF6/PF7 (C8 variant: PB6/PB7). Board IMU is on PB6/PB7 (`MPU_SCL`/`MPU_SDA`). With `-D PIN_WIRE_SDA=PB7 -D PIN_WIRE_SCL=PB6` the direct register reads work. |
| 2026-11-29 | GD32F130C6 | 4. `mpu.begin()` | ❌ | GD32 core Wire (`libraries/Wire/src/utility/twi.cpp`), measured with a temporary debug build: (1) zero-length `endTransmission()` (BusIO `detected()`) returned 2 (NACK) right after the 0x69 probe although the chip is at 0x68; `i2c_master_transmit()` does not clear AERR after a NACK, likely cause. (2) Repeated start is broken: after `endTransmission(false)` the bus stays busy (no STOP), `i2c_master_receive()` returns `I2C_BUSY` from `_i2c_busy_wait()`, `requestFrom()` still returns 1 but no byte is available, and the bus stays stuck (later reads: `no ACK`). Adafruit BusIO uses both, so `begin()` cannot work on GD32 with this core. Write + STOP + read (as in `readImuReg`) works. |
| 2026-11-29 | GD32F130C6 | 4./5. Raw MPU6050 driver (PR #20, with #19 pins) | ✅ | `IMU found!`, `w` still answers after init. Rest: `az` ≈ 10.45 m/s², pitch ≈ −1.7°, roll ≈ −1.3°, pitch noise ±0.3°, gyro X bias ≈ −0.1 rad/s. MPU6050 + AHRS fits on C6 (24320 B flash, 2092 B RAM). Tilt by hand 20 s: pitch −15…+85°, roll ±180°, back to ~0° at the end; `tx_pitch` = pitch×100, `tx_dpitch` follows `gy`, `tx_sensors` = 7 (bit 2 IMU OK). |
| 2026-11-29 | STM32F103C6 (DEV_ID 0x412, 32 KB, marking "FEB") | Unlock | ✅ | Read protection was on (FLASH_OBR RDPRT=1): `stm32f1x unlock 0` (mass erase, stock firmware lost). |
| 2026-11-29 | STM32F103C6 | 4. Raw MPU6050 driver (PR #20) | ✅ | WHO_AM_I 0x68 @0x68, reg 0x00=0x81, `IMU found!`, `w` OK after init. Rest: `az` ≈ 9.2 m/s², gyro bias < 0.07 rad/s. Tilt by hand: gravity moves between `az` and `ay`; gyro saturates at ±8.7 rad/s (±500 °/s range). Flash 26248 B; with `AHRS` it overflows by 544 B. |
| 2026-11-29 | STM32F103C6 | Optical sensors | ⚠️ | `s1`=`s2`=0 at rest; while covering them by hand: `s1`=1 for 28 samples, `s2`=1 for 22 (of 751), short pulses rather than a steady 1. `tx_sensors` bits 0/1 follow. To check what "covered" should read. |
| 2026-11-29 | "GD32F130C8" board, MCU is F103-family (probably GD32F103C8: DEV_ID 0x410, 64 KB, Cortex-M3 r2p1, GPIO at 0x40010800, nothing at 0x48000000) | Flash GD32F130C8 env | ❌ | HardFault (precise bus fault at 0x48000020, GPIOA AFSEL) in the first `pinMode` of `setup()`, before RTT starts: wrong env for this MCU. Check the MCU marking. |
| 2026-11-29 | same board, STM32F103C8 env | Boot + MPU6052C | ✅ | WHO_AM_I 0x72 @0x68, reg 0x00=0x85. Rejected by the 0x68-only check, accepted after adding 0x72 (PR #20). At rest `|a|` ≈ 9.8 m/s², gyro bias < 0.06 rad/s, temperature 19 °C with the MPU-6500 formula (34 °C with the MPU6050 one). With AHRS: tilt pitch −44…+54°, roll up to 133°, back to rest values. Flash 33636 B. |
| 2026-11-29 | GD32F130C6 (second board, 2 extra LEDs, IMU marked MPU6050A) | ST-Link | ⚠️ | After swapping boards the ST-Link hung (`read version failed` in OpenOCD, no probe in pyOCD): fixed by unplugging/replugging its USB. |
| 2026-11-29 | same board | Raw driver + ICM-20689 | ✅ | WHO_AM_I 0x98 @0x68, reg 0x00=0xC0 (not ICM-20948: that would be 0xEA at reg 0x00). Accepted after adding 0x98 (PR #20). With AHRS (24360 B): at rest `|a|` ≈ 10.0 m/s², 21.9 °C; tilt pitch −67…+85°, roll −101…+72°. Extra LEDs: pins not identified yet. |
| 2026-11-29 | GD32F130C6 + ICM-20618 ("IC2618") | IMU | ✅ with PR #22 | WHO_AM_I 0xA0 at bank-0 reg 0x00 (0x00 at 0x75): ICM-20x48 family, asleep after power-up. Detected by the new driver; gyro scale checked on a 78° tilt (gyro integral / accel angle = 0.96). |
| 2026-11-29 | GD32F130C8 + ICM-20618 (433 MHz receiver) | IMU, LEDs | ✅ / ⚠️ | ICM-20618 detected (PR #22). Green LED stays off although PB9 reads 1: probably wired to another pin, not found yet. After a flash during an I2C read the IMU held SDA low (I2C0 busy) until a power cycle. |
| 2026-11-29 | same board | Remote (REMOTE) | ✅ | Receiver on PC15 works (noise toggles the pin). Codes 6575745 / 6575746 / 6575748 / 6575752 (base 6575744 + 1/2/4/8, 24 bit, protocol 1): a different remote than `REMOTE_BUTTON1..4` in config.h (base 6637792). One 8-bit noise frame seen. |
| 2026-11-29 | GD32F130C8 + ICM-20618 (read-protected) | IMU | ✅ | Unlocked (`stm32f1x unlock 0`, FMC_OBSTAT 0x02 -> 0x00), ICM-20618 detected. The first I2C read at boot failed once. |
| 2026-11-29 | GD32F130C8 + ICM-20618 | IMU | ✅ | ICM-20618 detected. |
| 2026-11-29 | GD32F130C6 + MPU6050, Bluetooth module (advertises "Tao Tao Motor") | SWD, IMU | ✅ | No SWD until GND was taken elsewhere: the GND point of the connector used had no continuity to the MCU VSS. Read-protected (0x02), unlocked; MPU6050 detected (PR #22). The BT module keeps its own firmware; connecting from a phone failed (vendor app/protocol?). The old MCU firmware had USART0 enabled (BT link?). |
| 2026-11-29 | GD32F130C6 Bluetooth board, follow-up | BLE | ⚠️ | From the PC (bleak): module 98:5D:AD:09:90:B5, Device Information = Changzhou Sound Dragon W535-01, FW 3.1. Services: f439fa20 (fa23 write, fa24 notify: serial-like?), 0f551a00 (proprietary), TI OAD f000ffc0. First connection read everything; later connections dropped or timed out, also without any UART traffic; module reports no pairing support. Baud rate not found. Module UART on PA9/PA10 (USART0), from the old firmware registers and the board pinout. |
| 2026-11-29 | STM32F103C8 (DEV_ID 0x410, r1p1) + MPU6050C | IMU | ✅ | First SWD attempt failed, then connected (pyOCD/ST-Link glitch). Not protected. WHO_AM_I 0x68 at 0x68 (reg 0x00 = 0x83): detected as MPU6050 (PR #22), 21.5 °C, \|a\| 9.8 m/s². Both families + AHRS: 34396 B. |
| 2026-11-30 | STM32F103C8 (DEV_ID 0x410, r1p1), 12 V bench supply | 1. Boot LEDs | ✅ | Both blue LEDs on at power-up. With the core halted, PB4/PB5 forced high via GPIOB_BSRR: both blue LEDs on. JTAG off (AFIO_MAPR SWJ_CFG=010), so PB4 is a GPIO. |
| 2026-11-30 | GD32F130C6 (32 KB) with extra LED connectors, 2 LEDs per color | LED pins | ✅ | Core halted, one output high at a time: PA0 = both red, PB9 = both green, PB8 = both yellow, PB4 = blue on one connector, PB5 = blue on the other. Same 5 outputs as `defines.h`, no extra pins. |

## Next steps after the tests (context)

- **IMU plan:** done: raw-register driver with detection from WHO_AM_I (MPU family at
  0x75: MPU6050, MPU6052C, ICM-20689; ICM-20x48 family at 0x00: ICM-20618, ICM-20948).
  Next: fixed-point complementary filter (pitch/roll in deg×100), integer
  telemetry. Goal: drop Madgwick + soft-float + libm (~10 KB) so IMU + AHRS fits on
  STM32F103C6. No DMP (owner's choice).
- **Flash:** each CI run has a size table per component and a `size-summary` job
  comparing with `dev`. stm32duino#3117 (merged upstream, unreleased) saves ~2.1 KB
  more on STM32 once released.
- **Kept on purpose:** `MPU_SCL`/`MPU_SDA` in `defines.h` (not wired to `Wire` yet).
- **Ideas:** LED pins all have timer PWM (both MCUs) for dimming or driving
  H-bridge/BLDC driver inputs (tap the MCU side, the LED outputs are 15 V low-side);
  CC2541 as a BLE serial link (Web Bluetooth).
