# Hardware test plan (dev branch)

This file is the hardware test checklist, the place to write the results down (fill
the tables, commit them), and the bench know-how gathered so far. It is written so
that someone, or a Claude session, without the history of the earlier work can follow it.
A first session (Nov 2026) tested about 10 boards (GD32F130C6/C8, STM32F103C6/C8,
GD32F103C8) with 5 IMU types: see the results log, the pitfalls and the next steps.
A complete re-test of `dev` is planned.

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
A firmware for any of the tested boards: `-D IMU_MPU -D IMU_ICM20X48 -D AHRS` (the IMU
is detected at boot), plus `-D REMOTE` on boards with a 433 MHz receiver. Without
editing `platformio.ini`: set the extra flags in the `PLATFORMIO_BUILD_FLAGS`
environment variable, e.g. `$env:PLATFORMIO_BUILD_FLAGS="-D IMU_MPU -D IMU_ICM20X48 -D AHRS"`
(PowerShell), then `pio run -e <env> -t upload`.

## Bench procedures and pitfalls

Found during the first test sessions (Nov 2026, about 10 boards).

**Identify the board first:** `python tools/board_id.py` (read-only) prints the MCU
family, flash size, read protection and the env to use. Boards are not always what
they are sold as: one "GD32F130C8" board had an F103-family MCU (probably GD32F103C8,
F103 GPIO map). Flashing the GD32F130C8 env on it gives a HardFault in the first
`pinMode()` (bus fault at 0x48000020) before RTT starts; the `STM32F103C8` env works.

| MCU | DEV_ID | Flash | GPIOA at | Env |
|---|---|---|---|---|
| GD32F130C6 | 0x410 | 32 KB | 0x48000000 | GD32F130C6 |
| GD32F130C8 | 0x410 | 64 KB | 0x48000000 | GD32F130C8 |
| STM32F103C6 | 0x412 | 32 KB | 0x40010800 | STM32F103C6 |
| STM32F103C8 | 0x410 | 64 KB | 0x40010800 | STM32F103C8 (Cortex-M3 r1p1) |
| GD32F103C8 | 0x410 | 64 KB | 0x40010800 | STM32F103C8 (Cortex-M3 r2p1) |

**Read protection:** many boards with their original firmware are read-protected
(the flash cannot be read, so the original firmware cannot be saved). Removing it
erases the whole flash, original firmware included, for good:
`openocd -f interface/stlink.cfg -c "transport select swd" -f target/stm32f1x.cfg -c init -c "reset halt" -c "stm32f1x unlock 0" -c "reset halt" -c exit`
(works on GD32F130 and STM32F103). An unprotected board has usually been flashed
before (e.g. with an older version of this firmware).

**No SWD connection** (`Get IDCODE error`, OpenOCD `init mode failed`, target voltage OK):
- check SWDIO = PA13 (pin 34) and SWCLK = PA14 (pin 37) on the MCU (LQFP48);
- check **GND continuity to an MCU VSS pin** (23, 35, 47): on the Bluetooth board the
  GND point of the connector used was not connected to the MCU; GND taken elsewhere worked;
- the MCU may be held in reset (NRST, pin 7, should be ~3.3 V), or the running firmware
  may disable SWD: then connect while holding NRST low.

**ST-Link not found** (pyOCD `No connected debug probes`, OpenOCD `read version failed`
or `open failed`): it happens after swapping boards. Running OpenOCD once (`init`)
sometimes brings it back for pyOCD; otherwise unplug/replug its USB.

**I2C bus stuck after a flash:** if the MCU is reset in the middle of an IMU read,
the IMU can hold SDA low (I2C busy, `no ACK` at 0x68/0x69 although it worked before).
Only a power cycle helps today (see next steps). Once, the very first I2C read after
power-up also failed.

**Scripted console:** `python tools/rtt_console.py --env <env> :1.5 w:1 p1:20 p0:0.3`
prints the boot output, the IMU IDs, then 20 s of telemetry (redirect it to a file
to analyse a tilt test). `tools/rtt_monitor.py` is the live plot.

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

### 8. FlySky iBUS receiver (IBUS)

1. Enable `-D IBUS`. Receiver iBUS servo port to PA10 (USART0 RX, AUX), common GND, 5 V.
   Power the board from the bench supply: the ST-Link 3.3 V is not enough for the receiver.
2. `p1`: `ibus_frames` grows by ~130/s, `ch1..ch10` follow the sticks and switches,
   `tx_cmd1`/`tx_cmd2` = (ch1/ch2 − 1500) × 2, 0 within `IBUS_DEADBAND` of 1500.
3. Transmitter off: the FS-iA6B keeps sending frames (last values or the transmitter failsafe),
   so check that the failsafe of ch1/ch2 gives commands 0. Receiver unplugged: commands 0 after 100 ms.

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
| 2026-11-30 | GD32F130C6 + ICM-20689 | IMU timing (DWT cycle counter, temporary code) | ✅ | 48 MHz. dev before #29: IMU read 1.62 ms at 100 kHz (94 % of the update), filter 0.11 ms, 100 Hz. `setClock(400000)` alone: 2.48 ms (GD32 clock bug, ~64 kHz). #29: 0.44 ms; #30 (repeated start): 0.435 ms. 200 Hz after #29 (701 updates in 3505 ms). |
| 2026-11-30 | GD32F130C6 + ICM-20689 | Startup bias (#28), at rest | ✅ | Bias set ~1 s after the filter starts (roll −3.774, pitch 1.544 °/s = raw gyro), 3 s later −3.789 / 1.538: the slow loop barely moves it. Angle stable from the first output. dPitch at rest: −3…+5 LSB (was ≈ 25 LSB with the bias). |
| 2026-11-30 | GD32F130C6 + ICM-20689 | GD32 core Wire fixes (#30) | ✅ | Wire test sketch, 15 checks: upstream `main` 8/15, `i2c-fixes` 15/15 (100 register reads at 400 kHz: 63 ms -> 11 ms); each single-fix branch fixes exactly its checks. Sideboard: CKCFG 0x8028 after boot and after `w`, bus free. |
| 2026-11-30 | GD32F130C6 (extra LED connectors) | LED PWM (`analogWrite`, not merged) | ✅ / ⚠️ | Works: `l5` dims all LEDs. Cost: +7.8 KB on GD32, +4.4 KB on STM32; STM32F103C6 has no TIM4, so PB8/PB9 stay on/off; all features + PWM overflow C6 by 2908 B. Parked (local stash). |
| 2026-11-30 | STM32F103C6 (DEV_ID 0x412) + MPU6050, after #26–#30 | IMU, I2C, AHRS | ✅ | 64 MHz, APB1 32 MHz. MPU6050 found with repeated-start reads, `w` OK. I2C CCR 0xC004: fast mode, duty 16/9, **320 kHz** (HAL rounds down). Read 0.556 ms, filter 0.132 ms, 200 Hz (699 updates in 3495 ms). Flash IMU + AHRS 29432 B; all features 31564 B. |
| 2026-11-30 | same | Startup bias (#28) | ✅ | Filter state read over SWD 2.5 s after reset. At rest: bias pitch 3.146 / roll −2.502 °/s, gyro spread over 1 s 1.22 / 1.21 °/s (threshold 2). Moving: spread 183 / 341 °/s -> rejected, bias started from 0 (−0.95 / −1.33 °/s at 2.5 s; the startup average would have been +75 / −86 °/s). |
| 2026-11-30 | same | Bias learning while moving | ⚠️ | 8 s of hand motion: pitch_bias drifted up to 6.2 °/s (true 3.16), roll_bias down to −4.1 (true −2.55): the slow loop learns accelerations as bias. Existed before #28. |
| 2026-11-30 | GD32F130C6 + FlySky FS-iA6B (FS-i6 transmitter), 12 V bench supply | 8. iBUS (`-D IBUS`) | ✅ | Powered from the ST-Link only: no frames, PA10 always high (receiver not powered enough). From 12 V: 130 frames/s (one every 7.7 ms). ch1 1001–2000 → cmd1 −996…+1000, ch2 999–1924 → cmd2 −964…+846; ch7/ch8/ch10 1000/2000 (ch8 is a 2-position switch on this transmitter); ch9 stays 1000 (broken switch on the transmitter). Unused channels read 1000 (ch8/ch9 → FOC / VOLTAGE). |
| 2026-11-30 | same | 8. Transmitter off | ✅ | The receiver keeps sending frames with the transmitter failsafe values (ch1 1500, ch2 1501, ch5–ch10 1000): `IBUS_TIMEOUT` does not fire, the failsafe stops the motors. With `IBUS_DEADBAND` 10 µs, ch2 1501 gives cmd2 0 (was 2). |
| 2026-11-30 | STM32F103C6 (DEV_ID 0x412) + FS-iA6B, 12 V | 8. iBUS (temporary build: `ibusSerial` = `Serial2`, `-U HOVER_SERIAL -D IBUS`) | ✅ | No F103 board found with the PA9/PA10 pads (only the Bluetooth-ready GD32 boards expose USART0), so the receiver went to the mainboard connector RX (PA3, USART2). 129.9 frames/s; sticks ch1 1000–2000, ch2 999–1998, ch3 1200–1800, ch4 1001–2000; at rest same values as on GD32. Switches not moved. Not tested on hardware: `HardwareSerial(PA10, PA9)` (USART1). |

## Next steps after the tests (context)

- **IMU:** done. Raw-register driver with detection from WHO_AM_I (#20, #22): MPU
  family at 0x75 (MPU6050/6050C 0x68, MPU6052C 0x72, ICM-20689 0x98) and ICM-20x48
  family at bank-0 0x00 (ICM-20618 0xA0, ICM-20948 0xEA, the latter not tested on
  hardware). No DMP, no magnetometer (owner's choice: not useful on a hoverboard).
- **Tilt (AHRS):** done in float, no fixed point needed (#24): complementary filter
  with gyro bias learning instead of Madgwick, no yaw. Checked at rest only (learnt
  bias matches the gyro, angle within 0.1° of the accelerometer after ~30 s).
  **To do: a repeatable tilt test** (same motion every time, e.g. a hinged board or a
  servo; telemetry saved with `rtt_console.py` / `rtt_monitor.py --csv`) to check the
  response and the behaviour under accelerations, then tune `TILT_TIME_CONSTANT` and
  `TILT_BIAS_TIME_CONSTANT` (config.h) on a real hoverboard. Startup bias (#28): measured
  during the first second if the gyro spread is < `REST_RATE_RANGE` (2 °/s; MPU6050 noise
  alone gives 1.2 °/s, small margin), else learnt slowly from 0. **Open:** while the
  board moves, the slow loop learns accelerations as bias (pitch_bias 3.2 -> 6.2 °/s in
  8 s of hand motion): freeze or slow the learning when the gyro or |a| show motion?
  IMU + AHRS at 200 Hz, I2C 400 kHz (#29): 0.55 ms per update on GD32F130C6, 0.69 ms on
  STM32F103C6 (I2C 320 kHz there).
- **Flash:** everything enabled (REMOTE + both IMU families + AHRS + RTT + serial)
  fits everywhere; tightest is STM32F103C6, 31564 / 32768 B (after #28–#30). Largest part there is the
  framework's I2C stack (HAL I2C + Wire ≈ 7.5 KB), then the rest of the core/HAL; our
  IMU code is ~1.3 KB, the filter 0.4 KB. Each CI run has a size table per component
  and a `size-summary` job comparing with `dev`. stm32duino#3117 (merged upstream,
  unreleased) saves ~2.1 KB more on STM32 once released.
- **I2C robustness (open):** recover a stuck bus at boot (clock SCL up to 9 times
  before `Wire.begin()`) and retry the WHO_AM_I read (see pitfalls above).
- **GD32 core Wire bugs (not reported upstream yet; owner's choice):** (1) `setClock()`
  gives a wrong clock after `begin()` (SPL `i2c_clock_config()` ORs the divider into
  `I2C_CKCFG`: 400 kHz became ~64 kHz), (2) a NACK leaves AERR set and the next transfer
  fails, (3) repeated start (`endTransmission(false)`) leaves the bus busy, (4)
  `requestFrom()` returns the requested count even when nothing was read. Fixed on
  candas-agent/ArduinoCore-GD32, one branch each + `i2c-fixes` (all four), which the
  GD32 envs use (pinned commit). Test sketch: 15/15 checks with `i2c-fixes`, 8/15 on
  upstream `main`. To do: report upstream (owner), go back to upstream once merged.
- **Green LED (open):** on the GD32F130C8 board with the 433 MHz receiver the green
  LED stays off although PB9 is driven high. LEDs are on LED boards powered with 15 V
  (pinout: LED1 PA0, LED2 PB9, LED3 PB8, LED4 PB5, LED5 PB4), so with SWD 3.3 V only
  some may not light; check with 15 V before searching another pin. Same question for
  the blue LEDs (PB4/PB5) of the first GD32F130C6 board.
- **iBUS (#32, #33):** `-D IBUS`, FlySky receiver on PA10 (AUX). Tested with an FS-iA6B on
  GD32F130C6 (PA10) and on STM32F103C6 through the mainboard port (temporary build). The
  receiver keeps sending frames when the transmitter is off, so the **transmitter failsafe**
  (ch1/ch2 middle, ch7 aux off) is what stops the motors; `IBUS_TIMEOUT` only covers an
  unplugged receiver. Power the receiver from 5 V (board on 12 V), not from the ST-Link.
  **Open:** USART1 on PA9/PA10 on STM32 not tested on hardware (no F103 board found with
  these pads; only the Bluetooth-ready GD32 boards expose them); commands to a real
  mainboard (cmd1/cmd2, control type/mode, aux) not tested; send rate is still
  `TIME_SEND` 100 ms, so the stick reaches the mainboard with up to 100 ms delay.
- **Remote:** codes stay fixed in `config.h` (owner's choice: no learning mode). Each
  remote has its own 20-bit ID + 4 button bits (EV1527-type): read them with `r`.
- **Bluetooth board (open):** CC2541 module (Changzhou Sound Dragon W535-01, FW 3.1,
  advertises "TaoTao Motor") on USART0 = PA9 TX / PA10 RX. GATT: f439fa20 (fa23 write,
  fa24 notify: serial-like?), 0f551a00 (proprietary), TI OAD. A PC connected once and
  read everything, later connections dropped; baud rate unknown. Reflashing the
  CC2541 (HM-10-like firmware) needs a CC Debugger or CCLib (Arduino).
- **Ideas for the spare boards:** motor vibration logger for SimpleFOC tests (IMU at
  a few hundred Hz over RTT), reference tachometer with an optical fork, GD32 test
  boards for core bugs, robot/kart controller sending commands to FOC mainboards.
- **Kept on purpose:** `MPU_SCL`/`MPU_SDA` in `defines.h` (not wired to `Wire` yet).
- **Ideas:** LED pins all have timer PWM (both MCUs) for dimming or driving
  H-bridge/BLDC driver inputs (tap the MCU side, the LED outputs are 15 V low-side);
  CC2541 as a BLE serial link (Web Bluetooth).
