#!/usr/bin/env python3
"""Identify the MCU on the ST-Link and tell which PlatformIO env to use (read-only).

Sideboards are not always what they are sold as (a "GD32F130C8" board turned out
to have a GD32F103-family MCU), and many are read-protected. This reads, without
halting the core and without writing anything:
  - CPUID: Cortex-M3 r1p1 on STM32F103, r2p1 on GD32 parts
  - DBGMCU_IDCODE (0xE0042000) and the flash size register (0x1FFFF7E0)
  - where GPIOA is: 0x48000000 on GD32F1x0 (GD32F130), 0x40010800 on F103-style parts
  - the option byte status (read protection)
usage: python tools/board_id.py
"""

import sys

from pyocd.core.helpers import ConnectHelper


def read(target, address, size=32):
    try:
        return target.read32(address) if size == 32 else target.read16(address)
    except Exception:
        return None


def main():
    session = ConnectHelper.session_with_chosen_probe(target_override="cortex_m", connect_mode="attach", blocking=False)
    if session is None:
        sys.exit("No debug probe found (if the ST-Link is plugged in: unplug/replug it)")
    with session:
        t = session.board.target
        cpuid = read(t, 0xE000ED00)
        idcode = read(t, 0xE0042000)
        flash_kb = read(t, 0x1FFFF7E0, 16)
        gpio_f1x0 = read(t, 0x48000000)          # GD32F1x0 GPIOA_CTL (bus fault elsewhere)
        gpio_f103 = read(t, 0x40010800)          # F103 GPIOA_CRL (reads 0 on GD32F1x0)
        option_status = read(t, 0x4002201C)      # FLASH_OBR (F103) / FMC_OBSTAT (GD32F1x0)

    dev_id = idcode & 0xFFF if idcode is not None else None
    print(f"CPUID          0x{cpuid:08x} (Cortex-M3 r{(cpuid >> 20) & 0xF}p{cpuid & 0xF})" if cpuid else "CPUID          not readable")
    print(f"DBGMCU_IDCODE  0x{idcode:08x} (DEV_ID 0x{dev_id:03x})" if idcode is not None else "DBGMCU_IDCODE  not readable")
    print(f"Flash size     {flash_kb} KB" if flash_kb not in (None, 0xFFFF) else "Flash size     not readable (read protection?)")

    if gpio_f1x0 is not None:
        family, env = "GD32F1x0 (GD32F130)", "GD32F130C8" if flash_kb == 64 else "GD32F130C6"
        protected = option_status is not None and (option_status >> 1) & 0x3 != 0     # PLEVEL
    elif gpio_f103:
        family = "F103 family (STM32F103, or GD32F103 if CPUID is r2p1)"
        env = "STM32F103C8" if flash_kb == 64 or dev_id == 0x410 else "STM32F103C6"
        protected = option_status is not None and (option_status >> 1) & 0x1 != 0     # RDPRT
    else:
        family, env, protected = "unknown", "?", None
    print(f"Family         {family}")
    print(f"PlatformIO env {env}")
    if protected:
        print("Read protection ON: flashing needs 'stm32f1x unlock 0' in OpenOCD, which ERASES the")
        print("                firmware on the board (it cannot be read or saved first). See docs/TESTING.md.")
    elif protected is not None:
        print("Read protection off")


if __name__ == "__main__":
    main()
