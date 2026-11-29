#!/usr/bin/env python3
"""Text-only RTT console: send debug commands, print the answers (no plot).

Steps are "command:seconds": send the command (empty = send nothing), then print
everything the board writes for that many seconds. Useful for scripted checks,
e.g. boot output, IMU detection and a few telemetry lines:
    python tools/rtt_console.py --env GD32F130C6 :1.5 w:1 p1:0.2 p0:0.3
Save telemetry to a file for later analysis (tilt tests, filter tuning):
    python tools/rtt_console.py --env STM32F103C8 p1:20 p0:0.3 > tilt.log

The RTT control block address is read from the firmware ELF (_SEGGER_RTT).
Only one program can use the ST-Link at a time (see rtt_monitor.py).
"""

import argparse
import os
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--env", help="PlatformIO env: uses .pio/build/<env>/firmware.elf")
    src.add_argument("--elf", help="firmware ELF to read the _SEGGER_RTT address from")
    p.add_argument("--target", default="cortex_m", help="pyOCD target (default: generic cortex_m)")
    p.add_argument("steps", nargs="*", default=[":1", "?:1"], help='"command:seconds" (default: ":1 ?:1")')
    args = p.parse_args()

    from elftools.elf.elffile import ELFFile
    from pyocd.core.helpers import ConnectHelper
    from pyocd.debug.rtt import RTTControlBlock

    elf = args.elf or os.path.join(REPO, ".pio", "build", args.env, "firmware.elf")
    if not os.path.exists(elf):
        sys.exit(f"{elf} not found: build (and flash) this env first, with the same flags as the board")
    with open(elf, "rb") as f:
        symbols = ELFFile(f).get_section_by_name(".symtab").get_symbol_by_name("_SEGGER_RTT")
    if not symbols:
        sys.exit(f"_SEGGER_RTT not found in {elf} (built with DEBUG_RTT?)")
    address = symbols[0]["st_value"]

    session = ConnectHelper.session_with_chosen_probe(target_override=args.target, connect_mode="attach", blocking=False)
    if session is None:
        sys.exit("No debug probe found (if the ST-Link is plugged in: unplug/replug it, see docs/TESTING.md)")
    with session:
        cb = RTTControlBlock.from_target(session.board.target, address=address, size=None)
        cb.start()
        up, down = cb.up_channels[0], cb.down_channels[0]
        for step in args.steps:
            command, seconds = step.rsplit(":", 1)
            if command:
                down.write(command.encode() + b"\n")
                print(f"--- sent {command!r}", flush=True)
            t_end = time.time() + float(seconds)
            while time.time() < t_end:
                data = up.read()
                if data:
                    sys.stdout.write(data.decode(errors="replace").replace("\r", ""))
                else:
                    time.sleep(0.005)
        sys.stdout.flush()


if __name__ == "__main__":
    main()
