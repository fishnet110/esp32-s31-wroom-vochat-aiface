#!/usr/bin/env python3
"""One-shot: flash app partition + capture serial log (no idf_monitor, no gdb needed).

Run on the HOST terminal (where /dev/ttyACM0 exists):
    python3 flash_and_log.py [port] [log_seconds]

- Flashes only the app partition (bootloader/partition unchanged since v4).
- Resets the board via DTR/RTS, captures the boot + test log to
  build/phase3_serial.log so nothing is lost even on Guru Meditation.
"""
import subprocess
import sys
import time
from pathlib import Path

IDF_ENV = "/home/fishinnet/.espressif/env.sh"
PROJECT = Path(__file__).resolve().parent
GCC_BIN = "/home/fishinnet/.espressif/tools/riscv32-esp-elf/esp-16.2.0_20261109/riscv32-esp-elf/bin"

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
log_seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
log_path = PROJECT / "build" / "phase3_serial.log"

env = {
    "PATH": f"{GCC_BIN}:/home/fishinnet/.espressif/python_env/idf6.3_py3.13_env/bin:" + subprocess.os.environ.get("PATH", ""),
    "HOME": subprocess.os.environ.get("HOME", "/home/fishinnet"),
}


def run(cmd, cwd=PROJECT):
    print(f"$ {' '.join(cmd)}")
    return subprocess.run(cmd, cwd=cwd, env=env, check=True)


# 1) Flash app partition only (0xa0000); bootloader @0x2000 and
#    partition table @0xa000 are unchanged.
run([
    "python3", "-m", "esptool", "--chip", "esp32s31", "-p", port,
    "-b", "460800", "--before", "default-reset", "--after", "hard-reset",
    "--no-stub", "write-flash",
    "--flash-mode", "dio", "--flash-size", "16MB", "--flash-freq", "80m",
    "0xa0000", str(PROJECT / "build" / "jc1060f570c_phase1.bin"),
])

# 2) Capture serial log directly with pyserial (survives Guru Meditation).
import serial
import serial.tools.list_ports

print(f"\nOpening {port} for {log_seconds:.0f}s log capture ...")
ser = serial.Serial(port, 115200, timeout=0.5)
# Hardware reset via DTR/RTS (USB-JTAG CDC ACM convention)
ser.dtr = False
ser.rts = True
time.sleep(0.1)
ser.dtr = True
ser.rts = False
time.sleep(0.1)

log_path.parent.mkdir(parents=True, exist_ok=True)
t0 = time.time()
n = 0
with open(log_path, "w", encoding="utf-8", errors="replace") as f:
    f.write(f"=== flash_and_log: port={port} start={time.strftime('%Y-%m-%d %H:%M:%S')}\n")
    while time.time() - t0 < log_seconds:
        data = ser.read(4096)
        if data:
            f.write(data.decode("utf-8", errors="replace"))
            f.flush()
            n += len(data)
    f.write(f"\n=== capture done: {n} bytes, {log_seconds:.0f}s ===\n")

ser.close()
print(f"Log saved to: {log_path}")
print("Now tell the AI agent to read that file for analysis.")
