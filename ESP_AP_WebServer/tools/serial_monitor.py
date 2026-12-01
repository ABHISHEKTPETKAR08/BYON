"""Reset the ESP via RTS and capture boot logs for a fixed time.

Usage: python serial_monitor.py <PORT> <BAUD> [seconds]
"""
import sys
import time

import serial

port, baud = sys.argv[1], int(sys.argv[2])
secs = float(sys.argv[3]) if len(sys.argv) > 3 else 15.0

with serial.Serial() as s:
    s.port, s.baudrate, s.timeout = port, baud, 0.2
    s.dtr = False  # keep GPIO0 high -> normal (not download) boot
    s.rts = False
    s.open()
    # Pulse EN/RST low through RTS to capture the full boot log.
    s.rts = True
    time.sleep(0.1)
    s.rts = False
    print(f"--- monitoring {port} @ {baud} baud for {secs:.0f}s ---", flush=True)
    end = time.time() + secs
    while time.time() < end:
        data = s.read(512)
        if data:
            sys.stdout.write(data.decode("utf-8", errors="replace"))
            sys.stdout.flush()
print("\n--- monitor closed ---")
