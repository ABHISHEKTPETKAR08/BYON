"""Send test commands to Radar_ComponentTest firmware and print the replies.

Usage:
  python radar_test.py COM3 boot              # reset board, capture the automatic self-test
  python radar_test.py COM3 sonar nrf scan    # run individual commands (no reset)
  python radar_test.py COM3 "servo 0" "servo 180" buzz radar
"""
import sys
import time

import serial

BAUD = 74880
WAIT = {"boot": 25, "all": 20, "scan": 8, "radar": 12, "sweep": 4, "sonar": 3, "nrf": 3, "buzz": 2,
        "buzzinv": 3, "rxtest": 5, "sonardiag": 3}


def drain(s, secs):
    end = time.time() + secs
    while time.time() < end:
        data = s.read(512)
        if data:
            sys.stdout.write(data.decode("utf-8", errors="replace"))
            sys.stdout.flush()


def main():
    port, cmds = sys.argv[1], sys.argv[2:] or ["all"]
    with serial.Serial() as s:
        s.port, s.baudrate, s.timeout = port, BAUD, 0.2
        s.dtr = False  # opening must not reset the board or force flash mode
        s.rts = False
        s.open()
        for cmd in cmds:
            if cmd == "boot":
                s.rts = True  # pulse EN low -> reboot -> automatic self-test runs
                time.sleep(0.1)
                s.rts = False
            else:
                s.reset_input_buffer()
                s.write((cmd + "\n").encode())
            drain(s, WAIT.get(cmd.split()[0], 2))
    print()


if __name__ == "__main__":
    main()
