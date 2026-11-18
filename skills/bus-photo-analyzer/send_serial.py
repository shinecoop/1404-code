#!/usr/bin/env python3
"""Send a bus-photo-analyzer result to an Arduino over USB serial.

Usage:
    python3 send_serial.py '{"codes": [1, 2]}'
    echo '{"codes": [5]}' | python3 send_serial.py
    python3 send_serial.py --port /dev/cu.usbmodem14101 --baud 9600 '{"codes": [3]}'

Wire format (one line, ASCII):
    <1,2>\n     detected codes, ascending, comma-separated
    <0>\n       nothing visible
    <5>\n       image unclear, retake photo
    <E>\n       image_unavailable / error

Port selection: --port, else $BUS_SERIAL_PORT, else the first
/dev/cu.usbmodem* or /dev/cu.usbserial* device found.

Standard library only (termios), so no pyserial install is needed.
"""
import argparse
import glob
import json
import os
import select
import sys
import termios
import time

BAUDS = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
         57600: termios.B57600, 115200: termios.B115200}


def find_port():
    env = os.environ.get("BUS_SERIAL_PORT")
    if env:
        return env
    candidates = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.usbserial*")
                        + glob.glob("/dev/cu.wchusbserial*"))
    if not candidates:
        sys.exit("send_serial: no Arduino found (/dev/cu.usbmodem* or /dev/cu.usbserial*). "
                 "Plug it in or pass --port.")
    return candidates[0]


def encode(result):
    codes = result.get("codes")
    if not codes:  # None or empty -> error
        return "<E>\n"
    return "<" + ",".join(str(int(c)) for c in codes) + ">\n"


def open_port(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, _, _, cc = attrs
    iflag = 0
    oflag = 0
    lflag = 0
    cflag = (cflag & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8 \
        | termios.CREAD | termios.CLOCAL | termios.HUPCL
    speed = BAUDS[baud]
    termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, speed, speed, cc])
    return fd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("json", nargs="?", help="skill output JSON (default: read stdin)")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=9600, choices=sorted(BAUDS))
    ap.add_argument("--reset-wait", type=float, default=2.0,
                    help="seconds to wait after opening (Uno/Nano reset on connect)")
    ap.add_argument("--ack-timeout", type=float, default=1.0,
                    help="seconds to wait for the Arduino's reply line (0 = don't wait)")
    args = ap.parse_args()

    raw = args.json if args.json is not None else sys.stdin.read()
    try:
        result = json.loads(raw)
    except json.JSONDecodeError as e:
        sys.exit(f"send_serial: bad JSON: {e}")

    msg = encode(result)
    port = args.port or find_port()
    try:
        fd = open_port(port, args.baud)
    except OSError as e:
        sys.exit(f"send_serial: can't open {port}: {e} "
                 "(close the Arduino IDE Serial Monitor - only one program can hold the port)")

    try:
        time.sleep(args.reset_wait)  # opening the port resets most Arduinos
        termios.tcflush(fd, termios.TCIFLUSH)  # drop boot chatter
        os.write(fd, msg.encode("ascii"))
        termios.tcdrain(fd)
        print(f"sent {msg.strip()} -> {port} @ {args.baud}")

        if args.ack_timeout > 0:
            buf = b""
            deadline = time.time() + args.ack_timeout
            while time.time() < deadline and b"\n" not in buf:
                r, _, _ = select.select([fd], [], [], deadline - time.time())
                if r:
                    try:
                        buf += os.read(fd, 256)
                    except BlockingIOError:
                        pass
            if buf:
                print("arduino:", buf.decode("ascii", "replace").strip())
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
