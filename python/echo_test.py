#!/usr/bin/env python3
"""
echo_test.py - first hardware test: does the FPGA send back every byte it receives?

Load the uart_echo_top bitstream on the board first, then run:

  python echo_test.py --list            show the serial ports on this PC (find the board's COM port)
  python echo_test.py --port COM5       run the echo test on the board
  python echo_test.py --mock            check this script itself (no board needed)

Requires: pip install pyserial
"""
import argparse
import random
import sys
import time


class LoopbackMock:
    """Stands in for the board: returns whatever is written (perfect echo)."""
    def __init__(self):
        self.buf = bytearray()
    def write(self, data):
        self.buf += data
        return len(data)
    def read(self, n=1):
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out
    def reset_input_buffer(self):
        self.buf.clear()
    def close(self):
        pass


def run_echo_test(link, quiet=False):
    def say(msg):
        if not quiet:
            print(msg)

    results = []

    def record(name, ok, detail=""):
        results.append(ok)
        say("  [%s] %s%s" % ("PASS" if ok else "FAIL", name, ("  " + detail) if detail else ""))

    link.reset_input_buffer()

    # 1. A short text
    msg = b"Hello"
    link.write(msg)
    got = link.read(len(msg))
    record("send b'Hello', receive it back", got == msg, "" if got == msg else "got %r" % got)

    # 2. Every possible byte value, one at a time
    bad = []
    for value in range(256):
        link.write(bytes([value]))
        got = link.read(1)
        if got != bytes([value]):
            bad.append((value, got))
    record("all 256 byte values, one at a time", not bad,
           "" if not bad else "first mismatch: sent 0x%02X, got %r (%d bad)" % (bad[0][0], bad[0][1], len(bad)))

    # 3. A burst sent back-to-back (tests the holding register)
    rng = random.Random(1)
    burst = bytes(rng.randrange(256) for _ in range(500))
    link.reset_input_buffer()
    t0 = time.time()
    link.write(burst)
    got = b""
    while len(got) < len(burst) and time.time() - t0 < 5:
        chunk = link.read(len(burst) - len(got))
        if not chunk:
            break
        got += chunk
    record("500 random bytes sent back-to-back", got == burst,
           "" if got == burst else "received %d of %d bytes, first difference at %s"
           % (len(got), len(burst), next((i for i, (x, y) in enumerate(zip(got, burst)) if x != y), "end")))

    passed = sum(results)
    say("")
    say("ECHO TEST RESULT: %d / %d checks passed" % (passed, len(results)))
    if passed == len(results):
        say("The USB-UART link, COM port, clock and UART pins all work.")
    else:
        say("Check: correct COM port? uart_echo_top bitstream loaded? LED15 blinking? "
            "Wrong characters usually mean a clock or baud-rate problem.")
    return passed == len(results)


def main():
    ap = argparse.ArgumentParser(description="Echo test for the Nexys A7 USB-UART link")
    ap.add_argument("--port", help="serial port, e.g. COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--mock", action="store_true", help="test this script without a board")
    args = ap.parse_args()

    if args.list:
        try:
            from serial.tools import list_ports
        except ImportError:
            print("pyserial is not installed. Run:  pip install pyserial")
            return 2
        ports = list(list_ports.comports())
        if not ports:
            print("No serial ports found. Is the board connected with a DATA cable and switched on?")
        for p in ports:
            print("%-8s %s" % (p.device, p.description))
        return 0

    if args.mock:
        return 0 if run_echo_test(LoopbackMock()) else 1
    if not args.port:
        print("Use --list to find the port, then --port COMx. (--help for details)")
        return 2
    try:
        import serial
        link = serial.Serial(args.port, args.baud, timeout=1.0)
    except ImportError:
        print("pyserial is not installed. Run:  pip install pyserial")
        return 2
    except serial.SerialException as e:
        print("Cannot open %s: %s" % (args.port, e))
        return 2
    ok = run_echo_test(link)
    link.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
