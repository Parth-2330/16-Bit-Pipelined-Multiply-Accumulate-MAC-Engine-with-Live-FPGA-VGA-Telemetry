#!/usr/bin/env python3
"""
mac_host.py - PC-side host for the 16-bit pipelined MAC on the Nexys A7-100T.

The PC talks to the FPGA over the board's USB-UART (115200 baud, 8N1):

  Request  (PC -> FPGA, 6 bytes):  AA  CMD  A_hi A_lo  B_hi B_lo
  Reply    (FPGA -> PC, 9 bytes):  product (4 bytes, signed) + accumulator (5 bytes, signed)

  CMD: 01 MAC (multiply and accumulate)   02 CLEAR (accumulator = 0)
       03 MUL (multiply only)             04 READ  (change nothing, report state)

Every reply is checked against a software "golden" model, so each operation prints PASS/FAIL.

Usage:
  python mac_host.py --mock                  interactive shell on a simulated FPGA (no board needed)
  python mac_host.py --port COM5             interactive shell on the real board
  python mac_host.py --mock --selftest       automatic test battery on the simulated FPGA
  python mac_host.py --port COM5 --selftest  the same battery on the real board

Requires: Python 3.8+. For the real board: pip install pyserial.  For graphs: pip install matplotlib numpy.
"""

import argparse
import math
import random
import re
import struct
import sys
import time
from ast import literal_eval
from dataclasses import dataclass

# ----------------------------------------------------------------------------
# Protocol
# ----------------------------------------------------------------------------
HEADER = 0xAA
CMD_MAC, CMD_CLEAR, CMD_MUL, CMD_READ = 0x01, 0x02, 0x03, 0x04
CMD_NAMES = {CMD_MAC: "MAC", CMD_CLEAR: "CLEAR", CMD_MUL: "MUL", CMD_READ: "READ"}
INT16_MIN, INT16_MAX = -32768, 32767
REPLY_LEN = 9


def wrap_signed(value, bits):
    """Wrap an integer to a signed two's-complement number of the given width."""
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value


def pack_request(cmd, a=0, b=0):
    """Build the 6-byte request. A and B are signed 16-bit, sent big-endian."""
    return struct.pack(">BBhh", HEADER, cmd, a, b)


def parse_reply(raw):
    """Split the 9-byte reply into (product, accumulator), both signed."""
    if len(raw) != REPLY_LEN:
        raise ValueError("reply must be %d bytes, got %d" % (REPLY_LEN, len(raw)))
    product = int.from_bytes(raw[0:4], "big", signed=True)
    acc = int.from_bytes(raw[4:9], "big", signed=True)
    return product, acc


def fmt_sum(a, b):
    """Format a + b for display, with brackets around a negative second term."""
    return "%d + %d" % (a, b) if b >= 0 else "%d + (%d)" % (a, b)


def display_text(cmd, product, acc):
    """What the board's 7-segment display and LEDs should show after a command.

    MUL shows the product; every other command shows the accumulator.
    All 16 LEDs light if the displayed accumulator does not fit in 32 bits
    (bits 39..31 of the accumulator are not all equal)."""
    if cmd == CMD_MUL:
        return "%08X" % (product & 0xFFFFFFFF), False
    top = (acc >> 31) & 0x1FF
    return "%08X" % (acc & 0xFFFFFFFF), top not in (0, 0x1FF)


# ----------------------------------------------------------------------------
# Simulated FPGA (same byte-level behaviour as the real design)
# ----------------------------------------------------------------------------
class MockFPGA:
    """Software model of the FPGA. It has the same interface as a serial port
    (write / read / reset_input_buffer), so the host code cannot tell the difference.

    Behaviour copied from the RTL: bytes before a 0xAA header are ignored, an unknown
    command drops the packet without a reply, the product register keeps its last
    value, and the 40-bit accumulator wraps silently on overflow."""

    def __init__(self):
        self.reset()
        self._tx = bytearray()

    def reset(self):
        self.product = 0
        self.acc = 0
        self.last_cmd = CMD_READ
        self._pos = 0
        self._cmd = 0
        self._buf = []

    # ---- serial-port-like interface
    def write(self, data):
        for byte in data:
            self._feed(byte)
        return len(data)

    def read(self, n=1):
        data = bytes(self._tx[:n])
        del self._tx[:n]
        return data

    def reset_input_buffer(self):
        self._tx.clear()

    def close(self):
        pass

    # ---- internals
    def _feed(self, byte):
        if self._pos == 0:                        # waiting for the header
            if byte == HEADER:
                self._pos = 1
            return
        if self._pos == 1:                        # command byte
            if byte in CMD_NAMES:
                self._cmd = byte
                self._pos = 2
                self._buf = []
            else:                                 # unknown command: drop packet
                self._pos = 0
            return
        self._buf.append(byte)
        if len(self._buf) == 4:                   # A_hi A_lo B_hi B_lo received
            a = int.from_bytes(bytes(self._buf[0:2]), "big", signed=True)
            b = int.from_bytes(bytes(self._buf[2:4]), "big", signed=True)
            self._pos = 0
            self._execute(self._cmd, a, b)

    def _execute(self, cmd, a, b):
        if cmd == CMD_MAC:
            self.product = a * b
            self.acc = wrap_signed(self.acc + self.product, 40)
        elif cmd == CMD_MUL:
            self.product = a * b
        elif cmd == CMD_CLEAR:
            self.acc = 0
        self.last_cmd = cmd
        self._tx += (self.product & 0xFFFFFFFF).to_bytes(4, "big")
        self._tx += (self.acc & ((1 << 40) - 1)).to_bytes(5, "big")


# ----------------------------------------------------------------------------
# Host: sends commands, checks every reply against a golden model
# ----------------------------------------------------------------------------
@dataclass
class Result:
    cmd: int
    a: int
    b: int
    product: int
    acc: int
    exp_product: int
    exp_acc: int
    acc_before: int

    @property
    def ok(self):
        return self.product == self.exp_product and self.acc == self.exp_acc


class MacHost:
    def __init__(self, link):
        self.link = link
        self.ref_product = 0      # golden model of the FPGA state
        self.ref_acc = 0
        self.checks = 0
        self.failures = 0
        self.cmd_counts = {CMD_MAC: 0, CMD_CLEAR: 0, CMD_MUL: 0, CMD_READ: 0}

    # ---- one request/reply transaction
    def _transact(self, cmd, a, b):
        if not (INT16_MIN <= a <= INT16_MAX and INT16_MIN <= b <= INT16_MAX):
            raise ValueError("A and B must be between %d and %d" % (INT16_MIN, INT16_MAX))
        for attempt in (1, 2):
            self.link.reset_input_buffer()
            self.link.write(pack_request(cmd, a, b))
            raw = self.link.read(REPLY_LEN)
            if len(raw) == REPLY_LEN:
                return parse_reply(raw)
            time.sleep(0.2)       # no (or partial) reply: wait, then retry once
        raise TimeoutError("no reply from the FPGA. Check: board programmed, correct COM port, "
                           "press CPU_RESET on the board and try again.")

    def _golden(self, cmd, a, b):
        """Update the golden model and return the expected (product, acc)."""
        if cmd == CMD_MAC:
            self.ref_product = a * b
            self.ref_acc = wrap_signed(self.ref_acc + self.ref_product, 40)
        elif cmd == CMD_MUL:
            self.ref_product = a * b
        elif cmd == CMD_CLEAR:
            self.ref_acc = 0
        return self.ref_product, self.ref_acc

    def run(self, cmd, a=0, b=0):
        acc_before = self.ref_acc
        product, acc = self._transact(cmd, a, b)
        exp_product, exp_acc = self._golden(cmd, a, b)
        res = Result(cmd, a, b, product, acc, exp_product, exp_acc, acc_before)
        self.checks += 1
        self.cmd_counts[cmd] += 1
        if not res.ok:
            self.failures += 1
        return res

    def mac(self, a, b):   return self.run(CMD_MAC, a, b)
    def mul(self, a, b):   return self.run(CMD_MUL, a, b)
    def clear(self):       return self.run(CMD_CLEAR)
    def read(self):        return self.run(CMD_READ)

    def sync(self):
        """Adopt the FPGA's current state as the golden model's state.
        Use after pressing the board's reset button or when attaching to a running board."""
        product, acc = self._transact(CMD_READ, 0, 0)
        self.ref_product, self.ref_acc = product, acc
        return product, acc

    # ---- formatted output for one command
    def describe(self, res):
        name = CMD_NAMES[res.cmd]
        lines = []
        if res.cmd in (CMD_MAC, CMD_MUL, CMD_READ):
            lines.append("   Product     = %d" % res.product)
        if res.cmd == CMD_MAC:
            lines.append("   Accumulator = %-14d (%s)" % (res.acc, fmt_sum(res.acc_before, res.product)))
        elif res.cmd == CMD_MUL:
            lines.append("   Accumulator = %-14d (unchanged)" % res.acc)
        elif res.cmd == CMD_CLEAR:
            lines.append("   Accumulator = %d (cleared)" % res.acc)
        else:
            lines.append("   Accumulator = %d" % res.acc)
        if res.ok:
            shown = res.product if res.cmd == CMD_MUL else res.acc
            lines.append("   Expected    = %-14d PASS" % shown)
        else:
            lines.append("   Expected    : product %d, accumulator %d" % (res.exp_product, res.exp_acc))
            lines.append("   *** FAIL ***  (if you pressed the board's reset button, type 'sync')")
        text, led = display_text(res.cmd, res.product, res.acc)
        lines.append("   Board shows : %s   LEDs %s" % (text, "ALL ON (value exceeds 32 bits)" if led else "off"))
        return "\n".join(lines)

    # ------------------------------------------------------------------------
    # Dot product
    # ------------------------------------------------------------------------
    def dot(self, xs, ys, verbose=True):
        if len(xs) != len(ys) or not xs:
            raise ValueError("the two vectors must have the same, non-zero length")
        ok = self.clear().ok
        if verbose:
            print("   Clearing accumulator...")
        for i, (x, y) in enumerate(zip(xs, ys), 1):
            r = self.mac(x, y)
            ok = ok and r.ok
            if verbose:
                print("   Step %d: %6d x %-6d = %-12d | Accumulator = %-12d (%s)"
                      % (i, x, y, r.product, r.acc, fmt_sum(r.acc_before, r.product)))
        result = self.ref_acc if ok else self.read().acc
        expected = sum(x * y for x, y in zip(xs, ys))
        if verbose:
            print("   " + "-" * 64)
            print("   FPGA result     = %d" % result)
            print("   Python expected = %d      %s" % (expected, "PASS" if result == expected and ok else "FAIL"))
            print("   Operations: 1 CLEAR + %d MAC" % len(xs))
        return result, expected

    # ------------------------------------------------------------------------
    # FIR filter: y[n] = sum_k h[k] * x[n-k]
    # ------------------------------------------------------------------------
    @staticmethod
    def to_q15(c):
        return max(INT16_MIN, min(INT16_MAX, int(round(c * 32768))))

    def fir(self, h, x, verbose=True):
        if not h or not x:
            raise ValueError("h and x must not be empty")
        fractional = any(not float(c).is_integer() for c in h)
        h_int = [self.to_q15(c) for c in h] if fractional else [int(c) for c in h]
        scale = 32768.0 if fractional else 1.0
        if verbose and fractional:
            print("   Fractional coefficients: converting to Q15 (value x 32768): %s" % h_int)
        n_clear = n_mac = 0
        out, all_ok = [], True
        for n in range(len(x)):
            all_ok = self.clear().ok and all_ok
            n_clear += 1
            terms = []
            for k, hk in enumerate(h_int):
                if 0 <= n - k < len(x):
                    all_ok = self.mac(hk, x[n - k]).ok and all_ok
                    n_mac += 1
                    terms.append("%s x %d" % (hk if not fractional else "h%d" % k, x[n - k]))
            acc = self.ref_acc
            out.append(acc / scale)
            if verbose:
                print("   y[%d]: CLEAR, %-40s = %s" % (n, " + ".join(terms), ("%g" % (acc / scale))))
        expected = [sum(h_int[k] * x[n - k] for k in range(len(h_int)) if 0 <= n - k < len(x)) / scale
                    for n in range(len(x))]
        passed = all_ok and all(abs(a - b) < 1e-9 for a, b in zip(out, expected))
        if verbose:
            print("   " + "-" * 64)
            print("   FPGA output      = %s" % [round(v, 6) for v in out])
            print("   Expected (exact) = %s      %s" % ([round(v, 6) for v in expected], "PASS" if passed else "FAIL"))
            print("   Operations: %d CLEAR + %d MAC" % (n_clear, n_mac))
            print("   Note: the accumulator still holds the last output; type 'clear' before a new calculation.")
        return out, expected, passed

    # ------------------------------------------------------------------------
    # Random stress test
    # ------------------------------------------------------------------------
    @staticmethod
    def _rand_operand(rng):
        if rng.random() < 0.25:
            return rng.choice([0, 1, -1, INT16_MAX, INT16_MIN, 0x5555, -0x5556])
        return rng.randint(INT16_MIN, INT16_MAX)

    def stress(self, n, seed=None, verbose=True):
        rng = random.Random(seed)
        start = time.time()
        bad = 0
        for i in range(1, n + 1):
            pick = rng.random()
            a, b = self._rand_operand(rng), self._rand_operand(rng)
            if pick < 0.60:   r = self.mac(a, b)
            elif pick < 0.75: r = self.mul(a, b)
            elif pick < 0.90: r = self.read()
            else:             r = self.clear()
            if not r.ok:
                bad += 1
                if verbose and bad <= 5:
                    print("   FAIL at #%d: %s A=%d B=%d -> product %d acc %d, expected %d / %d"
                          % (i, CMD_NAMES[r.cmd], a, b, r.product, r.acc, r.exp_product, r.exp_acc))
            if verbose and n >= 10 and i % max(1, n // 10) == 0:
                print("   ... %d / %d done" % (i, n))
        if verbose:
            print("   %d / %d PASS   (%.1f s, %.1f commands/s)"
                  % (n - bad, n, time.time() - start, n / max(1e-9, time.time() - start)))
        return n - bad, n

    # ------------------------------------------------------------------------
    # FIR demo with a graph
    # ------------------------------------------------------------------------
    def firdemo(self, samples=120, taps=16, seed=1, png="firdemo.png", show=True):
        rng = random.Random(seed)
        x = [max(INT16_MIN, min(INT16_MAX, int(8000 * math.sin(2 * math.pi * 0.02 * n) + rng.gauss(0, 2500))))
             for n in range(samples)]
        # Hamming-windowed sinc low-pass, cutoff 0.06 of the sampling rate
        fc, m = 0.06, taps - 1
        h = []
        for n in range(taps):
            t = n - m / 2.0
            s = 2 * fc if t == 0 else math.sin(2 * math.pi * fc * t) / (math.pi * t)
            h.append(s * (0.54 - 0.46 * math.cos(2 * math.pi * n / m)))
        total = sum(h)
        h = [c / total for c in h]
        print("   Generating a noisy sine wave (%d samples), %d-tap low-pass filter..." % (samples, taps))
        print("   Running on the FPGA: %d commands. Please wait." % (samples * (taps + 1)))
        out, expected, passed = self.fir(h, x, verbose=False)
        ideal = [sum(h[k] * x[n - k] for k in range(taps) if 0 <= n - k < samples) for n in range(samples)]
        worst = max(abs(a - b) for a, b in zip(out, ideal))
        print("   %d / %d outputs match the exact Q15 reference: %s" % (samples if passed else 0, samples, "PASS" if passed else "FAIL"))
        print("   Largest difference from an ideal floating-point filter: %.4f (Q15 rounding of coefficients)" % worst)
        try:
            import matplotlib
            if not show:
                matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            plt.figure(figsize=(10, 5))
            plt.plot(x, color="0.7", label="noisy input")
            plt.plot(ideal, "k--", linewidth=1, label="reference filter (floating point)")
            plt.plot(out, "r", linewidth=1.6, label="FPGA output")
            plt.xlabel("sample")
            plt.ylabel("amplitude")
            plt.title("%d-tap FIR low-pass filter computed on the FPGA MAC" % taps)
            plt.legend()
            plt.grid(True, alpha=0.3)
            plt.savefig(png, dpi=120, bbox_inches="tight")
            print("   Graph saved to %s" % png)
            if show:
                plt.show()
        except ImportError:
            print("   (matplotlib is not installed: pip install matplotlib numpy  to see the graph)")
        return passed


# ----------------------------------------------------------------------------
# Self-test battery
# ----------------------------------------------------------------------------
def selftest(host, link_is_mock):
    results = []

    def check(name, cond):
        results.append(cond)
        print("  [%s] %s" % ("PASS" if cond else "FAIL", name))

    print("Protocol")
    check("request for 1200 x -35 is AA 01 04 B0 FF DD",
          pack_request(CMD_MAC, 1200, -35) == bytes.fromhex("AA0104B0FFDD"))
    check("reply FF FF 5B F0 / FF FF FF 5B F0 decodes to -42000 / -42000",
          parse_reply(bytes.fromhex("FFFF5BF0FFFFFF5BF0")) == (-42000, -42000))
    check("40-bit wrap: 2**39 becomes -2**39", wrap_signed(2 ** 39, 40) == -2 ** 39)

    print("Examiner sequence")
    host.sync()
    host.clear()
    seq = [(CMD_MAC, 5, 2, 10), (CMD_MAC, 5, 2, 20), (CMD_MAC, 5, -2, 10), (CMD_CLEAR, 0, 0, 0),
           (CMD_MAC, 5, 2, 10), (CMD_MAC, 5, 2, 20), (CMD_MAC, 5, -2, 10)]
    ok = True
    for cmd, a, b, acc in seq:
        r = host.run(cmd, a, b)
        ok = ok and r.ok and r.acc == acc
    check("5x2, 5x2, 5x-2 -> 10, 20, 10; clear; repeat gives 10, 20, 10", ok)
    r = host.mul(-5, 10)
    check("MUL -5 x 10 = -50 and the accumulator stays 10", r.ok and r.product == -50 and r.acc == 10)
    r = host.read()
    check("READ changes nothing", r.ok and r.product == -50 and r.acc == 10)

    print("Corner cases")
    host.clear()
    r = host.mac(-32768, -32768)
    check("-32768 x -32768 = 1073741824", r.ok and r.product == 1073741824)
    host.clear()
    r = host.mac(32767, 32767)
    check("32767 x 32767 = 1073676289", r.ok and r.product == 1073676289)
    r = host.mac(-32768, 32767)
    check("-32768 x 32767 accumulates to -32767", r.ok and r.acc == -32767)

    print("Dot product and FIR")
    res, exp = host.dot([3, -2, 5], [4, 7, -1], verbose=False)
    check("dot [3,-2,5].[4,7,-1] = -7", res == exp == -7)
    out, exp, passed = host.fir([1, 2, 1], [4, 8, 6, 2], verbose=False)
    check("FIR h=[1,2,1] x=[4,8,6,2] -> [4,16,26,22]", passed and out == [4, 16, 26, 22])
    out, exp, passed = host.fir([0.25, 0.5, 0.25], [100, 200, 150, 50], verbose=False)
    check("FIR with fractional (Q15) coefficients -> [25, 100, 162.5, 137.5]",
          passed and out == [25.0, 100.0, 162.5, 137.5])

    print("Accumulator overflow (40-bit wrap)")
    host.clear()
    r = None
    for _ in range(600):
        r = host.mac(-32768, -32768)
    check("600 x (2**30) wraps to -455266533376 (same value as the RTL stress test)",
          r.ok and r.acc == -455266533376)
    host.clear()

    print("Random stress test (1000 commands)")
    good, total = host.stress(1000, seed=2024, verbose=False)
    check("1000 random commands, %d / %d correct" % (good, total), good == total)

    if link_is_mock:
        print("Robustness (simulated FPGA)")
        link = host.link
        link.write(bytes([0x12, 0x34, 0x55]))                   # junk before a header
        r = host.mac(21, 2)
        check("junk bytes before a packet are ignored", r.ok)
        link.reset_input_buffer()
        link.write(bytes.fromhex("AA7700010002"))               # unknown command
        check("unknown command 0x77 gets no reply", link.read(9) == b"")
        r = host.mul(7, 8)
        check("next packet after an unknown command works", r.ok and r.product == 56)

    print()
    passed = sum(results)
    print("SELF-TEST RESULT: %d / %d checks passed; %d of %d FPGA replies matched the golden model"
          % (passed, len(results), host.checks - host.failures, host.checks))
    return all(results) and host.failures == 0


# ----------------------------------------------------------------------------
# Co-simulation helpers (compare the RTL simulation with this model)
# ----------------------------------------------------------------------------
def cosim_generate(path, n, seed=7):
    """Write a command file for the Verilog co-simulation testbench (tb_cosim.v)."""
    rng = random.Random(seed)
    cmds = [(CMD_MAC, 5, 2), (CMD_MAC, 5, 2), (CMD_MAC, 5, -2), (CMD_CLEAR, 0, 0),
            (CMD_MUL, -5, 10), (CMD_READ, 0, 0), (CMD_CLEAR, 0, 0),
            (CMD_MAC, -32768, -32768), (CMD_MAC, -32768, -32768), (CMD_MAC, -32768, -32768),
            (CMD_READ, 0, 0), (CMD_CLEAR, 0, 0), (CMD_MAC, 32767, 32767), (CMD_MAC, -32768, 32767)]
    while len(cmds) < n:
        pick = rng.random()
        cmd = CMD_MAC if pick < 0.6 else CMD_MUL if pick < 0.75 else CMD_READ if pick < 0.9 else CMD_CLEAR
        cmds.append((cmd, MacHost._rand_operand(rng), MacHost._rand_operand(rng)))
    with open(path, "w") as f:
        for cmd, a, b in cmds[:n]:
            f.write("%02x %04x %04x\n" % (cmd, a & 0xFFFF, b & 0xFFFF))
    print("wrote %d commands to %s" % (min(n, len(cmds)), path))


def cosim_check(cmd_path, reply_path):
    """Replay a command file on the simulated FPGA and compare with the RTL's replies."""
    mock = MockFPGA()
    bad = total = 0
    with open(cmd_path) as fc, open(reply_path) as fr:
        for lc, lr in zip(fc, fr):
            cmd, a, b = [int(t, 16) for t in lc.split()]
            a, b = wrap_signed(a, 16), wrap_signed(b, 16)
            mock.write(pack_request(cmd, a, b))
            product, acc = parse_reply(mock.read(9))
            rtl_p, rtl_a = [int(t, 16) for t in lr.split()]
            rtl_p, rtl_a = wrap_signed(rtl_p, 32), wrap_signed(rtl_a, 40)
            total += 1
            if (product, acc) != (rtl_p, rtl_a):
                bad += 1
                print("MISMATCH #%d %s A=%d B=%d: model P=%d ACC=%d | RTL P=%d ACC=%d"
                      % (total, CMD_NAMES[cmd], a, b, product, acc, rtl_p, rtl_a))
    print("CO-SIMULATION: %d / %d replies identical between the RTL and the Python model" % (total - bad, total))
    return bad == 0


# ----------------------------------------------------------------------------
# Interactive shell
# ----------------------------------------------------------------------------
HELP = """Commands:
  mul A B                    multiply only (accumulator unchanged)
  mac A B                    multiply and add to the accumulator
  acc                        read the current product and accumulator
  clear                      set the accumulator to 0
  dot [x1,x2,..] [y1,y2,..]  dot product (clears first, shows each step)
  fir h=[..] x=[..]          FIR filter; fractional h values use Q15 automatically
  firdemo                    noisy sine wave filtered on the FPGA, with a graph
  stress N                   N random commands checked against the golden model
  sync                       re-read the FPGA state (use after pressing the board's reset)
  status                     how many commands were sent / failed
  help, exit
A and B are decimal integers from -32768 to 32767 (hex like 0x7FFF also works)."""


def shell(host):
    print("=== 16-bit Pipelined MAC - interactive mode ===")
    try:
        product, acc = host.sync()
        print("Connected. FPGA state: product = %d, accumulator = %d" % (product, acc))
    except TimeoutError as e:
        print("WARNING: %s" % e)
    print("Type 'help' for commands.\n")
    while True:
        try:
            line = input("MAC> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        word = line.split()[0].lower()
        try:
            if word in ("exit", "quit", "q"):
                break
            elif word == "help":
                print(HELP)
            elif word in ("mul", "mac"):
                toks = line.split()
                if len(toks) != 3:
                    print("   usage: %s A B" % word)
                    continue
                a, b = int(toks[1], 0), int(toks[2], 0)
                print(host.describe(host.mul(a, b) if word == "mul" else host.mac(a, b)))
            elif word in ("acc", "read"):
                print(host.describe(host.read()))
            elif word == "clear":
                print(host.describe(host.clear()))
            elif word == "dot":
                lists = re.findall(r"\[[^\]]*\]", line)
                if len(lists) != 2:
                    print("   usage: dot [x1,x2,..] [y1,y2,..]")
                    continue
                host.dot(literal_eval(lists[0]), literal_eval(lists[1]))
            elif word == "fir":
                mh = re.search(r"h\s*=\s*(\[[^\]]*\])", line)
                mx = re.search(r"x\s*=\s*(\[[^\]]*\])", line)
                if not (mh and mx):
                    print("   usage: fir h=[..] x=[..]")
                    continue
                host.fir(literal_eval(mh.group(1)), literal_eval(mx.group(1)))
            elif word == "firdemo":
                host.firdemo()
            elif word == "stress":
                host.stress(int(line.split()[1]) if len(line.split()) > 1 else 1000)
            elif word == "sync":
                p, a = host.sync()
                print("   Synchronised: product = %d, accumulator = %d" % (p, a))
            elif word == "status":
                print("   %d commands sent, %d mismatches  %s" % (host.checks, host.failures, dict((CMD_NAMES[k], v) for k, v in host.cmd_counts.items())))
            else:
                print("   unknown command '%s' (type 'help')" % word)
        except (ValueError, SyntaxError) as e:
            print("   ERROR: %s" % e)
        except TimeoutError as e:
            print("   ERROR: %s" % e)
    print("Bye. %d commands sent, %d mismatches." % (host.checks, host.failures))


# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Host for the 16-bit pipelined MAC on the Nexys A7-100T")
    ap.add_argument("--port", help="serial port of the board, e.g. COM5 or /dev/ttyUSB1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--mock", action="store_true", help="use the simulated FPGA instead of a real board")
    ap.add_argument("--selftest", action="store_true", help="run the automatic test battery and exit")
    ap.add_argument("--cosim-gen", nargs="+", metavar=("FILE", "N"), help="write a command file for tb_cosim.v")
    ap.add_argument("--cosim-check", nargs=2, metavar=("CMDS", "REPLIES"), help="compare RTL replies with the model")
    args = ap.parse_args()

    if args.cosim_gen:
        cosim_generate(args.cosim_gen[0], int(args.cosim_gen[1]) if len(args.cosim_gen) > 1 else 40)
        return 0
    if args.cosim_check:
        return 0 if cosim_check(*args.cosim_check) else 1

    if args.mock:
        link = MockFPGA()
    elif args.port:
        try:
            import serial
        except ImportError:
            print("pyserial is not installed. Run:  pip install pyserial")
            return 2
        try:
            link = serial.Serial(args.port, args.baud, timeout=1.0)
        except serial.SerialException as e:
            print("Cannot open %s: %s" % (args.port, e))
            print("Check the COM port number in Device Manager (Ports) and close other programs using it.")
            return 2
    else:
        print("Choose --mock (simulated FPGA) or --port COMx (real board). Use --help for details.")
        return 2

    host = MacHost(link)
    if args.selftest:
        ok = selftest(host, isinstance(link, MockFPGA))
        print("OVERALL:", "ALL PASSED" if ok else "FAILED")
        return 0 if ok else 1
    shell(host)
    return 0


if __name__ == "__main__":
    sys.exit(main())
