# 16-bit High-Speed Pipelined MAC with Power Optimization

A 16-bit signed **multiply-accumulate (MAC)** unit for FPGA: radix-4 Booth multiplier, carry-save compressor tree,
3-stage pipeline and a 40-bit accumulator. It is built **only from LUTs (no DSP48 blocks)** and comes with a complete
demonstration system for the **Digilent Nexys A7-100T** (Artix-7 `xc7a100tcsg324-1`):

- a PC program (Python) that sends operands over USB-UART and checks every result against a software model,
- a 7-segment display and LEDs on the board,
- a VGA screen that lists every command with its result in signed decimal,
- self-checking testbenches, a co-simulation against the Python model, and a presentation testbench for demos.

![VGA screen](docs/images/vga_screen_preview.png)

*The VGA screen, captured from the simulated VGA pins after 8 commands. The last three commands push the accumulator
beyond 32 bits, so they are flagged and all 16 LEDs light up.*

---

## Contents

1. [Results](#1-results)
2. [Architecture](#2-architecture)
3. [Repository layout](#3-repository-layout)
4. [Requirements and setup](#4-requirements-and-setup)
5. [Quick start (no board needed)](#5-quick-start-no-board-needed)
6. [Simulation](#6-simulation)
7. [Build the bitstream](#7-build-the-bitstream)
8. [Program the board and bring it up](#8-program-the-board-and-bring-it-up)
9. [Host program reference](#9-host-program-reference-mac_hostpy)
10. [VGA screen](#10-vga-screen)
11. [Presentation testbench](#11-presentation-testbench-for-demos)
12. [Verification summary](#12-verification-summary)
13. [Design notes](#13-design-notes)
14. [Known limitations](#14-known-limitations)
15. [Troubleshooting](#15-troubleshooting)
16. [Authors, license, citation](#16-authors-license-citation)

---

## 1. Results

All numbers are post-implementation results from Vivado 2018.3 for `xc7a100tcsg324-1`.

### MAC core (the design analysed in the paper)

Constraint file: [`constraints/core_paper.xdc`](constraints/core_paper.xdc) (4.5 ns clock = 222 MHz).

| Metric | Baseline multiplier + accumulator | Pipelined MAC (this work) |
|---|---|---|
| Worst negative slack at 4.5 ns | -5.064 ns | **+0.643 ns** |
| Critical path | 9.564 ns | **3.857 ns** |
| Maximum frequency | 104.56 MHz | **about 259 MHz** (1 / 3.857 ns) |
| Slice LUTs | 346 | 365 |
| Slice registers | 64 | 274 (pipeline registers) |
| DSP48 blocks | 0 | 0 |

Speed-up: **2.48x** for **5.5 % more LUTs**.

| Power (Vivado vectorless estimate) | Baseline | Pipelined MAC |
|---|---|---|
| Core dynamic power (clocks + signals + logic) | 14.0 mW (a) | **10 mW** (b) |

> **(a)** Baseline run with Vivado's default input activity (its constraints contained only a clock).
> **(b)** Core run at 222 MHz with the activity settings in `constraints/core_paper.xdc`
> (12.5 % toggle rate, 0.5 static probability on every input). Confidence level is *Medium* in both cases
> because no simulation activity file was used. Re-running the baseline with the core's settings gives a lower figure
> than (a), so compare the two power figures only with this difference in mind; see the paper for the discussion.

### Complete board design (`mac_uart_top`, 100 MHz board clock)

| Metric | Value |
|---|---|
| Timing at 10 ns | WNS **+3.764 ns**, WHS +0.106 ns, 0 failing endpoints |
| Slice LUTs / registers | 538 / 644 |
| Bonded I/O | 36 |
| DRC / Methodology | no violations |

The VGA variant (`mac_uart_vga_top`) adds the text screen. Build it and read `build_mac_uart_vga_top/utilization.rpt`
for its numbers.

---

## 2. Architecture

### Datapath

```
 A, B  (signed 16-bit)
   |   AND mac_en                         <- operand isolation (saves switching power)
   v
 8 x radix-4 Booth encoder + partial-product generator   (sign extension, +1 correction)
   |
   +--> [ stage 1 registers: 8 rows ]
   v
 4-level 3:2 carry-save compressor tree      (8 rows -> sum vector + carry vector)
   |
   +--> [ stage 2 registers: sum, carry ]
   v
 carry-propagate adder (32 bit)
   |
   +--> [ stage 3 register: 32-bit product ]
   v
 sign-extend to 40 bit --> adder --> [ accumulator, 40-bit signed ]      (accum_en, clr_acc)
```

- **Stage 1:** 8 Booth-encoded partial products (sign-extended, with the two's-complement correction) into registers.
- **Stage 2:** four levels of 3:2 carry-save compressors reduce 8 rows to a sum and a carry vector.
- **Stage 3:** carry-propagate adder produces the 32-bit product register.
- **Accumulator:** 40-bit signed, 8 guard bits (8 extra bits above the 32-bit product).
- **Power optimization:** operands are ANDed with `mac_en` (operand isolation) and every pipeline register uses `mac_en` as a clock enable.
- **Latency:** 3 clocks to the product, 4 clocks to the accumulated value. **Throughput:** 1 MAC per clock when streaming.

### Board system

```
 PC (Python)  --USB-UART-->  uart_rx --> pkt_rx --> mac_ctrl --> MAC core (pipelined_mac_16bit_sys)
 mac_host.py  <--USB-UART--  uart_tx <-- result_tx <------------+
                                                      |
                                   display_ctrl --> seg7_driver --> 7-segment display + 16 LEDs
                                   screen_updater --> vga_screen --> VGA monitor (640 x 480 @ 60 Hz)
```

### UART protocol (115200 baud, 8N1)

Request, PC to FPGA, **6 bytes**: `AA  CMD  A_hi A_lo  B_hi B_lo` (A and B are signed 16-bit, big-endian).

| CMD | Name | Action |
|---|---|---|
| `01` | MAC | multiply A x B and add the product to the accumulator |
| `02` | CLEAR | accumulator = 0 |
| `03` | MUL | multiply A x B only (accumulator unchanged) |
| `04` | READ | change nothing, report the current state |

Reply, FPGA to PC, **9 bytes**: product (4 bytes, signed) followed by accumulator (5 bytes, signed), most significant byte first.

Example: `1200 x (-35)` is sent as `AA 01 04 B0 FF DD` and answered with `FF FF 5B F0 | FF FF FF 5B F0` (= -42000 and -42000).

### Board display rules

- The **7-segment display** shows the result of the last command in hex (lower 32 bits): the product after `MUL`, the accumulator after `MAC`, `CLEAR` and `READ`.
- **All 16 LEDs light** when the displayed accumulator does not fit in a signed 32-bit number.
- The **VGA screen** shows the last 8 commands with A, B, product and accumulator in signed decimal.
- The board's `CPU_RESET` button resets everything.

---

## 3. Repository layout

```
rtl/
  core/        booth_multiplier_16bit.v, pipelined_mac_16bit.v   <- the paper design (copy your files here)
  system/      uart_rx, uart_tx, pkt_rx, mac_ctrl, result_tx, seg7_driver, display_ctrl,
               pipelined_mac_16bit_sys, mac_uart_top
  vga/         vga_timing, bin2dec, char_ram, font_rom, screen_updater, vga_screen, mac_uart_vga_top
  bringup/     uart_echo, uart_echo_top        (first test on the board)
tb/            all testbenches (see section 6)
constraints/   core_paper.xdc, mac_uart_top.xdc, mac_uart_vga_top.xdc, uart_echo_top.xdc
python/        mac_host.py (host program), echo_test.py (echo test)
tools/         VGA font / screen generator and frame checker
scripts/       build.tcl, program.tcl (Vivado batch), showcase_wave.tcl (waveform layout)
docs/          images and a sample console output
bitstreams/    pre-built .bit files (optional)
Makefile       simulation with Icarus Verilog
```

`pipelined_mac_16bit_sys.v` is the same accumulator logic as the paper's `pipelined_mac_16bit.v`, with the 32-bit product
brought out as an extra output port (the UART reply needs it). The paper design itself is untouched.

---

## 4. Requirements and setup

| Tool | Version | Used for |
|---|---|---|
| Xilinx Vivado | 2018.3 (other versions should work) | synthesis, implementation, simulation (xsim), programming |
| Digilent Nexys A7-100T | | the demo board (USB cable with **data** lines, micro-USB) |
| Python | 3.8 or newer | host program, tools |
| Icarus Verilog (optional) | 11 or newer | simulation without Vivado (`make`) |
| VGA monitor or **active** VGA-to-HDMI adapter (optional) | | VGA screen |

```bash
git clone https://github.com/<your-username>/pipelined-mac-16bit.git
cd pipelined-mac-16bit
pip install -r requirements.txt        # pyserial, numpy, matplotlib, pillow
```

Then copy your paper design into `rtl/core/` (see `rtl/core/README.md`). On Windows use `py` instead of `python`
if `python` is not found.

---

## 5. Quick start (no board needed)

The host program has a built-in software model of the FPGA, so you can try everything on a laptop:

```bash
python python/mac_host.py --mock --selftest     # 17 automatic checks, ends with OVERALL: ALL PASSED
python python/mac_host.py --mock                # interactive shell
```

Inside the shell (the examiner sequence):

```
MAC> mac 5 2
MAC> mac 5 2
MAC> mac 5 -2
MAC> clear
MAC> mul -5 10
MAC> dot [3,-2,5] [4,7,-1]
MAC> fir h=[1,2,1] x=[4,8,6,2]
MAC> firdemo
MAC> exit
```

---

## 6. Simulation

### 6.1 Testbenches

| Testbench | RTL files needed | What it checks | Expected last line |
|---|---|---|---|
| `tb_uart_rx` | `uart_rx` | receiver, 6 byte patterns | `6 PASSED, 0 FAILED` |
| `tb_uart_tx` | `uart_tx` | transmitter timing and handshake | `37 checks passed, 0 failed` |
| `tb_uart_echo` | `uart_rx uart_tx uart_echo` | loopback, including back-to-back bytes | `28 checks passed, 0 failed` |
| `tb_uart_echo_top` | + `uart_echo_top` | board bring-up design | `17 checks passed, 0 failed` |
| `tb_pkt_rx` | `pkt_rx` | packet assembler, resync, timeout | `14 checks passed, 0 failed` |
| `tb_mac_ctrl` | core, `pipelined_mac_16bit_sys`, `mac_ctrl` | controller with the real MAC, 2000 random commands | `2025 checks passed, 0 failed` |
| `tb_mac_stress` | core, `pipelined_mac_16bit_sys` | 987,124 operand pairs, one per clock | `1974143 checks passed, 0 failed` |
| `tb_result_tx` | `uart_tx result_tx` | 9-byte reply, byte order | `134 checks passed, 0 failed` |
| `tb_display` | `seg7_driver display_ctrl` | 7-segment pins and overflow LEDs | `31 checks passed, 0 failed` |
| `tb_mac_uart_top` | all of `rtl/system` + core | whole design at 115200 baud | `200 checks passed, 0 failed` |
| `tb_showcase` | core, `pipelined_mac_16bit_sys`, `mac_ctrl` | presentation testbench (section 11) | `1278 checks passed, 0 failed` |
| `tb_bin2dec` | `bin2dec` | binary-to-decimal converter | `312 passed, 0 failed` |
| `tb_vga_frame` | `rtl/system` (without `mac_uart_top.v`) + `rtl/vga` + core | VGA timing, saves `frame.ppm` | `1951 checks passed, 0 failed` |
| `tb_cosim` | all of `rtl/system` + core | RTL replies for `cmds.txt` (section 6.4) | `co-simulation finished` |

### 6.2 With Vivado (GUI)

1. Create a project for `xc7a100tcsg324-1`, add the RTL files as **design sources** and the testbench as a **simulation source**.
2. Right-click the testbench under *Simulation Sources*, **Set as Top**.
3. *Run Simulation > Run Behavioral Simulation*. Check the log says `Design snapshot 'tb_xxx_behav' loaded`
   (the name must start with `tb_`).
4. In the Tcl console type `run all` (or set *Settings > Simulation > xsim.simulate.runtime* to `-all`).

### 6.3 With Vivado (command line, `xsim`)

From the repository root, in a Vivado command prompt:

```bash
xvlog rtl/core/booth_multiplier_16bit.v rtl/system/pipelined_mac_16bit_sys.v rtl/system/mac_ctrl.v tb/tb_showcase.v
xelab -debug typical tb_showcase -s showcase_sim
xsim showcase_sim -runall
```

Replace the file list and testbench name for the other testbenches (table above). For the whole design:

```bash
xvlog rtl/core/booth_multiplier_16bit.v rtl/system/uart_rx.v rtl/system/uart_tx.v rtl/system/pkt_rx.v rtl/system/mac_ctrl.v rtl/system/result_tx.v rtl/system/seg7_driver.v rtl/system/display_ctrl.v rtl/system/pipelined_mac_16bit_sys.v rtl/system/mac_uart_top.v tb/tb_mac_uart_top.v
xelab -debug typical tb_mac_uart_top -s system_sim
xsim system_sim -runall
```

The VGA testbench has a scenario parameter (0 = 8 commands, 1 = 5 commands + a rejected packet, 2 = empty screen):

```bash
xelab -debug typical -generic_top "SET=1" tb_vga_frame -s vga_sim
```

### 6.4 With Icarus Verilog (`make`)

```bash
make help            # list the targets
make sim-quick       # all fast testbenches, about 2 minutes
make sim-tb_mac_ctrl # a single testbench
make sim-stress      # 1.97 million checks on the core (several minutes)
make vga-frames      # VGA timing + screen text read back from the pixels, 3 scenarios
make cosim           # RTL vs the Python model
make python-test     # Python self-tests on the simulated FPGA
make sim-all         # everything
make fonts           # regenerate rtl/vga/font_rom.v and char_ram.v
```

Each target prints `>>> <name>: PASS` or `FAIL`.

**Co-simulation by hand** (RTL against the Python model; the two files must be in the simulator's working directory):

```bash
python python/mac_host.py --cosim-gen cmds.txt 40       # 1. write 40 commands
#   2. simulate tb_cosim (it writes replies.txt)
python python/mac_host.py --cosim-check cmds.txt replies.txt
# CO-SIMULATION: 40 / 40 replies identical between the RTL and the Python model
```

In Vivado, `cmds.txt` goes into `<project>.sim/sim_1/behav/xsim` before you run `tb_cosim`.

---

## 7. Build the bitstream

### GUI

1. New project, part `xc7a100tcsg324-1`.
2. Add the design sources for the chosen top (list below) and **only that top's** XDC file from `constraints/`.
3. *Set as Top*, then *Run Synthesis*, *Run Implementation*, *Generate Bitstream*.
4. Check *Report Timing Summary* (all constraints met) and *Report DRC*.

| Top module | Design sources | Constraints |
|---|---|---|
| `uart_echo_top` | `uart_rx uart_tx uart_echo uart_echo_top` | `uart_echo_top.xdc` |
| `mac_uart_top` | core + all of `rtl/system` | `mac_uart_top.xdc` |
| `mac_uart_vga_top` | core + all of `rtl/system` except `mac_uart_top.v` + all of `rtl/vga` | `mac_uart_vga_top.xdc` |

### Command line (one command, no project)

```bash
vivado -mode batch -source scripts/build.tcl -tclargs mac_uart_vga_top
vivado -mode batch -source scripts/build.tcl -tclargs mac_uart_top
vivado -mode batch -source scripts/build.tcl -tclargs uart_echo_top
```

Reports (`timing_summary.rpt`, `utilization.rpt`, `power.rpt`, `drc.rpt`, `methodology.rpt`) go to `build_<top>/`
and the bitstream to `bitstreams/<top>.bit`.

---

## 8. Program the board and bring it up

Connect the micro-USB cable to the **PROG / UART** port and switch the board on.

```bash
vivado -mode batch -source scripts/program.tcl -tclargs bitstreams/uart_echo_top.bit
```

(or *Hardware Manager > Open Target > Auto Connect > Program Device* in the GUI). The FPGA forgets its design at power-off.

**Step 1: echo test** (proves the USB link, COM port, clock and UART pins before the MAC is involved).
LED 15 blinks once the bitstream is loaded; LED 14 toggles for every byte received; LEDs 7..0 show the last byte.

```bash
python python/echo_test.py --list            # find the COM port, e.g. COM5 or /dev/ttyUSB1
python python/echo_test.py --port COM5       # expect: ECHO TEST RESULT: 3 / 3 checks passed
```

**Step 2: the full design**

```bash
vivado -mode batch -source scripts/program.tcl -tclargs bitstreams/mac_uart_vga_top.bit
python python/mac_host.py --port COM5 --selftest     # expect 14 / 14 (3 robustness checks run only on the model)
python python/mac_host.py --port COM5                # interactive demo
```

After power-up the 7-segment display shows `00000000`. Connect a VGA cable to see the command history.

---

## 9. Host program reference (`mac_host.py`)

```text
python python/mac_host.py --mock                       simulated FPGA, interactive
python python/mac_host.py --mock --selftest            simulated FPGA, automatic tests
python python/mac_host.py --port COM5                  real board, interactive
python python/mac_host.py --port COM5 --selftest       real board, automatic tests
python python/mac_host.py --cosim-gen FILE [N]         write N commands for tb_cosim
python python/mac_host.py --cosim-check CMDS REPLIES   compare RTL replies with the model
```

Interactive commands (A and B are integers from -32768 to 32767; hex such as `0x7FFF` also works):

| Command | Meaning |
|---|---|
| `mul A B` | multiply only (accumulator unchanged) |
| `mac A B` | multiply and add to the accumulator |
| `acc` | read the current product and accumulator |
| `clear` | accumulator = 0 |
| `dot [x1,x2,..] [y1,y2,..]` | dot product, shows every step |
| `fir h=[..] x=[..]` | FIR filter; fractional coefficients are converted to Q15 automatically |
| `firdemo [low\|high\|band]` | noisy sine wave filtered on the FPGA, saves `firdemo_<kind>.png` |
| `stress N` | N random commands checked against the model |
| `sync` | re-read the FPGA state (use after pressing the board's reset button) |
| `status`, `help`, `exit` | |

Every reply is compared with a software golden model and printed as `PASS` or `FAIL`. For each command the program also prints
what the board's 7-segment display and LEDs **should** show, so you can compare it with the real board.

Example:

```
MAC> mac -32768 -32768
   Product     = 1073741824
   Accumulator = 3221225472     (2147483648 + 1073741824)
   Expected    = 3221225472     PASS
   Board shows : C0000000   LEDs ALL ON (value exceeds 32 bits)
```

---

## 10. VGA screen

640 x 480 at 60 Hz (the 25 MHz pixel rate is made with a clock enable from the 100 MHz clock, so there is only one clock domain),
80 x 30 character cells of 8 x 16 pixels, 12-bit colour. The static text and the font are generated by Python:

```bash
python tools/vga_layout.py rtl/vga        # rewrites rtl/vga/font_rom.v and rtl/vga/char_ram.v
```

Check the screen without a monitor: simulate `tb_vga_frame` (it behaves like a monitor, checks the sync timing and saves
`frame.ppm`), then read the text back from the pixels and compare it with what the screen should show:

```bash
make vga-frames
# or by hand, after simulating tb_vga_frame:
python tools/ppm_to_png.py frame.ppm vga_frame.png
python tools/check_frame.py frame.ppm vga_frame.png 0       # 0, 1 or 2 = scenario
# CHARACTERS : 2400 of 2400 cells match the expected screen
```

![Rejected packet scenario](docs/images/vga_screen_rejected_packet.png)

---

## 11. Presentation testbench for demos

`tb/tb_showcase.v` is one self-checking testbench designed to be shown in the Vivado waveform and the Tcl console.
It has six sections: simple cases, extreme cases (all 36 pairs of {-32768, -32767, -1, 0, 1, 32767}), accumulator growth and the
40-bit wrap, controller behaviour (ignored packet, unknown command, reset in mid-operation), pipeline streaming
(one operand pair per clock, latency 3), and 500 random commands. A sample of its console output is in
[`docs/showcase_console_output.txt`](docs/showcase_console_output.txt).

In Vivado: add the three RTL files from the table in section 6.1, set `tb_showcase` as the simulation top, run the simulation, then in the Tcl console:

```tcl
source "C:/path/to/repo/scripts/showcase_wave.tcl"
run all
```

and click *Zoom Fit*. The `section_name` and `test_name` rows show in ASCII what is being tested at every moment.
If a negative number appears as a large value, right-click the signal and choose *Radix > Signed Decimal*.

---

## 12. Verification summary

| Level | Test | Result |
|---|---|---|
| Unit | UART receiver, transmitter, echo, packet assembler, result sender, display, binary-to-decimal | 6 + 37 + 28 + 14 + 134 + 31 + 312 checks, 0 failed |
| Core | `tb_mac_stress`: every A value against 6 special B values, every B value against 6 special A values, 200,000 random pairs, accumulator overflow | **1,974,143 checks**, 0 failed |
| Integration | `tb_mac_ctrl`: controller with the real MAC | 2,025 checks, 0 failed |
| System | `tb_mac_uart_top`: UART in, MAC, UART out, display pins, resync, timeout, reset | 200 checks, 0 failed |
| Presentation | `tb_showcase` | 1,278 checks, 0 failed |
| VGA | timing checked at the pins; screen text read back from the pixels | 1,951 / 1,967 / 2,019 timing checks and 3 x 2,400 cells, 0 failed |
| Software model | RTL against the Python model (`make cosim`) | 40 / 40 replies identical |
| Python | self-test on the model | 17 / 17 checks, 1,649 replies matched |
| Mutation | deliberately broken designs (wrong latency, wrong Booth case, missing sign extension, missing packet gate, ...) | every one caught |

Nearly all of the 1.97 million checks come from the one stress test; without it the testbenches contain about 2,500 checks.
The design was also run on a Nexys A7-100T: echo test, full design with the Python host, and the VGA history screen.

---

## 13. Design notes

- **One operation at a time through the UART.** `mac_ctrl` loads A and B into registers, holds `mac_en` high for three clocks
  (one per pipeline stage), pulses `accum_en` for exactly one clock when the product is valid, and then starts the reply.
  A packet that arrives while a command or a reply is in progress is ignored.
- **Streaming.** Without the controller, the pipeline accepts a new operand pair every clock. `tb_showcase` (section 5) and
  `tb_mac_stress` drive it that way and raise `accum_en` three clocks after each input, aligned with the multiplier latency.
- **Accumulator range.** The 40-bit accumulator has 8 guard bits, so 511 products of the largest size (2^30) fit safely;
  the 512th wraps to the minimum value (there is no saturation and no overflow flag).
  The LEDs only signal that the displayed value does not fit in 32 bits; the accumulator itself is still correct.
- **Display and negative numbers.** The 7-segment display shows two's complement hex (-10 is `FFFFFFF6`); the host program and
  the VGA screen show signed decimal.
- **Packet protection.** Bytes before the `AA` header are ignored, an unknown command is dropped without a reply, and a packet
  that stalls part-way is abandoned after 50 ms.
- **Reset.** The board's `CPU_RESET` button is synchronised to the clock; the design also resets itself at power-up.

---

## 14. Known limitations

- Commands are request and reply, one at a time; the serial link (about 1.3 ms per command at 115200 baud) limits the demo
  speed, not the MAC. The 1-MAC-per-clock throughput is shown in simulation.
- The accumulator wraps silently after 512 maximum-size products.
- The paper's timing numbers cover register-to-register paths in the constrained clock domain; the core constraints contain no
  input or output delays. In the board designs the slow board I/O is marked as false paths.
- Power figures are Vivado vectorless estimates (confidence *Medium*), not measurements.
- The VGA output is 640 x 480 at 59.5 Hz and needs a VGA input or an active VGA-to-HDMI adapter.

---

## 15. Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `Cannot open COM5` | Wrong port number (`python python/echo_test.py --list`) or another program is using it. |
| No COM port appears | Charge-only USB cable, board off, or missing FTDI driver. |
| `no reply from the FPGA` | Wrong bitstream loaded, wrong port, or the board needs a `CPU_RESET` press. |
| `FAIL` right after pressing `CPU_RESET` | The program's model is out of date: type `sync`. |
| Echo test fails, LED 15 does not blink | Bitstream not loaded, or `uart_echo_top.bit` was not the file programmed. |
| Black VGA screen | Check the monitor's input selection, the cable, and that `mac_uart_vga_top.bit` is loaded. |
| Slow commands on Windows (about 17 ms each) | Device Manager > Ports > the COM port > Properties > Port Settings > Advanced > Latency Timer = 1 ms. |
| Vivado simulates the wrong module | The log's snapshot name must start with `tb_`; set the testbench as top and run again. |
| `X` values at the start of a simulation | Simulator artifact: the Booth logic is not evaluated until an input changes. Start with a non-zero operand. |
| `source showcase_wave.tcl` fails | Use forward slashes and quotes in the path. |

---

## 16. Authors, license, citation

**Authors:** `<names of the team members>` , `<department, college>` , guide: `<name>`

**License:** `<choose one, for example MIT, and add a LICENSE file>`

**Citation:**

```
<authors>, "16-bit High-Speed Pipelined MAC Architecture with Power Optimization", <year>.
```
