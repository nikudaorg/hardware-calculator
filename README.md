# Hardware Calculator

Firmware and PCB files for an RP2350B calculator with an LT7683 display controller and a 320×240 panel.

Install the Raspberry Pi Pico SDK and ARM toolchain, then build:

```sh
cmake -S fw/bridge -B fw/bridge/build -DPICO_SDK_PATH=/path/to/pico-sdk
cmake --build fw/bridge/build
```

Host tools use Python and `pyserial`; `tools/cam.py` takes its camera URL from `DROIDCAM_URL`.
Vendor manuals and toolchain binaries are not bundled.

## Board bring-up

RP2350B + LT7683 graphics controller + 3.5" 320x240 ST7272A RGB panel (LMT035QV015U).

#### Layout
- `fw/bridge/`   pico-sdk C firmware: USB CDC command protocol for LT7683 (16-bit 8080 bus), I2C, GPIO, key matrix. Crash/watchdog -> BOOTSEL fallback. Build: `cd fw/bridge/build && ninja` (needs `PICO_SDK_PATH=tools/pico-sdk`, toolchain in `tools/arm-gnu-toolchain-*/bin`).
- `fw/bridge/build/bridge.uf2` is the generated firmware. Reflash: `picotool reboot -f -u && picotool load -x fw/bridge/build/bridge.uf2`.
- `tools/bridge.py` host library (register access, fills, lines, rounded rects, circles, text with internal 8x16/12x24/16x32 fonts).
- `tools/lt_init.py` full LT7683 + panel bring-up (PLL, SDRAM, timing, backlight). `tools/ui_demo.py` example calculator UI. `tools/cam.py` DroidCam frame grab.
- `hw/epro/netlist.txt` is the pad-to-net table extracted from the EasyEDA PCB. Obtain the LT7683, RP2350, and panel datasheets separately.

### Pin map (RP2350B GPIO)
DB15..DB0 = GPIO7..22 (reversed), WAIT#=23, A0=24, WR#=25, RD#=26, CS#=27, RST#=28, MODE(PSM2)=29 (0 = 8080), INT#=6,
I2C1 SDA=30 SCL=31 (SC09B touch at 0x40, TOUCH_INT=33), keys rows 40,34,36,37,35,38,32 cols 39,42,43,44,45,46,
charger EN1=2 EN2=4 CE#=5 CHG#=1 PGOOD#=3, TPS63020 PG=47 PS/SYNC=41, second flash CS=GPIO0.

### LT7683 settings that work
12 MHz crystal. PCLK PLL N=12 R=6 OD=4 -> 6.00 MHz (60 Hz frame, verified via VSYNC interrupt counting); MCLK/CCLK N=100 R=6 OD=2 -> 100 MHz.
Panel timing: HBP 43, HFP 8, HPW 8, VBP 12, VFP 8, VPW 4; 24-bit TFT output, HS/VS low active, DE high, data latched on PCLK falling (REG12 bit7=1).
Backlight: PWM0 pin as GPIO-C7 output high; PWM1 drives the dimming network (timer1 duty 0 = full brightness).

### Touch (SC09B, I2C1 addr 0x40)
- Electrode headers: CIN0..CIN8 -> PAD0..PAD8 via 3k resistors; board order left->right PAD2 PAD1 PAD0 PAD8 PAD7 PAD6 PAD5, plus PAD3 (upper) / PAD4 (lower) at the left edge. INT (GPIO33) is open-drain, low while any key is active.
- Protocol: write 1 byte register pointer (STOP), then read. 08h D4..D0 = CH0..CH4, 09h D7..D4 = CH5..CH8 (1 = touched); 0Ah/0Bh = rolling sample: CS[3:0] channel (4..12 = CIN0..8) + 12-bit value.
- Gotcha: the pointer is sticky across MCU resets (only power-up resets it to 08h); repeated-start reads are not supported; reads past 0Bh return FF, which looks like "all keys touched".
- Firmware starts the touch status screen at boot (`touchui 0/1` toggles it, `touch` prints one sample). Serial prints `TOUCH mask=... ` on every change.
- Display is mounted rotated 180 deg relative to the key side: init uses VDIR+HDIR (REG12 bits 3:4) so the image is upright with keys at the bottom (`lcdinit 0` for the other way).

### Key matrix (from PCB)
Rows BTN_ROW1..7 = GPIO 40,34,36,37,35,38,32 (direct on switch); columns BTN_COLUMN1..6 = GPIO 39,42,43,44,45,46 (via 1N4148WS per key; rows 2-7 cols 1-4 go through 0 R links).
Diode polarity is not in the export, so `app.c` scans both directions and ORs them; `kscan` prints both raw masks.
```
r0: a(0,0) b(0,1) c(0,2) d(0,3) AC-icon(0,4) menu(0,5)
r1: TYPE(1,0) store(1,1) log(1,2) ln(1,3) =(1,4) pi(1,5)
r2: shift(2,0) sin(2,1) cos(2,2) tan(2,3) sqrt(2,4) x2(2,5)
r3: 7(3,0) arrow-left(3,1) 8(3,2) 9(3,3) arrow-right(3,4) <-(3,5)
r4: 4(4,0) 5(4,1) 6(4,2) x(4,3) /(4,4) enter(4,5)
r5: 1(5,0) 2(5,1) 3(5,2) +(5,3) -(5,4)
r6: 0(6,0) .(6,1) x10^x(6,2) ((6,3) )(6,4)
```

### Calculator prototype (fw/bridge/app.c, engine calc.c)
Single-frame computation tape. Elements: Calculation, Error/true-false, SolvedEquation, UnsolvedEquation, System. Newest at the bottom, up/down (key or touch pads P3/P4) scroll; HOME soft key returns.
- Input: expression + `=`/enter. `=` inserts "=" when the entry contains a variable letter (stored or not) and no "=" yet, i.e. it starts an equation; `=` again or enter evaluates ("expr=" is a plain evaluation). Entries without variables evaluate on the first `=`. A statement whose variables are all stored is checked (true/false) and a false result names the stored value.
- Equations: solved numerically (Newton, up to 3 unknowns, several starts, roots sorted by distance from 0). One equation with several unknowns -> `x = ?` and soft key SYSTEM; in system mode further equations accumulate and solve automatically; STO stores the first solution into the variables; EXIT SYS / `<-` on empty input leaves.
- Variables: 26 case-insensitive letters plus tau/theta, `e` and `i` reserved. Typing a stored variable shows a notice in the top bar and soft key FREE clears it. STO after a calculation waits for a letter (or `=` for M). Shift+STO (or Tools 5) opens the MEMORY view: Ans and every stored variable with its value; arrows or touch pads P3/P4 select, soft keys FREE / COPY (value to clipboard) / USE (insert the letter into the entry) / BACK, STO overwrites the selected variable with the last result.
- Clipboard: shift+log = COPY (the entry line if not empty, otherwise the input of the element in view), shift+ln = PASTE at the cursor. `y = f(x)` (a free letter on one side, an expression in x on the other) becomes a graphable function element.
- Result forms (FORM soft key): decimal, fraction, mixed, sci. Trash bin (BIN) keeps the last 6 cleared inputs, digits restore. Menu (key or soft key): angle, bin, clear tape, free vars, Programs/TVM/Graph/Settings stubs with a "not implemented yet" overlay.
- Keys: shift = one-shot secondary (asin/acos/atan, root(, ^, e, M, [ ] ,), TYPE = alpha lock (lowercase: a b c d on the soft keys, e..j on store/log/ln/sin/cos/tan, m n o on 7 8 9, p q r on 4 5 6, s t on x /, u v w on 1 2 3, x y on + -, z on 0; none on <- and enter), arrow keys under the strip move the cursor one step (shift+arrow scrolls the tape), the rightmost touch pad P5 is x t theta (cycles by press count), touch pads P3/P4 scroll the tape, the slider pads P2..P6 move the cursor relatively while sliding (1 char per pad step), tap an end pad for one step, hold it to repeat.
- Row 0 right side: hammer key = Tools (angle, bin, free variables, clear tape, variables list), three-dots key = Menu (Programs/TVM/Graph/Settings stubs, Tools, About). Clear entry = CLR soft key or long-press <- (650 ms); cleared entries go to the bin.
- Soft-key labels are drawn in six slots aligned with the physical row: a b c d labels, then hammer and dots icons (coral when that mode is open).
- Math rendering (`pretty.c`): sqrt( ) -> radical with vinculum, root(n,x) -> n-th root, ^ and squared -> raised superscripts, 2E3 -> 2x10^3, pi/tau/theta drawn as vector glyphs (bytes 0xF0/0xF4/0xE8 in the expression string), `/` (the divide key inserts `/`) -> tall fraction: the numerator is the operand before the slash (number, letter, call, bracket group, with exponents), the denominator the operand after it; brackets around either part are hidden; an empty denominator shows a box while typing. Fraction result forms use the same layout. Lines have an ascent and a descent (`pretty_last_descent`). Cursor positions map back into the linear text; long inputs scroll horizontally to keep the cursor visible.
- Flicker-free drawing: every key/touch/timer handler is bracketed by `gfx_begin()`/`gfx_end()` (main.c). Begin copies the visible frame into a back buffer at SDRAM 0x40000 with a BTE memory copy and points the canvas there; end flips the main-image start address (REG 20h) to it, so only complete frames are shown. `dbuf 0` on the serial shell disables it.
- Colours follow the housing: charcoal background, coral accents / primary soft key, light-grey secondary soft keys.
- Serial debug: `key r c` injects, `expr`, `tape` dumps elements and variables, `gdump` graph state, `kscan` raw matrix, `touch`, `dbuf 0/1`.

### Graph mode (fw/bridge/graph.c)
Entered with soft key GRAPH on the last element (function of x, solved/unsolved equation, or a system) or Menu 3 (keeps the previous curves). Up to 4 curves: `y = f(x)` (an expression in x with no `=` becomes a "function of x" element) and implicit `lhs = rhs` in x and one more variable (marching squares, 5 px cells). Equation graphs plot both sides as functions and mark the solutions; systems plot each equation implicitly and mark the joint solution.
- Plot area y 22..212 with a "nice" grid and axis labels; standard window x -10..10, y -6..6 (reset every time a graph is opened from an element).
- Soft keys: a ZM IN, b ZM OUT, c TRACE (then CURVE cycles curves), d FEAT (zeros, extrema, y-intercepts, intersections, solutions; arrows or NEXT select, enter jumps trace to it); DONE leaves a sub-mode. The status bar shows "<- exit"; the Menu key also leaves (Menu 3 shows how many curves are kept). Arrows pan (shift = half screen), in trace they step 1 px (shift = 10 px). Trace shows x, y and the numerical dy/dx.
- Tools (hammer): 1 window (four prompts xmin/xmax/ymin/ymax typed in the input line), 2 standard window, 3 fit y, 4 add curve (typed expression; `lhs=rhs` -> implicit), 5 integral (trace to a, enter, trace to b, enter; Simpson), 6 clear, 7 exit. `<-` exits graph (first press clears a shown integral); Menu key opens the menu.
- Touch: P3/P4 pan y, slider pans x (or moves the trace point), rightmost pad is x t theta while typing.
- Serial debug: `gdump` prints curves, window, sub-mode, features and marks.
- Not implemented yet from the feature list: TVM, matrices, complex numbers, distributions, statistics/regression, tests, spreadsheet/recursion, phase portraits, numerical derivative/integral outside graph mode.
