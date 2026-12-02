# max5k9k

Fuse-map decompiler for Altera MAX 5000 and MAX 9000 by DARKSOFT. Program: `max5k9kdump`, version 0.90.
MAX 5000: EPM5016, EPM5032, EPM5064, EPM5128, EPM5128A, EPM5130 and EPM5192 in all 23 packages.
MAX 9000: EPM9320 in the LC84, RC208, GC280 and BC356 packages and EPM9320A in LC84, RC208 and BC356.
Built for arcade PCB preservation. Use at your own risk.

Input: the programming file of a MAX 5000 or MAX 9000 part (.pof as MAX+PLUS II writes it; .jed
for EPM5016 and EPM5032). Output: an AHDL design (.tdf) and its assignment file (.acf) that MAX+PLUS II
compiles back into the same part, every signal on its original pin and every logic cell in its
original place (for MAX 9000 also an assignment file with the pins only); a text report; a Verilog
model. A JEDEC file of EPM5016 or EPM5032 can be converted to a POF and back.

## Supported parts and how they were verified

Every design counted below was compiled with the vendor's compiler, decoded by this program from
the programming file alone, and judged as follows. "Verdict" is the outcome of: decode the vendor's programming file, emit the design, compile it
again with MAX+PLUS II 9.3, then (1) compare the fuses, (2) prove the emitted design equal to
the logic in the compiler's report of the original, with a formal equivalence check at every
pin, output enables included, and (3) run the vendor Simulator on both compiles with the same
10000+ step vectors and compare every pin on every step. BIT-EXACT: the recompile gives the
same fuses. EQUIVALENT: (2) and (3) both pass. EQUIVALENT-RACE: (2) passes, the design has a
timing race that the report names, and the two compiles simulated again with vectors that never
ask a register or latch to decide by delay give the same value on every pin and step; an
unknown value (X) is accepted there only when it is on the same pins at the same steps in both
compiles and every one goes back to a latch that the vendor's simulation of the original compile
shows unknown since power-up (a latch not yet opened). Nothing else counts as a pass.

| device | package | file | designs judged | bit-exact | equivalent | equivalent-race | failed |
|---|---|---|---|---|---|---|---|
| EPM5016 | D | POF, JEDEC | 10 | 8 | 2 | 0 | 0 |
| EPM5016 | L | POF, JEDEC | 254 | 198 | 56 | 0 | 0 |
| EPM5016 | P | POF, JEDEC | 10 | 8 | 2 | 0 | 0 |
| EPM5016 | S | POF, JEDEC | 10 | 8 | 2 | 0 | 0 |
| EPM5032 | D | POF, JEDEC | 10 | 5 | 5 | 0 | 0 |
| EPM5032 | J | POF, JEDEC | 10 | 5 | 5 | 0 | 0 |
| EPM5032 | L | POF, JEDEC | 273 | 154 | 119 | 0 | 0 |
| EPM5032 | P | POF, JEDEC | 10 | 5 | 5 | 0 | 0 |
| EPM5032 | S | POF, JEDEC | 10 | 5 | 5 | 0 | 0 |
| EPM5064 | J | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5064 | L | POF | 150 | 31 | 119 | 0 | 0 |
| EPM5128 | G | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5128 | J | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5128 | L | POF | 158 | 30 | 128 | 0 | 0 |
| EPM5128A | L | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5130 | G | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5130 | J | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5130 | L | POF | 36 | 5 | 30 | 1 | 0 |
| EPM5130 | Q | POF | 104 | 14 | 89 | 1 | 0 |
| EPM5130 | W | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5192 | G | POF | 12 | 0 | 12 | 0 | 0 |
| EPM5192 | J | POF | 32 | 3 | 29 | 0 | 0 |
| EPM5192 | L | POF | 100 | 14 | 86 | 0 | 0 |

MAX 9000 (EPM9320). Each package was cleared on its own: 52 new designs, then 52 more that had
been held out and never looked at before; every one of the 104 must pass.

| device | package | file | status | designs passed | bit-exact | equivalent | equivalent-race | equivalent-pins | equivalent-vendor | failed or refused | excluded |
|---|---|---|---|---|---|---|---|---|---|---|---|
| EPM9320 | LC84 | POF | supported | 104 | 0 | 100 | 4 | 0 | 0 | 0 | 3 |
| EPM9320A | LC84 | POF | supported | 104 | 0 | 102 | 2 | 0 | 0 | 0 | 5 |
| EPM9320 | RC208 | POF | supported | 104 | 1 | 101 | 1 | 1 | 0 | 0 | 2 |
| EPM9320A | RC208 | POF | supported | 104 | 0 | 102 | 1 | 0 | 1 | 0 | 1 |
| EPM9320 | GC280 | POF | supported | 104 | 1 | 102 | 1 | 0 | 0 | 0 | 4 |
| EPM9320 | BC356 | POF | supported | 104 | 1 | 100 | 2 | 1 | 0 | 0 | 0 |
| EPM9320A | BC356 | POF | supported | 104 | 0 | 102 | 2 | 0 | 0 | 0 | 3 |

EPM9320 RC208 and EPM9320A BC356 did not pass on their earlier sets (RC208 three times, EPM9320A
BC356 once): each time a design showed a fault of the decoder or of the check, the fault was fixed
and the package was held back, because a package is not released on a set in which the decoder had
to be changed. The rows above are their last sets, made of new designs after the last change:
all 104 pass.

EQUIVALENT-PINS: the compiler could not fit the decoded design again with every logic cell in
its original place (a routing limit of the part), so the design was compiled with its pins only
and judged in the same way. EXCLUDED: a design the vendor's own simulation cannot decide, so
that there is nothing to compare; it is neither a pass nor a failure and was replaced by another
design. Three kinds: clear and preset of one register active together from power-up; a
simulation that does not end in that state; an input that can never change without a timing
race; a register that clears itself and whose output reaches a clock, a latch enable, a clear,
a preset or an output enable (what the device does then depends on the width of a pulse that
no simulation fixes). The decoder decodes such files all the same and its report carries the
warning.

EQUIVALENT-VENDOR: the formal check is equal, but when the compiler compiles the decoded text it
drops a product term that is redundant, and the vendor Simulator then shows an unknown value
where the original shows 0 or 1. Counted as a pass only when all of this is shown for the
design: the dropped term is proven redundant; every unknown of the recompile goes back to the
cell of that term; and wherever neither simulation shows an unknown the two are identical.

Read the WARNING lines of the report (they are also comments in the design text) before
trusting a decoded MAX 9000 design in these cases:
- timing races: a register or latch whose result depends on which of two signals arrives first.
  The decoded design is the same logic, but a recompile may behave differently on a board;
- a register that clears itself (its clear is active whenever its own output is 1, directly or
  through a logic cell): it shows 1 only for the length of a delay. The check treats such a
  register as 0, as the compiler does, so a difference that exists only during that pulse is
  not seen by it;
- clear and preset of one register that can be active together: the design does not define the
  value, the device decides;
- a preset that is always active (prn = GND) beside a clear: what the device does while that
  clear is active is not known.

Notes on the table:
- The designs are random and directed test designs compiled here with MAX+PLUS II 9.3, not
  designs read from boards. Every package listed was judged with its own compiles. The packages
  of one device share the fuse map and differ only in the pin table.
- EPM5128A uses the EPM5128 fuse map: 12 designs compiled for both gave identical fuses.
- MAX+PLUS II writes no JEDEC file for EPM5064 and larger, so only the POF is read for them.
- Speed grades and temperature grades of a listed device and package are accepted; they do not
  change the fuses.
- A latch whose enable is the global clock pin is decoded on every part (it is open while the
  pin is high); the compiler itself refuses the other polarity. Designs with such a latch in the
  table above: EPM5064 35, EPM5128 35, EPM5192 40.
- An output of the decoded design may be a pin the original design did not use: the compiler
  leaves the pin of a buried logic cell driven by that cell, and the fuses are those of an output.
- MAX 5000: a pin whose output is never enabled and that nothing reads is kept in the decoded design,
  as `pin = TRI(cell, GND)` when its cell holds logic and as an input that nothing reads when it holds
  none (the compiler keeps such an input three-stated). An unused pin is not the same thing: the device
  drives an unused I/O pin from its unused cell. No design of the verdict table above had such a pin; it
  was judged on 72 designs made for it, on all 23 packages: all bit-exact.
- MAX 9000: a pin written as `TRI(GND, GND)` in the decoded design is a pin the device never drives
  and nothing reads. It is kept in the text because an unused pin is not the same thing: the
  device drives an unused I/O pin.
- The two families write a pin that nothing drives and nothing reads in two forms: MAX 5000 as an
  input that nothing reads (`INPUT`), MAX 9000 as `TRI(GND, GND)`. Each form is the one that compiles
  back to the same fuses in its own family and was judged there; they are not interchangeable.
- Clear and preset of one register: where a design allows both to be active at the same time,
  the report says so (WARNING) and the design text and the Verilog model carry a comment at that
  register. The decoder still decodes it; the search is exact, on every register. Such designs
  are part of the table above and were judged like the others.

## Not supported (refused by name)

| part | reason |
|---|---|
| EPM5192A | not known to MAX+PLUS II 9.3 |
| EPM9400, EPM9480, EPM9560, EPM9560A | could not be compiled here; nothing is known beyond the device tables |

## Fuses that never change

Some fuses were the same in every file the compiler wrote, whatever the design or the option
(EPM5016 / EPM5032: twenty fuses per logic cell and the byte after the fuses in the POF; the
four clock-mode fuses always agree with each other; larger parts: the bits of each POF cell
outside its mask, and the clock-mode row of each LAB is all 0 or all 1). Their meaning is not
known. The decoder does not guess: a file in which any of them differs is refused by name
(CONSTANT_CELL_FUSE, CONSTANT_EXTRA_BYTE, CLOCK_MODE_FUSES_DISAGREE, POF_MATRIX_BITS,
CLOCK_MODE_ROW_UNSEEN), the message lists the fuses, and nothing is written. The same holds for
any fuse pattern MAX+PLUS II was never seen to write.

## Commands

```
max5k9kdump decode <file> [-d DEVICE] [-o FILE]      text report: device, pins, equations
max5k9kdump emit   <file> [-d DEVICE] [-n NAME] -o DIR
                                                     DIR/NAME.tdf, NAME.acf for MAX+PLUS II
                                                     (MAX 9000 also NAME_pins.acf: pins only),
                                                     NAME.v (Verilog model), REPORT.txt
max5k9kdump dump   <file> [-d DEVICE] [-o FILE]      fuses, logic cell by logic cell
max5k9kdump diff   <file A> <file B> [-o FILE]       fuse differences between two files
max5k9kdump convert <file> -o OUT.{jed|pof} [-d DEVICE]
                                                     the same fuses as a .jed or a .pof
                                                     (EPM5016 and EPM5032 only)
max5k9kdump devices                                  device names accepted
max5k9kdump selftest [--fail]                        built-in check on embedded test files
max5k9kdump --version

Exit codes: 0 done, 3 refused by name (the reason is printed), 2 usage, 1 error.
```

A POF names its device; a JEDEC file may need `-d` with the full part name (for example
`-d EPM5032LC-25`). The package decides the pin numbers.

## The Verilog model

One module, the pins as ports (pN = pin N), without delays. It is an aid for simulation, not the
basis of the verdicts above.

Checked against the vendor Simulator. MAX 5000, 160 of the test designs: 145 give the same value
on every pin and step, 15 differ. MAX 9000 (EPM9320, 161 test designs): 124 the same, 37 differ.
Every one of the 52 that differ was simulated again, same compile, on input vectors that never
ask a cell to decide by delay, and on those the model and the vendor Simulator agree on every
pin and step: the differences are differences of timing, none is left unexplained. "Deciding by
delay" means: one input moves a register's clock and, in the same instant, its data, clear or
preset (or a latch's enable and its data); two inputs of a clock, clear, preset or of a latch
built from logic change together; one input reaches such a function through two paths and can
give it a short pulse; a register is set by its clock and cleared a delay later. The real device
and the vendor's timing simulation then decide by their delays, a model without delays cannot.
The report names the registers of the first kind (WARNING: timing races); the other kinds are
not searched. The model takes the data present just before the clock edge; a clock pulse of no
width is not an edge; a cell that would change without end within one instant shows x.

A quirk of the vendor Simulator (MAX 9000, seen on one design): a toggle register whose toggle
input is changed, on the very clock edge, by another register on the same clock toggles only if
that input is 1 before and after the edge. The model takes the value before the edge, as for
every register. The comparison of the model leaves such edges out; no verdict depends on this.

A register that clears itself (its clear is active whenever its own output is 1) shows 1 only
for the length of a delay; the report and the design text name such registers (WARNING). A
preset that is always active (prn = GND) beside a clear: what the device does while that clear
is active is not known; the vendor Simulator and the model show an unknown, the report warns.
One input pin that reaches a clock, clear, preset or latch by more than one path can give a
pulse; the report names the cells and pins by the structure of the design (WARNING: pulses
possible).

Clear and preset active together: the vendor Simulator shows an unknown value (X) on such a
register for as long as both are active, on MAX 5000 and on MAX 9000, for every kind of register
tried, also from power-up, and a clock edge in that state changes nothing; neither of the two
wins. The model gives x there too. When one of them is released the other decides (0 or 1);
when both are released in the same instant MAX 5000 stays unknown and MAX 9000 shows 0 (1 when
the clear is the global one). Unknown levels follow the vendor as well:

    clear active,   preset unknown    0
    preset active,  clear unknown     x
    clear unknown,  preset inactive   x, unless the register holds 0
    preset unknown, clear inactive    x, unless the register holds 1
    both unknown                      x
    clock edge, clear (preset) unknown: 0 (1) only if the register holds it and takes it again

A comparison of the model with the vendor Simulator that differed only for this reason, in a case
where the vendor's own behaviour could not be determined, would be listed on its own line as
DIFFERENT_ILL_DEFINED; no such case is left.

## Source and build

    src/decoder.c    the program (MAX 5000, commands, output writers)
    src/max9000.h    MAX 9000
    src/tables.h     device tables of MAX 5000
    src/tables9.h    routing switches and pin tables of EPM9320
    src/selftest.h   the designs embedded for `selftest`
    build.sh         the build

    ./build.sh
    build/max5k9kdump selftest

Needs a C99 compiler. C library only. With the mingw-w64 compiler present the Windows program
(`max5k9kdump.exe`, 64-bit) is built as well. `CHANGELOG.md` lists the versions.

## License

GPL-3.0-or-later. Copyright (C) DARKSOFT. See `LICENSE`.
