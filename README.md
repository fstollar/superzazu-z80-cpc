# Z80 emulator

## CPC timing fork

This fork adds a pluggable instruction-timing model (`z80_timing.h`) on
top of upstream's correctness-focused Z80 core. By default
(`z80_timing_generic`) behavior is bit-identical to stock
superzazu/z80. Call `z80_set_timing(&cpu, &z80_timing_cpc)` to switch to
Amstrad CPC's 1us-quantized bus timing instead of generic Z80 T-states
(every CPC instruction cost is a whole multiple of 1us -- the CPC's Gate
Array stretches each bus-touching M-cycle to the next 1us boundary; see
`docs/z80-cpc-timing.md` for the full table and its sourcing).

One scalar value (INT acknowledge in interrupt mode 0 -- see
`tools/gen_timing_cpc.py`'s `CPC_US` dict) applies on the timing-table
source only: on the WAIT-sampled-slots source an IM 0 acknowledge costs
its sampled span, like NMI, IM 1 and IM 2. Its cost genuinely depends on
the instruction the interrupting device puts on the bus, so it falls back
to the generic-Z80 value, clearly tagged `UNRESOLVED` in
`z80_timing_cpc.c`.
Every other timing value, including the instructions that used to be
ambiguous between two conflicting published sources, and the interrupt-
acknowledge figures for NMI/IM1/IM2 (corrected against cpctech's own
published numbers via a CPCEC cross-check), is now independently
confirmed (see
`docs/z80-cpc-timing.md`'s resolution notes).

This fork routes every IN and OUT through one `io_request` callback that receives the bus cycle record: the low line bits say which (the WR bit separates read from write), the record carries the real 16-bit port address (computed correctly for both the `IN r,(C)`/`OUT (C),r` and `IN A,(n)`/`OUT (n),A` forms) and, for a write, the byte driven; an IO read's return value is the byte read. CPC I/O device decoding needs the high byte too, which the record's address carries.

The fork also adds an `im0_bus(z80*, pc, z80_im0_cycle_t)` callback that supplies the bytes an IM 0 instruction reads after its first: `Z80_IM0_INTA` for each further opcode byte (after a CB/ED/DD/FD prefix) and `Z80_IM0_READ` for operand bytes. PC is frozen at its pre-interrupt value for the whole IM 0 instruction. With `im0_bus` left `NULL`, an INTA cycle reads 0xFF and a READ is a plain memory read at the frozen PC.

Every prefix byte is its own step: a `z80_step()` that fetches CB/ED/DD/FD records that prefix in `pending_prefix`, blocks interrupts (`int_accept` NONE) and returns after 1 µs on the CPC table. The following step fetches the next byte and either takes a further prefix (dropping the earlier one) or runs the opcode and clears `pending_prefix`. DD/FD followed by CB records a combined DDCB/FDCB state whose step reads the displacement and opcode bytes and runs the indexed-bit operation. EI sets `int_accept` to NMI_ONLY so only a non-maskable interrupt is recognised at EI's own boundary; every other step starts with `int_accept` ALL. A host that writes `pc` for a CPU that may be mid-instruction must also reset `pending_prefix` to NONE and `int_accept` to ALL.

Regenerate `z80_timing_cpc.c` after editing `docs/z80-cpc-timing.md` or
`tools/gen_timing_cpc.py` with `python3 tools/gen_timing_cpc.py`, then
`python3 tools/verify_cpc_timing.py` before committing.

---

A complete z80 emulator written in C99 under the MIT license. The emulator currently passes both zexdoc and zexall Z80 instruction exerciser tests. See `z80_tests.c` for example usage. Note that cycles are counted at instruction level.

You can run the tests by running `make && ./z80_tests`, which outputs:

```
*** TEST: roms/prelim.com
Preliminary tests complete
*** 899 instructions executed on 8721 cycles (expected=8721, diff=0)

*** TEST: roms/zexdoc.cim
Z80doc instruction exerciser
<adc,sbc> hl,<bc,de,hl,sp>....  OK
add hl,<bc,de,hl,sp>..........  OK
add ix,<bc,de,ix,sp>..........  OK
add iy,<bc,de,iy,sp>..........  OK
aluop a,nn....................  OK
aluop a,<b,c,d,e,h,l,(hl),a>..  OK
aluop a,<ixh,ixl,iyh,iyl>.....  OK
aluop a,(<ix,iy>+1)...........  OK
bit n,(<ix,iy>+1).............  OK
bit n,<b,c,d,e,h,l,(hl),a>....  OK
cpd<r>........................  OK
cpi<r>........................  OK
<daa,cpl,scf,ccf>.............  OK
<inc,dec> a...................  OK
<inc,dec> b...................  OK
<inc,dec> bc..................  OK
<inc,dec> c...................  OK
<inc,dec> d...................  OK
<inc,dec> de..................  OK
<inc,dec> e...................  OK
<inc,dec> h...................  OK
<inc,dec> hl..................  OK
<inc,dec> ix..................  OK
<inc,dec> iy..................  OK
<inc,dec> l...................  OK
<inc,dec> (hl)................  OK
<inc,dec> sp..................  OK
<inc,dec> (<ix,iy>+1).........  OK
<inc,dec> ixh.................  OK
<inc,dec> ixl.................  OK
<inc,dec> iyh.................  OK
<inc,dec> iyl.................  OK
ld <bc,de>,(nnnn).............  OK
ld hl,(nnnn)..................  OK
ld sp,(nnnn)..................  OK
ld <ix,iy>,(nnnn).............  OK
ld (nnnn),<bc,de>.............  OK
ld (nnnn),hl..................  OK
ld (nnnn),sp..................  OK
ld (nnnn),<ix,iy>.............  OK
ld <bc,de,hl,sp>,nnnn.........  OK
ld <ix,iy>,nnnn...............  OK
ld a,<(bc),(de)>..............  OK
ld <b,c,d,e,h,l,(hl),a>,nn....  OK
ld (<ix,iy>+1),nn.............  OK
ld <b,c,d,e>,(<ix,iy>+1)......  OK
ld <h,l>,(<ix,iy>+1)..........  OK
ld a,(<ix,iy>+1)..............  OK
ld <ixh,ixl,iyh,iyl>,nn.......  OK
ld <bcdehla>,<bcdehla>........  OK
ld <bcdexya>,<bcdexya>........  OK
ld a,(nnnn) / ld (nnnn),a.....  OK
ldd<r> (1)....................  OK
ldd<r> (2)....................  OK
ldi<r> (1)....................  OK
ldi<r> (2)....................  OK
neg...........................  OK
<rrd,rld>.....................  OK
<rlca,rrca,rla,rra>...........  OK
shf/rot (<ix,iy>+1)...........  OK
shf/rot <b,c,d,e,h,l,(hl),a>..  OK
<set,res> n,<bcdehl(hl)a>.....  OK
<set,res> n,(<ix,iy>+1).......  OK
ld (<ix,iy>+1),<b,c,d,e>......  OK
ld (<ix,iy>+1),<h,l>..........  OK
ld (<ix,iy>+1),a..............  OK
ld (<bc,de>),a................  OK
Tests complete
*** 5764169747 instructions executed on 46734978649 cycles (expected=46734978649, diff=0)

*** TEST: roms/zexall.cim
Z80all instruction exerciser
<adc,sbc> hl,<bc,de,hl,sp>....  OK
add hl,<bc,de,hl,sp>..........  OK
add ix,<bc,de,ix,sp>..........  OK
add iy,<bc,de,iy,sp>..........  OK
aluop a,nn....................  OK
aluop a,<b,c,d,e,h,l,(hl),a>..  OK
aluop a,<ixh,ixl,iyh,iyl>.....  OK
aluop a,(<ix,iy>+1)...........  OK
bit n,(<ix,iy>+1).............  OK
bit n,<b,c,d,e,h,l,(hl),a>....  OK
cpd<r>........................  OK
cpi<r>........................  OK
<daa,cpl,scf,ccf>.............  OK
<inc,dec> a...................  OK
<inc,dec> b...................  OK
<inc,dec> bc..................  OK
<inc,dec> c...................  OK
<inc,dec> d...................  OK
<inc,dec> de..................  OK
<inc,dec> e...................  OK
<inc,dec> h...................  OK
<inc,dec> hl..................  OK
<inc,dec> ix..................  OK
<inc,dec> iy..................  OK
<inc,dec> l...................  OK
<inc,dec> (hl)................  OK
<inc,dec> sp..................  OK
<inc,dec> (<ix,iy>+1).........  OK
<inc,dec> ixh.................  OK
<inc,dec> ixl.................  OK
<inc,dec> iyh.................  OK
<inc,dec> iyl.................  OK
ld <bc,de>,(nnnn).............  OK
ld hl,(nnnn)..................  OK
ld sp,(nnnn)..................  OK
ld <ix,iy>,(nnnn).............  OK
ld (nnnn),<bc,de>.............  OK
ld (nnnn),hl..................  OK
ld (nnnn),sp..................  OK
ld (nnnn),<ix,iy>.............  OK
ld <bc,de,hl,sp>,nnnn.........  OK
ld <ix,iy>,nnnn...............  OK
ld a,<(bc),(de)>..............  OK
ld <b,c,d,e,h,l,(hl),a>,nn....  OK
ld (<ix,iy>+1),nn.............  OK
ld <b,c,d,e>,(<ix,iy>+1)......  OK
ld <h,l>,(<ix,iy>+1)..........  OK
ld a,(<ix,iy>+1)..............  OK
ld <ixh,ixl,iyh,iyl>,nn.......  OK
ld <bcdehla>,<bcdehla>........  OK
ld <bcdexya>,<bcdexya>........  OK
ld a,(nnnn) / ld (nnnn),a.....  OK
ldd<r> (1)....................  OK
ldd<r> (2)....................  OK
ldi<r> (1)....................  OK
ldi<r> (2)....................  OK
neg...........................  OK
<rrd,rld>.....................  OK
<rlca,rrca,rla,rra>...........  OK
shf/rot (<ix,iy>+1)...........  OK
shf/rot <b,c,d,e,h,l,(hl),a>..  OK
<set,res> n,<bcdehl(hl)a>.....  OK
<set,res> n,(<ix,iy>+1).......  OK
ld (<ix,iy>+1),<b,c,d,e>......  OK
ld (<ix,iy>+1),<h,l>..........  OK
ld (<ix,iy>+1),a..............  OK
ld (<bc,de>),a................  OK
Tests complete
*** 5764169747 instructions executed on 46734978649 cycles (expected=46734978649, diff=0)

*** outi port test: OK
*** ini memptr test: OK
*** memptr test: OK
*** block x/y test: OK
*** ei delay test: OK
*** reti iff test: OK
*** stray prefix R test: OK
*** long prefix chain test: OK
*** im0 prefix chain test: OK
*** per-prefix step test: OK
*** q latch test: OK
*** cyc source test: OK
```

The full and split prefix chain tests are gone: every
prefix byte is now its own step (see the per-prefix step test above),
so there are no multi-prefix chunks left to run whole. Extra suites
not in the default run stay available by name: `pushorder`,
`im2order`, `hostcheck`, `hostequiv`, `strobe` and `ackcyc`.

A second test, `z80_tstate_test.c`, checks bus-cycle timing: for every
opcode it steps one instruction and compares the new T counter against
the charged cost, recording each bus callback's start time. It needs the
timed bus interface, so it is not part of `make all`; build it with
`make tstate_test` once the interface lands.

## Licensing

This project is under the MIT license; except the files in `roms` which are provided for convenience to test the z80 core implementation. These files authors' and licenses can be seen in the source files (.z80/.src files).

## Resources

- [Z80 CPU User Manual](http://z80.info/zip/z80cpu_um.pdf)
- [Z80 instruction set (+ timings)](http://map.grauw.nl/resources/z80instr.php)
- [Z80 timings](https://docs.google.com/spreadsheets/d/1eygwsPkhpBi6oLQI1mre7kxyN11o1j0TmvXCz1aBLLY/edit?usp=sharing)
- [Decoding Z80 Opcodes](http://z80.info/decoding.htm)
- [anotherlin/z80emu](https://github.com/anotherlin/z80emu)
