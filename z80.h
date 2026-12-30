#ifndef Z80_Z80_H_
#define Z80_Z80_H_

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "z80_timing.h"

// Half-T strobe edges: the Z80 drives and samples its bus strobes on
// its own clock edges, so every edge below lands on a half-T boundary
// (125 ns at 4 MHz, two half-T per T). Offsets are half-T counts from the
// bus cycle's start T, before any WAIT stretching. The sample T per cycle
// kind is the ACCC's (1.9 §4.4.4 p.26: opcode fetch and memory sample in
// T2, port in T3); the CLK H/L halves of diagrams A-C (p.28-29) put the
// /WAIT sample at the falling edge; for M1 cycles the read-data latch is
// at the rising edge that ends the sample T (the port latch is its own
// edge below). The board clock (16 MHz, two master ticks
// per half-T) adds an offset to a cycle's start T to reach the edge's
// tick. Output-strobe windows (/MREQ, /IORQ, /RD, /WR fall and rise) are
// analogue delays, not clock edges, so they stay out of this half-T grid;
// their per-T active phases are the operation rows of diagrams A-C.
enum {
  Z80_HALF_T_PER_T = 2, // half-T (Z80 clock halves) per T-state
  Z80_STROBE_WAIT_M1 = 3, // /WAIT sample: clock fall in T2 (M1, memory)
  Z80_STROBE_WAIT_PORT = 5, // /WAIT sample: clock fall in T3 (port, auto Tw)
  Z80_STROBE_DATA_M1 = 4, // read-data latch: clock rise ending T2 (M1, memory)
  Z80_STROBE_DATA_PORT = 7 // read-data latch: clock fall in the T after the /WAIT-sample T (the 4th T, Zilog's T3) (port)
};

typedef struct z80 z80;

// Every memory read carries its access kind so the host can tell
// opcode fetches and instruction-stream operands apart from data reads
// without decoding anything. M1 covers the opcode fetch including each
// CB/ED/DD/FD prefix byte; operand covers immediate/displacement bytes
// (ld a,n, jp nn, the d of (ix+d), and both the d and the final opcode byte
// of DD CB d op, which a real Z80 reads as non-M1 cycles); im2_vector covers
// the two IM2 vector-table reads during interrupt acceptance; data covers
// every other rb/rw (HL/BC/DE/IX+d/nn operands, stack pops, ex (sp),hl,
// block ops); halt_m1 covers the M1 cycle of the halt state, which reads
// the byte after HALT, discards it and advances neither PC nor the
// instruction stream; debug covers z80_debug_output's trace peeks, which are never
// real bus cycles and must never trip the host's read-before-write check.
typedef enum {
  Z80_READ_M1 = 0,
  Z80_READ_OPERAND = 1,
  Z80_READ_IM2_VECTOR = 2,
  Z80_READ_DATA = 3,
  Z80_READ_DEBUG = 4,
  Z80_READ_HALT_M1 = 5
} z80_read_kind_t;

// The bus lines a cycle drives, as a bit mask over the low bus lines.
// A cycle's kind is the union of the lines it drives (the Z80_CYCLE_*
// values below); a host tells a read from a write by the RD/WR bits.
enum {
  Z80_LINE_M1 = 1,    // /M1 low
  Z80_LINE_MREQ = 2,  // /MREQ low
  Z80_LINE_IORQ = 4,  // /IORQ low
  Z80_LINE_RD = 8,    // /RD low
  Z80_LINE_WR = 16,   // /WR low
  Z80_LINE_RFSH = 32  // /RFSH low (the refresh cycle's /MREQ is a refresh)
};

typedef enum {
  Z80_CYCLE_OPCODE_FETCH = Z80_LINE_M1 | Z80_LINE_MREQ | Z80_LINE_RD,
  Z80_CYCLE_MEMORY_READ = Z80_LINE_MREQ | Z80_LINE_RD,
  Z80_CYCLE_MEMORY_WRITE = Z80_LINE_MREQ | Z80_LINE_WR,
  Z80_CYCLE_IO_READ = Z80_LINE_IORQ | Z80_LINE_RD,
  Z80_CYCLE_IO_WRITE = Z80_LINE_IORQ | Z80_LINE_WR,
  Z80_CYCLE_INTERRUPT_ACKNOWLEDGE = Z80_LINE_M1 | Z80_LINE_IORQ,
  Z80_CYCLE_REFRESH = Z80_LINE_MREQ | Z80_LINE_RFSH
} z80_bus_cycle_kind_t;

// One bus cycle as the callbacks see it. lines_low says which lines the
// cycle drives low, address is the address on the bus, data_out the byte
// driven for a write (0 for a read), read_purpose why a read is made (a
// z80_read_kind_t value; writes carry Z80_READ_DATA). first_tstate is the
// counter at the cycle's first T, wait_sample_tstate its clear WAIT
// sample slot (advanced past any asserted WAIT bits, and by a device
// hold from inside the callback), step_first_sample_tstate the running
// step's first M1 sample slot: every stamp a host derives for this cycle
// is measured from the record, never from the core as it stands later.
typedef struct {
  uint8_t lines_low;
  uint8_t read_purpose;
  uint16_t address;
  uint8_t data_out;
  unsigned long first_tstate;
  unsigned long wait_sample_tstate;
  unsigned long step_first_sample_tstate;
} z80_bus_cycle_t;

typedef uint8_t (*z80_bus_cycle_fn)(void* userdata, const z80_bus_cycle_t* cycle);

// How the core charges the cycle count for an instruction. FROM_TABLE (the
// default, set by z80_init) adds the timing table's per-opcode and
// conditional costs as the instruction runs. FROM_WAIT_SLOTS charges once
// per step, at the end of the instruction, as the number of 4-T periods
// from the step's M1 sample slot to the next one; the per-opcode and
// conditional table charges are skipped, while every acknowledge,
// including IM 0, is charged from its own sampled slots. The
// mode applies to a step only when the WAIT mask leaves exactly one phase
// free; otherwise the step falls back to the table.
typedef enum {
  Z80_CYC_FROM_TABLE = 0,
  Z80_CYC_FROM_WAIT_SLOTS = 1
} z80_cyc_source_t;

// Which manufacturer's behaviour the core reproduces where Z80 parts
// differ. Timing-free. Zilog NMOS (and NMOS second sources like SGS)
// and the NEC uPD780C (NMOS) exist; later values are added per vendor.
typedef enum {
  Z80_VENDOR_ZILOG = 0, // Zilog NMOS and NMOS second sources (SGS):
                        // SCF/CCF X/Y = (Q ^ F) | A
  Z80_VENDOR_NEC = 1, // NEC NMOS (uPD780C): SCF/CCF X/Y = A
  Z80_VENDOR_LAST = Z80_VENDOR_NEC // highest valid value; move it
                                  // when a vendor is added
} z80_vendor_t;

// Which prefix byte the next step decodes: NONE when no prefix is pending,
// otherwise the prefix just fetched. Set by prefix steps, read back by the
// next step's dispatch; cleared by z80_init.
typedef enum {
  Z80_PREFIX_NONE = 0, Z80_PREFIX_CB, Z80_PREFIX_ED,
  Z80_PREFIX_DD, Z80_PREFIX_FD, Z80_PREFIX_DDCB, Z80_PREFIX_FDCB
} z80_prefix_t;

// Whether a step's end takes interrupts: ALL after an instruction, NMI only
// right after EI, NONE after a prefix. Set by the step that just ran;
// cleared to ALL by z80_init. Never touches IFF1 or IFF2.
typedef enum {
  Z80_ACCEPT_ALL = 0,
  Z80_ACCEPT_NMI_ONLY = 1,
  Z80_ACCEPT_NONE = 2
} z80_accept_t;

struct z80 {
  // Memory read and write cycles, one record each: the address, the byte
  // driven on a write, and the read's purpose (opcode fetch, operand,
  // vector read, plain data) ride in the record. A memory read's return
  // value is the byte read. Both must be set before the first access runs.
  z80_bus_cycle_fn memory_read;
  z80_bus_cycle_fn memory_write;
  // A plain byte peek for the debug output, outside any bus cycle: at the
  // caller's address, with no timing. NULL (the default) reads no bytes.
  uint8_t (*debug_peek)(void* userdata, uint16_t addr);
  // The one I/O callback, for every IN and OUT and every
  // interrupt-acknowledge cycle (the M1 and IORQ lines low, the frozen PC
  // on the address bus): the cycle record says which (the WR line bit
  // separates reads from writes) and carries the port address and, for a
  // write, the byte driven. An IO read's return value is the byte read;
  // an acknowledge cycle's return value is the acknowledged byte. Must
  // be set before the first I/O access or acknowledge runs.
  z80_bus_cycle_fn io_request;
  // The refresh cycle that ends every M1 cycle: called once the M1 cycle's
  // read part is done and the record has been repointed at the refresh
  // cycle: its address is what the CPU drives in T3 and T4 (I on the high
  // byte, the refresh counter as it stood before this cycle's increment on
  // the low byte), and its T-states are the M1 cycle's. NULL (the default)
  // skips the call.
  z80_bus_cycle_fn refresh;
  // The HALT output pin: called when the pin changes level, never otherwise.
  // low is the new level (true: halted). edge_half_tstates is the falling
  // clock edge that changes the pin, in half-T counts (two per T-state, as
  // in z80_strobe_window_t). NULL (the default) skips the call.
  void (*halt_line)(void* userdata, bool low, unsigned long edge_half_tstates);
  void* userdata;

  unsigned long cyc; // cycle count: the timing table's per-opcode costs,
                     // or, in Z80_CYC_FROM_WAIT_SLOTS, one charge per step
                     // from the WAIT-sampled M1 slots (see z80_cyc_source_t)
  const z80_timing_t* timing; // NULL until z80_init() sets z80_timing_generic
  uint8_t vendor; // z80_vendor_t: which manufacturer's behaviour the core
                  // reproduces where Z80 parts differ; z80_init() resets
                  // it to Z80_VENDOR_ZILOG
  z80_cyc_source_t cyc_source; // where the cyc charge comes from (above);
                               // Z80_CYC_FROM_TABLE until z80_set_cyc_source
                               // selects the WAIT-sampled slots
  uint8_t cyc_derived_step; // internal: latched at z80_step entry: whether
                            // this step derives the cycle count from the
                            // WAIT-sampled slots. The charge sites read the
                            // latch, so a mask or source change inside a
                            // step cannot split one step's charges across
                            // the two modes. An accepted acknowledge
                            // relatches it to its own decision.

  unsigned long t_counter; // T-state counter: every bus cycle and every
                           // internal stretch advances it. Without a WAIT
                           // mask one step's bus plus internal T equals the
                           // generic table cost the core charges to cyc
                           // above; a mask stretches bus cycles, and in
                           // Z80_CYC_FROM_WAIT_SLOTS cyc comes from the
                           // WAIT-sampled slots instead.
                           // A derived cyc charge spans M1 sample slot to
                           // M1 sample slot within one step only; absolute
                           // T is never converted.
  z80_bus_cycle_t cycle; // the bus cycle now running: its lines, address,
                         // data byte, first T, clear WAIT sample slot and
                         // the step's first M1 sample slot. Written when
                         // the cycle opens, read inside its callback.
  uint8_t periodic_wait_mask; // WAIT pin waveform: a 4-bit periodic mask
                              // over the T counter, a set bit asserting WAIT
                              // at that T. The core stretches each bus cycle
                              // at its sample T out to the next clear slot;
                              // mask 0 (the default) stretches nothing, and a
                              // mask with no clear slot is ignored. The
                              // board owns the pattern.
  unsigned long int_sample_point; // last T of the stepped instruction:
                                  // the T at which the core samples INT,
                                  // recorded by z80_step at the end of
                                  // the stepped instruction. A host ticks the board up
                                  // to this T before checking interrupts.
                                  // An accepted maskable acknowledge moves
                                  // it to that response's last T (the NMI
                                  // flip-flop is tested there too); a mode
                                  // 0 prefix byte handed over does not.

  uint16_t pc, sp, ix, iy; // special purpose registers
  uint16_t mem_ptr; // "wz" register
  // Q latch behind SCF/CCF's undocumented X/Y flags: the F of the last
  // flag-writing instruction, or 0 after anything else. A CB, ED, DD or
  // FD prefix byte clears it, as does an accepted NMI or maskable
  // interrupt; POP AF and EX AF,AF' change F without latching it.
  uint8_t q;
  uint8_t flags_written; // internal: set when the running step writes the flags
  // Whether LD A,I and LD A,R leave P/V cleared when a maskable
  // interrupt is accepted at their end. Zilog's CMOS part fixed this
  // (Zilog Z80 Family Q&A); other vendors' later parts differ.
  bool nmos_ld_a_ir_bug; // configuration: 1 models the NMOS behaviour
  // Set by LD A,I and LD A,R: their P/V copy of IFF2 lands after an
  // interrupt acceptance at the step's end, so an accepted maskable
  // interrupt leaves P/V cleared. Every step entry clears it, so only
  // the step that ran one of the two keeps it set.
  uint8_t ld_a_ir_late_pv; // internal
  uint8_t a, b, c, d, e, h, l; // main registers
  uint8_t a_, b_, c_, d_, e_, h_, l_, f_; // alternate registers
  uint8_t i, r; // interrupt vector, memory refresh

  // flags: sign, zero, yf, half-carry, xf, parity/overflow, negative, carry
  bool sf : 1, zf : 1, yf : 1, hf : 1, xf : 1, pf : 1, nf : 1, cf : 1;

  uint8_t pending_prefix; // z80_prefix_t: how the next step decodes
  uint8_t int_accept; // z80_accept_t: what the step end takes
  uint8_t interrupt_mode;
  bool iff1 : 1, iff2 : 1;
  bool halted : 1;
  bool int_pending : 1, nmi_pending : 1;
  uint8_t im0_active; // internal: set while an IM 0 instruction runs off the bus;
                      // bus routing only, no charge decision reads it
  // Whether an IM 0 prefix chain issues its follow-on acknowledge cycles
  // on the bus: when set (the default), each follow-on opcode byte after
  // a prefix is another acknowledge cycle through io_request, at the
  // frozen PC; when clear, the follow-on byte reads 0xFF and no cycle is
  // issued (its refresh still runs). Operand bytes are ordinary memory
  // reads at the frozen PC either way. A DD/FD run with no end never
  // ends the acknowledge either: each follow-on prefix is another
  // acknowledge cycle with pc still frozen, the same as the hardware.
  bool im0_followon_cycles;
  // When set, z80_step() skips its trailing interrupt check after recording
  // int_sample_point (its Q latch still runs first): the host brings its INT
  // and NMI inputs up to that T and then calls z80_check_interrupt() itself,
  // which latches Q for an IM0 acknowledge run there the same way. An
  // accepted maskable response moves the sample point to its own last T: the
  // host then brings NMI up to that new point and calls z80_check_interrupt()
  // a second time, and that call can take only an NMI (a maskable request
  // waits for the next instruction's end).
  // Clear (the default): z80_step() checks at once, as before.
  bool int_check_by_host;
};

// One /IORQ or /WR strobe window of the running bus cycle, in half-T
// counts (two per T-state): the strobe falls at begin and rises at end.
// Read inside a bus callback from the running cycle's record; the edges
// follow its first T and WAIT sample slot.
typedef struct {
  unsigned long begin_half_tstates;
  unsigned long end_half_tstates;
} z80_strobe_window_t;

// The cycle record's /IORQ window: twice its first T plus two to twice
// its WAIT sample slot plus three; an acknowledge cycle's falls one T
// later and rises at twice its sample slot plus two.
z80_strobe_window_t z80_iorq_window(const z80_bus_cycle_t* const cycle);
// The cycle record's /WR window: twice its first T plus three to twice
// its WAIT sample slot plus three.
z80_strobe_window_t z80_write_window(const z80_bus_cycle_t* const cycle);

void z80_init(z80* const z);
void z80_step(z80* const z);
void z80_debug_output(z80* const z);
void z80_gen_nmi(z80* const z);
void z80_gen_int(z80* const z);
// Drives the INT pin: low asserts a maskable interrupt request.
void z80_set_int_line(z80* const z, bool low);
void z80_set_timing(z80* const z, const z80_timing_t* timing);
void z80_set_vendor(z80* const z, z80_vendor_t vendor);
void z80_set_cyc_source(z80* const z, z80_cyc_source_t source);

// Adds n T-states to the running bus cycle from inside one of its
// callbacks, for a device that holds WAIT itself. The cycle count
// follows: through the step's span on the WAIT-slot source, charged here
// on the table source. Each call rounds the stretch it applied up to a
// whole table unit on its own, so several sub-unit holds in one step
// each round up (no remainder is carried).
void z80_add_wait_states(z80* const z, unsigned n);

// Services any pending NMI/interrupt immediately, without executing another
// instruction first. The host calls this after z80_step() when
// int_check_by_host is set, once its INT and NMI inputs reflect the level at
// int_sample_point. An accepted maskable response moves that point to the
// response's last T: bring NMI up to the new point and call again, and only
// the NMI can be taken there. With int_check_by_host clear, z80_step()
// already checks at its end, so other callers need this only if they
// generate an interrupt (z80_gen_int()/z80_gen_nmi()) *between*
// z80_step() calls and want it serviced right away instead of waiting for
// the next step's check. Right after EI a maskable request is not accepted,
// the same as in z80_step()'s own check: it stays pending until the
// instruction after EI has run. An NMI is accepted there.
void z80_check_interrupt(z80* const z);

#endif // Z80_Z80_H_
