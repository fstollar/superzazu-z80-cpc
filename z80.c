#include "z80.h"
#include "z80_timing.h"

// MARK: helpers

// get bit "n" of number "val"
#define GET_BIT(n, val) (((val) >> (n)) & 1)

// T-states a WAIT mask stretches a cycle sampled at each phase: the run of
// set bits from that phase up to the next clear one. A mask that never
// releases WAIT would stop a real processor forever; the core does not model
// a stuck WAIT line and ignores such a mask instead of stretching without
// end. Matches the derived-charge rule below, which falls back to the
// timing-table charge when no phase is free.
static const uint8_t wait_stretch[16][4] = {
#define WS(m, p) (uint8_t)(((m) & 15) == 15 ? 0 : \
    (((m) >> (p)) & 1) ? ((((m) >> (((p) + 1) & 3)) & 1) ? \
    ((((m) >> (((p) + 2) & 3)) & 1) ? 3 : 2) : 1) : 0)
#define WR(m) { WS(m, 0), WS(m, 1), WS(m, 2), WS(m, 3) }
  WR(0), WR(1), WR(2), WR(3), WR(4), WR(5), WR(6), WR(7),
  WR(8), WR(9), WR(10), WR(11), WR(12), WR(13), WR(14), WR(15)
#undef WR
#undef WS
};

// Applies the WAIT mask at one bus cycle's sample T (table form of the
// sample loop: the same stretch with no loop). A set bit holds the cycle
// one T and the sample repeats, so the cycle stretches out to the next
// clear slot; internal T never stretches. The sample sits in T2 of an M1 or
// memory cycle and in the 3rd T of a port cycle (the fetch and memory strobe
// edges are the Z80_STROBE_WAIT_M1/Z80_STROBE_WAIT_PORT constants in z80.h).
// Mask 0 stretches nothing, so the T counts do not move. The clear sample
// slot is recorded for dynamic holds to resume from.
static inline void apply_sampled_waits(z80* const z, unsigned long sample_t) {
  const unsigned n = wait_stretch[z->periodic_wait_mask & 0xFu][sample_t & 3u];
  z->t_counter += n;
  z->cycle.wait_sample_tstate = sample_t + n;
}

// Opens one bus cycle in the record: the lines it drives, the address on
// the bus, the byte driven for a write (0 for a read) and why a read is
// made (a z80_read_kind_t value; writes carry Z80_READ_DATA, the data
// class). The first T is the counter as it stands; the caller then
// samples WAIT and advances the counter over the cycle, as before.
static inline void begin_cycle(z80* const z, uint8_t lines_low, uint16_t address,
    uint8_t data_out, uint8_t read_purpose) {
  z->cycle.lines_low = lines_low;
  z->cycle.address = address;
  z->cycle.data_out = data_out;
  z->cycle.read_purpose = read_purpose;
  z->cycle.first_tstate = z->t_counter;
}

// Repoints the record at the refresh cycle that ends an M1 or acknowledge
// cycle: the address the CPU drives in T3 and T4 (I on the high byte, the
// refresh counter as it stood before this cycle's increment on the low
// byte). The T-states stay the fetch's. r_before is that counter value.
static inline void issue_refresh(z80* const z, uint8_t r_before) {
  z->cycle.lines_low = Z80_CYCLE_REFRESH;
  z->cycle.address = (uint16_t)((z->i << 8) | r_before);
  z->cycle.data_out = 0;
  z->cycle.read_purpose = Z80_READ_DATA;
  if (z->refresh != NULL)
    z->refresh(z->userdata, &z->cycle);
}

// The WAIT mask's single free phase (0-3), or 4 when the mask leaves zero
// or several phases free. Only a waveform with exactly one free phase can
// pace derivation; anything else (including mask 0, which stretches
// nothing) falls back to the table.
static unsigned wait_free_phase(unsigned long mask) {
  static const uint8_t free_phase[16] = {
    4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 2, 4, 1, 0, 4
  };
  return free_phase[mask & 0xFu];
}

// Rounds a T count up to the next free slot of a one-free-phase waveform.
static unsigned long align_free_slot(unsigned long stamp, unsigned free_phase) {
  return stamp + ((free_phase - stamp) & 3u);
}

// First slot at or after stamp that the WAIT mask leaves free: the stretch
// table above, without the counter side effects, so the
// M1 really samples there even when the mask leaves several phases free.
// A mask with no clear slot is ignored, like there.
static unsigned long first_free_slot(unsigned long stamp, unsigned long mask) {
  return stamp + wait_stretch[mask & 0xFu][stamp & 3u];
}

// Whether this step derives cyc from the WAIT-sampled slots: the source
// selects it and the mask leaves exactly one phase free. Evaluated once at
// z80_step entry and latched in cyc_derived_step below; the charge sites
// read the latch so every site agrees with the step's own span even if a
// callback changes the mask or source mid-step.
static inline bool cyc_derived_now(const z80* const z) {
  return z->cyc_source == Z80_CYC_FROM_WAIT_SLOTS && wait_free_phase(z->periodic_wait_mask) < 4;
}

// Whether this site keeps its timing-table charge: always in the table
// source. Reads the step-entry latch, so a mask or source change inside
// the step cannot split its charges; an accepted acknowledge relatches it
// to its own decision below.
static inline bool cyc_table_now(const z80* const z) {
  return !z->cyc_derived_step;
}

// Interrupt-acknowledge M1: six T with two automatic waits, sampled at the
// last automatic Tw. It opens like any bus cycle (the M1 and IORQ lines
// low, the frozen PC on the address bus), samples WAIT, advances the
// counter and asks the I/O callback for the acknowledged byte; the
// refresh cycle follows, as the hardware ends the acknowledge with it.
// With to_bus false no callback runs and the byte reads 0xFF (nobody
// drives the bus); the refresh still issues. The +3 sample is provisional
// until a hardware cross-check settles 3rd-T versus last-Tw sampling. The
// refresh takes the counter as it stood before the acknowledge's own
// increment, captured by the caller.
static inline uint8_t inta(z80* const z, uint8_t r_before, bool to_bus) {
  begin_cycle(z, Z80_CYCLE_INTERRUPT_ACKNOWLEDGE, z->pc, 0, Z80_READ_DATA);
  apply_sampled_waits(z, z->t_counter + 3);
  z->t_counter += 6;
  const uint8_t byte = to_bus ? z->io_request(z->userdata, &z->cycle) : 0xFF;
  issue_refresh(z, r_before);
  return byte;
}

static inline uint8_t rb(z80* const z, uint16_t addr) {
  // data -- every HL/BC/DE/IX+d/nn operand, stack pop,
  // ex (sp),hl and block-op byte. A data read holds the bus for 3 T.
  begin_cycle(z, Z80_CYCLE_MEMORY_READ, addr, 0, Z80_READ_DATA);
  apply_sampled_waits(z, z->t_counter + 1);
  z->t_counter += 3;
  return z->memory_read(z->userdata, &z->cycle);
}

// vector-table read during IM2 acknowledge: the same 3 T bus cycle as
// rb() above, tagged so the host can tell it apart.
static inline uint8_t rb_im2(z80* const z, uint16_t addr) {
  begin_cycle(z, Z80_CYCLE_MEMORY_READ, addr, 0, Z80_READ_IM2_VECTOR);
  apply_sampled_waits(z, z->t_counter + 1);
  z->t_counter += 3;
  return z->memory_read(z->userdata, &z->cycle);
}

static inline void wb(z80* const z, uint16_t addr, uint8_t val) {
  // A data write holds the bus for 3 T, like a data read.
  begin_cycle(z, Z80_CYCLE_MEMORY_WRITE, addr, val, Z80_READ_DATA);
  apply_sampled_waits(z, z->t_counter + 1);
  z->t_counter += 3;
  z->memory_write(z->userdata, &z->cycle);
}

static inline uint16_t rw(z80* const z, uint16_t addr) {
  // data -- 16-bit form of rb() above (stack pops, ld hl,(nn)).
  // Low byte first, as the Z80 bus does, sequenced explicitly: the old
  // single expression left the two hook calls unsequenced.
  const uint8_t lo = rb(z, addr);
  const uint8_t hi = rb(z, addr + 1);
  return (uint16_t)((hi << 8) | lo);
}

static inline void ww(z80* const z, uint16_t addr, uint16_t val) {
  wb(z, addr, val & 0xFF);
  wb(z, addr + 1, val >> 8);
}

// Stack pushes and exchange writes put the high byte on the bus first:
// the write to addr + 1 runs a full 3 T cycle ahead of the write to
// addr. Plain 16-bit stores keep ww()'s low-byte-first order above.
static inline void ww_hi_first(z80* const z, uint16_t addr, uint16_t val) {
  wb(z, addr + 1, val >> 8);
  wb(z, addr, val & 0xFF);
}

static inline void pushw(z80* const z, uint16_t val) {
  z->sp -= 2;
  ww_hi_first(z, z->sp, val);
}

static inline uint16_t popw(z80* const z) {
  z->sp += 2;
  return rw(z, z->sp - 2);
}

static inline uint8_t nextb(z80* const z) {
  // operand -- immediate/displacement bytes from the instruction
  // stream (ld a,n, jp nn, jr d, the d of (ix+d)). The M1 prefix/opcode
  // fetches use fetchb() instead; the DD CB d op tail (d and final op,
  // which a real Z80 reads as non-M1 cycles) deliberately stays here.
  // An operand read holds the bus for 3 T.
  if (z->im0_active) {
    // IM 0: operand bytes are normal memory reads at the frozen PC.
    begin_cycle(z, Z80_CYCLE_MEMORY_READ, z->pc, 0, Z80_READ_OPERAND);
    apply_sampled_waits(z, z->t_counter + 1);
    z->t_counter += 3;
    return z->memory_read(z->userdata, &z->cycle);
  }
  begin_cycle(z, Z80_CYCLE_MEMORY_READ, z->pc, 0, Z80_READ_OPERAND);
  apply_sampled_waits(z, z->t_counter + 1);
  z->t_counter += 3;
  const uint8_t byte = z->memory_read(z->userdata, &z->cycle);
  z->pc += 1;
  return byte;
}

static inline uint16_t nextw(z80* const z) {
  // operand -- 16-bit form of nextb() (jp/call nn addresses,
  // ld rr,nn). Cannot reuse rw(), which tags data. Low byte first
  // (matching rw()'s bus order), sequenced explicitly.
  if (z->im0_active) {
    // IM 0: both bytes are read at the frozen PC, low byte first.
    begin_cycle(z, Z80_CYCLE_MEMORY_READ, z->pc, 0, Z80_READ_OPERAND);
    apply_sampled_waits(z, z->t_counter + 1);
    z->t_counter += 3;
    const uint8_t lo = z->memory_read(z->userdata, &z->cycle);
    begin_cycle(z, Z80_CYCLE_MEMORY_READ, z->pc, 0, Z80_READ_OPERAND);
    apply_sampled_waits(z, z->t_counter + 1);
    z->t_counter += 3;
    const uint8_t hi = z->memory_read(z->userdata, &z->cycle);
    return (uint16_t)((hi << 8) | lo);
  }
  const uint8_t lo = nextb(z);
  const uint8_t hi = nextb(z);
  return (uint16_t)((hi << 8) | lo);
}

// M1 -- opcode fetch including each CB/ED/DD/FD prefix byte.
// Separate from nextb() so the host can tell fetches (never checked) apart
// from operand bytes (also never checked, but a distinct kind).
// An M1 fetch holds the bus for 4 T.
static inline uint8_t fetchb(z80* const z) {
  if (z->im0_active) {
    // IM 0: a follow-on opcode byte after a prefix is another full INTA
    // cycle -- no PC increment. With follow-on cycles issued it runs on
    // the bus through the I/O callback; without them the byte reads 0xFF
    // and no cycle runs. Either way the acknowledge's charge applies: on
    // the table source it adds the acknowledge overhead, on the
    // sampled-slots source the follow-on step's own span covers it.
    const uint8_t byte = inta(z, z->r, z->im0_followon_cycles);
    if (cyc_table_now(z)) z->cyc += z->timing->int_ack_im0;
    return byte;
  }
  begin_cycle(z, Z80_CYCLE_OPCODE_FETCH, z->pc, 0, Z80_READ_M1);
  apply_sampled_waits(z, z->t_counter + 1);
  z->t_counter += 4;
  const uint8_t fetched = z->memory_read(z->userdata, &z->cycle);
  z->pc += 1;
  issue_refresh(z, z->r);
  return fetched;
}

// A port access holds the bus for 4 T (3 bus T plus the automatic wait T).
// The accessed 16-bit port reaches the host through the io_request
// callback below, in the cycle record; its high byte is A for IN A,(n)
// and OUT (n),A, B or C for every other shape.
static inline uint8_t port_rd(z80* const z, uint16_t port) {
  begin_cycle(z, Z80_CYCLE_IO_READ, port, 0, Z80_READ_DATA);
  apply_sampled_waits(z, z->t_counter + 2);
  z->t_counter += 4;
  return z->io_request(z->userdata, &z->cycle);
}

static inline void port_wr(z80* const z, uint16_t port, uint8_t val) {
  begin_cycle(z, Z80_CYCLE_IO_WRITE, port, val, Z80_READ_DATA);
  apply_sampled_waits(z, z->t_counter + 2);
  z->t_counter += 4;
  z->io_request(z->userdata, &z->cycle);
}

// Advances the T counter over internal (non-bus) T-states, which run with
// no host callback. The bus helpers above advance it per bus cycle instead.
// Without a WAIT mask one step's bus plus internal T equals the generic
// table cost the core charges to cyc; with a mask the bus stretches move
// the counts, and in Z80_CYC_FROM_WAIT_SLOTS cyc comes from the sampled
// slots instead. Amounts below are plain T counts for the default
// generic table.
static inline void internal_t_states(z80* const z, unsigned n) {
  z->t_counter += n;
}

static inline uint16_t get_bc(z80* const z) {
  return (z->b << 8) | z->c;
}

static inline uint16_t get_de(z80* const z) {
  return (z->d << 8) | z->e;
}

static inline uint16_t get_hl(z80* const z) {
  return (z->h << 8) | z->l;
}

static inline void set_bc(z80* const z, uint16_t val) {
  z->b = val >> 8;
  z->c = val & 0xFF;
}

static inline void set_de(z80* const z, uint16_t val) {
  z->d = val >> 8;
  z->e = val & 0xFF;
}

static inline void set_hl(z80* const z, uint16_t val) {
  z->h = val >> 8;
  z->l = val & 0xFF;
}

static inline uint8_t get_f(z80* const z) {
  uint8_t val = 0;
  val |= z->cf << 0;
  val |= z->nf << 1;
  val |= z->pf << 2;
  val |= z->xf << 3;
  val |= z->hf << 4;
  val |= z->yf << 5;
  val |= z->zf << 6;
  val |= z->sf << 7;
  return val;
}

static inline void set_f(z80* const z, uint8_t val) {
  z->cf = (val >> 0) & 1;
  z->nf = (val >> 1) & 1;
  z->pf = (val >> 2) & 1;
  z->xf = (val >> 3) & 1;
  z->hf = (val >> 4) & 1;
  z->yf = (val >> 5) & 1;
  z->zf = (val >> 6) & 1;
  z->sf = (val >> 7) & 1;
}

// Undocumented X/Y source for SCF/CCF: bits of (Q ^ F) the vendor lets
// through, ORed with A. The Zilog mask is 0x28; the NEC uPD780C takes
// X/Y from A alone (mask 0x00). Later vendors add their own arms.
static inline uint8_t scf_ccf_xy(const z80* const z, uint8_t f_before) {
  uint8_t q_mask;
  switch (z->vendor) {
  case Z80_VENDOR_NEC: q_mask = 0x00; break;
  default: q_mask = 0x28; break;
  }
  return (uint8_t)(((z->q ^ f_before) & q_mask) | z->a);
}

// increments R, keeping the highest byte intact
static inline void inc_r(z80* const z) {
  z->r = (z->r & 0x80) | ((z->r + 1) & 0x7f);
}

// returns if there was a carry between bit "bit_no" and "bit_no - 1" when
// executing "a + b + cy"
static inline bool carry(int bit_no, uint16_t a, uint16_t b, bool cy) {
  int32_t result = a + b + cy;
  int32_t carry = result ^ a ^ b;
  return carry & (1 << bit_no);
}

// returns the parity of byte: 0 if number of 1 bits in `val` is odd, else 1
static inline bool parity(uint8_t val) {
  uint8_t nb_one_bits = 0;
  for (int i = 0; i < 8; i++) {
    nb_one_bits += ((val >> i) & 1);
  }

  return (nb_one_bits & 1) == 0;
}

// Drops the previous instruction's flag state: Q reads 0 and no flags
// are latched yet. Used after a CB/ED/DD/FD prefix byte (DD/FD SCF/CCF
// read Q 0), when an NMI or maskable interrupt is accepted, and around
// the IM 0 instruction off the bus.
static inline void q_clear(z80* const z) {
  z->q = 0;
  z->flags_written = 0;
}

static void exec_opcode(z80* const z, uint8_t opcode);
static void exec_opcode_cb(z80* const z, uint8_t opcode);
static void exec_opcode_dcb(
    z80* const z, const uint8_t opcode, const uint16_t addr);
static void exec_opcode_ed(z80* const z, uint8_t opcode);
static void exec_opcode_ddfd(z80* const z, uint8_t opcode, uint16_t* const iz);

// MARK: opcodes
// jumps to an address
static inline void jump(z80* const z, uint16_t addr) {
  z->pc = addr;
  z->mem_ptr = addr;
}

// jumps to next word in memory if condition is true
static inline void cond_jump(z80* const z, bool condition) {
  const uint16_t addr = nextw(z);
  if (condition) {
    jump(z, addr);
  }
  z->mem_ptr = addr;
}

// calls to next word in memory. The call closes its M3 with one internal
// T (the pushed address is settled) ahead of the two stack writes; RST,
// taken CALL, NMI and IM1 all share this shape. IM2 pushes directly too,
// but it cannot reuse call(): call() needs the target before it pushes,
// and IM2 learns the target only from the vector reads that come after
// the pushes.
static inline void call(z80* const z, uint16_t addr) {
  internal_t_states(z, 1);
  pushw(z, z->pc);
  z->pc = addr;
  z->mem_ptr = addr;
}

// calls to next word in memory if condition is true
static inline void cond_call(z80* const z, bool condition) {
  const uint16_t addr = nextw(z);
  if (condition) {
    call(z, addr);
    if (cyc_table_now(z)) z->cyc += z->timing->cond_call_taken_extra;
  }
  z->mem_ptr = addr;
}

// returns from subroutine
static inline void ret(z80* const z) {
  z->pc = popw(z);
  z->mem_ptr = z->pc;
}

// returns from subroutine if condition is true. The condition is evaluated
// during M1, stretching the fetch itself to 5 T either way; a taken RET
// adds the two stack reads past that.
static inline void cond_ret(z80* const z, bool condition) {
  internal_t_states(z, 1);
  if (condition) {
    ret(z);
    if (cyc_table_now(z)) z->cyc += z->timing->cond_ret_taken_extra;
  }
}

static inline void jr(z80* const z, int8_t displacement) {
  z->pc += displacement;
  z->mem_ptr = z->pc;
}

static inline void cond_jr(z80* const z, bool condition) {
  const int8_t b = nextb(z);
  if (condition) {
    jr(z, b);
    if (cyc_table_now(z)) z->cyc += z->timing->cond_jr_taken_extra;
    internal_t_states(z, z80_timing_generic.cond_jr_taken_extra);
  }
}

// ADD Byte: adds two bytes together
static inline uint8_t addb(z80* const z, uint8_t a, uint8_t b, bool cy) {
  const uint8_t result = a + b + cy;
  z->flags_written = 1;
  z->sf = result >> 7;
  z->zf = result == 0;
  z->hf = carry(4, a, b, cy);
  z->pf = carry(7, a, b, cy) != carry(8, a, b, cy);
  z->cf = carry(8, a, b, cy);
  z->nf = 0;
  z->xf = GET_BIT(3, result);
  z->yf = GET_BIT(5, result);
  return result;
}

// SUBstract Byte: substracts two bytes (with optional carry)
static inline uint8_t subb(z80* const z, uint8_t a, uint8_t b, bool cy) {
  uint8_t val = addb(z, a, ~b, !cy);
  z->cf = !z->cf;
  z->hf = !z->hf;
  z->nf = 1;
  return val;
}

// ADD Word: adds two words together
static inline uint16_t addw(z80* const z, uint16_t a, uint16_t b, bool cy) {
  uint8_t lsb = addb(z, a, b, cy);
  uint8_t msb = addb(z, a >> 8, b >> 8, z->cf);

  uint16_t result = (msb << 8) | lsb;
  z->zf = result == 0;
  z->mem_ptr = a + 1;
  return result;
}

// SUBstract Word: substracts two words (with optional carry)
static inline uint16_t subw(z80* const z, uint16_t a, uint16_t b, bool cy) {
  uint8_t lsb = subb(z, a, b, cy);
  uint8_t msb = subb(z, a >> 8, b >> 8, z->cf);

  uint16_t result = (msb << 8) | lsb;
  z->zf = result == 0;
  z->mem_ptr = a + 1;
  return result;
}

// adds a word to HL. The 16-bit add runs 7 T past the fetch.
static inline void addhl(z80* const z, uint16_t val) {
  internal_t_states(z, 7);
  bool sf = z->sf;
  bool zf = z->zf;
  bool pf = z->pf;
  uint16_t result = addw(z, get_hl(z), val, 0);
  set_hl(z, result);
  z->sf = sf;
  z->zf = zf;
  z->pf = pf;
}

// adds a word to IX or IY. Same 7 T tail as addhl above.
static inline void addiz(z80* const z, uint16_t* reg, uint16_t val) {
  internal_t_states(z, 7);
  bool sf = z->sf;
  bool zf = z->zf;
  bool pf = z->pf;
  uint16_t result = addw(z, *reg, val, 0);
  *reg = result;
  z->sf = sf;
  z->zf = zf;
  z->pf = pf;
}

// adds a word (+ carry) to HL. Same 7 T tail as addhl above.
static inline void adchl(z80* const z, uint16_t val) {
  internal_t_states(z, 7);
  uint16_t result = addw(z, get_hl(z), val, z->cf);
  z->sf = result >> 15;
  z->zf = result == 0;
  set_hl(z, result);
}

// substracts a word (+ carry) to HL. Same 7 T tail as addhl above.
static inline void sbchl(z80* const z, uint16_t val) {
  internal_t_states(z, 7);
  const uint16_t result = subw(z, get_hl(z), val, z->cf);
  z->sf = result >> 15;
  z->zf = result == 0;
  set_hl(z, result);
}

// increments a byte value
static inline uint8_t inc(z80* const z, uint8_t a) {
  bool cf = z->cf;
  uint8_t result = addb(z, a, 1, 0);
  z->cf = cf;
  return result;
}

// decrements a byte value
static inline uint8_t dec(z80* const z, uint8_t a) {
  bool cf = z->cf;
  uint8_t result = subb(z, a, 1, 0);
  z->cf = cf;
  return result;
}

// MARK: bitwise

// executes a logic "and" between register A and a byte, then stores the
// result in register A
static inline void land(z80* const z, uint8_t val) {
  const uint8_t result = z->a & val;
  z->flags_written = 1;
  z->sf = result >> 7;
  z->zf = result == 0;
  z->hf = 1;
  z->pf = parity(result);
  z->nf = 0;
  z->cf = 0;
  z->xf = GET_BIT(3, result);
  z->yf = GET_BIT(5, result);
  z->a = result;
}

// executes a logic "xor" between register A and a byte, then stores the
// result in register A
static inline void lxor(z80* const z, const uint8_t val) {
  const uint8_t result = z->a ^ val;
  z->flags_written = 1;
  z->sf = result >> 7;
  z->zf = result == 0;
  z->hf = 0;
  z->pf = parity(result);
  z->nf = 0;
  z->cf = 0;
  z->xf = GET_BIT(3, result);
  z->yf = GET_BIT(5, result);
  z->a = result;
}

// executes a logic "or" between register A and a byte, then stores the
// result in register A
static inline void lor(z80* const z, const uint8_t val) {
  const uint8_t result = z->a | val;
  z->flags_written = 1;
  z->sf = result >> 7;
  z->zf = result == 0;
  z->hf = 0;
  z->pf = parity(result);
  z->nf = 0;
  z->cf = 0;
  z->xf = GET_BIT(3, result);
  z->yf = GET_BIT(5, result);
  z->a = result;
}

// compares a value with register A
static inline void cp(z80* const z, const uint8_t val) {
  subb(z, z->a, val, 0);

  // the only difference between cp and sub is that
  // the xf/yf are taken from the value to be substracted,
  // not the result
  z->yf = GET_BIT(5, val);
  z->xf = GET_BIT(3, val);
}

// 0xCB opcodes
// rotate left with carry
static inline uint8_t cb_rlc(z80* const z, uint8_t val) {
  const bool old = val >> 7;
  val = (val << 1) | old;
  z->flags_written = 1;
  z->sf = val >> 7;
  z->zf = val == 0;
  z->pf = parity(val);
  z->nf = 0;
  z->hf = 0;
  z->cf = old;
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// rotate right with carry
static inline uint8_t cb_rrc(z80* const z, uint8_t val) {
  const bool old = val & 1;
  val = (val >> 1) | (old << 7);
  z->flags_written = 1;
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->cf = old;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// rotate left (simple)
static inline uint8_t cb_rl(z80* const z, uint8_t val) {
  const bool cf = z->cf;
  z->flags_written = 1;
  z->cf = val >> 7;
  val = (val << 1) | cf;
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// rotate right (simple)
static inline uint8_t cb_rr(z80* const z, uint8_t val) {
  const bool c = z->cf;
  z->flags_written = 1;
  z->cf = val & 1;
  val = (val >> 1) | (c << 7);
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// shift left preserving sign
static inline uint8_t cb_sla(z80* const z, uint8_t val) {
  z->flags_written = 1;
  z->cf = val >> 7;
  val <<= 1;
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// SLL (exactly like SLA, but sets the first bit to 1)
static inline uint8_t cb_sll(z80* const z, uint8_t val) {
  z->flags_written = 1;
  z->cf = val >> 7;
  val <<= 1;
  val |= 1;
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// shift right preserving sign
static inline uint8_t cb_sra(z80* const z, uint8_t val) {
  z->flags_written = 1;
  z->cf = val & 1;
  val = (val >> 1) | (val & 0x80); // 0b10000000
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// shift register right
static inline uint8_t cb_srl(z80* const z, uint8_t val) {
  z->flags_written = 1;
  z->cf = val & 1;
  val >>= 1;
  z->sf = val >> 7;
  z->zf = val == 0;
  z->nf = 0;
  z->hf = 0;
  z->pf = parity(val);
  z->xf = GET_BIT(3, val);
  z->yf = GET_BIT(5, val);
  return val;
}

// tests bit "n" from a byte
static inline uint8_t cb_bit(z80* const z, uint8_t val, uint8_t n) {
  const uint8_t result = val & (1 << n);
  z->flags_written = 1;
  z->sf = result >> 7;
  z->zf = result == 0;
  z->yf = GET_BIT(5, val);
  z->hf = 1;
  z->xf = GET_BIT(3, val);
  z->pf = z->zf;
  z->nf = 0;
  return result;
}

static inline void ldi(z80* const z) {
  const uint16_t de = get_de(z);
  const uint16_t hl = get_hl(z);
  const uint8_t val = rb(z, hl);

  wb(z, de, val);
  internal_t_states(z, 2); // the write closes with two internal T

  set_hl(z, get_hl(z) + 1);
  set_de(z, get_de(z) + 1);
  set_bc(z, get_bc(z) - 1);

  // see https://wikiti.brandonw.net/index.php?title=Z80_Instruction_Set
  // for the calculation of xf/yf on LDI
  const uint8_t result = val + z->a;
  z->flags_written = 1;
  z->xf = GET_BIT(3, result);
  z->yf = GET_BIT(1, result);

  z->nf = 0;
  z->hf = 0;
  z->pf = get_bc(z) > 0;
}

static inline void ldd(z80* const z) {
  ldi(z);
  // same as ldi but HL and DE are decremented instead of incremented
  set_hl(z, get_hl(z) - 2);
  set_de(z, get_de(z) - 2);
}

static inline void cpi(z80* const z) {
  bool cf = z->cf;
  const uint8_t result = subb(z, z->a, rb(z, get_hl(z)), 0);
  internal_t_states(z, 5); // the compare runs 5 T past the (HL) read
  set_hl(z, get_hl(z) + 1);
  set_bc(z, get_bc(z) - 1);
  z->xf = GET_BIT(3, result - z->hf);
  z->yf = GET_BIT(1, result - z->hf);
  z->pf = get_bc(z) != 0;
  z->cf = cf;
  z->mem_ptr += 1;
}

static inline void cpd(z80* const z) {
  cpi(z);
  // same as cpi but HL is decremented instead of incremented
  set_hl(z, get_hl(z) - 2);
  z->mem_ptr -= 2;
}

// On a repeat, the CPU re-reads its own instruction, and the undocumented
// X/Y flags come from bits 11 and 13 of the address it rewinds to
// (hoglet67 Z80Decoder notes; Banks/Helcmanovsky block-instruction
// findings; SingleStepTests ed b0/b8/b1/b9 vectors).
static inline void block_repeat_xy_from_pc(z80* const z) {
  z->xf = GET_BIT(11, z->pc);
  z->yf = GET_BIT(13, z->pc);
}

static void in_r_c(z80* const z, uint8_t* r) {
  // MEMPTR = BC + 1 for every IN r,(C), taken before r is written (IN B
  // and IN C change BC).
  z->mem_ptr = get_bc(z) + 1;
  *r = port_rd(z, get_bc(z));
  z->flags_written = 1;
  z->zf = *r == 0;
  z->sf = *r >> 7;
  z->yf = GET_BIT(5, *r);
  z->hf = 0;
  z->xf = GET_BIT(3, *r);
  z->pf = parity(*r);
  z->nf = 0;
}

// The I/O block instructions share one flag rule: S/Z/X/Y follow the
// decremented B as after a DEC B, N copies bit 7 of the port or memory
// byte, H and C are set when the 9-bit pairing k of that byte with its
// neighbouring register overflows past 255, and PV is the parity of
// (k & 7) xor the decremented B (Sean Young, The Undocumented Z80
// Documented, section 4.3: k pairs the byte with L after the HL step for
// the OUT pair, with C + 1 for INI, with C - 1 for IND).
static inline void block_io_flags(z80* const z, uint16_t k, uint8_t data) {
  z->sf = z->b >> 7;
  z->zf = z->b == 0;
  z->yf = GET_BIT(5, z->b);
  z->hf = k > 255;
  z->xf = GET_BIT(3, z->b);
  z->pf = parity((uint8_t)((k & 7) ^ z->b));
  z->nf = data >> 7;
  z->cf = k > 255;
  z->flags_written = 1;
}

// On a repeating INIR/INDR/OTIR/OTDR iteration the rewound instruction
// re-executes, so the plain flags above are recomputed on the next pass;
// the extra states that rewind the PC still leave their mark on H and PV
// first (the Z80Decoder notes describe this for interrupted block
// instructions), on top of the X/Y override, while the last iteration
// (B reaches 0) keeps the plain single-step result. B here is already
// decremented, CF the plain carry, data the port or memory byte.
static inline void block_io_repeat_hp(z80* const z, uint8_t data) {
  if (z->cf) {
    if (data & 0x80) {
      z->pf ^= parity((uint8_t)((z->b - 1) & 0x7)) ^ 1;
      z->hf = (z->b & 0x0F) == 0x00;
    } else {
      z->pf ^= parity((uint8_t)((z->b + 1) & 0x7)) ^ 1;
      z->hf = (z->b & 0x0F) == 0x0F;
    }
  } else {
    z->pf ^= parity((uint8_t)(z->b & 0x7)) ^ 1;
  }
}

static uint8_t ini(z80* const z) {
  // MEMPTR comes from BC as it was before B is decremented
  // (memptr_eng.txt: INI MEMPTR = BC_before_decrementing_B + 1).
  // The second fetch closes with one internal T ahead of the port read.
  internal_t_states(z, 1);
  uint16_t bc_before = get_bc(z);
  uint8_t val = port_rd(z, bc_before);
  wb(z, get_hl(z), val);
  set_hl(z, get_hl(z) + 1);
  z->b -= 1;
  block_io_flags(z, val + (uint16_t)((z->c + 1) & 0xFF), val);
  z->mem_ptr = bc_before + 1;
  return val;
}

static uint8_t ind(z80* const z) {
  // IND MEMPTR = BC_before_decrementing_B - 1 (memptr_eng.txt).
  internal_t_states(z, 1);
  uint16_t bc_before = get_bc(z);
  uint8_t val = port_rd(z, bc_before);
  wb(z, get_hl(z), val);
  set_hl(z, get_hl(z) - 1);
  z->b -= 1;
  block_io_flags(z, val + (uint16_t)((z->c - 1) & 0xFF), val);
  z->mem_ptr = bc_before - 1;
  return val;
}

static uint8_t outi(z80* const z) {
  // B is decremented before the port is accessed, so the port address
  // carries the decremented B (unlike INI/IND, which use BC before the
  // decrement). The Amstrad CPC compendium relies on this: CPC code loads
  // B with the port's high byte + 1 before OUTI/OUTD.
  // The second fetch closes with one internal T ahead of the (HL) read.
  internal_t_states(z, 1);
  uint8_t val = rb(z, get_hl(z));
  z->b -= 1;
  port_wr(z, get_bc(z), val);
  set_hl(z, get_hl(z) + 1);
  block_io_flags(z, val + z->l, val);
  z->mem_ptr = get_bc(z) + 1;
  return val;
}

static uint8_t outd(z80* const z) {
  internal_t_states(z, 1);
  uint8_t val = rb(z, get_hl(z));
  z->b -= 1;
  port_wr(z, get_bc(z), val);
  set_hl(z, get_hl(z) - 1);
  block_io_flags(z, val + z->l, val);
  z->mem_ptr = get_bc(z) - 1;
  return val;
}

static void daa(z80* const z) {
  // "When this instruction is executed, the A register is BCD corrected
  // using the  contents of the flags. The exact process is the following:
  // if the least significant four bits of A contain a non-BCD digit
  // (i. e. it is greater than 9) or the H flag is set, then $06 is
  // added to the register. Then the four most significant bits are
  // checked. If this more significant digit also happens to be greater
  // than 9 or the C flag is set, then $60 is added."
  // > http://z80-heaven.wikidot.com/instructions-set:daa
  uint8_t correction = 0;

  if ((z->a & 0x0F) > 0x09 || z->hf) {
    correction += 0x06;
  }

  if (z->a > 0x99 || z->cf) {
    correction += 0x60;
    z->cf = 1;
  }

  const bool substraction = z->nf;
  if (substraction) {
    z->hf = z->hf && (z->a & 0x0F) < 0x06;
    z->a -= correction;
  } else {
    z->hf = (z->a & 0x0F) > 0x09;
    z->a += correction;
  }

  z->sf = z->a >> 7;
  z->zf = z->a == 0;
  z->pf = parity(z->a);
  z->flags_written = 1;
  z->xf = GET_BIT(3, z->a);
  z->yf = GET_BIT(5, z->a);
}

static inline uint16_t displace(
    z80* const z, uint16_t base_addr, int8_t displacement) {
  const uint16_t addr = base_addr + displacement;
  z->mem_ptr = addr;
  return addr;
}

// A prefix byte just fetched (or just arrived on the bus): its own step
// charge, an R bump, a cleared Q latch, and the state the next step
// decodes. The charge is the timing table's entry for that byte, the same
// cost the old prefix loop paid per further prefix. No interrupt is
// accepted at the boundary after a prefix step.
static inline void take_prefix(z80* const z, uint8_t pending) {
  // One M1 fetch costs P whatever the prefix byte is (cyc_ddfd[CB] is 0:
  // the CB byte's fetch is paid here, its handler subtracts P again).
  if (cyc_table_now(z)) z->cyc += z->timing->cyc_ddfd[0xDD];
  inc_r(z);
  q_clear(z);
  z->pending_prefix = pending;
  z->int_accept = Z80_ACCEPT_NONE;
}

static void __attribute__((noinline)) acknowledge_interrupts(z80* const z) {
  // An acknowledge is charged like a step, from the slot the next opcode
  // fetch would have sampled to the slot after the acknowledge. The start
  // slot is recorded up front so the end charge below spans the whole
  // acknowledge, IM 0's injected instruction included (a prefixed one's
  // follow-on steps charge their own spans). Both ends use the
  // free phase read from the live mask here, at acknowledge entry, not
  // the phase the step latched, so a callback that changed the mask
  // during the step moves the acknowledge with it. Each accepted
  // acknowledge relatches the step latch to its own decision, so a mask
  // with no single free phase sends the whole acknowledge to the table.
  const bool ack_latched_derived = !cyc_table_now(z);
  const unsigned ack_free_phase =
      ack_latched_derived ? wait_free_phase(z->periodic_wait_mask) : 0;
  // A mask changed mid-step to one without a single free phase gives no
  // slot to align to: that acknowledge keeps its table charge.
  const bool ack_derived = ack_latched_derived && ack_free_phase < 4;
  const unsigned long ack_start_slot =
      ack_derived ? align_free_slot(z->t_counter + 1, ack_free_phase) : 0;
  // A prefix step takes no interrupt at its boundary: NMI stays latched
  // in nmi_pending, INT stays pending. This covers the trailing check and
  // a host-driven z80_check_interrupt() alike.
  if (z->int_accept == Z80_ACCEPT_NONE) {
    return;
  }
  // NMI is recognised at the end of every instruction, whatever the
  // interrupt flip-flops say -- so also right after EI.
  if (z->nmi_pending) {
    z->cyc_derived_step = ack_derived;
    // The HALT output pin rises on the clock fall in the last T of the
    // last halt-state cycle, half a T after the rising edge that sampled
    // the interrupt. Reset never reports through the fork (z80_init clears
    // the hook); the host raises the pin itself.
    if (z->halted && z->halt_line != NULL)
      z->halt_line(z->userdata, false, 2 * z->int_sample_point + 1);
    z->halted = 0;
    z->iff1 = 0;
    z->int_accept = Z80_ACCEPT_ALL;
    q_clear(z);
    z->ld_a_ir_late_pv = 0;
    const uint8_t nmi_r_before = z->r;
    inc_r(z);

    // The acknowledge M1 answers with no host memory callback of its own; call()
    // carries one of its internal T, the rest runs here up front.
    begin_cycle(z, Z80_CYCLE_OPCODE_FETCH, z->pc, 0, Z80_READ_M1);
    apply_sampled_waits(z, z->t_counter + 1);
    z->t_counter += 4;
    issue_refresh(z, nmi_r_before);
    if (!ack_derived)
      z->cyc += z->timing->nmi_ack;
    call(z, 0x66);
    if (ack_derived)
      z->cyc += (align_free_slot(z->t_counter + 1, ack_free_phase) -
          ack_start_slot) / 4;
    // The edge latch is held clear for the whole response, from this
    // M1's first T to the last T of the second push: an edge that fell
    // inside it is lost, so the latch clears here, at the response's
    // end. An edge from the handler's first T on belongs to the next
    // instruction's boundary and counts again.
    z->nmi_pending = 0;
    return;
  }

  // "When an EI instruction is executed, any pending interrupt request
  // is not accepted until after the instruction following EI is executed."
  // EI sets NMI_ONLY for the whole boundary after it, however often the
  // host checks it (z80_check_interrupt()); the next step's entry sets
  // ALL again when its own instruction runs. Whether NMI is really
  // accepted right after EI is unsourced -- that is a hardware question
  // (Young's z80-documented only says no interrupts are accepted right
  // after EI or DI).
  if (z->int_accept == Z80_ACCEPT_NMI_ONLY) {
    return;
  }

  if (z->int_pending && z->iff1) {
    z->cyc_derived_step = ack_derived;
    z->int_pending = 0;
    // The HALT output pin rises on the clock fall in the last T of the
    // last halt-state cycle (see the NMI path above).
    if (z->halted && z->halt_line != NULL)
      z->halt_line(z->userdata, false, 2 * z->int_sample_point + 1);
    z->halted = 0;
    z->iff1 = 0;
    z->iff2 = 0;
    z->int_accept = Z80_ACCEPT_ALL;
    // accepting the interrupt drops the running instruction's flag
    // state; the call (or the IM 0 instruction below) latches Q itself.
    q_clear(z);
    // NMOS: LD A,I / LD A,R leave P/V = 0 when a maskable interrupt is
    // accepted at their end (Zilog Z80 Family Q&A). NMI leaves IFF2
    // alone, so it leaves P/V alone. Zilog's CMOS part fixed this;
    // other vendors' later parts differ.
    if (z->ld_a_ir_late_pv && z->nmos_ld_a_ir_bug)
      z->pf = 0;
    z->ld_a_ir_late_pv = 0;

    switch (z->interrupt_mode) {
    case 0: {
      // The first byte is read in the INTA M1 cycle, through the I/O
      // callback. PC stays frozen at its pre-interrupt value for the
      // whole instruction; bytes after the first are follow-on INTA
      // cycles (when issued, see im0_followon_cycles) or operand memory
      // reads at the frozen PC. R is refreshed once per M1 by exec_opcode
      // and the prefix handlers.
      //
      // On the sampled-slots source the span below covers the whole
      // acknowledge, injected instruction included, up to the first
      // prefix byte; the follow-on steps charge their own spans.
      const uint8_t ack_byte = inta(z, z->r, true);
      if (!ack_derived)
        z->cyc += z->timing->int_ack_im0;
      z->im0_active = 1;
      q_clear(z);
      // The bus byte runs the same prefix logic as a fetched byte: a
      // prefix leaves its state pending and the bus active for the
      // follow-on steps, anything else runs at once. A prefix vector is
      // unreachable on the board (the classic vector is 0xFF, the Plus
      // vector even, so neither is a prefix byte); only a host-driven bus
      // like the chainim0 test stages one.
      if (ack_byte == 0xCB)
        take_prefix(z, Z80_PREFIX_CB);
      else if (ack_byte == 0xED)
        take_prefix(z, Z80_PREFIX_ED);
      else if (ack_byte == 0xDD)
        take_prefix(z, Z80_PREFIX_DD);
      else if (ack_byte == 0xFD)
        take_prefix(z, Z80_PREFIX_FD);
      else
        exec_opcode(z, ack_byte);
      if (z->pending_prefix == Z80_PREFIX_NONE) {
        z->im0_active = 0;
        // The off-bus instruction latches Q like any step does: without
        // this a host-driven check would leave the pre-step latch behind
        // while the in-step check leaves the instruction's flags.
        z->q = z->flags_written ? get_f(z) : 0;
      }
      if (ack_derived)
        z->cyc += (align_free_slot(z->t_counter + 1, ack_free_phase) -
            ack_start_slot) / 4;
      break;
    }

    case 1: {
      const uint8_t im1_r_before = z->r;
      inc_r(z);
      // Same shape as NMI above: one internal T in call(), the INTA cycle
      // up front, on the bus through the I/O callback.
      (void)inta(z, im1_r_before, true);
      if (!ack_derived)
        z->cyc += z->timing->int_ack_im1;
      call(z, 0x38);
      if (ack_derived)
        z->cyc += (align_free_slot(z->t_counter + 1, ack_free_phase) -
            ack_start_slot) / 4;
      break;
    }

    case 2: {
      const uint8_t im2_r_before = z->r;
      inc_r(z);
      // The acknowledge runs on the bus: the INTA cycle (through the I/O
      // callback), one internal T, then the two stack pushes back to
      // back, then the two vector-table reads back to back. Not call()
      // above: the jump target is only known after the reads, so the
      // pushes run first.
      // The vector byte is on the data bus only for the acknowledge
      // cycle, so latch the byte it returns: a device raising later
      // in the acknowledge must not change the vector of the interrupt
      // already taken. The pushes and the vector-table reads below keep
      // their cycles; only which byte forms the table address is fixed.
      const uint8_t ack_data = inta(z, im2_r_before, true);
      internal_t_states(z, 1);
      if (!ack_derived)
        z->cyc += z->timing->int_ack_im2;
      pushw(z, z->pc);
      // The jump address's high byte comes from the next address with
      // a 16-bit carry, as the other emulators do: vector byte 0xFF
      // reads (I+1):00, not I:00. Not confirmed on hardware.
      const uint16_t addr_lo = (uint16_t)(z->i << 8) | ack_data;
      const uint16_t addr_hi = (uint16_t)(addr_lo + 1);
      // im2_vector -- the two IM2 vector-table reads. Low byte
      // first, as the Z80 bus does, sequenced explicitly: the old single
      // expression left the two rb() calls unsequenced.
      const uint8_t vec_lo = rb_im2(z, addr_lo);
      const uint8_t vec_hi = rb_im2(z, addr_hi);
      const uint16_t vec = (uint16_t)(vec_hi << 8) | vec_lo;
      z->pc = vec;
      z->mem_ptr = vec;
      if (ack_derived)
        z->cyc += (align_free_slot(z->t_counter + 1, ack_free_phase) -
            ack_start_slot) / 4;
      break;
    }

    default:
      fprintf(stderr, "unsupported interrupt mode %d\n", z->interrupt_mode);
      break;
    }

    // The NMI flip-flop is tested on the rise of the last T of every
    // instruction and of every interrupt response: an edge that fell
    // during this response is taken now, off the handler address this
    // response reached (that fetch is discarded). The sample point
    // moves to this response's last T so a host ticking the board to it
    // and calling z80_check_interrupt() again sees the same boundary.
    // A mode 0 prefix byte handed over here is not the end of the
    // response: no move, no test -- the follow-on step ends with the
    // normal check.
    if (z->pending_prefix == Z80_PREFIX_NONE) {
      z->int_sample_point = z->t_counter - 1;
      if (!z->int_check_by_host && z->nmi_pending)
        acknowledge_interrupts(z);
    }
    return;
  }
}

static inline void process_interrupts(z80* const z) {
  // Nothing to accept at this boundary: skip the acknowledge set-up.
  if (z->int_accept == Z80_ACCEPT_NONE ||
      (!z->nmi_pending &&
       !(z->int_accept == Z80_ACCEPT_ALL && z->int_pending && z->iff1)))
    return;
  acknowledge_interrupts(z);
}

// MARK: interface
// initialises a z80 struct. Note that memory_read, memory_write,
// io_request and userdata must be manually set by the user afterwards.
void z80_init(z80* const z) {
  z->memory_read = NULL;
  z->memory_write = NULL;
  z->debug_peek = NULL;
  z->io_request = NULL;
  z->int_check_by_host = false;
  z->im0_active = 0;
  z->im0_followon_cycles = 1;
  z->refresh = NULL;
  z->halt_line = NULL;
  z->userdata = NULL;

  z->cyc = 0;
  z->t_counter = 0;
  z->cycle.lines_low = 0;
  z->cycle.read_purpose = 0;
  z->cycle.address = 0;
  z->cycle.data_out = 0;
  z->cycle.first_tstate = 0;
  z->cycle.wait_sample_tstate = 0;
  z->cycle.step_first_sample_tstate = 0;
  z->periodic_wait_mask = 0;
  z->int_sample_point = 0;
  z->timing = &z80_timing_generic;
  z->vendor = Z80_VENDOR_ZILOG;
  z->cyc_source = Z80_CYC_FROM_TABLE;
  z->cyc_derived_step = 0;

  z->pc = 0;
  z->sp = 0xFFFF;
  z->ix = 0;
  z->iy = 0;
  z->mem_ptr = 0;
  z->q = 0;
  z->flags_written = 0;
  z->ld_a_ir_late_pv = 0;
  z->nmos_ld_a_ir_bug = 1;

  // af and sp are set to 0xFFFF after reset,
  // and the other values are undefined (z80-documented)
  z->a = 0xFF;
  z->b = 0;
  z->c = 0;
  z->d = 0;
  z->e = 0;
  z->h = 0;
  z->l = 0;

  z->a_ = 0;
  z->b_ = 0;
  z->c_ = 0;
  z->d_ = 0;
  z->e_ = 0;
  z->h_ = 0;
  z->l_ = 0;
  z->f_ = 0;

  z->i = 0;
  z->r = 0;

  z->sf = 1;
  z->zf = 1;
  z->yf = 1;
  z->hf = 1;
  z->xf = 1;
  z->pf = 1;
  z->nf = 1;
  z->cf = 1;

  z->pending_prefix = Z80_PREFIX_NONE;
  z->int_accept = Z80_ACCEPT_ALL;
  z->interrupt_mode = 0;
  z->iff1 = 0;
  z->iff2 = 0;
  z->halted = 0;
  z->int_pending = 0;
  z->nmi_pending = 0;
}

// The running cycle's strobe windows, in half-T counts from the cycle's
// own first T and WAIT sample slot (see z80.h). The host reads these
// inside a bus callback from the cycle record, so the values are the
// running cycle's own even once the core has moved on.
z80_strobe_window_t z80_iorq_window(const z80_bus_cycle_t* const cycle) {
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE) {
    const z80_strobe_window_t w = {
      2 * cycle->first_tstate + 5, 2 * (cycle->wait_sample_tstate + 1)
    };
    return w;
  }
  const z80_strobe_window_t w = {
    2 * cycle->first_tstate + 2, 2 * cycle->wait_sample_tstate + 3
  };
  return w;
}

z80_strobe_window_t z80_write_window(const z80_bus_cycle_t* const cycle) {
  const z80_strobe_window_t w = {
    2 * cycle->first_tstate + 3, 2 * cycle->wait_sample_tstate + 3
  };
  return w;
}

// executes the next instruction in memory + handles interrupts
// Forced inline: the per-step call overhead is measurable on the CPC's 1 us loop.
// The spelling differs by compiler: the C99 inline form draws Clang 23's
// -Wstatic-in-inline (a C2y-extension warning, fatal only under -Werror)
// for calling the file-static helpers below, while always_inline wants the
// inline keyword, so each compiler gets the form it accepts warning-free.
// The generated code is the same either way (always_inline decides the inlining).
#if defined(__clang__)
__attribute__((always_inline)) void z80_step(z80* const z) {
#else
__attribute__((always_inline)) inline void z80_step(z80* const z) {
#endif
  z->int_accept = Z80_ACCEPT_ALL;
  z->flags_written = 0;
  z->ld_a_ir_late_pv = 0;
  // When deriving the cycle count from the WAIT-sampled slots, the charge
  // spans from the step's own M1 sample slot to the next step's. On the
  // halted path the fetch runs; the slot is the one the fetch uses.
  // The mode is latched here for the whole step (cyc_derived_step): the
  // charge sites below read the latch, so they agree with this span even
  // if a callback changes the mask or source mid-step. The follow-on step
  // of a prefixed IM 0 instruction is charged from its own sampled slots
  // like any other step. On the per-prefix-step core the acknowledge
  // step's span and the follow-on step's span are adjacent: the first
  // INTA ends one T before a free slot, so the follow-on step starts at
  // the slot where the acknowledge ended, and the two spans sum to the
  // whole instruction's span.
  const bool derived_now = cyc_derived_now(z);
  z->cyc_derived_step = derived_now;
  const unsigned free_phase = derived_now ? wait_free_phase(z->periodic_wait_mask) : 0;
  // The step's M1 sample slot: the first slot at or after one T past the
  // entry counter that the mask leaves free (entry T plus one when the
  // mask stretches nothing). This reads the mask itself, not the
  // derived-mode latch above (which is 0 outside derived mode): the slot
  // is set on both cycle-count sources. The derived charge below spans
  // from this same slot, so both agree even if a callback changes the
  // mask or the source mid-step; acknowledges never rewrite it, so it
  // still names the instruction's own slot after a trailing acknowledge.
  z->cycle.step_first_sample_tstate = first_free_slot(z->t_counter + 1, z->periodic_wait_mask);
  const unsigned long start_slot = derived_now ? z->cycle.step_first_sample_tstate : 0;
  if (z->halted) {
    // A halted CPU runs one M1 cycle per step: the byte after HALT is read
    // and discarded, PC unchanged, then a NOP runs for the table charge
    // and the R increment.
    begin_cycle(z, Z80_CYCLE_OPCODE_FETCH, z->pc, 0, Z80_READ_HALT_M1);
    apply_sampled_waits(z, z->t_counter + 1);
    z->t_counter += 4;
    (void)z->memory_read(z->userdata, &z->cycle);
    issue_refresh(z, z->r);
    exec_opcode(z, 0x00);
  } else if (z->pending_prefix == Z80_PREFIX_DDCB ||
      z->pending_prefix == Z80_PREFIX_FDCB) {
    // The DDCB step: the prefix bytes are behind us, so there is no M1
    // and no R increment. The displacement and the final op arrive as
    // operand reads, with two internal T between the op and the
    // (IX/IY+d) access. The two paid prefix charges come off first, so
    // the step lands the table's per-op cost.
    const bool is_dd = z->pending_prefix == Z80_PREFIX_DDCB;
    uint16_t* const iz = is_dd ? &z->ix : &z->iy;
    z->pending_prefix = Z80_PREFIX_NONE;
    if (cyc_table_now(z)) {
      z->cyc -= z->timing->cyc_ddfd[is_dd ? 0xDD : 0xFD];
      z->cyc -= z->timing->cyc_ddfd[0xDD];
    }
    const uint16_t addr = displace(z, *iz, nextb(z));
    const uint8_t op = nextb(z);
    internal_t_states(z, 2);
    exec_opcode_dcb(z, op, addr);
  } else {
    const uint8_t pending = z->pending_prefix;
    const uint8_t opcode = fetchb(z); // M1 opcode fetch
    if (pending == Z80_PREFIX_NONE) {
      if (opcode == 0xCB)
        take_prefix(z, Z80_PREFIX_CB);
      else if (opcode == 0xED)
        take_prefix(z, Z80_PREFIX_ED);
      else if (opcode == 0xDD)
        take_prefix(z, Z80_PREFIX_DD);
      else if (opcode == 0xFD)
        take_prefix(z, Z80_PREFIX_FD);
      else
        exec_opcode(z, opcode);
    } else if (pending == Z80_PREFIX_CB) {
      z->pending_prefix = Z80_PREFIX_NONE;
      if (cyc_table_now(z)) z->cyc -= z->timing->cyc_ddfd[0xDD];
      exec_opcode_cb(z, opcode);
    } else if (pending == Z80_PREFIX_ED) {
      z->pending_prefix = Z80_PREFIX_NONE;
      if (cyc_table_now(z)) z->cyc -= z->timing->cyc_ddfd[0xDD];
      exec_opcode_ed(z, opcode);
    } else {
      // DD/FD: the earlier prefix counts only until another prefix (or
      // the CB tail state) replaces it. Anything else runs indexed, with
      // the plain opcode through the default path.
      uint16_t* const iz = (pending == Z80_PREFIX_DD) ? &z->ix : &z->iy;
      if (opcode == 0xDD)
        take_prefix(z, Z80_PREFIX_DD);
      else if (opcode == 0xFD)
        take_prefix(z, Z80_PREFIX_FD);
      else if (opcode == 0xED)
        take_prefix(z, Z80_PREFIX_ED);
      else if (opcode == 0xCB)
        take_prefix(z, (pending == Z80_PREFIX_DD) ?
            Z80_PREFIX_DDCB : Z80_PREFIX_FDCB);
      else {
        z->pending_prefix = Z80_PREFIX_NONE;
        if (cyc_table_now(z))
          z->cyc -= z->timing->cyc_ddfd[pending == Z80_PREFIX_DD ? 0xDD : 0xFD];
        exec_opcode_ddfd(z, opcode, iz);
      }
    }
  }
  // The bus is idle again: an instruction that just ended leaves the
  // IM 0 bus, while a prefix step stays on it for the follow-on bytes.
  if (z->pending_prefix == Z80_PREFIX_NONE)
    z->im0_active = 0;

  // The derived instruction charge lands before the INT sample point and
  // any acknowledge, so acknowledges see before + instruction as with the
  // table, while every acknowledge is charged from its own sampled slots.
  if (derived_now)
    z->cyc += (align_free_slot(z->t_counter + 1, free_phase) - start_slot) / 4;

  // The T at which the core samples INT: the last T of the stepped
  // instruction, before any acknowledge. The host ticks the board up to
  // this T before checking interrupts; until it does, the trailing check
  // below keeps today's whole-instruction behaviour.
  z->int_sample_point = z->t_counter - 1;

  // With int_check_by_host the host runs the check itself once its INT and
  // NMI inputs reflect the recorded sample point; otherwise check at once.
  if (!z->int_check_by_host)
    process_interrupts(z);

  // The Q latch: F when the step wrote the flags, else 0.
  z->q = z->flags_written ? get_f(z) : 0;
}

void z80_check_interrupt(z80* const z) {
  process_interrupts(z);
}

void z80_add_wait_states(z80* const z, unsigned n) {
  if (n == 0)
    return;
  const unsigned long t_before = z->t_counter;
  z->t_counter += n;
  // The device released WAIT, but the board can still hold it: resume
  // sampling the periodic mask from the cycle's own clear sample slot
  // plus the held T, stretching to the next clear slot like any bus
  // cycle does. The n == 0 guard stays: before any bus cycle ran, the
  // recorded slot is the reset value, not a real clear slot, so even a
  // zero hold would stretch on a mask with bit 0 set.
  apply_sampled_waits(z, z->cycle.wait_sample_tstate + n);
  // A wait state the CPU has run is part of the running bus cycle, so
  // the cycle count follows the stretch just applied, rounded up to a
  // whole table unit. On the WAIT-slot source the step's own span
  // already covers the stretch (z80.c, the derived charge), so nothing
  // is added there. The step-entry latch picks the source, so a mask or
  // source change inside the step cannot split the charge.
  if (cyc_table_now(z)) {
    unsigned unit = z->timing->t_states_per_cycle_unit;
    if (unit == 0)
      unit = 1;
    z->cyc += (z->t_counter - t_before + unit - 1) / unit;
  }
}

// outputs to stdout a debug trace of the emulator
void z80_debug_output(z80* const z) {
  printf("PC: %04X, AF: %04X, BC: %04X, DE: %04X, HL: %04X, SP: %04X, "
         "IX: %04X, IY: %04X, I: %02X, R: %02X",
      z->pc, (z->a << 8) | get_f(z), get_bc(z), get_de(z), get_hl(z), z->sp,
      z->ix, z->iy, z->i, z->r);

  printf("\t(%02X %02X %02X %02X), cyc: %lu\n",
      // debug -- peeks at the next four bytes, never bus cycles.
      z->debug_peek ? z->debug_peek(z->userdata, z->pc) : 0,
      z->debug_peek ? z->debug_peek(z->userdata, z->pc + 1) : 0,
      z->debug_peek ? z->debug_peek(z->userdata, z->pc + 2) : 0,
      z->debug_peek ? z->debug_peek(z->userdata, z->pc + 3) : 0, z->cyc);
}

// function to call when an NMI is to be serviced
void z80_gen_nmi(z80* const z) {
  z->nmi_pending = 1;
}

// function to call when an INT is to be serviced
void z80_gen_int(z80* const z) {
  z->int_pending = 1;
}

// drives the INT pin: low asserts a maskable interrupt request
void z80_set_int_line(z80* const z, bool low) {
  z->int_pending = low;
}

// executes a non-prefixed opcode
void exec_opcode(z80* const z, uint8_t opcode) {
  if (cyc_table_now(z)) z->cyc += z->timing->cyc_00[opcode];
  inc_r(z);

  switch (opcode) {
  case 0x7F: z->a = z->a; break; // ld a,a
  case 0x78: z->a = z->b; break; // ld a,b
  case 0x79: z->a = z->c; break; // ld a,c
  case 0x7A: z->a = z->d; break; // ld a,d
  case 0x7B: z->a = z->e; break; // ld a,e
  case 0x7C: z->a = z->h; break; // ld a,h
  case 0x7D: z->a = z->l; break; // ld a,l

  case 0x47: z->b = z->a; break; // ld b,a
  case 0x40: z->b = z->b; break; // ld b,b
  case 0x41: z->b = z->c; break; // ld b,c
  case 0x42: z->b = z->d; break; // ld b,d
  case 0x43: z->b = z->e; break; // ld b,e
  case 0x44: z->b = z->h; break; // ld b,h
  case 0x45: z->b = z->l; break; // ld b,l

  case 0x4F: z->c = z->a; break; // ld c,a
  case 0x48: z->c = z->b; break; // ld c,b
  case 0x49: z->c = z->c; break; // ld c,c
  case 0x4A: z->c = z->d; break; // ld c,d
  case 0x4B: z->c = z->e; break; // ld c,e
  case 0x4C: z->c = z->h; break; // ld c,h
  case 0x4D: z->c = z->l; break; // ld c,l

  case 0x57: z->d = z->a; break; // ld d,a
  case 0x50: z->d = z->b; break; // ld d,b
  case 0x51: z->d = z->c; break; // ld d,c
  case 0x52: z->d = z->d; break; // ld d,d
  case 0x53: z->d = z->e; break; // ld d,e
  case 0x54: z->d = z->h; break; // ld d,h
  case 0x55: z->d = z->l; break; // ld d,l

  case 0x5F: z->e = z->a; break; // ld e,a
  case 0x58: z->e = z->b; break; // ld e,b
  case 0x59: z->e = z->c; break; // ld e,c
  case 0x5A: z->e = z->d; break; // ld e,d
  case 0x5B: z->e = z->e; break; // ld e,e
  case 0x5C: z->e = z->h; break; // ld e,h
  case 0x5D: z->e = z->l; break; // ld e,l

  case 0x67: z->h = z->a; break; // ld h,a
  case 0x60: z->h = z->b; break; // ld h,b
  case 0x61: z->h = z->c; break; // ld h,c
  case 0x62: z->h = z->d; break; // ld h,d
  case 0x63: z->h = z->e; break; // ld h,e
  case 0x64: z->h = z->h; break; // ld h,h
  case 0x65: z->h = z->l; break; // ld h,l

  case 0x6F: z->l = z->a; break; // ld l,a
  case 0x68: z->l = z->b; break; // ld l,b
  case 0x69: z->l = z->c; break; // ld l,c
  case 0x6A: z->l = z->d; break; // ld l,d
  case 0x6B: z->l = z->e; break; // ld l,e
  case 0x6C: z->l = z->h; break; // ld l,h
  case 0x6D: z->l = z->l; break; // ld l,l

  case 0x7E: z->a = rb(z, get_hl(z)); break; // ld a,(hl)
  case 0x46: z->b = rb(z, get_hl(z)); break; // ld b,(hl)
  case 0x4E: z->c = rb(z, get_hl(z)); break; // ld c,(hl)
  case 0x56: z->d = rb(z, get_hl(z)); break; // ld d,(hl)
  case 0x5E: z->e = rb(z, get_hl(z)); break; // ld e,(hl)
  case 0x66: z->h = rb(z, get_hl(z)); break; // ld h,(hl)
  case 0x6E: z->l = rb(z, get_hl(z)); break; // ld l,(hl)

  case 0x77: wb(z, get_hl(z), z->a); break; // ld (hl),a
  case 0x70: wb(z, get_hl(z), z->b); break; // ld (hl),b
  case 0x71: wb(z, get_hl(z), z->c); break; // ld (hl),c
  case 0x72: wb(z, get_hl(z), z->d); break; // ld (hl),d
  case 0x73: wb(z, get_hl(z), z->e); break; // ld (hl),e
  case 0x74: wb(z, get_hl(z), z->h); break; // ld (hl),h
  case 0x75: wb(z, get_hl(z), z->l); break; // ld (hl),l

  case 0x3E: z->a = nextb(z); break; // ld a,*
  case 0x06: z->b = nextb(z); break; // ld b,*
  case 0x0E: z->c = nextb(z); break; // ld c,*
  case 0x16: z->d = nextb(z); break; // ld d,*
  case 0x1E: z->e = nextb(z); break; // ld e,*
  case 0x26: z->h = nextb(z); break; // ld h,*
  case 0x2E: z->l = nextb(z); break; // ld l,*
  case 0x36: wb(z, get_hl(z), nextb(z)); break; // ld (hl),*

  case 0x0A:
    z->a = rb(z, get_bc(z));
    z->mem_ptr = get_bc(z) + 1;
    break; // ld a,(bc)
  case 0x1A:
    z->a = rb(z, get_de(z));
    z->mem_ptr = get_de(z) + 1;
    break; // ld a,(de)
  case 0x3A: {
    const uint16_t addr = nextw(z);
    z->a = rb(z, addr);
    z->mem_ptr = addr + 1;
  } break; // ld a,(**)

  case 0x02:
    wb(z, get_bc(z), z->a);
    z->mem_ptr = (z->a << 8) | ((get_bc(z) + 1) & 0xFF);
    break; // ld (bc),a

  case 0x12:
    wb(z, get_de(z), z->a);
    z->mem_ptr = (z->a << 8) | ((get_de(z) + 1) & 0xFF);
    break; // ld (de),a

  case 0x32: {
    const uint16_t addr = nextw(z);
    wb(z, addr, z->a);
    z->mem_ptr = (z->a << 8) | ((addr + 1) & 0xFF);
  } break; // ld (**),a

  case 0x01: set_bc(z, nextw(z)); break; // ld bc,**
  case 0x11: set_de(z, nextw(z)); break; // ld de,**
  case 0x21: set_hl(z, nextw(z)); break; // ld hl,**
  case 0x31: z->sp = nextw(z); break; // ld sp,**

  case 0x2A: {
    const uint16_t addr = nextw(z);
    set_hl(z, rw(z, addr));
    z->mem_ptr = addr + 1;
  } break; // ld hl,(**)

  case 0x22: {
    const uint16_t addr = nextw(z);
    ww(z, addr, get_hl(z));
    z->mem_ptr = addr + 1;
  } break; // ld (**),hl

  // ld sp,hl runs 2 T past its fetch, like inc/dec qq above.
  case 0xF9: internal_t_states(z, 2); z->sp = get_hl(z); break; // ld sp,hl

  case 0xEB: {
    const uint16_t de = get_de(z);
    set_de(z, get_hl(z));
    set_hl(z, de);
  } break; // ex de,hl

  case 0xE3: {
    // The two stack reads run back to back; one internal T turns the bus
    // around to the two writes, which close with two trailing internal T.
    const uint16_t val = rw(z, z->sp);
    internal_t_states(z, 1);
    ww_hi_first(z, z->sp, get_hl(z));
    internal_t_states(z, 2);
    set_hl(z, val);
    z->mem_ptr = val;
  } break; // ex (sp),hl

  case 0x87: z->a = addb(z, z->a, z->a, 0); break; // add a,a
  case 0x80: z->a = addb(z, z->a, z->b, 0); break; // add a,b
  case 0x81: z->a = addb(z, z->a, z->c, 0); break; // add a,c
  case 0x82: z->a = addb(z, z->a, z->d, 0); break; // add a,d
  case 0x83: z->a = addb(z, z->a, z->e, 0); break; // add a,e
  case 0x84: z->a = addb(z, z->a, z->h, 0); break; // add a,h
  case 0x85: z->a = addb(z, z->a, z->l, 0); break; // add a,l
  case 0x86: z->a = addb(z, z->a, rb(z, get_hl(z)), 0); break; // add a,(hl)
  case 0xC6: z->a = addb(z, z->a, nextb(z), 0); break; // add a,*

  case 0x8F: z->a = addb(z, z->a, z->a, z->cf); break; // adc a,a
  case 0x88: z->a = addb(z, z->a, z->b, z->cf); break; // adc a,b
  case 0x89: z->a = addb(z, z->a, z->c, z->cf); break; // adc a,c
  case 0x8A: z->a = addb(z, z->a, z->d, z->cf); break; // adc a,d
  case 0x8B: z->a = addb(z, z->a, z->e, z->cf); break; // adc a,e
  case 0x8C: z->a = addb(z, z->a, z->h, z->cf); break; // adc a,h
  case 0x8D: z->a = addb(z, z->a, z->l, z->cf); break; // adc a,l
  case 0x8E: z->a = addb(z, z->a, rb(z, get_hl(z)), z->cf); break; // adc a,(hl)
  case 0xCE: z->a = addb(z, z->a, nextb(z), z->cf); break; // adc a,*

  case 0x97: z->a = subb(z, z->a, z->a, 0); break; // sub a,a
  case 0x90: z->a = subb(z, z->a, z->b, 0); break; // sub a,b
  case 0x91: z->a = subb(z, z->a, z->c, 0); break; // sub a,c
  case 0x92: z->a = subb(z, z->a, z->d, 0); break; // sub a,d
  case 0x93: z->a = subb(z, z->a, z->e, 0); break; // sub a,e
  case 0x94: z->a = subb(z, z->a, z->h, 0); break; // sub a,h
  case 0x95: z->a = subb(z, z->a, z->l, 0); break; // sub a,l
  case 0x96: z->a = subb(z, z->a, rb(z, get_hl(z)), 0); break; // sub a,(hl)
  case 0xD6: z->a = subb(z, z->a, nextb(z), 0); break; // sub a,*

  case 0x9F: z->a = subb(z, z->a, z->a, z->cf); break; // sbc a,a
  case 0x98: z->a = subb(z, z->a, z->b, z->cf); break; // sbc a,b
  case 0x99: z->a = subb(z, z->a, z->c, z->cf); break; // sbc a,c
  case 0x9A: z->a = subb(z, z->a, z->d, z->cf); break; // sbc a,d
  case 0x9B: z->a = subb(z, z->a, z->e, z->cf); break; // sbc a,e
  case 0x9C: z->a = subb(z, z->a, z->h, z->cf); break; // sbc a,h
  case 0x9D: z->a = subb(z, z->a, z->l, z->cf); break; // sbc a,l
  case 0x9E: z->a = subb(z, z->a, rb(z, get_hl(z)), z->cf); break; // sbc a,(hl)
  case 0xDE: z->a = subb(z, z->a, nextb(z), z->cf); break; // sbc a,*

  case 0x09: addhl(z, get_bc(z)); break; // add hl,bc
  case 0x19: addhl(z, get_de(z)); break; // add hl,de
  case 0x29: addhl(z, get_hl(z)); break; // add hl,hl
  case 0x39: addhl(z, z->sp); break; // add hl,sp

  case 0xF3:
    z->iff1 = 0;
    z->iff2 = 0;
    break; // di
  case 0xFB:
    z->iff1 = 1;
    z->iff2 = 1;
    z->int_accept = Z80_ACCEPT_NMI_ONLY;
    break; // ei
  case 0x00: break; // nop
  case 0x76:
    z->halted = 1;
    // The HALT output pin falls on the T4 clock fall of the HALT's own
    // fetch (T2 is the WAIT sample slot, so T4 is two later).
    if (z->halt_line != NULL)
      z->halt_line(z->userdata, true, 2 * (z->cycle.wait_sample_tstate + 2) + 1);
    break; // halt

  case 0x3C: z->a = inc(z, z->a); break; // inc a
  case 0x04: z->b = inc(z, z->b); break; // inc b
  case 0x0C: z->c = inc(z, z->c); break; // inc c
  case 0x14: z->d = inc(z, z->d); break; // inc d
  case 0x1C: z->e = inc(z, z->e); break; // inc e
  case 0x24: z->h = inc(z, z->h); break; // inc h
  case 0x2C: z->l = inc(z, z->l); break; // inc l
  case 0x34: {
    // The modify runs between the read and the write (one internal T).
    uint8_t result = inc(z, rb(z, get_hl(z)));
    internal_t_states(z, 1);
    wb(z, get_hl(z), result);
  } break; // inc (hl)

  case 0x3D: z->a = dec(z, z->a); break; // dec a
  case 0x05: z->b = dec(z, z->b); break; // dec b
  case 0x0D: z->c = dec(z, z->c); break; // dec c
  case 0x15: z->d = dec(z, z->d); break; // dec d
  case 0x1D: z->e = dec(z, z->e); break; // dec e
  case 0x25: z->h = dec(z, z->h); break; // dec h
  case 0x2D: z->l = dec(z, z->l); break; // dec l
  case 0x35: {
    // Same one internal T between read and write as inc (hl).
    uint8_t result = dec(z, rb(z, get_hl(z)));
    internal_t_states(z, 1);
    wb(z, get_hl(z), result);
  } break; // dec (hl)

  // inc/dec qq: a 6 T M1 (the 16-bit step runs past the 4 T fetch).
  case 0x03: internal_t_states(z, 2); set_bc(z, get_bc(z) + 1); break; // inc bc
  case 0x13: internal_t_states(z, 2); set_de(z, get_de(z) + 1); break; // inc de
  case 0x23: internal_t_states(z, 2); set_hl(z, get_hl(z) + 1); break; // inc hl
  case 0x33: internal_t_states(z, 2); z->sp = z->sp + 1; break; // inc sp

  case 0x0B: internal_t_states(z, 2); set_bc(z, get_bc(z) - 1); break; // dec bc
  case 0x1B: internal_t_states(z, 2); set_de(z, get_de(z) - 1); break; // dec de
  case 0x2B: internal_t_states(z, 2); set_hl(z, get_hl(z) - 1); break; // dec hl
  case 0x3B: internal_t_states(z, 2); z->sp = z->sp - 1; break; // dec sp

  case 0x27: daa(z); break; // daa

  case 0x2F:
    z->a = ~z->a;
    z->nf = 1;
    z->hf = 1;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->flags_written = 1;
    break; // cpl

  case 0x37: {
    // Undocumented X/Y come from the vendor helper with F from before
    // the instruction.
    const uint8_t f_before = get_f(z);
    z->cf = 1;
    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, scf_ccf_xy(z, f_before));
    z->yf = GET_BIT(5, scf_ccf_xy(z, f_before));
    z->flags_written = 1;
  } break; // scf

  case 0x3F: {
    // Same undocumented X/Y source as SCF; H takes the old C.
    const uint8_t f_before = get_f(z);
    z->hf = z->cf;
    z->cf = !z->cf;
    z->nf = 0;
    z->xf = GET_BIT(3, scf_ccf_xy(z, f_before));
    z->yf = GET_BIT(5, scf_ccf_xy(z, f_before));
    z->flags_written = 1;
  } break; // ccf

  case 0x07: {
    z->cf = z->a >> 7;
    z->a = (z->a << 1) | z->cf;
    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->flags_written = 1;
  } break; // rlca (rotate left)

  case 0x0F: {
    z->cf = z->a & 1;
    z->a = (z->a >> 1) | (z->cf << 7);
    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->flags_written = 1;
  } break; // rrca (rotate right)

  case 0x17: {
    const bool cy = z->cf;
    z->cf = z->a >> 7;
    z->a = (z->a << 1) | cy;
    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->flags_written = 1;
  } break; // rla

  case 0x1F: {
    const bool cy = z->cf;
    z->cf = z->a & 1;
    z->a = (z->a >> 1) | (cy << 7);
    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->flags_written = 1;
  } break; // rra

  case 0xA7: land(z, z->a); break; // and a
  case 0xA0: land(z, z->b); break; // and b
  case 0xA1: land(z, z->c); break; // and c
  case 0xA2: land(z, z->d); break; // and d
  case 0xA3: land(z, z->e); break; // and e
  case 0xA4: land(z, z->h); break; // and h
  case 0xA5: land(z, z->l); break; // and l
  case 0xA6: land(z, rb(z, get_hl(z))); break; // and (hl)
  case 0xE6: land(z, nextb(z)); break; // and *

  case 0xAF: lxor(z, z->a); break; // xor a
  case 0xA8: lxor(z, z->b); break; // xor b
  case 0xA9: lxor(z, z->c); break; // xor c
  case 0xAA: lxor(z, z->d); break; // xor d
  case 0xAB: lxor(z, z->e); break; // xor e
  case 0xAC: lxor(z, z->h); break; // xor h
  case 0xAD: lxor(z, z->l); break; // xor l
  case 0xAE: lxor(z, rb(z, get_hl(z))); break; // xor (hl)
  case 0xEE: lxor(z, nextb(z)); break; // xor *

  case 0xB7: lor(z, z->a); break; // or a
  case 0xB0: lor(z, z->b); break; // or b
  case 0xB1: lor(z, z->c); break; // or c
  case 0xB2: lor(z, z->d); break; // or d
  case 0xB3: lor(z, z->e); break; // or e
  case 0xB4: lor(z, z->h); break; // or h
  case 0xB5: lor(z, z->l); break; // or l
  case 0xB6: lor(z, rb(z, get_hl(z))); break; // or (hl)
  case 0xF6: lor(z, nextb(z)); break; // or *

  case 0xBF: cp(z, z->a); break; // cp a
  case 0xB8: cp(z, z->b); break; // cp b
  case 0xB9: cp(z, z->c); break; // cp c
  case 0xBA: cp(z, z->d); break; // cp d
  case 0xBB: cp(z, z->e); break; // cp e
  case 0xBC: cp(z, z->h); break; // cp h
  case 0xBD: cp(z, z->l); break; // cp l
  case 0xBE: cp(z, rb(z, get_hl(z))); break; // cp (hl)
  case 0xFE: cp(z, nextb(z)); break; // cp *

  case 0xC3: jump(z, nextw(z)); break; // jm **
  case 0xC2: cond_jump(z, z->zf == 0); break; // jp nz, **
  case 0xCA: cond_jump(z, z->zf == 1); break; // jp z, **
  case 0xD2: cond_jump(z, z->cf == 0); break; // jp nc, **
  case 0xDA: cond_jump(z, z->cf == 1); break; // jp c, **
  case 0xE2: cond_jump(z, z->pf == 0); break; // jp po, **
  case 0xEA: cond_jump(z, z->pf == 1); break; // jp pe, **
  case 0xF2: cond_jump(z, z->sf == 0); break; // jp p, **
  case 0xFA: cond_jump(z, z->sf == 1); break; // jp m, **

  case 0x10: {
    // The B decrement overlaps M1, stretching the fetch itself to 5 T.
    --z->b;
    internal_t_states(z, 1);
    cond_jr(z, z->b != 0);
  } break; // djnz *
  case 0x18:
    jr(z, (int8_t) nextb(z));
    internal_t_states(z, 5); // taken unconditionally: same 5 T tail as a taken JR cc
    break; // jr *
  case 0x20: cond_jr(z, z->zf == 0); break; // jr nz, *
  case 0x28: cond_jr(z, z->zf == 1); break; // jr z, *
  case 0x30: cond_jr(z, z->cf == 0); break; // jr nc, *
  case 0x38: cond_jr(z, z->cf == 1); break; // jr c, *

  case 0xE9: z->pc = get_hl(z); break; // jp (hl)
  case 0xCD: call(z, nextw(z)); break; // call

  case 0xC4: cond_call(z, z->zf == 0); break; // cnz
  case 0xCC: cond_call(z, z->zf == 1); break; // cz
  case 0xD4: cond_call(z, z->cf == 0); break; // cnc
  case 0xDC: cond_call(z, z->cf == 1); break; // cc
  case 0xE4: cond_call(z, z->pf == 0); break; // cpo
  case 0xEC: cond_call(z, z->pf == 1); break; // cpe
  case 0xF4: cond_call(z, z->sf == 0); break; // cp
  case 0xFC: cond_call(z, z->sf == 1); break; // cm

  case 0xC9: ret(z); break; // ret
  case 0xC0: cond_ret(z, z->zf == 0); break; // ret nz
  case 0xC8: cond_ret(z, z->zf == 1); break; // ret z
  case 0xD0: cond_ret(z, z->cf == 0); break; // ret nc
  case 0xD8: cond_ret(z, z->cf == 1); break; // ret c
  case 0xE0: cond_ret(z, z->pf == 0); break; // ret po
  case 0xE8: cond_ret(z, z->pf == 1); break; // ret pe
  case 0xF0: cond_ret(z, z->sf == 0); break; // ret p
  case 0xF8: cond_ret(z, z->sf == 1); break; // ret m

  case 0xC7: call(z, 0x00); break; // rst 0
  case 0xCF: call(z, 0x08); break; // rst 1
  case 0xD7: call(z, 0x10); break; // rst 2
  case 0xDF: call(z, 0x18); break; // rst 3
  case 0xE7: call(z, 0x20); break; // rst 4
  case 0xEF: call(z, 0x28); break; // rst 5
  case 0xF7: call(z, 0x30); break; // rst 6
  case 0xFF: call(z, 0x38); break; // rst 7

  // push qq: the SP decrement overlaps M1, stretching the fetch to 5 T.
  case 0xC5: internal_t_states(z, 1); pushw(z, get_bc(z)); break; // push bc
  case 0xD5: internal_t_states(z, 1); pushw(z, get_de(z)); break; // push de
  case 0xE5: internal_t_states(z, 1); pushw(z, get_hl(z)); break; // push hl
  case 0xF5: internal_t_states(z, 1); pushw(z, (z->a << 8) | get_f(z)); break; // push af

  case 0xC1: set_bc(z, popw(z)); break; // pop bc
  case 0xD1: set_de(z, popw(z)); break; // pop de
  case 0xE1: set_hl(z, popw(z)); break; // pop hl
  case 0xF1: {
    // pop af changes F without latching Q, so no flags_written here.
    uint16_t val = popw(z);
    z->a = val >> 8;
    set_f(z, val & 0xFF);
  } break; // pop af

  case 0xDB: {
    // hardware quirk: A is placed on the upper 8 address lines for this
    // instruction, not B (as it is for the ED-prefixed "in r,(c)" form).
    const uint8_t port = nextb(z);
    const uint8_t a = z->a;
    z->a = port_rd(z, (uint16_t)(a << 8) | port);
    z->mem_ptr = (uint16_t)(((a << 8) | port) + 1);
  } break; // in a,(n)

  case 0xD3: {
    // same quirk as above: A supplies both the upper address byte and the
    // data byte for this instruction.
    const uint8_t port = nextb(z);
    port_wr(z, (uint16_t)(z->a << 8) | port, z->a);
    z->mem_ptr = (port + 1) | (z->a << 8);
  } break; // out (n), a

  case 0x08: {
    // ex af,af' swaps F without latching Q, so no flags_written here.
    uint8_t a = z->a;
    uint8_t f = get_f(z);

    z->a = z->a_;
    set_f(z, z->f_);

    z->a_ = a;
    z->f_ = f;
  } break; // ex af,af'
  case 0xD9: {
    uint8_t b = z->b, c = z->c, d = z->d, e = z->e, h = z->h, l = z->l;

    z->b = z->b_;
    z->c = z->c_;
    z->d = z->d_;
    z->e = z->e_;
    z->h = z->h_;
    z->l = z->l_;

    z->b_ = b;
    z->c_ = c;
    z->d_ = d;
    z->e_ = e;
    z->h_ = h;
    z->l_ = l;
  } break; // exx

  // Prefix bytes never reach this switch: the step dispatch decodes them
  // one step at a time and only calls back here for plain opcodes.

  default: fprintf(stderr, "unknown opcode %02X\n", opcode); break;
  }
}

// executes a DD/FD opcode (IZ = IX or IY)
void exec_opcode_ddfd(z80* const z, uint8_t opcode, uint16_t* const iz) {
  if (cyc_table_now(z)) z->cyc += z->timing->cyc_ddfd[opcode];
  inc_r(z);

#define IZD displace(z, *iz, nextb(z))
#define IZH (*iz >> 8)
#define IZL (*iz & 0xFF)

  switch (opcode) {
  case 0xE1: *iz = popw(z); break; // pop iz
  case 0xE5: internal_t_states(z, 1); pushw(z, *iz); break; // push iz

  case 0xE9: z->pc = *iz; break; // jp iz (like jp (hl), MEMPTR untouched)

  case 0x09: addiz(z, iz, get_bc(z)); break; // add iz,bc
  case 0x19: addiz(z, iz, get_de(z)); break; // add iz,de
  case 0x29: addiz(z, iz, *iz); break; // add iz,iz
  case 0x39: addiz(z, iz, z->sp); break; // add iz,sp

  case 0x84: z->a = addb(z, z->a, IZH, 0); break; // add a,izh
  case 0x85: z->a = addb(z, z->a, *iz & 0xFF, 0); break; // add a,izl
  case 0x8C: z->a = addb(z, z->a, IZH, z->cf); break; // adc a,izh
  case 0x8D: z->a = addb(z, z->a, *iz & 0xFF, z->cf); break; // adc a,izl

  case 0x86: { uint16_t addr = IZD; internal_t_states(z, 5); z->a = addb(z, z->a, rb(z, addr), 0); } break; // add a,(iz+*)
  case 0x8E: { uint16_t addr = IZD; internal_t_states(z, 5); z->a = addb(z, z->a, rb(z, addr), z->cf); } break; // adc a,(iz+*)
  case 0x96: { uint16_t addr = IZD; internal_t_states(z, 5); z->a = subb(z, z->a, rb(z, addr), 0); } break; // sub (iz+*)
  case 0x9E: { uint16_t addr = IZD; internal_t_states(z, 5); z->a = subb(z, z->a, rb(z, addr), z->cf); } break; // sbc (iz+*)

  case 0x94: z->a = subb(z, z->a, IZH, 0); break; // sub izh
  case 0x95: z->a = subb(z, z->a, *iz & 0xFF, 0); break; // sub izl
  case 0x9C: z->a = subb(z, z->a, IZH, z->cf); break; // sbc izh
  case 0x9D: z->a = subb(z, z->a, *iz & 0xFF, z->cf); break; // sbc izl

  case 0xA6: { uint16_t addr = IZD; internal_t_states(z, 5); land(z, rb(z, addr)); } break; // and (iz+*)
  case 0xA4: land(z, IZH); break; // and izh
  case 0xA5: land(z, *iz & 0xFF); break; // and izl

  case 0xAE: { uint16_t addr = IZD; internal_t_states(z, 5); lxor(z, rb(z, addr)); } break; // xor (iz+*)
  case 0xAC: lxor(z, IZH); break; // xor izh
  case 0xAD: lxor(z, *iz & 0xFF); break; // xor izl

  case 0xB6: { uint16_t addr = IZD; internal_t_states(z, 5); lor(z, rb(z, addr)); } break; // or (iz+*)
  case 0xB4: lor(z, IZH); break; // or izh
  case 0xB5: lor(z, *iz & 0xFF); break; // or izl

  case 0xBE: { uint16_t addr = IZD; internal_t_states(z, 5); cp(z, rb(z, addr)); } break; // cp (iz+*)
  case 0xBC: cp(z, IZH); break; // cp izh
  case 0xBD: cp(z, *iz & 0xFF); break; // cp izl

  // inc/dec iz run 2 T past their two fetches, like inc/dec qq.
  case 0x23: internal_t_states(z, 2); *iz += 1; break; // inc iz
  case 0x2B: internal_t_states(z, 2); *iz -= 1; break; // dec iz

  case 0x34: {
    // Read-modify-write: the displacement-add internal T runs ahead of
    // the M4 read, one internal T sits between the read and the write
    // (4,4,3,5,4,3 shape).
    uint16_t addr = IZD;
    internal_t_states(z, 5);
    uint8_t result = inc(z, rb(z, addr));
    internal_t_states(z, 1);
    wb(z, addr, result);
  } break; // inc (iz+*)

  case 0x35: {
    // Same read-modify-write shape as inc (iz+*) above.
    uint16_t addr = IZD;
    internal_t_states(z, 5);
    uint8_t result = dec(z, rb(z, addr));
    internal_t_states(z, 1);
    wb(z, addr, result);
  } break; // dec (iz+*)

  case 0x24: *iz = IZL | ((inc(z, IZH)) << 8); break; // inc izh
  case 0x25: *iz = IZL | ((dec(z, IZH)) << 8); break; // dec izh
  case 0x2C: *iz = (IZH << 8) | inc(z, IZL); break; // inc izl
  case 0x2D: *iz = (IZH << 8) | dec(z, IZL); break; // dec izl

  case 0x2A: {
    const uint16_t addr = nextw(z);
    *iz = rw(z, addr);
    z->mem_ptr = addr + 1;
  } break; // ld iz,(**)
  case 0x22: {
    const uint16_t addr = nextw(z);
    ww(z, addr, *iz);
    z->mem_ptr = addr + 1;
  } break; // ld (**),iz
  case 0x21: *iz = nextw(z); break; // ld iz,**

  case 0x36: {
    // The n byte lands in M4 with two internal T behind it; the write
    // closes M5 (4,4,3,5,3 shape).
    uint16_t addr = IZD;
    uint8_t n = nextb(z);
    internal_t_states(z, 2);
    wb(z, addr, n);
  } break; // ld (iz+*),*

  // Indexed stores: the displacement-add internal T runs after the
  // displacement read, ahead of the M5 write (4,4,3,5,3 shape).
  case 0x70: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->b); } break; // ld (iz+*),b
  case 0x71: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->c); } break; // ld (iz+*),c
  case 0x72: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->d); } break; // ld (iz+*),d
  case 0x73: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->e); } break; // ld (iz+*),e
  case 0x74: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->h); } break; // ld (iz+*),h
  case 0x75: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->l); } break; // ld (iz+*),l
  case 0x77: { uint16_t addr = IZD; internal_t_states(z, 5); wb(z, addr, z->a); } break; // ld (iz+*),a

  case 0x46: { uint16_t addr = IZD; internal_t_states(z, 5); z->b = rb(z, addr); } break; // ld b,(iz+*)
  case 0x4E: { uint16_t addr = IZD; internal_t_states(z, 5); z->c = rb(z, addr); } break; // ld c,(iz+*)
  case 0x56: { uint16_t addr = IZD; internal_t_states(z, 5); z->d = rb(z, addr); } break; // ld d,(iz+*)
  case 0x5E: { uint16_t addr = IZD; internal_t_states(z, 5); z->e = rb(z, addr); } break; // ld e,(iz+*)
  case 0x66: { uint16_t addr = IZD; internal_t_states(z, 5); z->h = rb(z, addr); } break; // ld h,(iz+*)
  case 0x6E: { uint16_t addr = IZD; internal_t_states(z, 5); z->l = rb(z, addr); } break; // ld l,(iz+*)
  case 0x7E: { uint16_t addr = IZD; internal_t_states(z, 5); z->a = rb(z, addr); } break; // ld a,(iz+*)

  case 0x44: z->b = IZH; break; // ld b,izh
  case 0x4C: z->c = IZH; break; // ld c,izh
  case 0x54: z->d = IZH; break; // ld d,izh
  case 0x5C: z->e = IZH; break; // ld e,izh
  case 0x7C: z->a = IZH; break; // ld a,izh

  case 0x45: z->b = IZL; break; // ld b,izl
  case 0x4D: z->c = IZL; break; // ld c,izl
  case 0x55: z->d = IZL; break; // ld d,izl
  case 0x5D: z->e = IZL; break; // ld e,izl
  case 0x7D: z->a = IZL; break; // ld a,izl

  case 0x60: *iz = IZL | (z->b << 8); break; // ld izh,b
  case 0x61: *iz = IZL | (z->c << 8); break; // ld izh,c
  case 0x62: *iz = IZL | (z->d << 8); break; // ld izh,d
  case 0x63: *iz = IZL | (z->e << 8); break; // ld izh,e
  case 0x64: break; // ld izh,izh
  case 0x65: *iz = (IZL << 8) | IZL; break; // ld izh,izl
  case 0x67: *iz = IZL | (z->a << 8); break; // ld izh,a
  case 0x26: *iz = IZL | (nextb(z) << 8); break; // ld izh,*

  case 0x68: *iz = (IZH << 8) | z->b; break; // ld izl,b
  case 0x69: *iz = (IZH << 8) | z->c; break; // ld izl,c
  case 0x6A: *iz = (IZH << 8) | z->d; break; // ld izl,d
  case 0x6B: *iz = (IZH << 8) | z->e; break; // ld izl,e
  case 0x6C: *iz = (IZH << 8) | IZH; break; // ld izl,izh
  case 0x6D: break; // ld izl,izl
  case 0x6F: *iz = (IZH << 8) | z->a; break; // ld izl,a
  case 0x2E: *iz = (IZH << 8) | nextb(z); break; // ld izl,*

  // ld sp,iz runs 2 T past its two fetches, like ld sp,hl.
  case 0xF9: internal_t_states(z, 2); z->sp = *iz; break; // ld sp,iz

  case 0xE3: {
    // Same two-reads-then-two-writes shape as ex (sp),hl, one M1 later:
    // one internal T turns the bus around, two trail the writes.
    const uint16_t val = rw(z, z->sp);
    internal_t_states(z, 1);
    ww_hi_first(z, z->sp, *iz);
    internal_t_states(z, 2);
    *iz = val;
    z->mem_ptr = val;
  } break; // ex (sp),iz

  // 0xCB never reaches this switch: the step dispatch turns DD/FD CB
  // into the DDCB/FDCB tail step, which reads d and op itself.

  default: {
    // Any other FD/DD opcode behaves as a non-prefixed opcode. The R
    // increment above paid for the stray prefix fetch, so it is undone
    // before the following instruction runs: an inner LD A,R then reads
    // the R the instruction's own fetches produce, and an inner LD R,A
    // leaves R = A (z80-documented section 6.1).
    z->r = (z->r & 0x80) | ((z->r - 1) & 0x7f);
    exec_opcode(z, opcode);
  } break;
  }

#undef IZD
#undef IZH
#undef IZL
}

// executes a CB opcode
void exec_opcode_cb(z80* const z, uint8_t opcode) {
  if (cyc_table_now(z)) z->cyc += z->timing->cyc_cb[opcode];
  inc_r(z);

  // decoding instructions from http://z80.info/decoding.htm#cb
  uint8_t x_ = (opcode >> 6) & 3; // 0b11
  uint8_t y_ = (opcode >> 3) & 7; // 0b111
  uint8_t z_ = opcode & 7; // 0b111

  uint8_t hl = 0;
  uint8_t* reg = 0;
  switch (z_) {
  case 0: reg = &z->b; break;
  case 1: reg = &z->c; break;
  case 2: reg = &z->d; break;
  case 3: reg = &z->e; break;
  case 4: reg = &z->h; break;
  case 5: reg = &z->l; break;
  case 6:
    hl = rb(z, get_hl(z));
    reg = &hl;
    break;
  case 7: reg = &z->a; break;
  }

  switch (x_) {
  case 0: {
    switch (y_) {
    case 0: *reg = cb_rlc(z, *reg); break;
    case 1: *reg = cb_rrc(z, *reg); break;
    case 2: *reg = cb_rl(z, *reg); break;
    case 3: *reg = cb_rr(z, *reg); break;
    case 4: *reg = cb_sla(z, *reg); break;
    case 5: *reg = cb_sra(z, *reg); break;
    case 6: *reg = cb_sll(z, *reg); break;
    case 7: *reg = cb_srl(z, *reg); break;
    }
  } break; // rot[y] r[z]
  case 1: { // BIT y, r[z]
    cb_bit(z, *reg, y_);

    // in bit (hl), x/y flags are handled differently:
    if (z_ == 6) {
      z->yf = GET_BIT(5, z->mem_ptr >> 8);
      z->xf = GET_BIT(3, z->mem_ptr >> 8);
    }
  } break;
  case 2: *reg &= ~(1 << y_); break; // RES y, r[z]
  case 3: *reg |= 1 << y_; break; // SET y, r[z]
  }

  // BIT n,(HL) only reads; every other CB operation on (HL) writes back.
  // BIT n,(HL) only reads; every other CB operation on (HL) writes back.
  // The write (or the trailing internal T of BIT) runs one T past the read.
  if (reg == &hl) {
    internal_t_states(z, 1);
    if (x_ != 1) {
      wb(z, get_hl(z), hl);
    }
  }
}

// executes a displaced CB opcode (DDCB or FDCB)
void exec_opcode_dcb(z80* const z, uint8_t opcode, uint16_t addr) {
  uint8_t val = rb(z, addr);
  // One internal T sits between the (IX+d) read and whatever follows it
  // (the write, or the instruction end for BIT).
  internal_t_states(z, 1);
  uint8_t result = 0;

  // decoding instructions from http://z80.info/decoding.htm#ddcb
  uint8_t x_ = (opcode >> 6) & 3; // 0b11
  uint8_t y_ = (opcode >> 3) & 7; // 0b111
  uint8_t z_ = opcode & 7; // 0b111

  switch (x_) {
  case 0: {
    // rot[y] (iz+d)
    switch (y_) {
    case 0: result = cb_rlc(z, val); break;
    case 1: result = cb_rrc(z, val); break;
    case 2: result = cb_rl(z, val); break;
    case 3: result = cb_rr(z, val); break;
    case 4: result = cb_sla(z, val); break;
    case 5: result = cb_sra(z, val); break;
    case 6: result = cb_sll(z, val); break;
    case 7: result = cb_srl(z, val); break;
    }
  } break;
  case 1: {
    result = cb_bit(z, val, y_);
    z->yf = GET_BIT(5, addr >> 8);
    z->xf = GET_BIT(3, addr >> 8);
  } break; // bit y,(iz+d)
  case 2: result = val & ~(1 << y_); break; // res y, (iz+d)
  case 3: result = val | (1 << y_); break; // set y, (iz+d)

  default: fprintf(stderr, "unknown XYCB opcode: %02X\n", opcode); break;
  }

  // ld r[z], rot[y] (iz+d)
  // ld r[z], res y,(iz+d)
  // ld r[z], set y,(iz+d)
  if (x_ != 1 && z_ != 6) {
    switch (z_) {
    case 0: z->b = result; break;
    case 1: z->c = result; break;
    case 2: z->d = result; break;
    case 3: z->e = result; break;
    case 4: z->h = result; break;
    case 5: z->l = result; break;
    case 6: wb(z, get_hl(z), result); break;
    case 7: z->a = result; break;
    }
  }

  if (x_ == 1) {
    // bit instructions take 20 cycles, others take 23
    if (cyc_table_now(z)) z->cyc += z->timing->ddfdcb_bit;
  } else {
    wb(z, addr, result);
    if (cyc_table_now(z)) z->cyc += z->timing->ddfdcb_other;
  }
}

// executes a ED opcode
void exec_opcode_ed(z80* const z, uint8_t opcode) {
  if (cyc_table_now(z)) z->cyc += z->timing->cyc_ed[opcode];
  inc_r(z);
  switch (opcode) {
  // ld i/r,a and ld a,i/r run one T past their two fetches.
  case 0x47: internal_t_states(z, 1); z->i = z->a; break; // ld i,a
  case 0x4F: internal_t_states(z, 1); z->r = z->a; break; // ld r,a

  case 0x57:
    internal_t_states(z, 1);
    z->a = z->i;
    z->sf = z->a >> 7;
    z->zf = z->a == 0;
    z->yf = GET_BIT(5, z->a);
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->nf = 0;
    z->pf = z->iff2;
    z->flags_written = 1;
    z->ld_a_ir_late_pv = 1;
    break; // ld a,i

  case 0x5F:
    internal_t_states(z, 1);
    z->a = z->r;
    z->sf = z->a >> 7;
    z->zf = z->a == 0;
    z->yf = GET_BIT(5, z->a);
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->nf = 0;
    z->pf = z->iff2;
    z->flags_written = 1;
    z->ld_a_ir_late_pv = 1;
    break; // ld a,r

  case 0x45:
  case 0x55:
  case 0x5D:
  case 0x65:
  case 0x6D:
  case 0x75:
  case 0x7D:
    z->iff1 = z->iff2;
    ret(z);
    break; // retn
  case 0x4D:
    z->iff1 = z->iff2;
    ret(z);
    break; // reti

  case 0xA0: ldi(z); break; // ldi
  case 0xB0: {
    ldi(z);

    if (get_bc(z) != 0) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      if (cyc_table_now(z)) z->cyc += z->timing->block_repeat_extra;
      internal_t_states(z, z80_timing_generic.block_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // ldir

  case 0xA8: ldd(z); break; // ldd
  case 0xB8: {
    ldd(z);

    if (get_bc(z) != 0) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      if (cyc_table_now(z)) z->cyc += z->timing->block_repeat_extra;
      internal_t_states(z, z80_timing_generic.block_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // lddr

  case 0xA1: cpi(z); break; // cpi
  case 0xA9: cpd(z); break; // cpd
  case 0xB1: {
    cpi(z);
    if (get_bc(z) != 0 && !z->zf) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      if (cyc_table_now(z)) z->cyc += z->timing->cpir_cpdr_repeat_extra;
      internal_t_states(z, z80_timing_generic.cpir_cpdr_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // cpir
  case 0xB9: {
    cpd(z);
    if (get_bc(z) != 0 && !z->zf) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      if (cyc_table_now(z)) z->cyc += z->timing->cpir_cpdr_repeat_extra;
      internal_t_states(z, z80_timing_generic.cpir_cpdr_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // cpdr

  case 0x40: in_r_c(z, &z->b); break; // in b, (c)
  case 0x48: in_r_c(z, &z->c); break; // in c, (c)
  case 0x50: in_r_c(z, &z->d); break; // in d, (c)
  case 0x58: in_r_c(z, &z->e); break; // in e, (c)
  case 0x60: in_r_c(z, &z->h); break; // in h, (c)
  case 0x68: in_r_c(z, &z->l); break; // in l, (c)
  case 0x70: {
    uint8_t val;
    in_r_c(z, &val);
  } break; // in (c)
  case 0x78:
    in_r_c(z, &z->a);
    break; // in a, (c)

  case 0xA2: ini(z); break; // ini
  case 0xB2: {
    uint8_t data = ini(z);
    if (z->b > 0) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      block_io_repeat_hp(z, data);
      if (cyc_table_now(z)) z->cyc += z->timing->block_repeat_extra;
      internal_t_states(z, z80_timing_generic.block_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // inir
  case 0xAA: ind(z); break; // ind
  case 0xBA: {
    uint8_t data = ind(z);
    if (z->b > 0) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      block_io_repeat_hp(z, data);
      if (cyc_table_now(z)) z->cyc += z->timing->block_repeat_extra;
      internal_t_states(z, z80_timing_generic.block_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // indr

  case 0x41:
    port_wr(z, get_bc(z), z->b);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), b
  case 0x49:
    port_wr(z, get_bc(z), z->c);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), c
  case 0x51:
    port_wr(z, get_bc(z), z->d);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), d
  case 0x59:
    port_wr(z, get_bc(z), z->e);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), e
  case 0x61:
    port_wr(z, get_bc(z), z->h);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), h
  case 0x69:
    port_wr(z, get_bc(z), z->l);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), l
  case 0x71:
    port_wr(z, get_bc(z), 0);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), 0
  case 0x79:
    port_wr(z, get_bc(z), z->a);
    z->mem_ptr = get_bc(z) + 1;
    break; // out (c), a

  case 0xA3: outi(z); break; // outi
  case 0xB3: {
    uint8_t data = outi(z);
    if (z->b > 0) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      block_io_repeat_hp(z, data);
      if (cyc_table_now(z)) z->cyc += z->timing->block_repeat_extra;
      internal_t_states(z, z80_timing_generic.block_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // otir
  case 0xAB: outd(z); break; // outd
  case 0xBB: {
    uint8_t data = outd(z);
    if (z->b > 0) {
      z->pc -= 2;
      block_repeat_xy_from_pc(z);
      block_io_repeat_hp(z, data);
      if (cyc_table_now(z)) z->cyc += z->timing->block_repeat_extra;
      internal_t_states(z, z80_timing_generic.block_repeat_extra);
      z->mem_ptr = z->pc + 1;
    }
  } break; // otdr

  case 0x42: sbchl(z, get_bc(z)); break; // sbc hl,bc
  case 0x52: sbchl(z, get_de(z)); break; // sbc hl,de
  case 0x62: sbchl(z, get_hl(z)); break; // sbc hl,hl
  case 0x72: sbchl(z, z->sp); break; // sbc hl,sp

  case 0x4A: adchl(z, get_bc(z)); break; // adc hl,bc
  case 0x5A: adchl(z, get_de(z)); break; // adc hl,de
  case 0x6A: adchl(z, get_hl(z)); break; // adc hl,hl
  case 0x7A: adchl(z, z->sp); break; // adc hl,sp

  case 0x43: {
    const uint16_t addr = nextw(z);
    ww(z, addr, get_bc(z));
    z->mem_ptr = addr + 1;
  } break; // ld (**), bc

  case 0x53: {
    const uint16_t addr = nextw(z);
    ww(z, addr, get_de(z));
    z->mem_ptr = addr + 1;
  } break; // ld (**), de

  case 0x63: {
    const uint16_t addr = nextw(z);
    ww(z, addr, get_hl(z));
    z->mem_ptr = addr + 1;
  } break; // ld (**), hl

  case 0x73: {
    const uint16_t addr = nextw(z);
    ww(z, addr, z->sp);
    z->mem_ptr = addr + 1;
  } break; // ld (**),sp

  case 0x4B: {
    const uint16_t addr = nextw(z);
    set_bc(z, rw(z, addr));
    z->mem_ptr = addr + 1;
  } break; // ld bc, (**)

  case 0x5B: {
    const uint16_t addr = nextw(z);
    set_de(z, rw(z, addr));
    z->mem_ptr = addr + 1;
  } break; // ld de, (**)

  case 0x6B: {
    const uint16_t addr = nextw(z);
    set_hl(z, rw(z, addr));
    z->mem_ptr = addr + 1;
  } break; // ld hl, (**)

  case 0x7B: {
    const uint16_t addr = nextw(z);
    z->sp = rw(z, addr);
    z->mem_ptr = addr + 1;
  } break; // ld sp,(**)

  case 0x44:
  case 0x54:
  case 0x64:
  case 0x74:
  case 0x4C:
  case 0x5C:
  case 0x6C:
  case 0x7C: z->a = subb(z, 0, z->a, 0); break; // neg

  case 0x46:
  case 0x4E: // undocumented duplicate
  case 0x66:
  case 0x6E: // undocumented duplicate
    z->interrupt_mode = 0; break; // im 0
  case 0x56:
  case 0x76: z->interrupt_mode = 1; break; // im 1
  case 0x5E:
  case 0x7E: z->interrupt_mode = 2; break; // im 2

  case 0x67: {
    uint8_t a = z->a;
    uint8_t val = rb(z, get_hl(z));
    internal_t_states(z, 4); // the digit shuffle runs between the read and the write
    z->a = (a & 0xF0) | (val & 0xF);
    wb(z, get_hl(z), (val >> 4) | (a << 4));

    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->zf = z->a == 0;
    z->sf = z->a >> 7;
    z->pf = parity(z->a);
    z->flags_written = 1;
    z->mem_ptr = get_hl(z) + 1;
  } break; // rrd

  case 0x6F: {
    uint8_t a = z->a;
    uint8_t val = rb(z, get_hl(z));
    internal_t_states(z, 4); // same read/shuffle/write shape as rrd above
    z->a = (a & 0xF0) | (val >> 4);
    wb(z, get_hl(z), (val << 4) | (a & 0xF));

    z->nf = 0;
    z->hf = 0;
    z->xf = GET_BIT(3, z->a);
    z->yf = GET_BIT(5, z->a);
    z->zf = z->a == 0;
    z->sf = z->a >> 7;
    z->pf = parity(z->a);
    z->flags_written = 1;
    z->mem_ptr = get_hl(z) + 1;
  } break; // rld

  default: break; // undefined ED opcode: acts as a two-byte NOP
  }
}

#undef GET_BIT

void z80_set_timing(z80* const z, const z80_timing_t* timing) {
  z->timing = timing;
}

void z80_set_vendor(z80* const z, z80_vendor_t vendor) {
  z->vendor = (unsigned)vendor <= (unsigned)Z80_VENDOR_LAST ? (uint8_t)vendor : Z80_VENDOR_ZILOG;
}

void z80_set_cyc_source(z80* const z, z80_cyc_source_t source) {
  z->cyc_source = source;
}
