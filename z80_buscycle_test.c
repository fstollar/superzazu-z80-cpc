/* Cycle ledger for the bus callbacks (the committed baseline of every bus cycle).
 *
 * For a fixed set of programs, every bus cycle the core issues is recorded
 * as (lines low, address, data out, T1, final sample slot, step origin,
 * byte read), each T relative to the step's entry counter except the step
 * origin, which z80_init resets per program. The committed LEDGER lines
 * below are the behaviour at the time of writing; later steps must keep
 * them byte-identical, except where a step names its change. The
 * acknowledge cycles run before their refresh cycle, so each acknowledge
 * row now precedes its refresh row.
 *
 * Build: make buscycle_test (kept out of the default src glob like the
 * T-state test: it has its own main). Run: ./buscycle_test (exit 0 when
 * every line matches, non-zero with a diff).
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "z80.h"

static uint8_t ram[0x10000];
static z80 *active_cpu;
static unsigned long step_entry_tstate;
static unsigned step_origin;
static int hold_armed;
static int hold_fired;

#define MAX_EVENTS 256

/* One bus cycle as the callbacks see it. kind: R/W memory, I/O out/in,
 * A acknowledge, F refresh, 0 IM 0 follow-on INTA, N IM 0 operand read. */
struct event {
  char kind;
  unsigned addr;
  unsigned data_out; /* writes and OUTs; 0 otherwise */
  unsigned data_in;  /* reads and INs; INTA byte for A; 0 otherwise */
  unsigned bus_cycle_start_tstate; /* cycle.first_tstate, step-relative */
  unsigned sample;   /* cycle.wait_sample_tstate, step-relative */
  unsigned origin;   /* cycle.step_first_sample_tstate, absolute (0-based per program) */
};

static struct event events[MAX_EVENTS];
static unsigned event_count;

static void record(char kind, unsigned addr, unsigned data_out, unsigned data_in, z80 *cpu)
{
  if (event_count < MAX_EVENTS) {
    struct event *e = &events[event_count++];
    e->kind = kind;
    e->addr = addr;
    e->data_out = data_out;
    e->data_in = data_in;
    e->bus_cycle_start_tstate = (unsigned)(cpu->cycle.first_tstate - step_entry_tstate);
    e->sample = (unsigned)(cpu->cycle.wait_sample_tstate - step_entry_tstate);
    e->origin = (unsigned)cpu->cycle.step_first_sample_tstate;
  }
}

static void maybe_hold(z80 *cpu)
{
  if (hold_armed && !hold_fired) {
    hold_fired = 1;
    z80_add_wait_states(cpu, 2);
  }
}

static uint8_t memory_read(void *user_data, const z80_bus_cycle_t *cycle)
{
  (void)user_data;
  z80 *cpu = active_cpu;
  maybe_hold(cpu);
  uint8_t v = ram[cycle->address];
  record('R', cycle->address, 0, v, cpu);
  return v;
}

static uint8_t memory_write(void *user_data, const z80_bus_cycle_t *cycle)
{
  (void)user_data;
  z80 *cpu = active_cpu;
  maybe_hold(cpu);
  record('W', cycle->address, cycle->data_out, 0, cpu);
  ram[cycle->address] = cycle->data_out;
  return 0;
}

/* Staged acknowledge bytes: the first acknowledge of a program answers
 * ack_first_byte; follow-on INTA bytes answer im0_first / im0_second
 * (plain NOP when unstaged). Reset per program in set_base. */
static uint8_t ack_first_byte = 0xFF;
static int ack_stage;
static int im0_first = -1;
static int im0_second = -1;

/* The one I/O callback: an IO read returns 0x42, an IO write records
 * data_out, an acknowledge records 'A' (the first) or '0' (a follow-on)
 * and returns the staged byte. The strobe windows read off the record
 * must match the cycle's own T fields after the hold, so the moved
 * sample slot is what the windows are built from: for an acknowledge
 * the /IORQ window falls five half-T after its first T and rises one
 * T past its sample slot. */
static int window_failures;

static uint8_t io_request(void *user_data, const z80_bus_cycle_t *cycle)
{
  (void)user_data;
  z80 *cpu = active_cpu;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE) {
    maybe_hold(cpu);
    uint8_t v;
    char kind;
    if (ack_stage == 0) {
      v = ack_first_byte;
      kind = 'A';
    } else if (ack_stage == 1 && im0_first >= 0) {
      v = (uint8_t)im0_first;
      kind = '0';
    } else if (ack_stage == 2 && im0_second >= 0) {
      v = (uint8_t)im0_second;
      kind = '0';
    } else {
      v = 0x00;
      kind = '0';
    }
    record(kind, cycle->address, 0, v, cpu);
    ++ack_stage;
    {
      z80_strobe_window_t iorq = z80_iorq_window(cycle);
      unsigned long t = cycle->first_tstate;
      unsigned long smp = cycle->wait_sample_tstate;
      if (iorq.begin_half_tstates != 2 * t + 5 ||
          iorq.end_half_tstates != 2 * (smp + 1)) {
        printf("FAIL window ACK addr %04X: iorq [%lu,%lu), t=%lu sample=%lu\n",
            cycle->address, iorq.begin_half_tstates, iorq.end_half_tstates, t, smp);
        ++window_failures;
      }
    }
    return v;
  }
  maybe_hold(cpu);
  int is_write = (cycle->lines_low & Z80_LINE_WR) != 0;
  record(is_write ? 'O' : 'I', cycle->address, is_write ? cycle->data_out : 0,
      is_write ? 0 : 0x42, cpu);
  {
    z80_strobe_window_t iorq = z80_iorq_window(cycle);
    z80_strobe_window_t wr = z80_write_window(cycle);
    unsigned long t = cycle->first_tstate;
    unsigned long smp = cycle->wait_sample_tstate;
    if (iorq.begin_half_tstates != 2 * t + 2 || iorq.end_half_tstates != 2 * smp + 3 ||
        wr.begin_half_tstates != 2 * t + 3 || wr.end_half_tstates != 2 * smp + 3) {
      printf("FAIL window %s addr %04X: iorq [%lu,%lu) wr [%lu,%lu), t=%lu sample=%lu\n",
          is_write ? "OUT" : "IN", cycle->address, iorq.begin_half_tstates,
          iorq.end_half_tstates, wr.begin_half_tstates, wr.end_half_tstates, t, smp);
      ++window_failures;
    }
  }
  return is_write ? 0 : 0x42;
}

static uint8_t refresh(void *userdata, const z80_bus_cycle_t *cycle)
{
  (void)userdata;
  record('F', cycle->address, 0, 0, active_cpu);
  return 0;
}

static int failures;

static void set_base(z80 *z)
{
  memset(ram, 0, sizeof(ram));
  z80_init(z);
  z->memory_read = memory_read;
  z->memory_write = memory_write;
  z->io_request = io_request;
  z->refresh = refresh;
  z->userdata = 0;
  z->pc = 0x1000;
  z->sp = 0xF000;
  z->ix = 0x4000;
  z->iy = 0x5000;
  z->a = 0xAA;
  z->b = 0x02; /* two block-op iterations (repeat + terminate); port high byte below */
  z->c = 0x10;
  z->d = 0x50;
  z->e = 0x1C;
  z->h = 0x20;
  z->l = 0x00;
  z->a_ = z->b_ = z->c_ = z->d_ = z->e_ = z->f_ = z->h_ = z->l_ = 0;
  z->i = 0x10;
  z->r = 0;
  z->mem_ptr = 0;
  z->q = 0;
  z->int_accept = Z80_ACCEPT_ALL;
  z->interrupt_mode = 1;
  z->iff1 = 0;
  z->iff2 = 0;
  z->halted = 0;
  z->int_pending = 0;
  z->nmi_pending = 0;
  z->im0_active = 0;
  im0_first = im0_second = -1;
  ack_first_byte = 0xFF;
  ack_stage = 0;
}

/* Committed ledger: one line per program step, from today's behaviour.
 * Regenerate by running with BUSCYCLE_DUMP=1 and pasting stdout below. */
static const char *expected[] = {
  "LEDGER out_n_a m0 4: R1000:00:D3:0:1:1 F1000:00:00:0:1:1 R1001:00:10:4:5:1 OAA10:AA:00:7:9:1",
  "LEDGER in_a_n m0 4: R1000:00:DB:0:1:1 F1000:00:00:0:1:1 R1001:00:10:4:5:1 IAA10:00:42:7:9:1",
  "LEDGER in_b_c m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER in_b_c m0 3: R1001:00:40:0:1:5 F1001:00:00:0:1:5 I0210:00:42:4:6:5",
  "LEDGER out_c_c m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER out_c_c m0 3: R1001:00:49:0:1:5 F1001:00:00:0:1:5 O0210:10:00:4:6:5",
  "LEDGER ini m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER ini m0 4: R1001:00:A2:0:1:5 F1001:00:00:0:1:5 I0210:00:42:5:7:5 W2000:42:00:9:10:5",
  "LEDGER inir m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER inir m0 4: R1001:00:B2:0:1:5 F1001:00:00:0:1:5 I0210:00:42:5:7:5 W2000:42:00:9:10:5",
  "LEDGER inir m0 2: R1000:00:ED:0:1:22 F1002:00:00:0:1:22",
  "LEDGER inir m0 4: R1001:00:B2:0:1:26 F1003:00:00:0:1:26 I0110:00:42:5:7:26 W2001:42:00:9:10:26",
  "LEDGER outi m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER outi m0 4: R1001:00:A3:0:1:5 F1001:00:00:0:1:5 R2000:00:00:5:6:5 O0110:00:00:8:10:5",
  "LEDGER otir m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER otir m0 4: R1001:00:B3:0:1:5 F1001:00:00:0:1:5 R2000:00:00:5:6:5 O0110:00:00:8:10:5",
  "LEDGER otir m0 2: R1000:00:ED:0:1:22 F1002:00:00:0:1:22",
  "LEDGER otir m0 4: R1001:00:B3:0:1:26 F1003:00:00:0:1:26 R2001:00:00:5:6:26 O0010:00:00:8:10:26",
  "LEDGER out_n_a mE 4: R1000:00:D3:0:4:4 F1000:00:00:0:4:4 R1001:00:10:7:8:4 OAA10:AA:00:10:12:4",
  "LEDGER in_a_n mE 4: R1000:00:DB:0:4:4 F1000:00:00:0:4:4 R1001:00:10:7:8:4 IAA10:00:42:10:12:4",
  "LEDGER in_b_c mE 2: R1000:00:ED:0:4:4 F1000:00:00:0:4:4",
  "LEDGER in_b_c mE 3: R1001:00:40:0:1:8 F1001:00:00:0:1:8 I0210:00:42:4:9:8",
  "LEDGER out_c_c mE 2: R1000:00:ED:0:4:4 F1000:00:00:0:4:4",
  "LEDGER out_c_c mE 3: R1001:00:49:0:1:8 F1001:00:00:0:1:8 O0210:10:00:4:9:8",
  "LEDGER ini mE 2: R1000:00:ED:0:4:4 F1000:00:00:0:4:4",
  "LEDGER ini mE 4: R1001:00:A2:0:1:8 F1001:00:00:0:1:8 I0210:00:42:5:9:8 W2000:42:00:11:13:8",
  "LEDGER inir mE 2: R1000:00:ED:0:4:4 F1000:00:00:0:4:4",
  "LEDGER inir mE 4: R1001:00:B2:0:1:8 F1001:00:00:0:1:8 I0210:00:42:5:9:8 W2000:42:00:11:13:8",
  "LEDGER inir mE 2: R1000:00:ED:0:1:28 F1002:00:00:0:1:28",
  "LEDGER inir mE 4: R1001:00:B2:0:1:32 F1003:00:00:0:1:32 I0110:00:42:5:9:32 W2001:42:00:11:13:32",
  "LEDGER outi mE 2: R1000:00:ED:0:4:4 F1000:00:00:0:4:4",
  "LEDGER outi mE 4: R1001:00:A3:0:1:8 F1001:00:00:0:1:8 R2000:00:00:5:9:8 O0110:00:00:11:13:8",
  "LEDGER otir mE 2: R1000:00:ED:0:4:4 F1000:00:00:0:4:4",
  "LEDGER otir mE 4: R1001:00:B3:0:1:8 F1001:00:00:0:1:8 R2000:00:00:5:9:8 O0110:00:00:11:13:8",
  "LEDGER otir mE 2: R1000:00:ED:0:1:28 F1002:00:00:0:1:28",
  "LEDGER otir mE 4: R1001:00:B3:0:1:32 F1003:00:00:0:1:32 R2001:00:00:5:9:32 O0010:00:00:11:13:32",
  "LEDGER out_n_a m0h 4: R1000:00:D3:0:3:1 F1000:00:00:0:3:1 R1001:00:10:6:7:1 OAA10:AA:00:9:11:1",
  "LEDGER in_a_n m0h 4: R1000:00:DB:0:3:1 F1000:00:00:0:3:1 R1001:00:10:6:7:1 IAA10:00:42:9:11:1",
  "LEDGER in_b_c m0h 2: R1000:00:ED:0:3:1 F1000:00:00:0:3:1",
  "LEDGER in_b_c m0h 3: R1001:00:40:0:3:7 F1001:00:00:0:3:7 I0210:00:42:6:8:7",
  "LEDGER out_c_c m0h 2: R1000:00:ED:0:3:1 F1000:00:00:0:3:1",
  "LEDGER out_c_c m0h 3: R1001:00:49:0:3:7 F1001:00:00:0:3:7 O0210:10:00:6:8:7",
  "LEDGER ini m0h 2: R1000:00:ED:0:3:1 F1000:00:00:0:3:1",
  "LEDGER ini m0h 4: R1001:00:A2:0:3:7 F1001:00:00:0:3:7 I0210:00:42:7:9:7 W2000:42:00:11:12:7",
  "LEDGER inir m0h 2: R1000:00:ED:0:3:1 F1000:00:00:0:3:1",
  "LEDGER inir m0h 4: R1001:00:B2:0:3:7 F1001:00:00:0:3:7 I0210:00:42:7:9:7 W2000:42:00:11:12:7",
  "LEDGER inir m0h 2: R1000:00:ED:0:3:26 F1002:00:00:0:3:26",
  "LEDGER inir m0h 4: R1001:00:B2:0:3:32 F1003:00:00:0:3:32 I0110:00:42:7:9:32 W2001:42:00:11:12:32",
  "LEDGER outi m0h 2: R1000:00:ED:0:3:1 F1000:00:00:0:3:1",
  "LEDGER outi m0h 4: R1001:00:A3:0:3:7 F1001:00:00:0:3:7 R2000:00:00:7:8:7 O0110:00:00:10:12:7",
  "LEDGER otir m0h 2: R1000:00:ED:0:3:1 F1000:00:00:0:3:1",
  "LEDGER otir m0h 4: R1001:00:B3:0:3:7 F1001:00:00:0:3:7 R2000:00:00:7:8:7 O0110:00:00:10:12:7",
  "LEDGER otir m0h 2: R1000:00:ED:0:3:26 F1002:00:00:0:3:26",
  "LEDGER otir m0h 4: R1001:00:B3:0:3:32 F1003:00:00:0:3:32 R2001:00:00:7:8:32 O0010:00:00:10:12:32",
  "LEDGER out_n_a mEh 4: R1000:00:D3:0:8:4 F1000:00:00:0:8:4 R1001:00:10:11:12:4 OAA10:AA:00:14:16:4",
  "LEDGER in_a_n mEh 4: R1000:00:DB:0:8:4 F1000:00:00:0:8:4 R1001:00:10:11:12:4 IAA10:00:42:14:16:4",
  "LEDGER in_b_c mEh 2: R1000:00:ED:0:8:4 F1000:00:00:0:8:4",
  "LEDGER in_b_c mEh 3: R1001:00:40:0:5:12 F1001:00:00:0:5:12 I0210:00:42:8:13:12",
  "LEDGER out_c_c mEh 2: R1000:00:ED:0:8:4 F1000:00:00:0:8:4",
  "LEDGER out_c_c mEh 3: R1001:00:49:0:5:12 F1001:00:00:0:5:12 O0210:10:00:8:13:12",
  "LEDGER ini mEh 2: R1000:00:ED:0:8:4 F1000:00:00:0:8:4",
  "LEDGER ini mEh 4: R1001:00:A2:0:5:12 F1001:00:00:0:5:12 I0210:00:42:9:13:12 W2000:42:00:15:17:12",
  "LEDGER inir mEh 2: R1000:00:ED:0:8:4 F1000:00:00:0:8:4",
  "LEDGER inir mEh 4: R1001:00:B2:0:5:12 F1001:00:00:0:5:12 I0210:00:42:9:13:12 W2000:42:00:15:17:12",
  "LEDGER inir mEh 2: R1000:00:ED:0:5:36 F1002:00:00:0:5:36",
  "LEDGER inir mEh 4: R1001:00:B2:0:5:44 F1003:00:00:0:5:44 I0110:00:42:9:13:44 W2001:42:00:15:17:44",
  "LEDGER outi mEh 2: R1000:00:ED:0:8:4 F1000:00:00:0:8:4",
  "LEDGER outi mEh 4: R1001:00:A3:0:5:12 F1001:00:00:0:5:12 R2000:00:00:9:13:12 O0110:00:00:15:17:12",
  "LEDGER otir mEh 2: R1000:00:ED:0:8:4 F1000:00:00:0:8:4",
  "LEDGER otir mEh 4: R1001:00:B3:0:5:12 F1001:00:00:0:5:12 R2000:00:00:9:13:12 O0110:00:00:15:17:12",
  "LEDGER otir mEh 2: R1000:00:ED:0:5:36 F1002:00:00:0:5:36",
  "LEDGER otir mEh 4: R1001:00:B3:0:5:44 F1003:00:00:0:5:44 R2001:00:00:9:13:44 O0010:00:00:15:17:44",
  "LEDGER ld_a_i m0 2: R1000:00:ED:0:1:1 F1000:00:00:0:1:1",
  "LEDGER ld_a_i m0 2: R1001:00:57:0:1:5 F1001:00:00:0:1:5",
  "LEDGER ddcb m0 2: R1000:00:DD:0:1:1 F1000:00:00:0:1:1",
  "LEDGER ddcb m0 2: R1001:00:CB:0:1:5 F1001:00:00:0:1:5",
  "LEDGER ddcb m0 4: R1002:00:02:0:1:9 R1003:00:06:3:4:9 R4002:00:00:8:9:9 W4002:00:00:12:13:9",
  "LEDGER ack_im1_after_nop m0 6: R1000:00:00:0:1:1 F1000:00:00:0:1:1 A1001:00:FF:4:7:1 F1001:00:00:4:7:1 WEFFF:10:00:11:12:1 WEFFE:01:00:14:15:1",
  "LEDGER ack_im1_after_nop m0 2: R0038:00:00:0:1:18 F1002:00:00:0:1:18",
  "LEDGER ack_im2_after_mem m0 12: R1000:00:22:0:1:1 F2000:00:00:0:1:1 R1001:00:00:4:5:1 R1002:00:20:7:8:1 W2000:00:00:10:11:1 W2001:20:00:13:14:1 A1003:00:FF:16:19:1 F2001:00:00:16:19:1 WEFFF:10:00:23:24:1 WEFFE:03:00:26:27:1 R20FF:00:00:29:30:1 R2100:00:30:32:33:1",
  "LEDGER ack_im2_after_mem m0 2: R3000:00:00:0:1:36 F2002:00:00:0:1:36",
  "LEDGER halt_enter m0 2: R1000:00:76:0:1:1 F1000:00:00:0:1:1",
  "LEDGER halt_fetch m0 2: R1001:00:00:0:1:5 F1001:00:00:0:1:5",
  "LEDGER ack_im0_from_halt m0 4: R1001:00:00:0:1:9 F1002:00:00:0:1:9 A1001:00:00:4:7:9 F1003:00:00:4:7:9",
  "LEDGER ack_im0_from_halt m0 2: R1001:00:00:0:1:19 F1004:00:00:0:1:19",
  "LEDGER ack_im0_prefix m0 4: R1000:00:00:0:1:1 F1000:00:00:0:1:1 A1001:00:DD:4:7:1 F1001:00:00:4:7:1",
  "LEDGER ack_im0_prefix m0 2: 01001:00:DD:0:3:11 F1002:00:00:0:3:11",
  "LEDGER ack_im0_prefix m0 2: 01001:00:E9:0:3:17 F1003:00:00:0:3:17",
  "LEDGER ack_im0_prefix m0 2: R4000:00:00:0:1:23 F1004:00:00:0:1:23",
  NULL
};

static void begin_step(z80 *z)
{
  event_count = 0;
  active_cpu = z;
  hold_fired = 0;
  step_entry_tstate = z->t_counter;
  step_origin = (unsigned)z->cycle.step_first_sample_tstate;
  (void)step_origin;
}

/* Render one step's ledger into buf; returns bytes written. */
static size_t render(char *buf, size_t len, const char *name, const char *cfg)
{
  size_t used = 0;
  used += (size_t)snprintf(buf + used, len - used, "LEDGER %s %s %u:", name, cfg, event_count);
  for (unsigned i = 0; i < event_count && used < len; ++i) {
    const struct event *e = &events[i];
    used += (size_t)snprintf(buf + used, len - used, " %c%04X:%02X:%02X:%u:%u:%u", e->kind, e->addr,
        e->data_out & 0xFF, e->data_in & 0xFF, e->bus_cycle_start_tstate, e->sample, e->origin);
  }
  return used;
}

static unsigned expected_at;

static void end_step(const char *name, const char *cfg)
{
  char line[4096];
  render(line, sizeof(line), name, cfg);
  if (getenv("BUSCYCLE_DUMP") != NULL) {
    printf("%s\n", line);
    return;
  }
  const char *want = expected[expected_at];
  if (want == NULL) {
    printf("FAIL %s %s: no committed line (index %u), got:\n  %s\n", name, cfg, expected_at, line);
    ++failures;
  } else if (strcmp(line, want) != 0) {
    printf("FAIL %s %s:\n  got:  %s\n  want: %s\n", name, cfg, line, want);
    ++failures;
  }
  ++expected_at;
}

static void load(z80 *z, const uint8_t *bytes, size_t n)
{
  memcpy(&ram[0x1000], bytes, n);
  z->pc = 0x1000;
  (void)z;
}

/* One program under one configuration; steps n_steps, one LEDGER line each.
 * b_init >= 0 overrides B (block-op repeat counts); iff1 sets IFF1/2. */
static void run(const char *name, const uint8_t *bytes, size_t n, const char *cfg, uint8_t mask,
    int hold, unsigned n_steps, int b_init, int iff1, z80 *z)
{
  set_base(z);
  load(z, bytes, n);
  z->periodic_wait_mask = mask;
  if (b_init >= 0)
    z->b = (uint8_t)b_init;
  z->iff1 = z->iff2 = (uint8_t)(iff1 != 0);
  for (unsigned s = 0; s < n_steps; ++s) {
    hold_armed = hold;
    begin_step(z);
    z80_step(z);
    end_step(name, cfg);
  }
}

int main(void)
{
  static z80 cpu;
  z80 *z = &cpu;

  /* I/O forms: every prefix step plus the execute step. Four configs:
   * mask 0, one-free-phase mask (0x0E: only T0 free), each with and
   * without a 2T hold fired in the first bus callback of the step. */
  { static const uint8_t p[] = {0xD3, 0x10}; run("out_n_a", p, sizeof(p), "m0", 0, 0, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xDB, 0x10}; run("in_a_n", p, sizeof(p), "m0", 0, 0, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x40}; run("in_b_c", p, sizeof(p), "m0", 0, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x49}; run("out_c_c", p, sizeof(p), "m0", 0, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA2}; run("ini", p, sizeof(p), "m0", 0, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB2}; run("inir", p, sizeof(p), "m0", 0, 0, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA3}; run("outi", p, sizeof(p), "m0", 0, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB3}; run("otir", p, sizeof(p), "m0", 0, 0, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xD3, 0x10}; run("out_n_a", p, sizeof(p), "mE", 0x0E, 0, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xDB, 0x10}; run("in_a_n", p, sizeof(p), "mE", 0x0E, 0, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x40}; run("in_b_c", p, sizeof(p), "mE", 0x0E, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x49}; run("out_c_c", p, sizeof(p), "mE", 0x0E, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA2}; run("ini", p, sizeof(p), "mE", 0x0E, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB2}; run("inir", p, sizeof(p), "mE", 0x0E, 0, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA3}; run("outi", p, sizeof(p), "mE", 0x0E, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB3}; run("otir", p, sizeof(p), "mE", 0x0E, 0, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xD3, 0x10}; run("out_n_a", p, sizeof(p), "m0h", 0, 1, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xDB, 0x10}; run("in_a_n", p, sizeof(p), "m0h", 0, 1, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x40}; run("in_b_c", p, sizeof(p), "m0h", 0, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x49}; run("out_c_c", p, sizeof(p), "m0h", 0, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA2}; run("ini", p, sizeof(p), "m0h", 0, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB2}; run("inir", p, sizeof(p), "m0h", 0, 1, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA3}; run("outi", p, sizeof(p), "m0h", 0, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB3}; run("otir", p, sizeof(p), "m0h", 0, 1, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xD3, 0x10}; run("out_n_a", p, sizeof(p), "mEh", 0x0E, 1, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xDB, 0x10}; run("in_a_n", p, sizeof(p), "mEh", 0x0E, 1, 1, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x40}; run("in_b_c", p, sizeof(p), "mEh", 0x0E, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0x49}; run("out_c_c", p, sizeof(p), "mEh", 0x0E, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA2}; run("ini", p, sizeof(p), "mEh", 0x0E, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB2}; run("inir", p, sizeof(p), "mEh", 0x0E, 1, 4, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xA3}; run("outi", p, sizeof(p), "mEh", 0x0E, 1, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xED, 0xB3}; run("otir", p, sizeof(p), "mEh", 0x0E, 1, 4, -1, 0, z); }
  /* LD A,I; DD CB. */
  { static const uint8_t p[] = {0xED, 0x57}; run("ld_a_i", p, sizeof(p), "m0", 0, 0, 2, -1, 0, z); }
  { static const uint8_t p[] = {0xDD, 0xCB, 0x02, 0x06}; run("ddcb", p, sizeof(p), "m0", 0, 0, 3, -1, 0, z); }
  /* NOP then acknowledge, IM 1: the NOP step, then the ack step. */
  {
    static const uint8_t p[] = {0x00, 0x00};
    set_base(z);
    load(z, p, sizeof(p));
    z->iff1 = z->iff2 = 1;
    z80_gen_int(z);
    for (int s = 0; s < 2; ++s) {
      begin_step(z);
      z80_step(z);
      end_step("ack_im1_after_nop", "m0");
    }
  }
  /* Memory-ending instruction then acknowledge, IM 2 (vector table set). */
  {
    static const uint8_t p[] = {0x22, 0x00, 0x20, 0x00};
    set_base(z);
    load(z, p, sizeof(p));
    z->interrupt_mode = 2;
    z->i = 0x20;
    ram[0x20FF] = 0x00;
    ram[0x2100] = 0x30;
    z->iff1 = z->iff2 = 1;
    z80_gen_int(z);
    for (int s = 0; s < 2; ++s) {
      begin_step(z);
      z80_step(z);
      end_step("ack_im2_after_mem", "m0");
    }
  }
  /* Halt-state fetch, then acknowledge from the halt state, IM 0 plain. */
  {
    static const uint8_t p[] = {0x76, 0x00};
    set_base(z);
    load(z, p, sizeof(p));
    z->interrupt_mode = 0;
    begin_step(z);
    z80_step(z);
    end_step("halt_enter", "m0");
    z->halted = 1;
    z->iff1 = z->iff2 = 1;
    begin_step(z);
    z80_step(z);
    end_step("halt_fetch", "m0");
    ack_first_byte = 0x00;
    z80_gen_int(z);
    for (int s = 0; s < 2; ++s) {
      begin_step(z);
      z80_step(z);
      end_step("ack_im0_from_halt", "m0");
    }
  }
  /* IM 0 with a prefix follow-on: DD then E9 (JP (IX)) off the bus. */
  {
    static const uint8_t p[] = {0x00};
    set_base(z);
    load(z, p, sizeof(p));
    z->interrupt_mode = 0;
    z->iff1 = 1;
    z->int_pending = 0;
    /* Prime the bus: first byte DD (prefix), then DD, then E9 (JP (IX)). */
    ack_first_byte = 0xDD;
    im0_first = 0xDD;
    im0_second = 0xE9;
    z80_gen_int(z);
    /* Acknowledge (DD) + follow-on INTA (E9) + the JP (IX) fetch run. */
    for (int s = 0; s < 4; ++s) {
      begin_step(z);
      z80_step(z);
      end_step("ack_im0_prefix", "m0");
    }
  }

  if (getenv("BUSCYCLE_DUMP") == NULL) {
    if (expected[expected_at] != NULL) {
      printf("FAIL: %u committed line(s) not reached\n", (unsigned)(expected_at));
      while (expected[expected_at] != NULL) {
        printf("  extra: %s\n", expected[expected_at]);
        ++expected_at;
        ++failures;
      }
    }
  }
  failures += window_failures;
  if (failures == 0)
    printf("buscycle: all ledger lines match\n");
  else
    printf("buscycle: %d failure(s)\n", failures);
  return failures != 0;
}
