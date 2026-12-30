// fork()/alarm()/waitpid() for the no-free-phase WAIT test below: the POSIX
// declarations stay hidden under strict C99 without the feature macro, so it
// comes before every system include.
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include "z80.h"

// MARK: simple memory interface
#define MEMORY_SIZE 0x10000
static uint8_t* memory = NULL;
static bool test_finished = 0;

static uint8_t rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  return memory[cycle->address];
}

static uint8_t wb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  memory[cycle->address] = cycle->data_out;
  return 0;
}

static int load_file(const char* filename, uint16_t addr) {
  FILE* f = fopen(filename, "rb");
  if (f == NULL) {
    fprintf(stderr, "error: can't open file '%s'.\n", filename);
    return 1;
  }

  // file size check:
  fseek(f, 0, SEEK_END);
  size_t file_size = ftell(f);
  rewind(f);

  if (file_size + addr >= MEMORY_SIZE) {
    fprintf(stderr, "error: file %s can't fit in memory.\n", filename);
    return 1;
  }

  // copying the bytes in memory:
  size_t result = fread(&memory[addr], sizeof(uint8_t), file_size, f);
  if (result != file_size) {
    fprintf(stderr, "error: while reading file '%s'\n", filename);
    return 1;
  }

  fclose(f);
  return 0;
}

static uint8_t in(z80* const z, uint16_t port) {
  (void)port;
  uint8_t operation = z->c;

  // print a character stored in E
  if (operation == 2) {
    printf("%c", z->e);
  }
  // print from memory at (DE) until '$' char
  else if (operation == 9) {
    uint16_t addr = (z->d << 8) | z->e;
    do {
      printf("%c", memory[addr++]);
    } while (memory[addr] != '$');
  }

  return 0xFF;
}

static void out(z80* const z, uint16_t port, uint8_t val) {
  (void)z;
  (void)port;
  (void)val;
  test_finished = 1;
}

// MARK: block output port address
// OUTI/OUTD decrement B before the port is accessed, so the port address
// carries the decremented B. (Amstrad CPC compendium, "B is decremented
// before accessing the port"; memptr_eng.txt gives MEMPTR = BC after the
// decrement, plus or minus one.) OTIR/OTDR do the same on their last
// iteration; an iteration that repeats sets MEMPTR to PC + 1 instead.
static uint16_t last_out_port = 0;
static uint8_t last_out_val = 0;
static int out_count = 0;

static void record_out(z80* const z, uint16_t port, uint8_t val) {
  (void)z;
  last_out_port = port;
  last_out_val = val;
  out_count += 1;
}

/* The one I/O callback most tests install: a write runs out() /
 * record_out() on the record's port and byte, a read answers through
 * in() on the CPU the install site recorded. The WR line bit separates
 * the two. */
static z80 *io_cpu;

/* Staged acknowledge answers: stage_ack_byte() sets the byte the first
 * acknowledge of a raise answers with; follow-on acknowledge cycles
 * answer ack_follow_byte (0xFF unless a case sets it after staging). */
static uint8_t ack_first_byte = 0xFF;
static uint8_t ack_follow_byte = 0xFF;
static unsigned ack_cycle_count;
static int ack_follow_calls;

static void stage_ack_byte(uint8_t first_byte) {
  ack_first_byte = first_byte;
  ack_follow_byte = 0xFF;
  ack_cycle_count = 0;
  ack_follow_calls = 0;
}

static uint8_t answer_ack_cycle(void) {
  if (ack_cycle_count != 0) {
    ack_follow_calls += 1;
    return ack_follow_byte;
  }
  ack_cycle_count = 1;
  return ack_first_byte;
}

static uint8_t io_request_test(void *userdata, const z80_bus_cycle_t *cycle) {
  (void)userdata;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return answer_ack_cycle();
  if ((cycle->lines_low & Z80_LINE_WR) != 0) {
    out(io_cpu, cycle->address, cycle->data_out);
    return 0;
  }
  return in(io_cpu, cycle->address);
}

static uint8_t io_request_record(void *userdata, const z80_bus_cycle_t *cycle) {
  (void)userdata;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return answer_ack_cycle();
  if ((cycle->lines_low & Z80_LINE_WR) != 0) {
    record_out(io_cpu, cycle->address, cycle->data_out);
    return 0;
  }
  return 0xFF;
}

static int check_out_port(const char* name, uint8_t opcode, uint16_t bc,
    uint16_t expected_port, uint16_t expected_memptr) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = io_request_record;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0xED;
  memory[0x0001] = opcode;
  memory[0x4000] = 0x5A;
  z.pc = 0;
  z.h = 0x40;
  z.l = 0x00;
  z.b = (uint8_t)(bc >> 8);
  z.c = (uint8_t)(bc & 0xFF);
  out_count = 0;
  // The ED prefix is its own step; run to the end of the instruction.
  do {
    z80_step(&z);
  } while (z.pending_prefix != Z80_PREFIX_NONE);
  int failed = 0;
  if (out_count != 1 || last_out_port != expected_port ||
      last_out_val != 0x5A) {
    printf("*** ERROR %s: port %04X value %02X (expected %04X value 5A)\n",
        name, last_out_port, last_out_val, expected_port);
    failed = 1;
  }
  if (z.mem_ptr != expected_memptr) {
    printf("*** ERROR %s: MEMPTR %04X (expected %04X)\n", name, z.mem_ptr,
        expected_memptr);
    failed = 1;
  }
  return failed;
}

static int run_outi_port_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  // BC=BE01: the port is BD01 (the CPC's CRTC data port address).
  r += check_out_port("outi", 0xA3, 0xBE01, 0xBD01, 0xBD02);
  r += check_out_port("outd", 0xAB, 0xBE01, 0xBD01, 0xBD00);
  // One repeating iteration of OTIR/OTDR (B is still non-zero afterwards):
  // MEMPTR is PC + 1 of the rewound instruction.
  r += check_out_port("otir", 0xB3, 0xBE01, 0xBD01, 0x0001);
  r += check_out_port("otdr", 0xBB, 0xBE01, 0xBD01, 0x0001);
  // The last iteration (B=1 becomes 0) behaves as OUTI/OUTD.
  r += check_out_port("otir last", 0xB3, 0x0101, 0x0001, 0x0002);
  r += check_out_port("otdr last", 0xBB, 0x0101, 0x0001, 0x0000);
  printf("*** outi port test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: block input MEMPTR
// INI/IND set MEMPTR from BC as it was before B is decremented, plus or
// minus one (memptr_eng.txt). INIR/INDR do the same on their last
// iteration; an iteration that repeats sets MEMPTR to PC + 1 instead.
static int check_in_memptr(const char* name, uint8_t opcode, uint16_t bc,
    uint16_t expected_memptr) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0xED;
  memory[0x0001] = opcode;
  z.pc = 0;
  z.h = 0x40;
  z.l = 0x00;
  z.b = (uint8_t)(bc >> 8);
  z.c = (uint8_t)(bc & 0xFF);
  // The ED prefix is its own step; run to the end of the instruction.
  do {
    z80_step(&z);
  } while (z.pending_prefix != Z80_PREFIX_NONE);
  if (z.mem_ptr != expected_memptr) {
    printf("*** ERROR %s: MEMPTR %04X (expected %04X)\n", name, z.mem_ptr,
        expected_memptr);
    return 1;
  }
  return 0;
}

static int run_ini_memptr_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  // BC=BE01: MEMPTR is BE01 + 1 and BE01 - 1, not the decremented BD01 + 1.
  r += check_in_memptr("ini", 0xA2, 0xBE01, 0xBE02);
  r += check_in_memptr("ind", 0xAA, 0xBE01, 0xBE00);
  // One repeating iteration (B is still non-zero afterwards): PC + 1.
  r += check_in_memptr("inir", 0xB2, 0xBE01, 0x0001);
  r += check_in_memptr("indr", 0xBA, 0xBE01, 0x0001);
  // The last iteration (B=1 becomes 0) behaves as INI/IND.
  r += check_in_memptr("inir last", 0xB2, 0x0101, 0x0102);
  r += check_in_memptr("indr last", 0xBA, 0x0101, 0x0100);
  printf("*** ini memptr test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: MEMPTR of single instructions
// Runs one instruction at address 0 and checks MEMPTR afterwards. MEMPTR
// starts at 1234 so that instructions which leave it alone, or only step
// it by one, can be told apart. memptr_eng.txt describes each rule.
static int check_memptr(const char* name, const uint8_t* code, int len,
    uint8_t a, uint16_t bc, uint16_t de, uint16_t hl, uint16_t ix,
    uint8_t at_hl, uint16_t expected_memptr) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memcpy(memory, code, (size_t)len);
  memory[hl] = at_hl;
  z.pc = 0;
  z.a = a;
  z.b = (uint8_t)(bc >> 8);
  z.c = (uint8_t)(bc & 0xFF);
  z.d = (uint8_t)(de >> 8);
  z.e = (uint8_t)(de & 0xFF);
  z.h = (uint8_t)(hl >> 8);
  z.l = (uint8_t)(hl & 0xFF);
  z.ix = ix;
  z.mem_ptr = 0x1234;
  // Prefix bytes are their own steps; run to the end of the instruction.
  // (Repeat cases rewind the pc and finish in the same opcode step, so the
  // loop ends with pending NONE there too.)
  do {
    z80_step(&z);
  } while (z.pending_prefix != Z80_PREFIX_NONE);
  if (z.mem_ptr != expected_memptr) {
    printf("*** ERROR %s: MEMPTR %04X (expected %04X)\n", name, z.mem_ptr,
        expected_memptr);
    return 1;
  }
  return 0;
}

static int run_memptr_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  static const uint8_t cpir[] = {0xED, 0xB1};
  static const uint8_t cpdr[] = {0xED, 0xB9};
  static const uint8_t ldir[] = {0xED, 0xB0};
  static const uint8_t lddr[] = {0xED, 0xB8};
  static const uint8_t in_a_n[] = {0xDB, 0xFF};
  static const uint8_t in_a_fe[] = {0xDB, 0xFE};
  static const uint8_t jr[] = {0x18, 0x05};
  static const uint8_t jp_ix[] = {0xDD, 0xE9};
  static const uint8_t ld_nn_ix[] = {0xDD, 0x22, 0x00, 0x60};
  static const uint8_t ld_ix_nn[] = {0xDD, 0x2A, 0x00, 0x60};
  static const uint8_t out_c_b[] = {0xED, 0x41};
  static const uint8_t in_b_c[] = {0xED, 0x40};
  int r = 0;
  // CPIR/CPDR: a repeating iteration sets PC + 1; the last one (BC reaches
  // 0, or A matches) behaves as CPI/CPD, MEMPTR + 1 or - 1.
  r += check_memptr("cpir repeat", cpir, 2, 0x01, 0x0002, 0, 0x4000, 0, 0x00,
      0x0001);
  r += check_memptr("cpir last bc", cpir, 2, 0x01, 0x0001, 0, 0x4000, 0, 0x00,
      0x1235);
  r += check_memptr("cpir last match", cpir, 2, 0x01, 0x0005, 0, 0x4000, 0,
      0x01, 0x1235);
  r += check_memptr("cpdr repeat", cpdr, 2, 0x01, 0x0002, 0, 0x4000, 0, 0x00,
      0x0001);
  r += check_memptr("cpdr last bc", cpdr, 2, 0x01, 0x0001, 0, 0x4000, 0, 0x00,
      0x1233);
  r += check_memptr("cpdr last match", cpdr, 2, 0x01, 0x0005, 0, 0x4000, 0,
      0x01, 0x1233);
  // LDIR/LDDR: PC + 1 on a repeating iteration, unchanged on the last one.
  r += check_memptr("ldir repeat", ldir, 2, 0, 0x0002, 0x5000, 0x4000, 0, 0,
      0x0001);
  r += check_memptr("ldir last", ldir, 2, 0, 0x0001, 0x5000, 0x4000, 0, 0,
      0x1234);
  r += check_memptr("lddr last", lddr, 2, 0, 0x0001, 0x5000, 0x4000, 0, 0,
      0x1234);
  // IN A,(n): (A << 8 | n) + 1, A taken before the read; n=FF carries.
  // The input value (FF from in()) must not be used: n=FE tells them apart.
  r += check_memptr("in a,(n)", in_a_n, 2, 0x12, 0, 0, 0x4000, 0, 0, 0x1300);
  r += check_memptr("in a,(fe)", in_a_fe, 2, 0x12, 0, 0, 0x4000, 0, 0,
      0x12FF);
  // JR e: the jump target.
  r += check_memptr("jr", jr, 2, 0, 0, 0, 0x4000, 0, 0, 0x0007);
  // JP (IX) leaves MEMPTR alone.
  r += check_memptr("jp (ix)", jp_ix, 2, 0, 0, 0, 0x4000, 0x5678, 0, 0x1234);
  // LD (nn),IX and LD IX,(nn): nn + 1.
  r += check_memptr("ld (nn),ix", ld_nn_ix, 4, 0, 0, 0, 0x4000, 0, 0, 0x6001);
  r += check_memptr("ld ix,(nn)", ld_ix_nn, 4, 0, 0, 0, 0x4000, 0, 0, 0x6001);
  // OUT (C),r and IN r,(C): BC + 1, with BC taken before IN B writes B.
  r += check_memptr("out (c),b", out_c_b, 2, 0, 0x12FF, 0, 0x4000, 0, 0,
      0x1300);
  r += check_memptr("in b,(c)", in_b_c, 2, 0, 0x12FF, 0, 0x4000, 0, 0, 0x1300);
  printf("*** memptr test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: block-instruction repeat X/Y flags
// pack_qf/seed_qf live with the Q-latch suite further down; declared here
// so this suite can seed F and read it back as a byte.
static uint8_t pack_qf(const z80* const z);
static void seed_qf(z80* const z, uint8_t f);
// Runs one step of a block instruction at `addr` and checks the full F
// byte. On a repeating iteration (BC - 1 != 0, and no match for CPIR/CPDR)
// X/Y come from the rewound PC: bit 11 feeds X, bit 13 feeds Y, where the
// PC points back at the ED byte. The last iteration (BC reaches 0, or a
// match) keeps the LDI/CPI formula. Everything besides X/Y is what
// ldi()/cpi() compute: S/Z/C keep their seeded value, H and N are cleared
// (LDI) or come from the subtraction (CPI), PV is set while BC is nonzero
// afterwards. F is seeded with 0 so an untouched flag reads back 0.
static int check_blockxy(const char* name, const uint8_t* code, uint16_t addr,
    uint8_t a, uint16_t bc, uint16_t de, uint16_t hl,
    uint8_t at_hl, uint16_t expected_pc, uint8_t expected_f) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memcpy(&memory[addr], code, 2);
  memory[hl] = at_hl;
  z.pc = addr;
  z.a = a;
  z.b = (uint8_t)(bc >> 8);
  z.c = (uint8_t)(bc & 0xFF);
  z.d = (uint8_t)(de >> 8);
  z.e = (uint8_t)(de & 0xFF);
  z.h = (uint8_t)(hl >> 8);
  z.l = (uint8_t)(hl & 0xFF);
  seed_qf(&z, 0);
  // Prefix bytes are their own steps; run to the end of the instruction.
  // (A repeat rewinds the pc and finishes in the same opcode step, so the
  // loop ends with pending NONE there too.)
  do {
    z80_step(&z);
  } while (z.pending_prefix != Z80_PREFIX_NONE);
  int failed = 0;
  if (z.pc != expected_pc) {
    printf("*** ERROR %s: PC %04X (expected %04X)\n", name, z.pc,
        expected_pc);
    failed = 1;
  }
  const uint8_t f = pack_qf(&z);
  if (f != expected_f) {
    printf("*** ERROR %s: F %02X (expected %02X)\n", name, f, expected_f);
    failed = 1;
  }
  return failed;
}

static int run_blockxy_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  static const uint8_t ldir[] = {0xED, 0xB0};
  static const uint8_t lddr[] = {0xED, 0xB8};
  static const uint8_t cpir[] = {0xED, 0xB1};
  static const uint8_t cpdr[] = {0xED, 0xB9};
  int r = 0;
  // LDIR repeats: the LDI formula gives X = bit 3 and Y = bit 1 of
  // (HL) + A, which the PC rule overrides. A = (HL) = FF makes the
  // formula read 1/1, A = (HL) = 00 makes it read 0/0.
  r += check_blockxy("ldir repeat xy00", ldir, 0x0000, 0xFF, 2, 0x5000,
      0x4000, 0xFF, 0x0000, 0x04);
  r += check_blockxy("ldir repeat xy10", ldir, 0x0800, 0x00, 2, 0x5000,
      0x4000, 0x00, 0x0800, 0x0C);
  r += check_blockxy("ldir repeat xy01", ldir, 0x2000, 0x00, 2, 0x5000,
      0x4000, 0x00, 0x2000, 0x24);
  r += check_blockxy("ldir repeat xy11", ldir, 0x2800, 0x00, 2, 0x5000,
      0x4000, 0x00, 0x2800, 0x2C);
  // LDIR last (BC reaches 0): the LDI formula stands. A = (HL) = 00 gives
  // formula X/Y = 0/0 while the PC rule at 0x2800 would give 1/1.
  r += check_blockxy("ldir last", ldir, 0x2800, 0x00, 1, 0x5000, 0x4000,
      0x00, 0x2802, 0x00);
  // LDDR repeat overrides the same way; LDDR last keeps the formula. The
  // 0x0000 repeat uses A = (HL) = FF so the formula reads 1/1 against the
  // PC rule's 0/0.
  r += check_blockxy("lddr repeat xy11", lddr, 0x2800, 0x00, 2, 0x5000,
      0x4000, 0x00, 0x2800, 0x2C);
  r += check_blockxy("lddr repeat xy00", lddr, 0x0000, 0xFF, 2, 0x5000,
      0x4000, 0xFF, 0x0000, 0x04);
  r += check_blockxy("lddr last", lddr, 0x0000, 0xFF, 1, 0x5000, 0x4000,
      0xFF, 0x0002, 0x28);
  // CPIR repeats: A = 01 over (HL) = 00 misses with formula X/Y = 0/0;
  // A = 00 over (HL) = F7 misses with formula X/Y = 1/0 (the subtraction
  // half-borrows, and X/Y read result - H). N, PV and the half-borrow stay
  // set, the rest is 0.
  r += check_blockxy("cpir repeat xy11", cpir, 0x2800, 0x01, 2, 0, 0x4000,
      0x00, 0x2800, 0x2E);
  r += check_blockxy("cpir repeat xy00", cpir, 0x0000, 0x00, 2, 0, 0x4000,
      0xF7, 0x0000, 0x16);
  // CPIR last by BC or by match: the CPI formula stands (here 0/0), PV
  // stays set on a match while BC is still nonzero afterwards.
  r += check_blockxy("cpir last bc", cpir, 0x2800, 0x01, 1, 0, 0x4000,
      0x00, 0x2802, 0x02);
  r += check_blockxy("cpir last match", cpir, 0x0000, 0x05, 2, 0, 0x4000,
      0x05, 0x0002, 0x46);
  // The same match at 0x2800: the formula still gives X/Y 0/0, while
  // reading bits 11/13 of the PC on this last iteration would give 1/1.
  r += check_blockxy("cpir last match 2800", cpir, 0x2800, 0x05, 2, 0, 0x4000,
      0x05, 0x2802, 0x46);
  // CPDR repeat overrides the same way; CPDR last by BC or match keeps
  // the formula. The 0x0000 repeat uses A = 00 over (HL) = F7 so the
  // formula reads 1/0 against the PC rule's 0/0; the last-bc case uses
  // A = 08 over (HL) = 00 so the formula reads 1/0 (F 0x0A) against the
  // PC rule's 0/0 (F 0x02). The last-match case at 0x0000 cannot differ:
  // a match forces result 0 with no half-borrow, so the formula is 0/0
  // exactly like the PC rule there.
  r += check_blockxy("cpdr repeat xy11", cpdr, 0x2800, 0x01, 2, 0, 0x4000,
      0x00, 0x2800, 0x2E);
  r += check_blockxy("cpdr repeat xy00", cpdr, 0x0000, 0x00, 2, 0, 0x4000,
      0xF7, 0x0000, 0x16);
  r += check_blockxy("cpdr last bc", cpdr, 0x0000, 0x08, 1, 0, 0x4000,
      0x00, 0x0002, 0x0A);
  r += check_blockxy("cpdr last match", cpdr, 0x2800, 0x05, 2, 0, 0x4000,
      0x05, 0x2802, 0x46);
  // At 0x07FE the pre-rewind PC is 0x0800, so X/Y from PC+2 would read 1/0.
  r += check_blockxy("ldir repeat 07fe", ldir, 0x07FE, 0x00, 2, 0x5000,
      0x4000, 0x00, 0x07FE, 0x04);
  // At 0x27FF MEMPTR lands on 0x2800, so X/Y from PC+1 (MEMPTR) would
  // read 1/1.
  r += check_blockxy("ldir repeat 27ff", ldir, 0x27FF, 0x00, 2, 0x5000,
      0x4000, 0x00, 0x27FF, 0x24);
  printf("*** block x/y test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: I/O block instruction flags
// IN r,(C) reports X/Y from the value read (bits 3 and 5). INI/IND/OUTI/
// OUTD set S/Z/X/Y from the decremented B, N from bit 7 of the port or
// memory byte, H and C when a 9-bit sum k overflows past 255, and PV from
// the parity of (k & 7) xor the decremented B, where k pairs the data byte
// with the neighbouring register: L after the HL step for the OUT pair,
// C + 1 for INI, C - 1 for IND. A repeating INIR/INDR/OTIR/OTDR iteration
// instead reports X/Y from bits 11/13 of the rewound PC and adjusts H/PV
// for the rewind (the extra end-of-instruction states the Z80Decoder notes
// describe for interrupted block instructions); the last iteration, where
// B reaches 0, keeps the plain single-step result. Every expected F byte
// below is the final state of the named SingleStepTests vector, replayed
// register-for-register (initial B/C/HL, the byte at HL, the port value).
static uint8_t ioflags_port_val = 0;
static int ioflags_port_count = 0;

static uint8_t ioflags_in(z80* const z, uint16_t port) {
  (void)z;
  (void)port;
  ioflags_port_count += 1;
  return ioflags_port_val;
}

static void ioflags_out(z80* const z, uint16_t port, uint8_t val) {
  (void)z;
  (void)port;
  (void)val;
  ioflags_port_count += 1;
}

static uint8_t ioflags_request(void *userdata, const z80_bus_cycle_t *cycle) {
  (void)userdata;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return answer_ack_cycle();
  if ((cycle->lines_low & Z80_LINE_WR) != 0) {
    ioflags_out(io_cpu, cycle->address, cycle->data_out);
    return 0;
  }
  return ioflags_in(io_cpu, cycle->address);
}

// Runs one I/O block step at `addr` and checks the full F byte, the PC,
// and that exactly one port access happened. The data byte comes from the
// port for the IN pair (ioflags_port_val) and from memory at HL for the
// OUT pair (at_hl).
static int check_ioflag(const char* name, const uint8_t* code, uint16_t addr,
    uint8_t b, uint8_t c, uint16_t hl, uint8_t at_hl, uint8_t port_val,
    uint16_t expected_pc, uint8_t expected_f) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = ioflags_request;
  memset(memory, 0, MEMORY_SIZE);
  memcpy(&memory[addr], code, 2);
  memory[hl] = at_hl;
  z.pc = addr;
  z.b = b;
  z.c = c;
  z.h = (uint8_t)(hl >> 8);
  z.l = (uint8_t)(hl & 0xFF);
  ioflags_port_val = port_val;
  ioflags_port_count = 0;
  seed_qf(&z, 0);
  // Prefix bytes are their own steps; run to the end of the instruction.
  // (A repeat rewinds the pc and finishes in the same opcode step, so the
  // loop ends with pending NONE there too.)
  do {
    z80_step(&z);
  } while (z.pending_prefix != Z80_PREFIX_NONE);
  int failed = 0;
  if (z.pc != expected_pc) {
    printf("*** ERROR %s: PC %04X (expected %04X)\n", name, z.pc,
        expected_pc);
    failed = 1;
  }
  const uint8_t f = pack_qf(&z);
  if (f != expected_f) {
    printf("*** ERROR %s: F %02X (expected %02X)\n", name, f, expected_f);
    failed = 1;
  }
  if (ioflags_port_count != 1) {
    printf("*** ERROR %s: %d port accesses (expected 1)\n", name,
        ioflags_port_count);
    failed = 1;
  }
  return failed;
}

static int run_ioflags_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  static const uint8_t in_b_c[] = {0xED, 0x40};
  static const uint8_t ini[] = {0xED, 0xA2};
  static const uint8_t inir[] = {0xED, 0xB2};
  static const uint8_t ind[] = {0xED, 0xAA};
  static const uint8_t indr[] = {0xED, 0xBA};
  static const uint8_t outi[] = {0xED, 0xA3};
  static const uint8_t otir[] = {0xED, 0xB3};
  static const uint8_t outd[] = {0xED, 0xAB};
  static const uint8_t otdr[] = {0xED, 0xBB};
  int r = 0;
  // IN B,(C): X/Y read bits 3/5 of the port value (here 92 = 5C, bit 3
  // set and bit 5 clear, so a swapped X/Y reads back 24). The M5 mutant
  // (no X/Y) reports 0/0 and reads F 04.
  r += check_ioflag("in b,(c) xy", in_b_c, 0xF54A, 120, 9, 0xBF28, 0,
      92, 0xF54C, 0x0C); // SingleStepTests "ED 40 0001"
  // INI: k = data + (C + 1); H/C set past 255, PV from (k & 7) ^ B.
  r += check_ioflag("ini k over", ini, 0x5CB7, 64, 237, 0x72D5, 0, 117,
      0x5CB9, 0x3D); // SingleStepTests "ED A2 0001", k = 355
  r += check_ioflag("ini k within", ini, 0xD3A9, 102, 98, 0x550F, 0, 91,
      0xD3AB, 0x24); // SingleStepTests "ED A2 0000", k = 190
  // INI with data + C == 255: the M2 mutant (C instead of C + 1 in k)
  // misses the carry and reads H/C 0/0 (F 87).
  r += check_ioflag("ini c plus one", ini, 0x8315, 131, 17, 0xB73D, 0, 238,
      0x8317, 0x97); // SingleStepTests "ED A2 0342", k = 256
  // IND: k = data + (C - 1).
  r += check_ioflag("ind k over", ind, 0x0251, 41, 156, 0xF2B0, 0, 198,
      0x0253, 0x3B); // SingleStepTests "ED AA 0003", k = 353
  r += check_ioflag("ind k within", ind, 0x90BE, 250, 136, 0xAAB0, 0, 41,
      0x90C0, 0xAC); // SingleStepTests "ED AA 0000", k = 176
  // OUTI: k = data + L after the HL increment.
  r += check_ioflag("outi k over", outi, 0xCA85, 216, 10, 0x0590, 242, 0,
      0xCA87, 0x97); // SingleStepTests "ED A3 0000", k = 387
  r += check_ioflag("outi k within", outi, 0x9301, 56, 143, 0xD340, 156, 0,
      0x9303, 0x22); // SingleStepTests "ED A3 0001", k = 221
  // OUTI with data + L == 255 before the increment: the M1 mutant (the
  // old L in k) misses the carry and reads H/C 0/0 (F 07).
  r += check_ioflag("outi incremented l", outi, 0xDEFF, 121, 199, 0xF151,
      174, 0, 0xDF01, 0x3F); // SingleStepTests "ED A3 00E6", k = 256
  // OUTD: k = data + L after the HL decrement.
  r += check_ioflag("outd k over", outd, 0xF722, 221, 88, 0xC9FB, 192, 0,
      0xF724, 0x9F); // SingleStepTests "ED AB 0001", k = 442
  r += check_ioflag("outd k within", outd, 0xBA1C, 217, 147, 0xDE11, 208, 0,
      0xBA1E, 0x8E); // SingleStepTests "ED AB 0000", k = 224
  // INIR repeats: X/Y from bits 11/13 of the rewound PC, H/PV adjusted
  // for the rewind, in every carry/data-bit-7 combination. The M3 mutant
  // (no H/PV change) keeps the plain single-step H/PV here.
  r += check_ioflag("inir repeat carry data80", inir, 0x5F7E, 255, 216,
      0xA02C, 0, 172, 0x5F7E, 0x8B); // SingleStepTests "ED B2 0007"
  r += check_ioflag("inir repeat carry dataclear", inir, 0x7BD7, 109, 157,
      0x13B2, 0, 118, 0x7BD7, 0x29); // SingleStepTests "ED B2 0000"
  r += check_ioflag("inir repeat nocarry data80", inir, 0x361D, 50, 55,
      0x42E9, 0, 154, 0x361D, 0x22); // SingleStepTests "ED B2 0001"
  r += check_ioflag("inir repeat nocarry dataclear", inir, 0x8B51, 213, 22,
      0x4A2E, 0, 26, 0x8B51, 0x8C); // SingleStepTests "ED B2 0003"
  // At 0x07FF the pre-rewind PC is 0x0801, so X/Y from the next PC instead
  // of the rewound one (the M4 mutant) would read 1/0.
  r += check_ioflag("inir repeat next-pc xy", inir, 0x07FF, 143, 41, 0x50E6,
      0, 86, 0x07FF, 0x84); // SingleStepTests "ED B2 0370"
  // INIR last (B reaches 0): the plain INI result stands.
  r += check_ioflag("inir last", inir, 0xB829, 1, 216, 0x3336, 0, 198,
      0xB82B, 0x53); // SingleStepTests "ED B2 004B"
  // INDR repeat with the carry set (k = 394): the plain rule gives H/PV
  // 1/1 (F 9F); the repeat change clears both.
  r += check_ioflag("indr repeat carry", indr, 0x9F58, 252, 212,
      0xBBB2, 0, 183, 0x9F58, 0x8B); // SingleStepTests "ED BA 0001"
  // OTIR repeat with the carry set (k = 362): the plain rule gives H = 1
  // (F 97); the repeat change clears it.
  r += check_ioflag("otir repeat carry", otir, 0x10EE, 186, 250,
      0xB4A3, 198, 0, 0x10EE, 0x87); // SingleStepTests "ED B3 0001"
  // OTDR repeats: the same four combinations for the OUT pair.
  r += check_ioflag("otdr repeat carry data80", otdr, 0xDD5F, 225, 160,
      0x125C, 213, 0, 0xDD5F, 0x9F); // SingleStepTests "ED BB 0000"
  r += check_ioflag("otdr repeat carry dataclear", otdr, 0x7D6C, 252, 106,
      0xD6AA, 125, 0, 0x7D6C, 0xAD); // SingleStepTests "ED BB 0003"
  r += check_ioflag("otdr repeat nocarry data80", otdr, 0x52BF, 207, 184,
      0xF013, 162, 0, 0x52BF, 0x86); // SingleStepTests "ED BB 0001"
  r += check_ioflag("otdr repeat nocarry dataclear", otdr, 0x0BE5, 20, 165,
      0xD9AE, 39, 0, 0x0BE5, 0x0C); // SingleStepTests "ED BB 0004"
  // At 0x6FFE the pre-rewind PC is 0x7000, so X/Y from the next PC (the
  // M4 mutant) would read 0/1 instead of 1/1.
  r += check_ioflag("otdr repeat next-pc xy", otdr, 0x6FFE, 137, 186,
      0x2BAB, 133, 0, 0x6FFE, 0xAF); // SingleStepTests "ED BB 019A"
  // OTDR last (B reaches 0): the plain OUTD result stands. The corpus
  // holds no OTDR vector with B reaching 0, so this replays "ED AB 0274"
  // (an OUTD vector with initial B 1) under the OTDR opcode: outd() runs
  // once and the repeat branch is not taken. k = 285 overflows and the PC
  // has bit 11 set, so adjusting H/PV or X/Y on the last iteration (as a
  // repeat would) shows: X reads back 1, PV flips to 0 (F 57 expected).
  r += check_ioflag("otdr last", otdr, 0x8850, 1, 239, 0x5E8F, 143, 0,
      0x8852, 0x57);
  printf("*** io block flags test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: interrupt after EI
// No maskable interrupt is accepted at the boundary right after EI, only
// after the instruction that follows it (z80-documented section 5.5). A host
// that raises an interrupt between z80_step() calls and services it at once
// with z80_check_interrupt() must get the same answer at that boundary as
// z80_step()'s own trailing check did.
static void init_ei_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
  z->interrupt_mode = 1;
}

static uint16_t pushed_return(const z80* const z) {
  return (uint16_t)(memory[z->sp] | (memory[(uint16_t)(z->sp + 1)] << 8));
}

static int check_ei_boundary(const char* name, bool ei_on_bus) {
  z80 z;
  init_ei_cpu(&z);
  if (ei_on_bus) {
    // IM 0 with EI on the bus: the interrupt is accepted after the NOP at
    // 0000, EI runs off the bus without moving pc, and pc stays at 0001.
    z.interrupt_mode = 0;
    z.iff1 = 1;
    z.iff2 = 1;
    stage_ack_byte(0xFB); z80_gen_int(&z);
    z80_step(&z);
    if (z.pc != 0x0001 || !z.iff1 || !z.iff2) {
      printf("*** ERROR %s: after EI on the bus pc %04X iff1 %d iff2 %d"
             " (expected 0001 1 1)\n", name, z.pc, z.iff1, z.iff2);
      return 1;
    }
    z.interrupt_mode = 1;
  } else {
    memory[0x0000] = 0xFB; // ei
    z80_step(&z);
    if (z.pc != 0x0001 || !z.iff1 || !z.iff2) {
      printf("*** ERROR %s: after EI pc %04X iff1 %d iff2 %d"
             " (expected 0001 1 1)\n", name, z.pc, z.iff1, z.iff2);
      return 1;
    }
  }
  const uint16_t next = z.pc;

  // Raised at EI's boundary and checked there again: not accepted.
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_check_interrupt(&z);
  if (z.pc != next || !z.int_pending) {
    printf("*** ERROR %s: interrupt accepted right after EI (pc %04X)\n",
        name, z.pc);
    return 1;
  }
  // Accepted once the next instruction has run.
  z80_step(&z);
  if (z.pc != 0x0038 || pushed_return(&z) != (uint16_t)(next + 1)) {
    printf("*** ERROR %s: pc %04X return %04X (expected 0038 %04X)\n", name,
        z.pc, pushed_return(&z), (uint16_t)(next + 1));
    return 1;
  }
  return 0;
}

// The EI hold-off is for maskable interrupts only: NMI is recognised at the
// end of every instruction, whatever the interrupt flip-flops say
// (z80-documented section 2.5, NMI pin), so also right after EI.
static int check_nmi_after_ei(const char* name, bool raised_during_ei) {
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  if (raised_during_ei) {
    z80_gen_nmi(&z); // taken by z80_step()'s own check at EI's end
    z80_step(&z);
  } else {
    z80_step(&z);
    z80_gen_nmi(&z);
    z80_check_interrupt(&z);
  }
  if (z.pc != 0x0066 || z.nmi_pending || pushed_return(&z) != 0x0001) {
    printf("*** ERROR %s: pc %04X return %04X nmi_pending %d"
           " (expected 0066 0001 0)\n", name, z.pc, pushed_return(&z),
        z.nmi_pending);
    return 1;
  }
  return 0;
}

// The interrupt is still pending, not accepted: pc where the program left it.
static int expect_held(const char* name, const char* where, const z80* const z,
    uint16_t pc) {
  if (z->pc != pc || !z->int_pending) {
    printf("*** ERROR %s: %s pc %04X int_pending %d (expected %04X 1)\n",
        name, where, z->pc, z->int_pending, pc);
    return 1;
  }
  return 0;
}

// The interrupt was accepted in IM 1 with `ret` as its return address, and
// the acknowledge cleared both flip-flops.
static int expect_taken(const char* name, const z80* const z, uint16_t ret) {
  if (z->pc != 0x0038 || z->int_pending || pushed_return(z) != ret ||
      z->iff1 || z->iff2) {
    printf("*** ERROR %s: pc %04X return %04X int_pending %d iff1 %d iff2 %d"
           " (expected 0038 %04X 0 0 0)\n", name, z->pc, pushed_return(z),
        z->int_pending, z->iff1, z->iff2, ret);
    return 1;
  }
  return 0;
}

// A run of EIs holds the interrupt off through all of them; it is accepted
// after the first instruction that is not an EI (z80-documented section 5.5,
// "a large sequence of EI instructions").
static int check_ei_ei(void) {
  const char* name = "ei ; ei";
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0xFB; // ei
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_check_interrupt(&z);
  if (expect_held(name, "after the first EI", &z, 0x0001)) {
    return 1;
  }
  z80_step(&z);
  z80_check_interrupt(&z);
  if (expect_held(name, "after the second EI", &z, 0x0002)) {
    return 1;
  }
  z80_step(&z); // nop
  return expect_taken(name, &z, 0x0003);
}

// DI right after EI clears IFF1 before the hold-off ends, so the interrupt
// is never accepted and stays pending.
static int check_ei_di(void) {
  const char* name = "ei ; di";
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0xF3; // di
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  z80_check_interrupt(&z);
  if (expect_held(name, "after DI", &z, 0x0002)) {
    return 1;
  }
  z80_step(&z); // nop
  if (expect_held(name, "after the NOP", &z, 0x0003)) {
    return 1;
  }
  if (z.iff1 || z.iff2) {
    printf("*** ERROR %s: iff1 %d iff2 %d (expected 0 0)\n", name, z.iff1,
        z.iff2);
    return 1;
  }
  return 0;
}

// EI ; HALT with an interrupt pending: accepted at HALT's own boundary, and
// the return address is the instruction after HALT (z80-documented section
// 5.4, "the PC is increased before the interrupt routine is called").
static int check_ei_halt(void) {
  const char* name = "ei ; halt";
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0x76; // halt
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  if (expect_held(name, "after EI", &z, 0x0001)) {
    return 1;
  }
  z80_step(&z);
  if (z.halted) {
    printf("*** ERROR %s: still halted after the acknowledge\n", name);
    return 1;
  }
  return expect_taken(name, &z, 0x0002);
}

// DD FB acts as EI, one prefix step at a time: no interrupt between the
// prefix and FB (z80-documented section 5.5, "including the prefixed ones"),
// and the hold-off covers the instruction after it, as for a plain EI.
static int check_prefixed_ei(void) {
  const char* name = "dd fb";
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0xFB; // ei
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // DD prefix step: the interrupt stays held
  z80_check_interrupt(&z);
  if (expect_held(name, "after the DD step", &z, 0x0001)) {
    return 1;
  }
  z80_step(&z); // FB step: EI sets the hold-off
  z80_check_interrupt(&z);
  if (expect_held(name, "after DD FB", &z, 0x0002)) {
    return 1;
  }
  if (!z.iff1 || !z.iff2) {
    printf("*** ERROR %s: iff1 %d iff2 %d (expected 1 1)\n", name, z.iff1,
        z.iff2);
    return 1;
  }
  z80_step(&z); // nop
  return expect_taken(name, &z, 0x0003);
}

// RETN copies IFF2 into IFF1 with no hold-off: a pending interrupt is
// accepted at RETN's own boundary, with RETN's target as return address.
// With IFF2 clear it stays disabled and the interrupt stays pending.
static int check_retn_pending(const char* name, bool iff2) {
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x45; // retn
  memory[0xF000] = 0x34; // return address 1234
  memory[0xF001] = 0x12;
  z.iff1 = 0;
  z.iff2 = iff2;
  z80_step(&z); // ED prefix step
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // RETN itself
  if (iff2) {
    return expect_taken(name, &z, 0x1234);
  }
  return expect_held(name, "after RETN", &z, 0x1234);
}

static int run_ei_delay_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_ei_boundary("ei", false);
  r += check_ei_boundary("ei on the im 0 bus", true);
  r += check_nmi_after_ei("nmi raised during ei", true);
  r += check_nmi_after_ei("nmi raised after ei", false);
  r += check_ei_ei();
  r += check_ei_di();
  r += check_ei_halt();
  r += check_prefixed_ei();
  r += check_retn_pending("retn with int pending", true);
  r += check_retn_pending("retn with iff2 clear", false);
  printf("*** ei delay test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: RETI restores IFF1
// RETI copies IFF2 into IFF1 like RETN (z80-documented sections 3.4 and
// 5.3). It matters after an NMI taken inside a maskable handler: the NMI
// clears IFF1 only, and a RETI back out of that state must re-enable.
static int check_reti_iff(const char* name, uint8_t opcode) {
  z80 z;
  init_ei_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = opcode;
  memory[0xF000] = 0x34; // return address 1234
  memory[0xF001] = 0x12;
  z.iff1 = 0;
  z.iff2 = 1;
  z80_step(&z); // ED prefix step
  z80_step(&z); // RETI/RETN itself
  if (z.pc != 0x1234 || !z.iff1 || !z.iff2) {
    printf("*** ERROR %s: pc %04X iff1 %d iff2 %d (expected 1234 1 1)\n",
        name, z.pc, z.iff1, z.iff2);
    return 1;
  }
  return 0;
}

static int run_reti_iff_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_reti_iff("reti", 0x4D);
  r += check_reti_iff("retn", 0x45);
  printf("*** reti iff test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: stray DD/FD prefix and R
// Every prefix byte is its own step with its own R increment, so a stray
// DD/FD prefix keeps its increment even though the next prefix drops it:
// LD A,R behind one stray prefix reads R0 + 3 (DD, ED, ED op) and behind
// two R0 + 4; LD R,A leaves R = A in both cases (z80-documented
// section 6.1).
static void init_stray_r_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  z80_set_timing(z, &z80_timing_cpc);
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
  z->r = 0x10;
  z->a = 0x50;
}

static int check_ld_a_r_after_stray(const char* name, int strays,
    uint8_t exp_a, uint8_t exp_r) {
  z80 z;
  init_stray_r_cpu(&z);
  for (int i = 0; i < strays; i++) {
    memory[i] = 0xDD;
  }
  memory[strays] = 0xED;
  memory[strays + 1] = 0x5F; // ld a,r
  for (int i = 0; i < strays + 2; i++) {
    z80_step(&z);
  }
  if (z.a != exp_a || z.r != exp_r || z.pc != (uint16_t)(strays + 2)) {
    printf("*** ERROR %s: a %02X r %02X pc %04X (expected %02X %02X %04X)\n",
        name, z.a, z.r, z.pc, exp_a, exp_r, strays + 2);
    return 1;
  }
  return 0;
}

static int check_ld_r_a_after_stray(const char* name, int strays) {
  z80 z;
  init_stray_r_cpu(&z);
  for (int i = 0; i < strays; i++) {
    memory[i] = 0xDD;
  }
  memory[strays] = 0xED;
  memory[strays + 1] = 0x4F; // ld r,a
  for (int i = 0; i < strays + 2; i++) {
    z80_step(&z);
  }
  if (z.r != 0x50 || z.a != 0x50 || z.pc != (uint16_t)(strays + 2)) {
    printf("*** ERROR %s: a %02X r %02X pc %04X (expected 50 50 %04X)\n",
        name, z.a, z.r, z.pc, strays + 2);
    return 1;
  }
  return 0;
}

static int run_stray_r_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_ld_a_r_after_stray("dd ed 5f", 1, 0x13, 0x13);
  r += check_ld_a_r_after_stray("dd dd ed 5f", 2, 0x14, 0x14);
  r += check_ld_r_a_after_stray("dd ed 4f", 1);
  r += check_ld_r_a_after_stray("dd dd ed 4f", 2);
  printf("*** stray prefix R test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: long DD/FD prefix chains
// A run of DD/FD prefixes runs one step per byte: each prefix is its own
// 1 µs fetch with its own R increment, and every step between the first
// prefix and the opcode carries the pending prefix with no interrupt
// accepted in between. All cycle counts below use the CPC table so the µs
// numbers read directly.
static void init_chain_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  z80_set_timing(z, &z80_timing_cpc);
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
}

// 1000 mixed DD/FD prefixes and LD IX/IY,nn run one step per byte: pc past
// the whole chain, the index register of the last prefix, one µs per prefix
// plus the 3 µs of the LD step (its 4 µs table charge minus the prefix µs),
// one R increment per fetch, MEMPTR untouched.
static int check_long_chain(void) {
  const char* name = "1000 mixed prefixes";
  z80 z;
  init_chain_cpu(&z);
  for (int i = 0; i < 1000; i++) {
    memory[i] = (i & 1) ? 0xFD : 0xDD; // the last prefix is FD
  }
  memory[1000] = 0x21; // ld iz,**
  memory[1001] = 0x34;
  memory[1002] = 0x12;
  z.r = 0xFF;
  const unsigned long cyc0 = z.cyc;
  int steps = 0;
  do {
    z80_step(&z);
    steps += 1;
  } while (z.pending_prefix != Z80_PREFIX_NONE && steps < 2000);
  if (steps != 1001 || z.pc != 1003 || z.iy != 0x1234 || z.ix != 0 ||
      z.cyc - cyc0 != 1003 || z.r != 0xE8 || z.mem_ptr != 0) {
    printf("*** ERROR %s: steps %d pc %04X ix %04X iy %04X cyc %lu r %02X"
        " memptr %04X (expected 1001 03EB 0000 1234 +1003 E8 0000)\n",
        name, steps, z.pc, z.ix, z.iy, z.cyc - cyc0, z.r, z.mem_ptr);
    return 1;
  }
  return 0;
}

// IM 0 follow-on bytes after a prefix arrive over acknowledge cycles with
// pc frozen: each bus byte is its own step, with no wrap bound. The first
// step runs the NOP at 0 (pc to 1), then the acknowledge takes the first
// prefix byte; each follow-on step fetches one byte over its own
// acknowledge cycle until LD iz,nn ends the instruction, its operand
// bytes read at the frozen PC.
static unsigned im0_intas;
static int im0_prefixes_left;
static int im0_reads;
static int im0_acks;

static uint8_t im0_chain_read(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->read_purpose == Z80_READ_OPERAND) {
    im0_reads++;
    if (im0_reads == 1) {
      return 0x34;
    }
    if (im0_reads == 2) {
      return 0x12;
    }
    return 0x00;
  }
  return rb(userdata, cycle);
}

static uint8_t im0_chain_request(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE) {
    if (im0_acks == 0) {
      im0_acks++;
      return 0xDD; // the first prefix byte
    }
    im0_intas++;
    if (im0_prefixes_left > 0) {
      im0_prefixes_left--;
      return 0xDD;
    }
    return 0x21; // ld iz,**
  }
  return io_request_test(userdata, cycle);
}

static int check_im0_chain(void) {
  const char* name = "im0 prefix chain";
  z80 z;
  init_chain_cpu(&z);
  z.interrupt_mode = 0;
  z.iff1 = 1;
  z.iff2 = 1;
  z.memory_read = im0_chain_read;
  z.io_request = im0_chain_request;
  im0_intas = 0;
  im0_prefixes_left = 999; // with the first acknowledge byte: 1000 prefixes
  im0_reads = 0;
  im0_acks = 0;
  z.r = 0x10;
  stage_ack_byte(0xDD); z80_gen_int(&z); // first prefix byte
  const unsigned long cyc0 = z.cyc;
  int steps = 0;
  do {
    z80_step(&z);
    steps += 1;
  } while (z.pending_prefix != Z80_PREFIX_NONE && steps < 2000);
  // R: seed 10h + 1 (the NOP) + 1 (the acknowledge prefix) + 999 (bus
  // prefixes) + 1 (LD iz,nn). cyc: 3 for the first step (NOP + acknowledge
  // + prefix), 2 per bus prefix step (INTA fetch + prefix), 4 for the last
  // (INTA fetch + LD iz,nn minus the prefix µs).
  if (steps != 1001 || z.ix != 0x1234 || z.iy != 0 || z.r != 0x7A ||
      im0_intas != 1000 || im0_acks != 1 || z.pc != 1 ||
      z.cyc - cyc0 != 2005 || z.im0_active != 0 || z.int_pending) {
    printf("*** ERROR %s: steps %d ix %04X iy %04X r %02X intas %u acks %d"
        " pc %04X cyc %lu active %d pending %d"
        " (expected 1001 1234 0000 7A 1000 1 0001 +2005 0 0)\n",
        name, steps, z.ix, z.iy, z.r, im0_intas, im0_acks, z.pc,
        z.cyc - cyc0, z.im0_active, z.int_pending);
    return 1;
  }
  return 0;
}

static int run_chain_long_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  const int r = check_long_chain();
  printf("*** long prefix chain test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

static int run_chain_im0_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  const int r = check_im0_chain();
  printf("*** im0 prefix chain test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: every prefix is its own step
// Each CB/ED/DD/FD prefix byte is one z80_step(): one M1 fetch, R + 1 and
// 1 us on the CPC table. The next step decodes the following byte by the
// pending prefix. No INT or NMI is accepted after a prefix; EI holds off
// INT only (NMI still goes through). All cycle counts below use the CPC
// table so the us numbers read directly.
static void init_prefix_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  z80_set_timing(z, &z80_timing_cpc);
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
  z->r = 0x10;
}

// No interrupt after a prefix exactly when a prefix is pending.
static int check_accept_matches_prefix(const char* name, const char* where,
    const z80* const z) {
  const int pending = z->pending_prefix != Z80_PREFIX_NONE;
  const int none = z->int_accept == Z80_ACCEPT_NONE;
  if (pending != none) {
    printf("*** ERROR %s %s: pending %02X accept %u"
        " (NONE exactly while a prefix is pending)\n",
        name, where, z->pending_prefix, z->int_accept);
    return 1;
  }
  return 0;
}

// T1, one prefix: DD 21 34 12 costs 1 + 3 us, R + 1 per step.
static int check_prefix_single(void) {
  const char* name = "single DD prefix";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x21; // ld ix,**
  memory[0x0002] = 0x34;
  memory[0x0003] = 0x12;
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_DD ||
      z.int_accept != Z80_ACCEPT_NONE || z.cyc != 1 || z.r != 0x11 ||
      z.ix != 0) {
    printf("*** ERROR %s after the prefix: pc %04X pending %02X accept %u"
        " cyc %lu r %02X ix %04X (expected 0001 DD NONE 1 11 0000)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r, z.ix);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the prefix", &z);
  z80_step(&z);
  if (z.pc != 4 || z.pending_prefix != Z80_PREFIX_NONE ||
      z.int_accept != Z80_ACCEPT_ALL || z.cyc != 4 || z.r != 0x12 ||
      z.ix != 0x1234) {
    printf("*** ERROR %s after the opcode: pc %04X pending %02X accept %u"
        " cyc %lu r %02X ix %04X (expected 0004 NONE ALL 4 12 1234)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r, z.ix);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the opcode", &z);
  return r;
}

// T2, chain: DD FD DD 21 34 12. The last prefix wins, so IX is loaded.
static int check_prefix_chain(void) {
  const char* name = "DD FD DD chain";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0xFD;
  memory[0x0002] = 0xDD;
  memory[0x0003] = 0x21; // ld iz,**
  memory[0x0004] = 0x34;
  memory[0x0005] = 0x12;
  static const uint8_t want_prefix[3] = {
    Z80_PREFIX_DD, Z80_PREFIX_FD, Z80_PREFIX_DD
  };
  int r = 0;
  for (int step = 0; step < 3; step++) {
    z80_step(&z);
    if (z.pc != (uint16_t)(step + 1) ||
        z.pending_prefix != want_prefix[step] ||
        z.int_accept != Z80_ACCEPT_NONE || z.cyc != (unsigned long)(step + 1) ||
        z.r != (uint8_t)(0x11 + step)) {
      printf("*** ERROR %s step %d: pc %04X pending %02X accept %u cyc %lu"
          " r %02X (expected %04X %02X NONE %d %02X)\n", name, step + 1, z.pc,
          z.pending_prefix, z.int_accept, z.cyc, z.r, step + 1,
          want_prefix[step], step + 1, 0x11 + step);
      r = 1;
    }
    r += check_accept_matches_prefix(name, "on a prefix step", &z);
  }
  z80_step(&z);
  if (z.pc != 6 || z.pending_prefix != Z80_PREFIX_NONE ||
      z.int_accept != Z80_ACCEPT_ALL || z.cyc != 6 || z.r != 0x14 ||
      z.ix != 0x1234 || z.iy != 0) {
    printf("*** ERROR %s after the opcode: pc %04X pending %02X accept %u"
        " cyc %lu r %02X ix %04X iy %04X"
        " (expected 0006 NONE ALL 6 14 1234 0000)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r, z.ix, z.iy);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the opcode", &z);
  return r;
}

// T3, CB and ED: CB 47 costs 1 + 1; LDIR with BC = 2 costs 1 + 5 with PC
// back, then 1 + 4.
static int check_prefix_cb(void) {
  const char* name = "CB prefix";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xCB;
  memory[0x0001] = 0x47; // bit 0,a
  z.a = 0x01;
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_CB ||
      z.int_accept != Z80_ACCEPT_NONE || z.cyc != 1 || z.r != 0x11) {
    printf("*** ERROR %s after the prefix: pc %04X pending %02X accept %u"
        " cyc %lu r %02X (expected 0001 CB NONE 1 11)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the prefix", &z);
  z80_step(&z);
  if (z.pc != 2 || z.pending_prefix != Z80_PREFIX_NONE ||
      z.int_accept != Z80_ACCEPT_ALL || z.cyc != 2 || z.r != 0x12 ||
      z.zf != 0) {
    printf("*** ERROR %s after the opcode: pc %04X pending %02X accept %u"
        " cyc %lu r %02X zf %d (expected 0002 NONE ALL 2 12 0)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r, z.zf);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the opcode", &z);
  return r;
}

static int check_prefix_ldir(void) {
  const char* name = "ED LDIR";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0xB0; // ldir
  memory[0x4000] = 0xAA;
  memory[0x4001] = 0xAA; // the second pass copies this one to 0x5001
  z.b = 0;
  z.c = 2;
  z.h = 0x40;
  z.l = 0x00;
  z.d = 0x50;
  z.e = 0x00;
  int r = 0;
  z80_step(&z); // ED prefix
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_ED ||
      z.int_accept != Z80_ACCEPT_NONE || z.cyc != 1 || z.r != 0x11) {
    printf("*** ERROR %s after the prefix: pc %04X pending %02X accept %u"
        " cyc %lu r %02X (expected 0001 ED NONE 1 11)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the prefix", &z);
  z80_step(&z); // first pass: BC 2 -> 1, PC back
  if (z.pc != 0 || z.pending_prefix != Z80_PREFIX_NONE ||
      z.int_accept != Z80_ACCEPT_ALL || z.cyc != 6 || z.r != 0x12 ||
      ((uint16_t)(z.b << 8) | z.c) != 1) {
    printf("*** ERROR %s first pass: pc %04X pending %02X accept %u cyc %lu"
        " r %02X bc %02X%02X (expected 0000 NONE ALL 6 12 0001)\n",
        name, z.pc, z.pending_prefix, z.int_accept, z.cyc, z.r, z.b, z.c);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the first pass", &z);
  z80_step(&z); // ED prefix again
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_ED || z.cyc != 7 ||
      z.r != 0x13) {
    printf("*** ERROR %s second prefix: pc %04X pending %02X cyc %lu r %02X"
        " (expected 0001 ED 7 13)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the second prefix", &z);
  z80_step(&z); // last pass: BC 1 -> 0, PC past
  if (z.pc != 2 || z.pending_prefix != Z80_PREFIX_NONE || z.cyc != 11 ||
      z.r != 0x14 || z.b != 0 || z.c != 0 || memory[0x5000] != 0xAA ||
      memory[0x5001] != 0xAA) {
    printf("*** ERROR %s last pass: pc %04X pending %02X cyc %lu r %02X"
        " bc %02X%02X (expected 0002 NONE 11 14 0000)\n",
        name, z.pc, z.pending_prefix, z.cyc, z.r, z.b, z.c);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the last pass", &z);
  return r;
}

// T4, DDCB: DD CB 05 46 costs 1, 1, 4 with R + 1, + 1, + 0. The third step
// reads d and op as operands and the (IX+d) byte as data, with no M1.
// The T counter pins the two internal T between the op and the data
// access: 4 + 4 + 12 = 20, so dropping them reads 18 with cyc unchanged.
static z80_read_kind_t ddcb_kinds[8];
static int ddcb_kind_count;

static uint8_t ddcb_kind_rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (ddcb_kind_count < 8) {
    ddcb_kinds[ddcb_kind_count++] =
        (z80_read_kind_t)cycle->read_purpose;
  }
  return memory[cycle->address];
}

static int check_prefix_ddcb(void) {
  const char* name = "DDCB step";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0xCB;
  memory[0x0002] = 0x05; // d
  memory[0x0003] = 0x46; // bit 0,(ix+5)
  z.ix = 0x4000;
  memory[0x4005] = 0x81;
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_DD || z.cyc != 1 ||
      z.t_counter != 4 || z.r != 0x11) {
    printf("*** ERROR %s step 1: pc %04X pending %02X cyc %lu t %lu r %02X"
        " (expected 0001 DD 1 4 11)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.t_counter, z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 1", &z);
  z80_step(&z);
  if (z.pc != 2 || z.pending_prefix != Z80_PREFIX_DDCB || z.cyc != 2 ||
      z.t_counter != 8 || z.r != 0x12) {
    printf("*** ERROR %s step 2: pc %04X pending %02X cyc %lu t %lu r %02X"
        " (expected 0002 DDCB 2 8 12)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.t_counter, z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 2", &z);
  z.memory_read = ddcb_kind_rb;
  ddcb_kind_count = 0;
  z80_step(&z);
  if (z.pc != 4 || z.pending_prefix != Z80_PREFIX_NONE || z.cyc != 6 ||
      z.t_counter != 20 || z.r != 0x12 || z.zf != 0) {
    printf("*** ERROR %s step 3: pc %04X pending %02X cyc %lu t %lu r %02X"
        " zf %d (expected 0004 NONE 6 20 12 0)\n", name, z.pc,
        z.pending_prefix, z.cyc, z.t_counter, z.r, z.zf);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 3", &z);
  if (ddcb_kind_count != 3 || ddcb_kinds[0] != Z80_READ_OPERAND ||
      ddcb_kinds[1] != Z80_READ_OPERAND || ddcb_kinds[2] != Z80_READ_DATA) {
    printf("*** ERROR %s step 3: %d reads (expected OPERAND OPERAND DATA)\n",
        name, ddcb_kind_count);
    r = 1;
  }
  for (int i = 0; i < ddcb_kind_count; i++) {
    if (ddcb_kinds[i] == Z80_READ_M1) {
      printf("*** ERROR %s step 3: read %d is an M1 fetch\n", name, i);
      r = 1;
    }
  }
  return r;
}

// T4b, FDCB: FD CB 05 46 mirrors the DDCB step on IY -- 1, 1, 4 us with
// R + 1, + 1, + 0, and the same two internal T, so 4 + 4 + 12 = 20 T.
static int check_prefix_fdcb(void) {
  const char* name = "FDCB step";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xFD;
  memory[0x0001] = 0xCB;
  memory[0x0002] = 0x05; // d
  memory[0x0003] = 0x46; // bit 0,(iy+5)
  z.iy = 0x4000;
  memory[0x4005] = 0x81;
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_FD || z.cyc != 1 ||
      z.t_counter != 4 || z.r != 0x11) {
    printf("*** ERROR %s step 1: pc %04X pending %02X cyc %lu t %lu r %02X"
        " (expected 0001 FD 1 4 11)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.t_counter, z.r);
    r = 1;
  }
  z80_step(&z);
  if (z.pc != 2 || z.pending_prefix != Z80_PREFIX_FDCB || z.cyc != 2 ||
      z.t_counter != 8 || z.r != 0x12) {
    printf("*** ERROR %s step 2: pc %04X pending %02X cyc %lu t %lu r %02X"
        " (expected 0002 FDCB 2 8 12)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.t_counter, z.r);
    r = 1;
  }
  z80_step(&z);
  if (z.pc != 4 || z.pending_prefix != Z80_PREFIX_NONE || z.cyc != 6 ||
      z.t_counter != 20 || z.r != 0x12 || z.zf != 0) {
    printf("*** ERROR %s step 3: pc %04X pending %02X cyc %lu t %lu r %02X"
        " zf %d (expected 0004 NONE 6 20 12 0)\n", name, z.pc,
        z.pending_prefix, z.cyc, z.t_counter, z.r, z.zf);
    r = 1;
  }
  return r;
}

// T5, DD ED: DD ED 6A runs ADC HL,HL on HL, leaving IX alone.
static int check_prefix_dd_ed(void) {
  const char* name = "DD ED ADC";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0xED;
  memory[0x0002] = 0x6A; // adc hl,hl
  z.h = 0x10;
  z.l = 0x00;
  z.ix = 0x4000;
  z.cf = 0;
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_DD || z.cyc != 1) {
    printf("*** ERROR %s step 1: pc %04X pending %02X cyc %lu"
        " (expected 0001 DD 1)\n", name, z.pc, z.pending_prefix, z.cyc);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 1", &z);
  z80_step(&z);
  if (z.pc != 2 || z.pending_prefix != Z80_PREFIX_ED || z.cyc != 2 ||
      ((uint16_t)(z.h << 8) | z.l) != 0x1000 || z.ix != 0x4000) {
    printf("*** ERROR %s step 2: pc %04X pending %02X cyc %lu hl %02X%02X"
        " ix %04X (expected 0002 ED 2 1000 4000)\n", name, z.pc,
        z.pending_prefix, z.cyc, z.h, z.l, z.ix);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 2", &z);
  z80_step(&z);
  if (z.pc != 3 || z.pending_prefix != Z80_PREFIX_NONE || z.cyc != 5 ||
      ((uint16_t)(z.h << 8) | z.l) != 0x2000 || z.ix != 0x4000) {
    printf("*** ERROR %s step 3: pc %04X pending %02X cyc %lu hl %02X%02X"
        " ix %04X (expected 0003 NONE 5 2000 4000)\n", name, z.pc,
        z.pending_prefix, z.cyc, z.h, z.l, z.ix);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 3", &z);
  return r;
}

// T6, ED DD: two 1 us steps, PC + 2, R + 2. The second byte runs as an
// invalid ED op with no effect, so no prefix stays pending afterwards.
static int check_prefix_ed_dd(void) {
  const char* name = "ED DD";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0xDD;
  z.a = 0x5A;
  z.mem_ptr = 0x1234;
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_ED || z.cyc != 1 ||
      z.r != 0x11) {
    printf("*** ERROR %s step 1: pc %04X pending %02X cyc %lu r %02X"
        " (expected 0001 ED 1 11)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 1", &z);
  z80_step(&z);
  if (z.pc != 2 || z.pending_prefix != Z80_PREFIX_NONE || z.cyc != 2 ||
      z.r != 0x12 || z.a != 0x5A || z.mem_ptr != 0x1234) {
    printf("*** ERROR %s step 2: pc %04X pending %02X cyc %lu r %02X"
        " (expected 0002 NONE 2 12)\n", name, z.pc, z.pending_prefix, z.cyc,
        z.r);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "step 2", &z);
  return r;
}

// T7, INT: with I set before DD 21 nn nn, nothing is taken after the
// prefix; it is taken after the opcode, stacking 0x0004.
static int check_prefix_int(void) {
  const char* name = "INT across a prefix";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x21; // ld ix,**
  memory[0x0002] = 0x34;
  memory[0x0003] = 0x12;
  z.interrupt_mode = 1;
  z.iff1 = 1;
  z.iff2 = 1;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || !z.int_pending || z.sp != 0xF000) {
    printf("*** ERROR %s after the prefix: pc %04X int %d sp %04X"
        " (expected 0001 1 F000)\n", name, z.pc, z.int_pending, z.sp);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the prefix", &z);
  z80_step(&z);
  r += expect_taken(name, &z, 0x0004);
  r += check_accept_matches_prefix(name, "after the acknowledge", &z);
  return r;
}

// T8, NMI: the same across a prefix, stacking 0x0004 at 0x66.
static int check_prefix_nmi(void) {
  const char* name = "NMI across a prefix";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x21; // ld ix,**
  memory[0x0002] = 0x34;
  memory[0x0003] = 0x12;
  z80_gen_nmi(&z);
  int r = 0;
  z80_step(&z);
  if (z.pc != 1 || !z.nmi_pending || z.sp != 0xF000) {
    printf("*** ERROR %s after the prefix: pc %04X nmi %d sp %04X"
        " (expected 0001 1 F000)\n", name, z.pc, z.nmi_pending, z.sp);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the prefix", &z);
  z80_step(&z);
  if (z.pc != 0x0066 || z.nmi_pending || pushed_return(&z) != 0x0004) {
    printf("*** ERROR %s after the opcode: pc %04X return %04X nmi %d"
        " (expected 0066 0004 0)\n", name, z.pc, pushed_return(&z),
        z.nmi_pending);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the acknowledge", &z);
  return r;
}

// T9, EI: INT waits for the instruction after EI, even across prefixes;
// NMI goes through right after EI.
static void init_prefix_ei_cpu(z80* const z) {
  init_prefix_cpu(z);
  z->interrupt_mode = 1;
  z->iff1 = 1;
  z->iff2 = 1;
}

static int check_prefix_ei_nop(void) {
  const char* name = "EI NOP with INT";
  z80 z;
  init_prefix_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0x00; // nop
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (z.pc != 1 || z.int_accept != Z80_ACCEPT_NMI_ONLY || !z.int_pending) {
    printf("*** ERROR %s after EI: pc %04X accept %u int %d"
        " (expected 0001 NMI_ONLY 1)\n", name, z.pc, z.int_accept,
        z.int_pending);
    r = 1;
  }
  z80_step(&z);
  r += expect_taken(name, &z, 0x0002);
  return r;
}

static int check_prefix_ei_ei_nop(void) {
  const char* name = "EI EI NOP with INT";
  z80 z;
  init_prefix_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0xFB; // ei
  memory[0x0002] = 0x00; // nop
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  int r = 0;
  if (z.pc != 2 || z.int_accept != Z80_ACCEPT_NMI_ONLY || !z.int_pending) {
    printf("*** ERROR %s after two EIs: pc %04X accept %u int %d"
        " (expected 0002 NMI_ONLY 1)\n", name, z.pc, z.int_accept,
        z.int_pending);
    r = 1;
  }
  z80_step(&z);
  r += expect_taken(name, &z, 0x0003);
  return r;
}

static int check_prefix_ei_dd_op(void) {
  const char* name = "EI DD LD IX with INT";
  z80 z;
  init_prefix_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0xDD;
  memory[0x0002] = 0x21; // ld ix,**
  memory[0x0003] = 0x34;
  memory[0x0004] = 0x12;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  int r = 0;
  if (z.pc != 2 || !z.int_pending || z.ix != 0) {
    printf("*** ERROR %s after the prefix: pc %04X int %d ix %04X"
        " (expected 0002 1 0000)\n", name, z.pc, z.int_pending, z.ix);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the prefix", &z);
  z80_step(&z);
  if (z.ix != 0x1234) {
    printf("*** ERROR %s after the opcode: ix %04X (expected 1234)\n",
        name, z.ix);
    r = 1;
  }
  r += expect_taken(name, &z, 0x0005);
  return r;
}

static int check_prefix_ei_nmi(void) {
  const char* name = "EI NOP with NMI";
  z80 z;
  init_prefix_ei_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0x00; // nop
  z80_gen_nmi(&z);
  z80_step(&z);
  int r = 0;
  if (z.pc != 0x0066 || z.nmi_pending || pushed_return(&z) != 0x0001) {
    printf("*** ERROR %s: pc %04X return %04X nmi %d (expected 0066 0001 0)\n",
        name, z.pc, pushed_return(&z), z.nmi_pending);
    r = 1;
  }
  return r;
}

// T10, IM0 prefix: the bus gives DD, then 0x21 over INTA, then the
// operands at the frozen PC. The acknowledge step leaves DD with the IM0
// run still open; the next step loads IX and leaves PC frozen.
static int prefix_im0_reads;

/* The follow-on acknowledge answers 0x21 (ld iz,** after the DD prefix)
 * through the staged ack_follow_byte; the operand bytes at the frozen
 * PC are 0x34 then 0x12. */
static uint8_t prefix_im0_read(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->read_purpose == Z80_READ_OPERAND) {
    prefix_im0_reads++;
    return prefix_im0_reads == 1 ? 0x34 : 0x12;
  }
  return rb(userdata, cycle);
}

static int check_prefix_im0_once(bool derived) {
  const char* name = derived ? "IM0 prefix derived" : "IM0 prefix";
  z80 z;
  init_prefix_cpu(&z);
  z.interrupt_mode = 0;
  z.iff1 = 1;
  z.iff2 = 1;
  z.memory_read = prefix_im0_read;
  prefix_im0_reads = 0;
  if (derived) {
    z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
    z.periodic_wait_mask = 0xD;
  }
  stage_ack_byte(0xDD); // the prefix byte on the bus
  ack_follow_byte = 0x21;
  z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_DD || !z.im0_active ||
      z.cyc != 3) {
    printf("*** ERROR %s after the acknowledge: pc %04X pending %02X"
        " active %d cyc %lu (expected 0001 DD 1 3)\n",
        name, z.pc, z.pending_prefix, z.im0_active, z.cyc);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the acknowledge", &z);
  z80_step(&z);
  if (z.pc != 1 || z.pending_prefix != Z80_PREFIX_NONE || z.im0_active ||
      z.cyc != 7 || z.ix != 0x1234 || ack_follow_calls != 1 ||
      prefix_im0_reads != 2) {
    printf("*** ERROR %s after the opcode: pc %04X pending %02X active %d"
        " cyc %lu ix %04X intas %d reads %d"
        " (expected 0001 NONE 0 7 1234 1 2)\n",
        name, z.pc, z.pending_prefix, z.im0_active, z.cyc, z.ix,
        ack_follow_calls, prefix_im0_reads);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the opcode", &z);
  return r;
}

static int check_prefix_im0(void) {
  int r = 0;
  r += check_prefix_im0_once(false);
  r += check_prefix_im0_once(true);
  return r;
}

// T11, invariant: accept is NONE exactly while a prefix is pending,
// across a DDCB run and an EI+NMI run.
static int check_prefix_invariant(void) {
  const char* name = "accept invariant";
  z80 z;
  init_prefix_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0xCB;
  memory[0x0002] = 0x05;
  memory[0x0003] = 0x46; // bit 0,(ix+5)
  memory[0x0004] = 0xFB; // ei
  z.ix = 0x4000;
  memory[0x4005] = 0x81;
  int r = 0;
  for (int step = 0; step < 3; step++) {
    z80_step(&z);
    r += check_accept_matches_prefix(name, "on a DDCB step", &z);
  }
  if (z.pc != 4 || z.pending_prefix != Z80_PREFIX_NONE ||
      z.int_accept != Z80_ACCEPT_ALL) {
    printf("*** ERROR %s after DDCB: pc %04X pending %02X accept %u"
        " (expected 0004 NONE ALL)\n", name, z.pc, z.pending_prefix,
        z.int_accept);
    r = 1;
  }
  z80_gen_nmi(&z);
  z80_step(&z); // EI with NMI: taken at once
  if (z.pc != 0x0066 || z.int_accept != Z80_ACCEPT_ALL) {
    printf("*** ERROR %s after EI+NMI: pc %04X accept %u"
        " (expected 0066 ALL)\n", name, z.pc, z.int_accept);
    r = 1;
  }
  r += check_accept_matches_prefix(name, "after the acknowledge", &z);
  return r;
}

static int run_prefix_step_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_prefix_single();
  r += check_prefix_chain();
  r += check_prefix_cb();
  r += check_prefix_ldir();
  r += check_prefix_ddcb();
  r += check_prefix_fdcb();
  r += check_prefix_dd_ed();
  r += check_prefix_ed_dd();
  r += check_prefix_int();
  r += check_prefix_nmi();
  r += check_prefix_ei_nop();
  r += check_prefix_ei_ei_nop();
  r += check_prefix_ei_dd_op();
  r += check_prefix_ei_nmi();
  r += check_prefix_im0();
  r += check_prefix_invariant();
  printf("*** per-prefix step test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: Q latch
// The core keeps an 8-bit Q latch behind SCF/CCF's undocumented X/Y
// flags: after an instruction that wrote the flags Q holds F, otherwise
// 0. A CB/ED/DD/FD prefix byte clears it (so DD/FD SCF/CCF read Q 0),
// as does an accepted NMI or maskable interrupt; POP AF and EX AF,AF'
// change F without latching it.
static void init_q_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
}

static uint8_t pack_qf(const z80* const z) {
  return (uint8_t)((z->cf << 0) | (z->nf << 1) | (z->pf << 2) |
      (z->xf << 3) | (z->hf << 4) | (z->yf << 5) | (z->zf << 6) |
      (z->sf << 7));
}

static void seed_qf(z80* const z, uint8_t f) {
  z->cf = (f >> 0) & 1;
  z->nf = (f >> 1) & 1;
  z->pf = (f >> 2) & 1;
  z->xf = (f >> 3) & 1;
  z->hf = (f >> 4) & 1;
  z->yf = (f >> 5) & 1;
  z->zf = (f >> 6) & 1;
  z->sf = (f >> 7) & 1;
}

// z80_init() clears Q; a step must overwrite it, never inherit it, so
// every check below seeds Q with garbage first.
static int check_q_init(void) {
  const char* name = "init";
  z80 z;
  z80_init(&z);
  if (z.q != 0) {
    printf("*** ERROR %s: q %02X (expected 00)\n", name, z.q);
    return 1;
  }
  return 0;
}

// ADD A,n writes the flags, so Q latches F: 0xFF + 0x01 wraps to zero
// with Z, H and C set (F 0x51).
static int check_q_after_add(void) {
  const char* name = "add a,n";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xC6; // add a,n
  memory[0x0001] = 0x01;
  z.a = 0xFF;
  z.q = 0xA5;
  z80_step(&z);
  if (pack_qf(&z) != 0x51 || z.q != 0x51) {
    printf("*** ERROR %s: q %02X f %02X (expected 51 51)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// NOP writes no flags, so Q is 0 even with F left at 0xFF.
static int check_q_after_nop(void) {
  const char* name = "nop";
  z80 z;
  init_q_cpu(&z);
  seed_qf(&z, 0xFF);
  z.q = 0xA5;
  z80_step(&z);
  if (pack_qf(&z) != 0xFF || z.q != 0) {
    printf("*** ERROR %s: q %02X f %02X (expected 00 FF)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// POP AF changes F but must not latch it: Q stays 0.
static int check_q_after_pop_af(void) {
  const char* name = "pop af";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xF1; // pop af
  memory[0xF000] = 0x18; // F
  memory[0xF001] = 0x00; // A
  z.q = 0xA5;
  z80_step(&z);
  if (z.a != 0 || pack_qf(&z) != 0x18 || z.q != 0) {
    printf("*** ERROR %s: a %02X q %02X f %02X (expected 00 00 18)\n",
        name, z.a, z.q, pack_qf(&z));
    return 1;
  }
  return 0;
}

// EX AF,AF' swaps F but must not latch it: Q stays 0.
static int check_q_after_ex_af(void) {
  const char* name = "ex af,af'";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x08; // ex af,af'
  z.a = 0x11;
  seed_qf(&z, 0x22);
  z.a_ = 0x33;
  z.f_ = 0x44;
  z.q = 0xA5;
  z80_step(&z);
  if (z.a != 0x33 || pack_qf(&z) != 0x44 || z.q != 0) {
    printf("*** ERROR %s: a %02X q %02X f %02X (expected 33 00 44)\n",
        name, z.a, z.q, pack_qf(&z));
    return 1;
  }
  return 0;
}

// LD A,I writes the flags (S/Z from A, P from IFF2, C preserved), so Q
// latches F: I 0x80 with IFF2 set and C seeded gives F 0x85.
static int check_q_after_ld_a_i(void) {
  const char* name = "ld a,i";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  z.i = 0x80;
  z.iff2 = 1;
  seed_qf(&z, 0xFF);
  z.q = 0xA5;
  z80_step(&z); // ED prefix
  z80_step(&z); // ld a,i
  if (z.a != 0x80 || pack_qf(&z) != 0x85 || z.q != 0x85) {
    printf("*** ERROR %s: a %02X q %02X f %02X (expected 80 85 85)\n",
        name, z.a, z.q, pack_qf(&z));
    return 1;
  }
  return 0;
}

// SCF after a flag writer reads Q == F: BIT 3,B leaves F 0x18, so
// (Q ^ F) | A is 0 and SCF's X/Y come out clear (F 0x01).
static int check_scf_after_bit(void) {
  const char* name = "bit 3,b ; scf";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xCB;
  memory[0x0001] = 0x58; // bit 3,b
  memory[0x0002] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0);
  z.b = 0x08;
  z.q = 0xA5;
  z80_step(&z); // CB prefix
  z80_step(&z); // bit 3,b
  z80_step(&z); // scf
  if (pack_qf(&z) != 0x01 || z.q != 0x01) {
    printf("*** ERROR %s: q %02X f %02X (expected 01 01)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// SCF after LD B,0 reads Q 0 with the same F 0x18 before it, so
// (Q ^ F) | A keeps X set (F 0x09) -- unlike the BIT case above.
static int check_scf_after_ld(void) {
  const char* name = "ld b,0 ; scf";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x18);
  z.q = 0xA5;
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x09 || z.q != 0x09) {
    printf("*** ERROR %s: q %02X f %02X (expected 09 09)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// POP AF then SCF behaves like the LD case, not the BIT case: the
// popped F 0x18 is not latched, so SCF still sees Q 0 (F 0x09).
static int check_scf_after_pop_af(void) {
  const char* name = "pop af ; scf";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xF1; // pop af
  memory[0x0001] = 0x37; // scf
  memory[0xF000] = 0x18; // F
  memory[0xF001] = 0x00; // A
  z.a = 0x99;
  z.q = 0xA5;
  z80_step(&z);
  if (z.q != 0) {
    printf("*** ERROR %s: q %02X after pop (expected 00)\n", name, z.q);
    return 1;
  }
  z80_step(&z);
  if (pack_qf(&z) != 0x09 || z.q != 0x09) {
    printf("*** ERROR %s: q %02X f %02X (expected 09 09)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// DD SCF reads Q 0: the prefix byte clears the seeded garbage, so with
// F 0x44 (Z+P) SCF's X/Y come out clear (F 0x45). An inherited Q 0xFF
// would give (Q ^ F) | A = 0xBB and F 0x6D instead.
static int check_dd_scf_clears_q(void) {
  const char* name = "dd 37";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x44);
  z.q = 0xFF;
  z80_step(&z); // DD prefix step: clears Q
  z80_step(&z); // SCF itself
  if (pack_qf(&z) != 0x45 || z.q != 0x45) {
    printf("*** ERROR %s: q %02X f %02X (expected 45 45)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// CCF's formula with Q 0: H takes old C (0), C sets, and X/Y come from
// (Q ^ F) | A = 0x18, so X sets (F 0x09).
static int check_ccf_after_ld(void) {
  const char* name = "ld b,0 ; ccf";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x3F; // ccf
  z.a = 0;
  seed_qf(&z, 0x18);
  z.q = 0xA5;
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x09 || z.q != 0x09) {
    printf("*** ERROR %s: q %02X f %02X (expected 09 09)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// z80_init() resets the vendor to Zilog, even after a value only a
// later vendor holds was stored in the field directly.
static int check_vendor_init_reset(void) {
  const char* name = "init resets vendor";
  z80 z;
  z80_init(&z);
  z.vendor = 0xA5;
  z80_init(&z);
  if (z.vendor != Z80_VENDOR_ZILOG) {
    printf("*** ERROR %s: vendor %02X (expected 00)\n", name, z.vendor);
    return 1;
  }
  return 0;
}

// A zero-initialised struct reads as Zilog: the field is 0, and SCF
// with Q 0, F 0x28 and A 0 sets X/Y (F 0x29). The timing table is
// attached by hand; only the vendor reading is under test.
static int check_vendor_zero_init(void) {
  const char* name = "zero init reads as zilog";
  z80 z;
  memset(&z, 0, sizeof z);
  if (z.vendor != Z80_VENDOR_ZILOG) {
    printf("*** ERROR %s: vendor %02X (expected 00)\n", name, z.vendor);
    return 1;
  }
  z.timing = &z80_timing_generic;
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0x37; // scf
  z.pc = 0;
  z.sp = 0xF000;
  z.a = 0;
  seed_qf(&z, 0x28);
  z80_step(&z);
  if (pack_qf(&z) != 0x29 || z.q != 0x29) {
    printf("*** ERROR %s: q %02X f %02X (expected 29 29)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// Out-of-range values clamp to Zilog, and the clamped core still runs
// the Zilog X/Y rule.
static int check_vendor_clamp(void) {
  const char* name = "set vendor clamps";
  z80 z;
  init_q_cpu(&z);
  // Derived from the last valid value, so later vendors need not edit
  // this list: the first two are the nearest out-of-range values, the
  // rest are wide and negative (as unsigned) bit patterns.
  static const uint8_t bad[] = {
    (uint8_t)(Z80_VENDOR_LAST + 1), (uint8_t)(Z80_VENDOR_LAST + 2),
    7, 0x7F, 0xFF, (uint8_t)(z80_vendor_t)-1
  };
  size_t i;
  for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
    z80_set_vendor(&z, (z80_vendor_t)bad[i]);
    if (z.vendor != Z80_VENDOR_ZILOG) {
      printf("*** ERROR %s: vendor %02X after setting %02X (expected 00)\n",
          name, z.vendor, bad[i]);
      return 1;
    }
  }
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  if (z.vendor != Z80_VENDOR_ZILOG) {
    printf("*** ERROR %s: vendor %02X (expected 00)\n", name, z.vendor);
    return 1;
  }
  memory[0x0000] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0;
  z80_step(&z);
  if (pack_qf(&z) != 0x29 || z.q != 0x29) {
    printf("*** ERROR %s: q %02X f %02X (expected 29 29)\n", name, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// SCF with Q 0, F 0x28 and A 0: the Zilog rule keeps X/Y set (F 0x29),
// with C set and H/N clear.
static int check_scf_q_zero_xy(void) {
  const char* name = "ld b,0 ; scf with f 28 (zilog)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x29 || z.q != 0x29 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 29 29)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// CCF with Q 0, F 0x28 (C clear) and A 0: H takes the old C (0), C
// sets, X/Y stay set (F 0x29), N clear.
static int check_ccf_q_zero_xy(void) {
  const char* name = "ld b,0 ; ccf with f 28 (zilog)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x3F; // ccf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x29 || z.q != 0x29 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 29 29)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// CCF after a flag writer reads Q == F: BIT 3,B leaves F 0x18, so
// (Q ^ F) | A is 0 and CCF's X/Y come out clear (F 0x01).
static int check_ccf_after_bit(void) {
  const char* name = "bit 3,b ; ccf (zilog)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xCB;
  memory[0x0001] = 0x58; // bit 3,b
  memory[0x0002] = 0x3F; // ccf
  z.a = 0;
  seed_qf(&z, 0);
  z.b = 0x08;
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  z80_step(&z); // CB prefix
  z80_step(&z); // bit 3,b
  z80_step(&z); // ccf
  if (pack_qf(&z) != 0x01 || z.q != 0x01 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 01 01)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// DD SCF after a flag writer reads Q 0 anyway: the prefix byte clears
// the latched F 0x28, so with A 0 the Zilog rule keeps X/Y set
// (F 0x29).
static int check_dd_scf_after_flag_writer(void) {
  const char* name = "flag writer ; dd 37 (zilog)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0x28; // as if a flag writer left F 0x28 latched
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  z80_step(&z); // DD prefix step: clears Q
  z80_step(&z); // SCF itself
  if (pack_qf(&z) != 0x29 || z.q != 0x29 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 29 29)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// SCF with A 0x28, F 0 and Q 0: A alone sets X/Y (F 0x29), with C set
// and H/N clear.
static int check_scf_a_xy(void) {
  const char* name = "ld b,0 ; scf with a 28 (zilog)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x37; // scf
  z.a = 0x28;
  seed_qf(&z, 0x00);
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x29 || z.q != 0x29 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 29 29)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// OUT (C),0 sends 0x00 on the Zilog behaviour. Only the later CMOS
// values change it, but this pins the untouched path against a send-0xFF
// regression.
static int check_ed71_sends_zero(void) {
  const char* name = "out (c),0 (zilog)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x71; // out (c),0
  z.b = 0x12;
  z.c = 0x34;
  z80_set_vendor(&z, Z80_VENDOR_ZILOG);
  z.io_request = io_request_record;
  out_count = 0;
  z80_step(&z); // ED prefix
  z80_step(&z); // out (c),0
  if (out_count != 1 || last_out_port != 0x1234 || last_out_val != 0x00) {
    printf("*** ERROR %s: count %d port %04X val %02X (expected 1 1234 00)\n",
        name, out_count, last_out_port, last_out_val);
    return 1;
  }
  return 0;
}

// SCF with Q 0, F 0x28 and A 0 on the NEC behaviour: the uPD780C takes
// X/Y from A alone, so both come out clear (F 0x01), with C set and H/N
// clear.
static int check_scf_q_zero_xy_nec(void) {
  const char* name = "ld b,0 ; scf with f 28 (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x01 || z.q != 0x01 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 01 01)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// CCF with Q 0, F 0x28 (C clear) and A 0 on the NEC behaviour: H takes
// the old C (0), C sets, X/Y come out clear (F 0x01), N clear.
static int check_ccf_q_zero_xy_nec(void) {
  const char* name = "ld b,0 ; ccf with f 28 (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x3F; // ccf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x01 || z.q != 0x01 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 01 01)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// SCF after a flag writer on the NEC behaviour reads Q == F: BIT 3,B
// leaves F 0x18, so A alone (0) sets X/Y and SCF's X/Y come out clear
// (F 0x01).
static int check_scf_after_bit_nec(void) {
  const char* name = "bit 3,b ; scf (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xCB;
  memory[0x0001] = 0x58; // bit 3,b
  memory[0x0002] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0);
  z.b = 0x08;
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z80_step(&z); // CB prefix
  z80_step(&z); // bit 3,b
  z80_step(&z); // scf
  if (pack_qf(&z) != 0x01 || z.q != 0x01 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 01 01)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// CCF after a flag writer on the NEC behaviour: same Q == F shape, so
// X/Y come out clear (F 0x01).
static int check_ccf_after_bit_nec(void) {
  const char* name = "bit 3,b ; ccf (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xCB;
  memory[0x0001] = 0x58; // bit 3,b
  memory[0x0002] = 0x3F; // ccf
  z.a = 0;
  seed_qf(&z, 0);
  z.b = 0x08;
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z80_step(&z); // CB prefix
  z80_step(&z); // bit 3,b
  z80_step(&z); // ccf
  if (pack_qf(&z) != 0x01 || z.q != 0x01 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 01 01)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// DD SCF after a flag writer on the NEC behaviour reads Q 0 anyway: the
// prefix byte clears the latched F 0x28, so with A 0 X/Y come out clear
// (F 0x01).
static int check_dd_scf_after_flag_writer_nec(void) {
  const char* name = "flag writer ; dd 37 (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x37; // scf
  z.a = 0;
  seed_qf(&z, 0x28);
  z.q = 0x28; // as if a flag writer left F 0x28 latched
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z80_step(&z); // DD prefix step: clears Q
  z80_step(&z); // SCF itself
  if (pack_qf(&z) != 0x01 || z.q != 0x01 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 01 01)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// SCF with A 0x28, F 0 and Q 0 on the NEC behaviour: A alone sets X/Y
// (F 0x29), with C set and H/N clear.
static int check_scf_a_xy_nec(void) {
  const char* name = "ld b,0 ; scf with a 28 (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x06; // ld b,n
  memory[0x0001] = 0x00;
  memory[0x0002] = 0x37; // scf
  z.a = 0x28;
  seed_qf(&z, 0x00);
  z.q = 0xA5;
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z80_step(&z);
  z80_step(&z);
  if (pack_qf(&z) != 0x29 || z.q != 0x29 || !z.cf || z.hf || z.nf) {
    printf("*** ERROR %s: c %d h %d n %d q %02X f %02X"
        " (expected 1 0 0 29 29)\n", name, z.cf, z.hf, z.nf, z.q,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// OUT (C),0 sends 0x00 on the NEC behaviour too: the uPD780C is NMOS
// and keeps the Zilog value.
static int check_ed71_sends_zero_nec(void) {
  const char* name = "out (c),0 (nec)";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x71; // out (c),0
  z.b = 0x12;
  z.c = 0x34;
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  z.io_request = io_request_record;
  out_count = 0;
  z80_step(&z); // ED prefix
  z80_step(&z); // out (c),0
  if (out_count != 1 || last_out_port != 0x1234 || last_out_val != 0x00) {
    printf("*** ERROR %s: count %d port %04X val %02X (expected 1 1234 00)\n",
        name, out_count, last_out_port, last_out_val);
    return 1;
  }
  return 0;
}

// Accepting a maskable interrupt drops the running instruction's flag
// state even when that instruction wrote the flags (ADD leaves F
// 0x51): Q is 0 afterwards.
static int check_q_after_int(void) {
  const char* name = "add a,n with int accepted";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xC6; // add a,n
  memory[0x0001] = 0x01;
  z.a = 0xFF;
  z.interrupt_mode = 1;
  z.iff1 = 1;
  z.iff2 = 1;
  z.q = 0xA5;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  int r = expect_taken(name, &z, 0x0002);
  if (z.q != 0) {
    printf("*** ERROR %s: q %02X (expected 00)\n", name, z.q);
    return 1;
  }
  return r;
}

// Same for NMI: the ADD's flags don't survive into Q.
static int check_q_after_nmi(void) {
  const char* name = "add a,n with nmi accepted";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0xC6; // add a,n
  memory[0x0001] = 0x01;
  z.a = 0xFF;
  z.q = 0xA5;
  z80_gen_nmi(&z);
  z80_step(&z);
  if (z.pc != 0x0066 || z.nmi_pending || pushed_return(&z) != 0x0002 ||
      z.q != 0) {
    printf("*** ERROR %s: pc %04X return %04X q %02X"
        " (expected 0066 0002 00)\n", name, z.pc, pushed_return(&z), z.q);
    return 1;
  }
  return 0;
}

// HALT writes no flags: Q is 0 after it.
static int check_q_after_halt(void) {
  const char* name = "halt";
  z80 z;
  init_q_cpu(&z);
  memory[0x0000] = 0x76; // halt
  z.q = 0xA5;
  z80_step(&z);
  if (!z.halted || z.q != 0) {
    printf("*** ERROR %s: halted %d q %02X (expected 1 00)\n", name,
        z.halted, z.q);
    return 1;
  }
  return 0;
}

static int run_qlatch_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_q_init();
  r += check_q_after_add();
  r += check_q_after_nop();
  r += check_q_after_pop_af();
  r += check_q_after_ex_af();
  r += check_q_after_ld_a_i();
  r += check_scf_after_bit();
  r += check_scf_after_ld();
  r += check_scf_after_pop_af();
  r += check_dd_scf_clears_q();
  r += check_ccf_after_ld();
  r += check_vendor_init_reset();
  r += check_vendor_zero_init();
  r += check_vendor_clamp();
  r += check_scf_q_zero_xy();
  r += check_ccf_q_zero_xy();
  r += check_ccf_after_bit();
  r += check_dd_scf_after_flag_writer();
  r += check_scf_a_xy();
  r += check_ed71_sends_zero();
  r += check_scf_q_zero_xy_nec();
  r += check_ccf_q_zero_xy_nec();
  r += check_scf_after_bit_nec();
  r += check_ccf_after_bit_nec();
  r += check_dd_scf_after_flag_writer_nec();
  r += check_scf_a_xy_nec();
  r += check_ed71_sends_zero_nec();
  r += check_q_after_int();
  r += check_q_after_nmi();
  r += check_q_after_halt();
  printf("*** q latch test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: NMOS LD A,I / LD A,R P/V bug
// On the NMOS part LD A,I and LD A,R copy IFF2 into P/V only after an
// interrupt acceptance at their end has cleared IFF2, so an accepted
// maskable interrupt leaves P/V = 0. Nothing else changes: an interrupt
// that is merely pending, an NMI, or any later instruction leaves the
// copied IFF2 alone.
static void init_ldair_cpu(z80* const z) {
  init_ei_cpu(z);
  z->iff1 = 1;
  z->iff2 = 1;
  z->i = 0x80;
  seed_qf(z, 0x01); // C is kept through LD A,I/R; P/V is seeded clear
}

// LD A,I with an INT accepted at its end: taken to 0x38 with return
// 0x0002, A reads I, and P/V is clear although IFF2 was set.
static int check_ldair_int_taken(void) {
  const char* name = "ld a,i with int accepted";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // ED prefix step: the interrupt stays held
  z80_step(&z); // ld a,i: taken at its end
  int r = expect_taken(name, &z, 0x0002);
  if (z.a != 0x80 || pack_qf(&z) != 0x81 || z.q != 0) {
    printf("*** ERROR %s: a %02X q %02X f %02X (expected 80 00 81)\n",
        name, z.a, z.q, pack_qf(&z));
    r = 1;
  }
  return r;
}

// LD A,I with an INT accepted at its end on the NEC behaviour: the
// uPD780C is NMOS, so P/V is clear although IFF2 was set.
static int check_ldair_int_taken_nec(void) {
  const char* name = "ld a,i with int accepted (nec)";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  z80_set_vendor(&z, Z80_VENDOR_NEC);
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // ED prefix step: the interrupt stays held
  z80_step(&z); // ld a,i: taken at its end
  int r = expect_taken(name, &z, 0x0002);
  if (z.a != 0x80 || pack_qf(&z) != 0x81 || z.q != 0) {
    printf("*** ERROR %s: a %02X q %02X f %02X (expected 80 00 81)\n",
        name, z.a, z.q, pack_qf(&z));
    r = 1;
  }
  return r;
}

// The control: without an interrupt LD A,I copies the set IFF2, so P/V
// stays set (S = 1 from A, C kept).
static int check_ldair_no_int(void) {
  const char* name = "ld a,i without int";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  z80_step(&z);
  z80_step(&z);
  if (z.pc != 0x0002 || z.int_pending || z.a != 0x80 ||
      pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: pc %04X pending %d a %02X f %02X"
        " (expected 0002 0 80 85)\n", name, z.pc, z.int_pending, z.a,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// The host path: the step ends first and the host takes the interrupt
// afterwards with z80_check_interrupt(). P/V is still cleared, so the
// rule lives at acceptance, not at instruction end.
static int check_ldair_host_check(void) {
  const char* name = "ld a,i with host-side accept";
  z80 z;
  init_ldair_cpu(&z);
  z.int_check_by_host = 1;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  z80_step(&z); // ED prefix step
  z80_check_interrupt(&z); // nothing pending
  z80_step(&z); // ld a,i runs with P/V set
  stage_ack_byte(0xFF); z80_gen_int(&z); // raised after the step
  z80_check_interrupt(&z); // taken here
  int r = expect_taken(name, &z, 0x0002);
  if (z.a != 0x80 || pack_qf(&z) != 0x81) {
    printf("*** ERROR %s: a %02X f %02X (expected 80 81)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// EI holds the interrupt off through its own boundary; it is taken at
// the end of LD A,I instead, with P/V clear.
static int check_ldair_after_ei(void) {
  const char* name = "ei ; ld a,i";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xFB; // ei
  memory[0x0001] = 0xED;
  memory[0x0002] = 0x57; // ld a,i
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // ei
  if (expect_held(name, "after EI", &z, 0x0001)) {
    return 1;
  }
  z80_step(&z); // ED prefix step
  if (expect_held(name, "after the ED step", &z, 0x0002)) {
    return 1;
  }
  z80_step(&z); // ld a,i: taken at its end
  int r = expect_taken(name, &z, 0x0003);
  if (z.a != 0x80 || pack_qf(&z) != 0x81) {
    printf("*** ERROR %s: a %02X f %02X (expected 80 81)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// LD A,R behaves the same: the ED and 5F steps refresh R from 0x10 to
// 0x12, A reads that back, the acknowledge fetch refreshes R once more,
// and the accepted INT clears P/V.
static int check_ldair_ld_a_r(void) {
  const char* name = "ld a,r with int accepted";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x5F; // ld a,r
  z.r = 0x10;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  int r = expect_taken(name, &z, 0x0002);
  if (z.a != 0x12 || z.r != 0x13 || pack_qf(&z) != 0x01) {
    printf("*** ERROR %s: a %02X r %02X f %02X (expected 12 13 01)\n",
        name, z.a, z.r, pack_qf(&z));
    r = 1;
  }
  return r;
}

// The window ends at once: an INT raised after LD A,I's step is taken
// after the NOP that follows, with P/V still set.
static int check_ldair_after_nop(void) {
  const char* name = "ld a,i ; nop with late int";
  z80 z;
  init_ldair_cpu(&z);
  z.int_check_by_host = 1;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  memory[0x0002] = 0x00; // nop
  z80_step(&z);
  z80_check_interrupt(&z);
  z80_step(&z);
  z80_check_interrupt(&z); // P/V set, nothing pending
  if (z.a != 0x80 || pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: a %02X f %02X after ld a,i (expected 80 85)\n",
        name, z.a, pack_qf(&z));
    return 1;
  }
  stage_ack_byte(0xFF); z80_gen_int(&z); // raised after LD A,I's step
  z80_step(&z); // nop
  z80_check_interrupt(&z); // taken here
  int r = expect_taken(name, &z, 0x0003);
  if (z.a != 0x80 || pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: a %02X f %02X (expected 80 85)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// An NMI at the end of LD A,I leaves P/V alone: it only clears IFF1,
// so the late copy still reads the set IFF2.
static int check_ldair_nmi(void) {
  const char* name = "ld a,i with nmi";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  z80_gen_nmi(&z);
  z80_step(&z);
  z80_step(&z);
  if (z.pc != 0x0066 || z.nmi_pending || pushed_return(&z) != 0x0002 ||
      !z.iff2 || z.iff1 || z.a != 0x80 || pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: pc %04X return %04X nmi %d iff1 %d iff2 %d"
        " a %02X f %02X (expected 0066 0002 0 0 1 80 85)\n", name, z.pc,
        pushed_return(&z), z.nmi_pending, z.iff1, z.iff2, z.a,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// With both pending the NMI wins at LD A,I's end with P/V set, and the
// INT stays pending (IFF1 is clear).
static int check_ldair_nmi_and_int(void) {
  const char* name = "ld a,i with nmi and int";
  z80 z;
  init_ldair_cpu(&z);
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  z80_gen_nmi(&z);
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0002 || !z.int_pending ||
      !z.iff2 || z.iff1 || z.a != 0x80 || pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: pc %04X return %04X int %d iff1 %d iff2 %d"
        " a %02X f %02X (expected 0066 0002 1 0 1 80 85)\n", name, z.pc,
        pushed_return(&z), z.int_pending, z.iff1, z.iff2, z.a,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// The configuration switch: with the NMOS behaviour off, an accepted
// INT leaves the copied IFF2 alone.
static int check_ldair_bug_off(void) {
  const char* name = "ld a,i with int accepted, bug off";
  z80 z;
  init_ldair_cpu(&z);
  z.nmos_ld_a_ir_bug = 0;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  int r = expect_taken(name, &z, 0x0002);
  if (z.a != 0x80 || pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: a %02X f %02X (expected 80 85)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// Inside an NMI handler (IFF1 clear, IFF2 set) no INT is accepted, so
// P/V keeps IFF2 even with one pending.
static int check_ldair_iff1_clear(void) {
  const char* name = "ld a,i with iff1 clear";
  z80 z;
  init_ldair_cpu(&z);
  z.iff1 = 0;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  if (expect_held(name, "after ld a,i", &z, 0x0002)) {
    return 1;
  }
  if (z.a != 0x80 || pack_qf(&z) != 0x85 || !z.iff2) {
    printf("*** ERROR %s: a %02X f %02X iff2 %d (expected 80 85 1)\n",
        name, z.a, pack_qf(&z), z.iff2);
    return 1;
  }
  return 0;
}

// IM 0 with 0xFF on the bus (RST 38) clears P/V the same way.
static int check_ldair_im0(void) {
  const char* name = "ld a,i with int accepted in im 0";
  z80 z;
  init_ldair_cpu(&z);
  z.interrupt_mode = 0;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  stage_ack_byte(0xFF); z80_gen_int(&z); // rst 38
  z80_step(&z);
  z80_step(&z);
  int r = expect_taken(name, &z, 0x0002);
  if (z.a != 0x80 || pack_qf(&z) != 0x81) {
    printf("*** ERROR %s: a %02X f %02X (expected 80 81)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// IM 2 through a vector table at I:20h (I stays 0x80) clears P/V too.
static int check_ldair_im2(void) {
  const char* name = "ld a,i with int accepted in im 2";
  z80 z;
  init_ldair_cpu(&z);
  z.interrupt_mode = 2;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  memory[0x8020] = 0x34;
  memory[0x8021] = 0x12;
  stage_ack_byte(0x20); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  if (z.pc != 0x1234 || z.int_pending || pushed_return(&z) != 0x0002 ||
      z.iff1 || z.iff2 || z.a != 0x80 || pack_qf(&z) != 0x81) {
    printf("*** ERROR %s: pc %04X return %04X int %d iff1 %d iff2 %d"
        " a %02X f %02X (expected 1234 0002 0 0 0 80 81)\n", name, z.pc,
        pushed_return(&z), z.int_pending, z.iff1, z.iff2, z.a,
        pack_qf(&z));
    return 1;
  }
  return 0;
}

// LD I,A sets no late flag: an accepted INT leaves the seeded P/V set.
static int check_ldair_ld_i_a(void) {
  const char* name = "ld i,a with int accepted";
  z80 z;
  init_ldair_cpu(&z);
  seed_qf(&z, 0x04); // P/V seeded set
  z.a = 0x55;
  z.i = 0x00;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x47; // ld i,a
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  z80_step(&z);
  int r = expect_taken(name, &z, 0x0002);
  if (z.i != 0x55 || pack_qf(&z) != 0x04) {
    printf("*** ERROR %s: i %02X f %02X (expected 55 04)\n", name, z.i,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// Any other flag writer is untouched: XOR A sets P/V by parity and the
// accepted INT keeps it.
static int check_ldair_other_flags(void) {
  const char* name = "xor a with int accepted";
  z80 z;
  init_ldair_cpu(&z);
  seed_qf(&z, 0x00);
  z.a = 0xFF;
  memory[0x0000] = 0xAF; // xor a
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  int r = expect_taken(name, &z, 0x0001);
  if (z.a != 0x00 || pack_qf(&z) != 0x44) {
    printf("*** ERROR %s: a %02X f %02X (expected 00 44)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

// A prefix step ends the window: the INT raised after LD A,I is held
// through the DD prefix step and taken after DD 00, with P/V still set.
static int check_ldair_prefix_boundary(void) {
  const char* name = "ld a,i ; dd nop with late int";
  z80 z;
  init_ldair_cpu(&z);
  z.int_check_by_host = 1;
  memory[0x0000] = 0xED;
  memory[0x0001] = 0x57; // ld a,i
  memory[0x0002] = 0xDD;
  memory[0x0003] = 0x00; // dd nop
  z80_step(&z);
  z80_check_interrupt(&z);
  z80_step(&z);
  z80_check_interrupt(&z);
  stage_ack_byte(0xFF); z80_gen_int(&z); // raised after LD A,I's step
  z80_step(&z); // DD prefix step
  z80_check_interrupt(&z);
  if (expect_held(name, "after the DD step", &z, 0x0003)) {
    return 1;
  }
  z80_step(&z); // dd nop
  z80_check_interrupt(&z); // taken here
  int r = expect_taken(name, &z, 0x0004);
  if (z.a != 0x80 || pack_qf(&z) != 0x85) {
    printf("*** ERROR %s: a %02X f %02X (expected 80 85)\n", name, z.a,
        pack_qf(&z));
    r = 1;
  }
  return r;
}

static int run_ld_a_ir_bug_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_ldair_int_taken();
  r += check_ldair_int_taken_nec();
  r += check_ldair_no_int();
  r += check_ldair_host_check();
  r += check_ldair_after_ei();
  r += check_ldair_ld_a_r();
  r += check_ldair_after_nop();
  r += check_ldair_nmi();
  r += check_ldair_nmi_and_int();
  r += check_ldair_bug_off();
  r += check_ldair_iff1_clear();
  r += check_ldair_im0();
  r += check_ldair_im2();
  r += check_ldair_ld_i_a();
  r += check_ldair_other_flags();
  r += check_ldair_prefix_boundary();
  printf("*** ld a,i/r interrupt test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: stack write order
// A push puts the high byte on the bus first: the write to the higher
// address runs a full cycle ahead of the write to the lower one. CALL,
// RST and the interrupt acknowledge push the return address the same way,
// as do the two writes of ex (sp),hl/iz. Plain ld (**),rr stores keep
// their low-byte-first order and are not covered here.
static uint16_t write_log[8];
static int write_count = 0;

static uint8_t record_write(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  memory[cycle->address] = cycle->data_out;
  if (write_count < 8) {
    write_log[write_count++] = cycle->address;
  }
  return 0;
}

static void init_push_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = record_write;
  z->io_request = io_request_test;
  io_cpu = z;
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0x1000;
  write_count = 0;
}

static int check_push_order(const char* name, uint16_t hi, uint16_t lo) {
  if (write_count != 2 || write_log[0] != hi || write_log[1] != lo) {
    printf("*** ERROR %s: writes", name);
    for (int i = 0; i < write_count; ++i) {
      printf(" %04X", write_log[i]);
    }
    printf(" (expected %04X %04X)\n", hi, lo);
    return 1;
  }
  return 0;
}

static int check_pushed(const char* name, const z80* const z,
    uint16_t expected) {
  if (pushed_return(z) != expected) {
    printf("*** ERROR %s: pushed %04X (expected %04X)\n", name,
        pushed_return(z), expected);
    return 1;
  }
  return 0;
}

static int run_push_order_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  z80 z;

  // PUSH BC stores B at SP - 1 ahead of C at SP - 2.
  init_push_cpu(&z);
  memory[0x0000] = 0xC5; // push bc
  z.b = 0x12;
  z.c = 0x34;
  z80_step(&z);
  r += check_push_order("push bc", 0x0FFF, 0x0FFE);
  r += check_pushed("push bc", &z, 0x1234);

  // CALL pushes the return address high byte first, then jumps.
  init_push_cpu(&z);
  memory[0x0000] = 0xCD; // call 1234
  memory[0x0001] = 0x34;
  memory[0x0002] = 0x12;
  z80_step(&z);
  r += check_push_order("call", 0x0FFF, 0x0FFE);
  r += check_pushed("call", &z, 0x0003);
  if (z.pc != 0x1234) {
    printf("*** ERROR call: pc %04X (expected 1234)\n", z.pc);
    r += 1;
  }

  // RST pushes the return address the same way.
  init_push_cpu(&z);
  memory[0x0000] = 0xFF; // rst 38h
  z80_step(&z);
  r += check_push_order("rst", 0x0FFF, 0x0FFE);
  r += check_pushed("rst", &z, 0x0001);
  if (z.pc != 0x0038) {
    printf("*** ERROR rst: pc %04X (expected 0038)\n", z.pc);
    r += 1;
  }

  // The IM 1 acknowledge pushes the interrupted pc high byte first.
  init_push_cpu(&z);
  z.interrupt_mode = 1;
  z.iff1 = 1;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  r += check_push_order("im1 ack", 0x0FFF, 0x0FFE);
  r += check_pushed("im1 ack", &z, 0x0001);
  if (z.pc != 0x0038) {
    printf("*** ERROR im1 ack: pc %04X (expected 0038)\n", z.pc);
    r += 1;
  }

  // ex (sp),hl reads the stack pair, then writes the high byte to SP + 1
  // ahead of the low byte to SP.
  init_push_cpu(&z);
  memory[0x0000] = 0xE3; // ex (sp),hl
  memory[0x1000] = 0x78;
  memory[0x1001] = 0x56;
  z.h = 0x12;
  z.l = 0x34;
  z80_step(&z);
  r += check_push_order("ex (sp),hl", 0x1001, 0x1000);
  if (memory[0x1001] != 0x12 || memory[0x1000] != 0x34 || z.h != 0x56 || z.l != 0x78) {
    printf("*** ERROR ex (sp),hl: stack %02X%02X hl %02X%02X (expected 1234 5678)\n",
        memory[0x1001], memory[0x1000], z.h, z.l);
    r += 1;
  }

  printf("*** push order test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: IM2 acknowledge bus order
// The acknowledge pushes the return address before reading the vector, as
// the Zilog sequence does: INTA, one internal T, push PCH, push PCL, read
// the vector low byte, read the high byte, jump. The four cycles keep
// their 3 T shape either way; only their order moves, so the T span is
// unchanged and the jump target stays the same.
#define IM2ORDER_MAX_EVENTS 8
static struct {
  char kind; // 'M' M1 fetch, 'v' vector-table read, 'r' other read, 'w' write
  uint16_t addr;
  uint8_t val;
  unsigned long start; // the cycle record's first T
} im2order_events[IM2ORDER_MAX_EVENTS];
static int im2order_event_count;

static uint8_t im2order_rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (im2order_event_count < IM2ORDER_MAX_EVENTS) {
    const z80_read_kind_t kind = (z80_read_kind_t)cycle->read_purpose;
    im2order_events[im2order_event_count].kind =
        kind == Z80_READ_IM2_VECTOR ? 'v'
            : ((cycle->lines_low & Z80_LINE_M1) ? 'M' : 'r');
    im2order_events[im2order_event_count].addr = cycle->address;
    im2order_events[im2order_event_count].val = memory[cycle->address];
    im2order_events[im2order_event_count].start = cycle->first_tstate;
    im2order_event_count++;
  }
  return memory[cycle->address];
}

static uint8_t im2order_wb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (im2order_event_count < IM2ORDER_MAX_EVENTS) {
    im2order_events[im2order_event_count].kind = 'w';
    im2order_events[im2order_event_count].addr = cycle->address;
    im2order_events[im2order_event_count].val = cycle->data_out;
    im2order_events[im2order_event_count].start = cycle->first_tstate;
    im2order_event_count++;
  }
  memory[cycle->address] = cycle->data_out;
  return 0;
}

// One IM2 acknowledge over a NOP with no WAIT stretching, so every T is
// pinned: the NOP fetch opens at T 0, the INTA at T 4, then one internal T
// puts the four acknowledge cycles at T 11/14/17/20. Push first means the
// two stack writes (PCH to SP - 1, PCL to SP - 2) come ahead of the two
// vector reads; the jump target and the pushed bytes pin the addresses and
// data, and MEMPTR must end on the jump target read from the table. The T
// counter span is the same in either order.
static int check_im2order(const char* name, uint8_t data, uint16_t vec_lo_addr,
    uint16_t vec_hi_addr, uint8_t vec_lo, uint8_t vec_hi, uint16_t target) {
  z80 z;
  z80_init(&z);
  z.memory_read = im2order_rb;
  z.memory_write = im2order_wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  z.userdata = &z;
  z.periodic_wait_mask = 0x0; // no stretching: absolute T below is exact
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z.pc = 0;
  z.sp = 0xF000;
  z.interrupt_mode = 2;
  z.iff1 = 1;
  z.iff2 = 1;
  z.i = 0x10;
  memory[vec_lo_addr] = vec_lo;
  memory[vec_hi_addr] = vec_hi;
  im2order_event_count = 0;
  stage_ack_byte(data); z80_gen_int(&z);
  z80_step(&z);
  int failed = 0;
  // The NOP return address 0x0001 pushes PCH 0x00 ahead of PCL 0x01.
  static const struct {
    char kind;
    uint16_t addr;
    uint8_t val;
    unsigned long start;
  } expected[] = {
    {'M', 0x0000, 0x00, 0},
    {'w', 0xEFFF, 0x00, 11},
    {'w', 0xEFFE, 0x01, 14},
    {'v', 0, 0, 17}, // addresses and bytes filled in below
    {'v', 0, 0, 20},
  };
  if (im2order_event_count != 5) {
    printf("*** ERROR %s: %d bus events (expected 5)\n", name, im2order_event_count);
    return 1;
  }
  for (int i = 0; i < 5; ++i) {
    uint16_t addr = expected[i].addr;
    uint8_t val = expected[i].val;
    if (i == 3) {
      addr = vec_lo_addr;
      val = vec_lo;
    }
    if (i == 4) {
      addr = vec_hi_addr;
      val = vec_hi;
    }
    if (im2order_events[i].kind != expected[i].kind ||
        im2order_events[i].addr != addr || im2order_events[i].val != val ||
        im2order_events[i].start != expected[i].start) {
      printf("*** ERROR %s event %d: %c %04X %02X start %lu"
          " (expected %c %04X %02X start %lu)\n", name, i,
          im2order_events[i].kind, im2order_events[i].addr,
          im2order_events[i].val, im2order_events[i].start,
          expected[i].kind, addr, val, expected[i].start);
      failed = 1;
    }
  }
  if (z.pc != target || z.sp != 0xEFFE || z.t_counter != 23 || z.mem_ptr != target) {
    printf("*** ERROR %s: pc %04X sp %04X t %lu mem_ptr %04X"
        " (expected %04X EFFE 23 %04X)\n",
        name, z.pc, z.sp, z.t_counter, z.mem_ptr, target, target);
    failed = 1;
  }
  return failed;
}

static int run_im2order_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  // Plain vector byte: the table entry is I<<8|data and the next byte.
  r += check_im2order("im2 push first", 0x20, 0x1020, 0x1021, 0x34, 0x12, 0x1234);
  // Vector byte 0xFF: the high byte comes from the next page, a plain
  // 16-bit increment of the vector address, the way the other emulators
  // read it.
  r += check_im2order("im2 push first page carry", 0xFF, 0x10FF, 0x1100, 0x78, 0x56, 0x5678);
  printf("*** im2 order test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: IM2 vector byte latched at INTA
// The peripheral puts the vector byte on the data bus in response to the
// acknowledge, so only the byte present at the acknowledge counts: a
// device raising later in the acknowledge must not change the vector of
// the interrupt already taken. Staged here with the byte answered at the
// acknowledge cycle itself (0x30) and a late raise from the first push
// write (the late raise the machine's DMA executor models): the latched
// byte is the acknowledge's, whatever raises afterwards.
static int im2latch_fired;

static uint8_t im2latch_request(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return 0x30; // the byte present at the acknowledge
  return io_request_test(userdata, cycle);
}

static uint8_t im2latch_wb(void* userdata, const z80_bus_cycle_t* cycle) {
  z80* const z = (z80*)userdata;
  if (!im2latch_fired) {
    im2latch_fired = 1;
    z80_gen_int(z);
  }
  memory[cycle->address] = cycle->data_out;
  return 0;
}

static int run_im2latch_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = im2latch_wb;
  z.io_request = im2latch_request;
  io_cpu = &z;
  z.userdata = &z;
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z.pc = 0;
  z.sp = 0xF000;
  z.interrupt_mode = 2;
  z.iff1 = 1;
  z.iff2 = 1;
  z.i = 0x10;
  memory[0x1030] = 0x34; // the acknowledge byte vectors to 0x1234
  memory[0x1031] = 0x12;
  memory[0x1020] = 0x78; // a pre-step byte would vector to 0x5678
  memory[0x1021] = 0x56;
  memory[0x10FF] = 0xBC; // the late raise would vector to 0x9ABC
  memory[0x1100] = 0x9A;
  im2latch_fired = 0;
  stage_ack_byte(0x20); z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (z.pc != 0x1234 || z.sp != 0xEFFE || pushed_return(&z) != 0x0001) {
    printf("*** ERROR im2 latch: pc %04X sp %04X pushed %04X"
        " (expected 1234 EFFE 0001)\n", z.pc, z.sp, pushed_return(&z));
    r = 1;
  }
  printf("*** im2 latch test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: derived cycle-count source
// With the source off (the default) the table charges are unchanged; with
// it on and a WAIT mask with exactly one free phase, one step charges the
// number of 4-T periods from its M1 sample slot to the next one; any other
// mask falls back to the table.
static int check_cyc_source(const char* name, uint8_t opcode, z80_cyc_source_t source,
    uint8_t mask, unsigned long expected_cyc) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = opcode;
  z.pc = 0;
  z80_set_cyc_source(&z, source);
  z.periodic_wait_mask = mask;
  z80_step(&z);
  if (z.cyc != expected_cyc) {
    printf("*** ERROR %s: cyc %lu (expected %lu)\n", name, z.cyc, expected_cyc);
    return 1;
  }
  return 0;
}

// A mask with every slot set would hold WAIT asserted forever: the stretch
// loop looks for the next clear slot and never finds one. No board produces
// such a mask, but a test or caller bug could, and hanging the process is
// the wrong answer. The core ignores a mask with no clear phase instead.
// The step runs in a forked child under alarm(): before the fix the child
// hangs and the alarm kills it, after it the child steps one unstretched
// NOP and exits clean.
static int check_wait_mask_no_free_phase_case(const char* name, int phase) {
  const pid_t pid = fork();
  if (pid < 0) {
    printf("*** ERROR %s: fork failed\n", name);
    return 1;
  }
  if (pid == 0) {
    alarm(5);
    z80 z;
    z80_init(&z);
    z.memory_read = rb;
    z.memory_write = wb;
    z.io_request = io_request_test;
    io_cpu = &z;
    z.pc = 0;
    z.periodic_wait_mask = 0xF;
    if (phase == 2)
      z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
    z80_step(&z);
    if (phase == 0) {
      // One unstretched M1 fetch: 4 T, the table charge, pc advanced by one.
      _exit(z.t_counter == 4 && z.cyc == 4 && z.pc == 1 ? 0 : 2);
    }
    if (phase == 1) {
      // A device hold after the step adds its T and resumes sampling past
      // it instead of hanging: the recorded clear slot is not a real one
      // under this mask, but there is nothing to stretch on. On the table
      // source the held T joins the cycle count.
      z80_add_wait_states(&z, 2);
      _exit(z.t_counter == 6 && z.cyc == 6 && z.pc == 1 ? 0 : 2);
    }
    // With no free phase the derived source falls back to the table.
    _exit(z.t_counter == 4 && z.cyc == 4 && z.pc == 1 ? 0 : 2);
  }
  int status = 0;
  if (waitpid(pid, &status, 0) != pid || !WIFEXITED(status) ||
      WEXITSTATUS(status) != 0) {
    if (WIFEXITED(status))
      printf("*** ERROR %s: child exited %d (expected an unstretched step)\n",
          name, WEXITSTATUS(status));
    else
      printf("*** ERROR %s: child did not finish (WAIT stretched forever)\n",
          name);
    return 1;
  }
  return 0;
}

static int check_wait_mask_no_free_phase(void) {
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0x00; // nop
  int r = 0;
  r += check_wait_mask_no_free_phase_case("mask 0xF", 0);
  r += check_wait_mask_no_free_phase_case("mask 0xF hold", 1);
  r += check_wait_mask_no_free_phase_case("mask 0xF derived", 2);
  return r;
}

// The WAIT stretch as the old sample loop computed it: the run of set bits
// from the sample phase up to the next clear one, nothing for a mask with
// no clear bit. The table in z80.c must agree with this for every input.
static unsigned wait_stretch_reference(unsigned mask, unsigned long sample) {
  if ((mask & 0xFu) == 0xFu)
    return 0;
  unsigned n = 0;
  while ((mask >> ((sample + n) & 3u)) & 1u)
    n++;
  return n;
}

// Every mask x sample phase through one unstretched-or-stretched M1 fetch:
// a NOP step costs 4 T plus the stretch, and both the recorded clear slot
// and the step's M1 sample slot land on the first clear slot. This pins the
// table behind both apply_sampled_waits and first_free_slot: any wrong
// entry moves the T counter or one of the slots off the loop's answer.
static int check_wait_stretch_table(void) {
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0x00; // nop
  int r = 0;
  for (unsigned mask = 0; mask < 16; mask++) {
    for (unsigned phase = 0; phase < 4; phase++) {
      z80 z;
      z80_init(&z);
      z.memory_read = rb;
      z.memory_write = wb;
      z.io_request = io_request_test;
      io_cpu = &z;
      z.pc = 0;
      z.periodic_wait_mask = (uint8_t)mask;
      z.t_counter = (phase + 3) & 3; // sample slot (t_counter + 1) is phase
      const unsigned long t0 = z.t_counter;
      const unsigned expected = wait_stretch_reference(mask, t0 + 1);
      z80_step(&z);
      if (z.t_counter != t0 + 4 + expected) {
        printf("*** ERROR wait stretch mask 0x%x phase %u: t %lu (expected %lu)\n",
            mask, phase, z.t_counter, t0 + 4 + expected);
        r += 1;
      }
      if (z.cycle.wait_sample_tstate != t0 + 1 + expected) {
        printf("*** ERROR wait stretch mask 0x%x phase %u: sample %lu (expected %lu)\n",
            mask, phase, z.cycle.wait_sample_tstate, t0 + 1 + expected);
        r += 1;
      }
      if (z.cycle.step_first_sample_tstate != t0 + 1 + expected) {
        printf("*** ERROR wait stretch mask 0x%x phase %u: m1 slot %lu (expected %lu)\n",
            mask, phase, z.cycle.step_first_sample_tstate, t0 + 1 + expected);
        r += 1;
      }
    }
  }
  printf("*** wait stretch table test: %s\n", r == 0 ? "OK" : "FAILED");
  return r;
}

// The clear WAIT sample slot each bus-cycle kind samples at, seen live
// inside the bus callbacks the same way the board sees it: the record's
// first T and its clear WAIT sample slot. With no
// WAIT mask asserted the offsets are M1, operand and data cycles at start
// + 1 and port cycles at start + 2 (the acknowledge's start + 3 rides on
// the acknowledge sighting checks above). The board stamps its free sample
// from these slots, so every kind is pinned here: moving any sample moves
// the board's stamp with it.
static z80_read_kind_t sample_kinds[8];
static unsigned long sample_buses[8];
static unsigned long sample_slots[8];
static int sample_count;
static unsigned long sample_port_bus;
static unsigned long sample_port_slot;
static int sample_port_count;

static uint8_t record_sample_rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (sample_count < 8) {
    sample_kinds[sample_count] = (z80_read_kind_t)cycle->read_purpose;
    sample_buses[sample_count] = cycle->first_tstate;
    sample_slots[sample_count] = cycle->wait_sample_tstate;
    sample_count += 1;
  }
  return memory[cycle->address];
}

static uint8_t record_sample_wb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (sample_count < 8) {
    sample_kinds[sample_count] = Z80_READ_DATA;
    sample_buses[sample_count] = cycle->first_tstate;
    sample_slots[sample_count] = cycle->wait_sample_tstate;
    sample_count += 1;
  }
  memory[cycle->address] = cycle->data_out;
  return 0;
}

static uint8_t record_sample_request(void *userdata, const z80_bus_cycle_t *cycle) {
  (void)userdata;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return answer_ack_cycle();
  sample_port_bus = cycle->first_tstate;
  sample_port_slot = cycle->wait_sample_tstate;
  sample_port_count += 1;
  return 0xFF;
}

static int check_sample_slots_case(const char* name, const uint8_t* prog, int len,
    const z80_read_kind_t* exp_kinds, const unsigned long* exp_offsets, int exp_reads,
    int exp_ports, unsigned long exp_port_offset) {
  z80 z;
  z80_init(&z);
  z.memory_read = record_sample_rb;
  z.memory_write = record_sample_wb;
  z.io_request = record_sample_request;
  z.userdata = &z;
  memset(memory, 0, MEMORY_SIZE);
  memcpy(memory, prog, (size_t)len);
  memory[0x1234] = 0xA5;
  z.pc = 0;
  z.a = 0x5A;
  sample_count = 0;
  sample_port_count = 0;
  z80_step(&z);
  int r = 0;
  if (sample_count != exp_reads) {
    printf("*** ERROR %s: %d memory cycles (expected %d)\n", name, sample_count, exp_reads);
    return 1;
  }
  for (int i = 0; i < exp_reads; i++) {
    if (sample_kinds[i] != exp_kinds[i] || sample_slots[i] - sample_buses[i] != exp_offsets[i]) {
      printf("*** ERROR %s cycle %d: kind %d sample %lu start %lu (expected kind %d offset %lu)\n",
          name, i, (int)sample_kinds[i], sample_slots[i], sample_buses[i],
          (int)exp_kinds[i], exp_offsets[i]);
      r = 1;
    }
  }
  if (sample_port_count != exp_ports) {
    printf("*** ERROR %s: %d port cycles (expected %d)\n", name, sample_port_count, exp_ports);
    return 1;
  }
  if (exp_ports == 1 && sample_port_slot - sample_port_bus != exp_port_offset) {
    printf("*** ERROR %s port: sample %lu start %lu (expected offset %lu)\n",
        name, sample_port_slot, sample_port_bus, exp_port_offset);
    r = 1;
  }
  return r;
}

static int check_bus_sample_slots(void) {
  static const uint8_t nop[] = {0x00};
  static const z80_read_kind_t nop_kinds[] = {Z80_READ_M1};
  static const unsigned long nop_offs[] = {1};
  static const uint8_t ld_a[] = {0x3A, 0x34, 0x12};
  static const z80_read_kind_t ld_a_kinds[] = {Z80_READ_M1, Z80_READ_OPERAND, Z80_READ_OPERAND,
      Z80_READ_DATA};
  static const unsigned long ld_a_offs[] = {1, 1, 1, 1};
  static const uint8_t ld_m[] = {0x32, 0x34, 0x12};
  static const z80_read_kind_t ld_m_kinds[] = {Z80_READ_M1, Z80_READ_OPERAND, Z80_READ_OPERAND,
      Z80_READ_DATA};
  static const unsigned long ld_m_offs[] = {1, 1, 1, 1};
  static const uint8_t in_a[] = {0xDB, 0x12};
  static const z80_read_kind_t in_a_kinds[] = {Z80_READ_M1, Z80_READ_OPERAND};
  static const unsigned long in_a_offs[] = {1, 1};
  static const uint8_t out_a[] = {0xD3, 0x12};
  int r = 0;
  r += check_sample_slots_case("sample nop", nop, 1, nop_kinds, nop_offs, 1, 0, 0);
  r += check_sample_slots_case("sample ld a,(nn)", ld_a, 3, ld_a_kinds, ld_a_offs, 4, 0, 0);
  r += check_sample_slots_case("sample ld (nn),a", ld_m, 3, ld_m_kinds, ld_m_offs, 4, 0, 0);
  r += check_sample_slots_case("sample in a,(n)", in_a, 2, in_a_kinds, in_a_offs, 2, 1, 2);
  r += check_sample_slots_case("sample out (n),a", out_a, 2, in_a_kinds, in_a_offs, 2, 1, 2);
  printf("*** bus sample slots test: %s\n", r == 0 ? "OK" : "FAILED");
  return r;
}

static int run_cyc_source_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  // Source off: the table charge, whatever the mask.
  r += check_cyc_source("table nop", 0x00, Z80_CYC_FROM_TABLE, 0xD, 4);
  // Source on without a one-free-phase mask: still the table (mask 0
  // stretches nothing; mask 0x5 leaves two phases free).
  r += check_cyc_source("slots nop mask 0", 0x00, Z80_CYC_FROM_WAIT_SLOTS, 0x0, 4);
  r += check_cyc_source("slots nop mask 5", 0x00, Z80_CYC_FROM_WAIT_SLOTS, 0x5, 4);
  // Source on with one free phase: the M1-slot span (NOP one 4-T period,
  // INC BC two).
  r += check_cyc_source("slots nop", 0x00, Z80_CYC_FROM_WAIT_SLOTS, 0xD, 1);
  r += check_cyc_source("slots nop rotated", 0x00, Z80_CYC_FROM_WAIT_SLOTS, 0x7, 1);
  r += check_cyc_source("slots incbc", 0x03, Z80_CYC_FROM_WAIT_SLOTS, 0xD, 2);
  // Two chained steps share the running counter.
  {
    z80 z;
    z80_init(&z);
    z.memory_read = rb;
    z.memory_write = wb;
    z.io_request = io_request_test;
    io_cpu = &z;
    memset(memory, 0, MEMORY_SIZE);
    memory[0x0000] = 0x00;
    memory[0x0001] = 0x00;
    z.pc = 0;
    z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
    z.periodic_wait_mask = 0xD;
    z80_step(&z);
    z80_step(&z);
    if (z.cyc != 2) {
      printf("*** ERROR slots nop chained: cyc %lu (expected 2)\n", z.cyc);
      r += 1;
    }
  }
  r += check_wait_mask_no_free_phase();
  r += check_wait_stretch_table();
  r += check_bus_sample_slots();
  printf("*** cyc source test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: dynamic holds join the cycle count on the table source
// A device that holds WAIT itself stretches the running bus cycle; the
// stretched T is time the core has consumed, so the cycle count follows
// it on the table source too. On the WAIT-slot source the step's own span
// already covers the stretch, so a hold adds nothing more there.
static unsigned hold_port_n = 0;

static uint8_t hold_port_request(void *userdata, const z80_bus_cycle_t *cycle) {
  (void)userdata;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return answer_ack_cycle();
  if ((cycle->lines_low & Z80_LINE_WR) != 0) {
    out(io_cpu, cycle->address, cycle->data_out);
    return 0;
  }
  if (hold_port_n != 0)
    z80_add_wait_states(io_cpu, hold_port_n);
  return 0xFF;
}

static int check_table_hold(const char* name, const z80_timing_t* timing,
    uint8_t mask, unsigned hold_n, unsigned long opcode_cost,
    unsigned long expected_extra) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = hold_port_request;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0xDB; // IN A,(n)
  memory[0x0001] = 0x34;
  z.pc = 0;
  z80_set_timing(&z, timing);
  z80_set_cyc_source(&z, Z80_CYC_FROM_TABLE);
  z.periodic_wait_mask = mask;
  hold_port_n = hold_n;
  z80_step(&z);
  hold_port_n = 0;
  const unsigned long want = opcode_cost + expected_extra;
  if (z.cyc != want) {
    printf("*** ERROR %s: cyc %lu (expected %lu)\n", name, z.cyc, want);
    return 1;
  }
  return 0;
}

static unsigned long slots_in_a_n(unsigned mask, unsigned hold_n) {
  z80 z;
  z80_init(&z);
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = hold_port_request;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0xDB; // IN A,(n)
  memory[0x0001] = 0x34;
  z.pc = 0;
  z80_set_timing(&z, &z80_timing_cpc);
  z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
  z.periodic_wait_mask = (uint8_t)mask;
  hold_port_n = hold_n;
  z80_step(&z);
  hold_port_n = 0;
  return z.cyc;
}

// On the WAIT-slot source the step's own span already covers a hold, so
// the hold changes the derived count by exactly its whole microseconds
// and nothing more.
static int check_slots_hold(const char* name, unsigned hold_n,
    unsigned long expected_extra) {
  const unsigned long base = slots_in_a_n(0xD, 0);
  const unsigned long held = slots_in_a_n(0xD, hold_n);
  if (held - base != expected_extra) {
    printf("*** ERROR %s: held delta %lu (expected %lu)\n", name,
        held - base, expected_extra);
    return 1;
  }
  return 0;
}

static int run_wait_charge_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  // Generic table, no mask: a 3 T port hold joins the count whole.
  r += check_table_hold("table hold no mask", &z80_timing_generic, 0x0, 3, 11, 3);
  // CPC table under the one-free-phase mask: whole-microsecond holds.
  r += check_table_hold("table hold 4T", &z80_timing_cpc, 0xD, 4, 3, 1);
  r += check_table_hold("table hold 8T", &z80_timing_cpc, 0xD, 8, 3, 2);
  // CPC table, no mask: a 3 T hold rounds up to one microsecond.
  r += check_table_hold("table hold rounds up", &z80_timing_cpc, 0x0, 3, 3, 1);
  // A hold that re-stretches past the mask charges the whole applied
  // stretch, not just the held T: generic table under 0xD, 2 T held from
  // a clear slot, 2 T of mask stretch on top.
  r += check_table_hold("table hold restretches", &z80_timing_generic, 0xD, 2, 11, 4);
  // WAIT-slot source: the span already covers the hold.
  r += check_slots_hold("slots hold 4T", 4, 1);
  r += check_slots_hold("slots hold 8T", 8, 2);
  printf("*** wait charge test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: host-driven interrupt check
// With int_check_by_host set, z80_step() stops after recording
// int_sample_point and leaves a pending interrupt alone; the host brings its
// inputs up to that T and runs the check itself with z80_check_interrupt().
// The acknowledge callback runs inside the INTA cycle, so it sees that
// cycle's start T and clear WAIT sample slot.
static unsigned long ack_bus_start;
static unsigned long ack_sample_t;
static unsigned long ack_t_counter;
static int ack_calls;

static uint8_t ack_record_request(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE) {
    ack_calls += 1;
    ack_bus_start = cycle->first_tstate;
    ack_sample_t = cycle->wait_sample_tstate;
    ack_t_counter = io_cpu->t_counter;
    return answer_ack_cycle();
  }
  return io_request_test(userdata, cycle);
}

static void init_ack_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = ack_record_request;
  io_cpu = z;
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
  z->interrupt_mode = 1;
  z->iff1 = 1;
  z->iff2 = 1;
  ack_calls = 0;
}

// Flag clear: the step accepts as before, and the callback runs inside the
// INTA cycle: the record's first T and its clear WAIT sample slot
// slot, and the T counter sits six T past the start. The mask-0xD row pins
// the clear slot past a stretch; NMI never calls the hook.
static int check_ack_sighting(const char* name, int mode, uint8_t data,
    uint8_t mask, unsigned long exp_bus, unsigned long exp_sample,
    unsigned long exp_t, uint16_t exp_pc) {
  z80 z;
  init_ack_cpu(&z);
  z.interrupt_mode = (uint8_t)mode;
  z.i = 0x10;
  memory[0x1020] = 0x34;
  memory[0x1021] = 0x12;
  z.periodic_wait_mask = mask;
  stage_ack_byte(data); z80_gen_int(&z);
  z80_step(&z);
  if (z.pc != exp_pc || z.int_pending || ack_calls != 1) {
    printf("*** ERROR %s: pc %04X int_pending %d calls %d"
        " (expected %04X 0 1)\n", name, z.pc, z.int_pending, ack_calls,
        exp_pc);
    return 1;
  }
  if (ack_bus_start != exp_bus || ack_sample_t != exp_sample ||
      ack_t_counter != exp_t) {
    printf("*** ERROR %s: bus_start %lu sample %lu t %lu"
        " (expected %lu %lu %lu)\n", name, ack_bus_start, ack_sample_t,
        ack_t_counter, exp_bus, exp_sample, exp_t);
    return 1;
  }
  return 0;
}

static int check_hostcheck_clear(void) {
  int r = 0;
  // IM1 with no stretch: the INTA opens past the NOP fetch.
  r += check_ack_sighting("flag clear im1", 1, 0xFF, 0x0, 4, 7, 10, 0x0038);
  // IM0 runs a NOP off the frozen bus; the hook still sees the INTA.
  r += check_ack_sighting("flag clear im0", 0, 0x00, 0x0, 4, 7, 10, 0x0001);
  // IM2 reads its vector at 0x1020; the hook still sees the INTA first.
  r += check_ack_sighting("flag clear im2", 2, 0x20, 0x0, 4, 7, 10, 0x1234);
  // IM1 under mask 0xD: the INTA sample stretches to the clear slot.
  r += check_ack_sighting("flag clear mask d", 1, 0xFF, 0xD, 4, 9, 12,
      0x0038);
  // NMI takes 0x66 with no hook call: the hook is maskable-only.
  {
    z80 z;
    init_ack_cpu(&z);
    z80_gen_nmi(&z);
    z80_step(&z);
    if (z.pc != 0x0066 || z.nmi_pending || ack_calls != 0) {
      printf("*** ERROR nmi: pc %04X nmi_pending %d calls %d"
          " (expected 0066 0 0)\n", z.pc, z.nmi_pending, ack_calls);
      r += 1;
    }
  }
  return r;
}

// Flag set: the step leaves the pending interrupt and pc alone; the host's
// own check then reaches exactly the flag-clear end state.
static int check_hostcheck_set(void) {
  const char* name = "flag set";
  z80 clear;
  init_ack_cpu(&clear);
  stage_ack_byte(0xFF); z80_gen_int(&clear);
  z80_step(&clear);
  const unsigned long clear_bus = ack_bus_start;
  const unsigned long clear_sample = ack_sample_t;
  const unsigned long clear_t = ack_t_counter;
  z80 host;
  init_ack_cpu(&host);
  host.int_check_by_host = true;
  stage_ack_byte(0xFF); z80_gen_int(&host);
  z80_step(&host);
  if (host.pc != 0x0001 || !host.int_pending) {
    printf("*** ERROR %s: after the step pc %04X int_pending %d"
        " (expected 0001 1)\n", name, host.pc, host.int_pending);
    return 1;
  }
  z80_check_interrupt(&host);
  if (host.pc != clear.pc || host.sp != clear.sp ||
      host.t_counter != clear.t_counter || host.cyc != clear.cyc ||
      host.iff1 != clear.iff1 || host.iff2 != clear.iff2 ||
      host.r != clear.r || host.mem_ptr != clear.mem_ptr ||
      host.int_pending || ack_calls != 1 ||
      ack_bus_start != clear_bus || ack_sample_t != clear_sample ||
      ack_t_counter != clear_t) {
    printf("*** ERROR %s: host pc %04X sp %04X t %lu cyc %lu pending %d"
        " (clear pc %04X sp %04X t %lu cyc %lu)\n", name, host.pc, host.sp,
        host.t_counter, host.cyc, host.int_pending, clear.pc, clear.sp,
        clear.t_counter, clear.cyc);
    return 1;
  }
  return 0;
}

// Flag set with EI first: no maskable request is accepted at EI's boundary or
// by the host's check there; the next step takes it.
static int check_hostcheck_ei(void) {
  const char* name = "flag set after ei";
  z80 z;
  init_ack_cpu(&z);
  z.int_check_by_host = true;
  memory[0x0000] = 0xFB; // ei
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  if (z.pc != 0x0001 || !z.int_pending) {
    printf("*** ERROR %s: after EI pc %04X int_pending %d"
        " (expected 0001 1)\n", name, z.pc, z.int_pending);
    return 1;
  }
  z80_check_interrupt(&z);
  if (z.pc != 0x0001 || !z.int_pending) {
    printf("*** ERROR %s: host check accepted at EI's boundary (pc %04X)\n",
        name, z.pc);
    return 1;
  }
  z80_step(&z); // nop
  if (z.pc != 0x0002 || !z.int_pending) {
    printf("*** ERROR %s: after the next step pc %04X int_pending %d"
        " (expected 0002 1)\n", name, z.pc, z.int_pending);
    return 1;
  }
  z80_check_interrupt(&z);
  if (z.pc != 0x0038 || z.int_pending || ack_calls != 1) {
    printf("*** ERROR %s: pc %04X int_pending %d calls %d"
        " (expected 0038 0 1)\n", name, z.pc, z.int_pending, ack_calls);
    return 1;
  }
  return 0;
}

// z80_init() zeroes the M1 sample slot: a garbage-filled struct still
// steps with a clear slot.
static int check_hostcheck_init(void) {
  const char* name = "init clears the slot";
  z80 z;
  memset(&z, 0xA5, sizeof z);
  z80_init(&z);
  if (z.cycle.step_first_sample_tstate != 0) {
    printf("*** ERROR %s: sample slot %lu (want 0)\n",
        name, z.cycle.step_first_sample_tstate);
    return 1;
  }
  z.memory_read = rb;
  z.memory_write = wb;
  z.io_request = ack_record_request;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z.pc = 0;
  z.sp = 0xF000;
  z.interrupt_mode = 1;
  z.iff1 = 1;
  z.iff2 = 1;
  ack_calls = 0;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z);
  if (z.int_check_by_host) {
    printf("*** ERROR %s: flag still set after z80_init()\n", name);
    return 1;
  }
  if (z.pc != 0x0038 || z.int_pending) {
    printf("*** ERROR %s: pc %04X int_pending %d (expected 0038 0)\n",
        name, z.pc, z.int_pending);
    return 1;
  }
  return 0;
}

// Flag clear vs flag set with an IM0 data byte that writes the flags: the
// acknowledge's Q latch must match. 0xAF is XOR A; with A seeded to 0xAF
// the result is zero, so Q comes out Z+P (0x44).
static int check_hostcheck_im0_q(void) {
  const char* name = "im0 q latch";
  z80 clear;
  init_ack_cpu(&clear);
  clear.interrupt_mode = 0;
  clear.a = 0xAF;
  stage_ack_byte(0xAF); z80_gen_int(&clear);
  z80_step(&clear);
  z80 host;
  init_ack_cpu(&host);
  host.interrupt_mode = 0;
  host.a = 0xAF;
  host.int_check_by_host = true;
  stage_ack_byte(0xAF); z80_gen_int(&host);
  z80_step(&host);
  z80_check_interrupt(&host);
  if (clear.q == 0) {
    printf("*** ERROR %s: flag-clear q is 0, the test proves nothing\n", name);
    return 1;
  }
  if (host.q != clear.q || host.pc != clear.pc) {
    printf("*** ERROR %s: host q %02X pc %04X (clear q %02X pc %04X)\n",
        name, host.q, host.pc, clear.q, clear.pc);
    return 1;
  }
  return 0;
}

static int run_hostcheck_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_hostcheck_clear();
  r += check_hostcheck_set();
  r += check_hostcheck_ei();
  r += check_hostcheck_init();
  r += check_hostcheck_im0_q();
  printf("*** host check test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: flag-clear vs flag-set equivalence sweep
// Every combination of NMI, interrupt mode, data byte, WAIT mask, cycle
// source and stepped instruction must end in the same whole-struct state
// whether the acknowledge runs inside z80_step() or in a following
// z80_check_interrupt() under int_check_by_host.
static unsigned long equiv_cyc, equiv_bus, equiv_ws, equiv_t;
static int equiv_calls;

static uint8_t equiv_request(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE) {
    equiv_calls += 1;
    equiv_cyc = io_cpu->cyc;
    equiv_bus = cycle->first_tstate;
    equiv_ws = cycle->wait_sample_tstate;
    equiv_t = io_cpu->t_counter;
    return answer_ack_cycle();
  }
  return io_request_test(userdata, cycle);
}

static void setup_equiv(z80* const z, int mode, uint8_t data, uint8_t mask,
    int derived, uint8_t op, int nmi) {
  memset(z, 0, sizeof *z);
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = equiv_request;
  io_cpu = z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = op;
  memory[0x0001] = 0x00;
  memory[0x3000] = 0x34;
  memory[0x3001] = 0x12;
  z->pc = 0;
  z->sp = 0xF000;
  z->i = 0x30;
  z->interrupt_mode = (uint8_t)mode;
  z->iff1 = 1;
  z->iff2 = 1;
  z->r = 0x7F;
  z->periodic_wait_mask = mask;
  z->t_counter = 2;
  if (derived)
    z80_set_cyc_source(z, Z80_CYC_FROM_WAIT_SLOTS);
  z80_set_timing(z, &z80_timing_cpc);
  if (nmi)
    z80_gen_nmi(z);
  else {
    stage_ack_byte(data);
    z80_gen_int(z);
  }
  equiv_calls = 0;
}

static int run_hostequiv_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  static const uint8_t masks[] = {0x0, 0xD, 0x5, 0x7, 0xF};
  static const uint8_t datas[] = {0xFF, 0xAF, 0x3C, 0xCB, 0x00, 0x37};
  static const uint8_t ops[] = {0x00, 0x37, 0x3C, 0xFB, 0x76};
  int bad = 0, total = 0;
  for (int nmi = 0; nmi < 2; nmi++)
  for (int mode = 0; mode < 3; mode++)
  for (unsigned di = 0; di < sizeof datas; di++)
  for (unsigned mi = 0; mi < sizeof masks; mi++)
  for (int derived = 0; derived < 2; derived++)
  for (unsigned oi = 0; oi < sizeof ops; oi++) {
    if (nmi && (mode || di))
      continue;
    z80 clear_run, host_run;
    total++;
    setup_equiv(&clear_run, mode, datas[di], masks[mi], derived, ops[oi],
        nmi);
    z80_step(&clear_run);
    const int clear_calls = equiv_calls;
    const unsigned long clear_cyc = equiv_cyc, clear_bus = equiv_bus;
    const unsigned long clear_ws = equiv_ws, clear_t = equiv_t;
    setup_equiv(&host_run, mode, datas[di], masks[mi], derived, ops[oi],
        nmi);
    host_run.int_check_by_host = true;
    z80_step(&host_run);
    z80_check_interrupt(&host_run);
    host_run.int_check_by_host = false;
    if (memcmp(&clear_run, &host_run, sizeof clear_run) != 0 ||
        clear_calls != equiv_calls ||
        (clear_calls && (clear_cyc != equiv_cyc || clear_bus != equiv_bus ||
            clear_ws != equiv_ws || clear_t != equiv_t))) {
      bad++;
      printf("*** ERROR equiv nmi=%d im%d data=%02X mask=%X derived=%d"
          " op=%02X: q %02X vs %02X pc %04X/%04X t %lu/%lu cyc %lu/%lu\n",
          nmi, mode, datas[di], masks[mi], derived, ops[oi], clear_run.q,
          host_run.q, clear_run.pc, host_run.pc, clear_run.t_counter,
          host_run.t_counter, clear_run.cyc, host_run.cyc);
    }
  }
  printf("*** hostequiv: %d of %d cases differ\n", bad, total);
  free(memory);
  return bad != 0;
}

// MARK: M1 sample slot and strobe windows
// The step's first M1 WAIT-sample slot, the running cycle's /IORQ and /WR
// windows, and which port shapes take their address high byte from A.
// Every bus-cycle shape (M1 fetch, memory read, memory write, port read,
// port write) runs at four start phases under mask 0 (no stretching) and
// mask 0xD (one free phase), on both cycle-count sources. The slot must be
// the first free slot at or after entry T plus one; both windows must
// follow the running cycle's start and WAIT sample T; only IN A,(n) and
// OUT (n),A address the port with the high byte from A. A trailing NMI acknowledge must
// leave the slot alone, and the halted path reports the slot its fetch
// would have used.
#define STROBE_MAX_EVENTS 16
static struct {
  char kind; // 'm' M1 fetch, 'r' memory/operand read, 'w' memory write,
             // 'i' port read, 'o' port write
  unsigned long start, sample;
  unsigned long iorq_begin, iorq_end, wr_begin, wr_end;
  uint16_t port; // the accessed 16-bit port ('i'/'o' only): A in the high
                 // byte for IN A,(n) and OUT (n),A, B or C otherwise
} strobe_events[STROBE_MAX_EVENTS];
static int strobe_event_count;
static z80* strobe_cpu;

static void strobe_record(char kind, z80* const z, uint16_t port) {
  if (strobe_event_count < STROBE_MAX_EVENTS) {
    strobe_events[strobe_event_count].kind = kind;
    strobe_events[strobe_event_count].start = z->cycle.first_tstate;
    strobe_events[strobe_event_count].sample = z->cycle.wait_sample_tstate;
    const z80_strobe_window_t iorq = z80_iorq_window(&z->cycle);
    const z80_strobe_window_t wr = z80_write_window(&z->cycle);
    strobe_events[strobe_event_count].iorq_begin = iorq.begin_half_tstates;
    strobe_events[strobe_event_count].iorq_end = iorq.end_half_tstates;
    strobe_events[strobe_event_count].wr_begin = wr.begin_half_tstates;
    strobe_events[strobe_event_count].wr_end = wr.end_half_tstates;
    strobe_events[strobe_event_count].port = port;
    strobe_event_count++;
  }
}

static uint8_t strobe_rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  strobe_record((cycle->lines_low & Z80_LINE_M1) ? 'm' : 'r', strobe_cpu, 0);
  return memory[cycle->address];
}

static uint8_t strobe_wb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  strobe_record('w', strobe_cpu, 0);
  memory[cycle->address] = cycle->data_out;
  return 0;
}

static uint8_t strobe_in(z80* const z, uint16_t port) {
  strobe_record('i', z, port);
  return 0xFF;
}

static void strobe_out(z80* const z, uint16_t port, uint8_t val) {
  (void)val;
  strobe_record('o', z, port);
}

static uint8_t strobe_request(void *userdata, const z80_bus_cycle_t *cycle) {
  (void)userdata;
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE)
    return answer_ack_cycle();
  if ((cycle->lines_low & Z80_LINE_WR) != 0) {
    strobe_out(io_cpu, cycle->address, cycle->data_out);
    return 0;
  }
  return strobe_in(io_cpu, cycle->address);
}

// First free phase-1 slot at or after entry T plus one: mask 0xD leaves
// only phase 1 free.
static unsigned long strobe_slot_0xd(unsigned long entry) {
  const unsigned long t = entry + 1;
  return t + ((1u - t) & 3u);
}

static int check_strobe_shape(const char* name, const uint8_t* bytes,
    const char* want_kinds, int port_kind, int derived, int settles_first,
    long want_rel_begin, long want_rel_end, int split_prefix) {
  int failed = 0;
  static const uint8_t masks[] = {0x0, 0xD};
  for (unsigned mi = 0; mi < sizeof masks; mi++)
  for (unsigned long entry = 0; entry < 4; entry++) {
    z80 z;
    z80_init(&z);
    z.memory_read = strobe_rb;
    z.memory_write = strobe_wb;
    z.io_request = strobe_request;
    io_cpu = &z;
    memset(memory, 0, MEMORY_SIZE);
    memcpy(memory + 0x1000, bytes, 8);
    z.pc = 0x1000;
    z.sp = 0xF000;
    z.a = 0x56;
    z.b = 0x12;
    z.c = 0x34;
    z.t_counter = entry;
    z.periodic_wait_mask = masks[mi];
    if (derived)
      z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
    strobe_cpu = &z;
    strobe_event_count = 0;
    // HALT only settles into the halted path on the step after the one
    // that executes it, so discard the executing step and check the next.
    if (settles_first)
      z80_step(&z);
    // A prefixed shape costs two steps: the prefix byte's own M1 first,
    // checked here, then the opcode step below with want_kinds holding the
    // remaining events.
    if (split_prefix) {
      const unsigned long pbase = strobe_cpu->t_counter;
      z80_step(&z);
      const unsigned long pwant =
          masks[mi] == 0 ? pbase + 1 : strobe_slot_0xd(pbase);
      char pwhere[96];
      snprintf(pwhere, sizeof pwhere, "%s prefix mask=%X entry=%lu%s", name,
          masks[mi], pbase, derived ? " derived" : "");
      if (z.cycle.step_first_sample_tstate != pwant) {
        printf("*** ERROR %s: sample slot %lu (want %lu)\n", pwhere,
            z.cycle.step_first_sample_tstate, pwant);
        failed = 1;
      }
      if (strobe_event_count != 1 || strobe_events[0].kind != 'm' ||
          strobe_events[0].start != pbase ||
          strobe_events[0].sample != pwant) {
        printf("*** ERROR %s: prefix step events %d (want 1 m)\n", pwhere,
            strobe_event_count);
        failed = 1;
        continue;
      }
      strobe_event_count = 0;
    }
    const unsigned long base = strobe_cpu->t_counter;
    strobe_event_count = 0;
    z80_step(&z);
    const unsigned long want_slot =
        masks[mi] == 0 ? base + 1 : strobe_slot_0xd(base);
    char where[96];
    snprintf(where, sizeof where, "%s mask=%X entry=%lu%s", name,
        masks[mi], base, derived ? " derived" : "");
    if (z.cycle.step_first_sample_tstate != want_slot) {
      printf("*** ERROR %s: sample slot %lu (want %lu)\n", where,
          z.cycle.step_first_sample_tstate, want_slot);
      failed = 1;
    }
    const size_t want_count = strlen(want_kinds);
    if ((size_t)strobe_event_count != want_count) {
      printf("*** ERROR %s: %d bus events (want %lu %s)\n", where,
          strobe_event_count, (unsigned long)want_count, want_kinds);
      failed = 1;
      continue;
    }
    for (size_t i = 0; i < want_count; i++) {
      if (strobe_events[i].kind != want_kinds[i]) {
        printf("*** ERROR %s: event %lu kind %c (want %c)\n", where,
            (unsigned long)i, strobe_events[i].kind, want_kinds[i]);
        failed = 1;
      }
      const unsigned long bcs = strobe_events[i].start;
      const unsigned long ws = strobe_events[i].sample;
      if (strobe_events[i].iorq_begin != 2 * bcs + 2 ||
          strobe_events[i].iorq_end != 2 * ws + 3 ||
          strobe_events[i].wr_begin != 2 * bcs + 3 ||
          strobe_events[i].wr_end != 2 * ws + 3) {
        printf("*** ERROR %s: event %lu windows [%lu,%lu]/[%lu,%lu]"
            " (want [%lu,%lu]/[%lu,%lu])\n", where, (unsigned long)i,
            strobe_events[i].iorq_begin, strobe_events[i].iorq_end,
            strobe_events[i].wr_begin, strobe_events[i].wr_end,
            2 * bcs + 2, 2 * ws + 3, 2 * bcs + 3, 2 * ws + 3);
        failed = 1;
      }
      const int want_a =
          port_kind != 0 && strobe_events[i].kind == port_kind;
      if (strobe_events[i].kind == 'i' || strobe_events[i].kind == 'o') {
        // The A-sourced shapes address the full port (A<<8)|n -- 0x5634
        // here; every other shape with B or C instead (high byte not A).
        // The port argument carries the fact the flag used to report.
        if (want_a ? strobe_events[i].port != 0x5634
                   : (strobe_events[i].port >> 8) == 0x56) {
          printf("*** ERROR %s: event %lu port %04X (want %s)\n",
              where, (unsigned long)i, strobe_events[i].port,
              want_a ? "5634" : "high byte not 56");
          failed = 1;
        }
      }
    }
    // The first M1 fetch opens at the step's entry T and samples the slot.
    if (want_count > 0 && (strobe_events[0].start != base ||
        strobe_events[0].sample != want_slot)) {
      printf("*** ERROR %s: first fetch start/sample %lu/%lu"
          " (want %lu/%lu)\n", where, strobe_events[0].start,
          strobe_events[0].sample, base, want_slot);
      failed = 1;
    }
    // Literal half-T /IORQ row of the port access, relative to the grid
    // origin, under the one-free-phase mask. Mask 0 stretches nothing, so
    // its windows are narrower and not listed here.
    if (want_rel_begin >= 0 && masks[mi] == 0xD) {
      size_t pi = want_count;
      for (size_t i = 0; i < want_count; i++)
        if (strobe_events[i].kind == 'i' || strobe_events[i].kind == 'o') {
          pi = i;
          break;
        }
      if (pi >= want_count) {
        printf("*** ERROR %s: no port access for the literal row\n", where);
        failed = 1;
      } else {
        const unsigned long origin = 2 * (z.cycle.step_first_sample_tstate - 1);
        const long got_begin = (long)(strobe_events[pi].iorq_begin - origin);
        const long got_end = (long)(strobe_events[pi].iorq_end - origin);
        if (got_begin != want_rel_begin || got_end != want_rel_end) {
          printf("*** ERROR %s: port /IORQ [%ld,%ld) (want [%ld,%ld))\n",
              where, got_begin, got_end, want_rel_begin, want_rel_end);
          failed = 1;
        }
      }
    }
  }
  return failed;
}

// A trailing NMI acknowledge runs more bus cycles after the instruction;
// the step's sample slot must still be the instruction's own.
static int check_strobe_ack_slot(void) {
  int failed = 0;
  static const uint8_t masks[] = {0x0, 0xD};
  for (unsigned mi = 0; mi < sizeof masks; mi++)
  for (unsigned long entry = 0; entry < 4; entry++) {
    z80 z;
    z80_init(&z);
    z.memory_read = strobe_rb;
    z.memory_write = strobe_wb;
    z.io_request = strobe_request;
    io_cpu = &z;
    memset(memory, 0, MEMORY_SIZE);
    memory[0x1000] = 0x00; // NOP, then the NMI acknowledge
    z.pc = 0x1000;
    z.sp = 0xF000;
    z.t_counter = entry;
    z.periodic_wait_mask = masks[mi];
    z80_gen_nmi(&z);
    strobe_cpu = &z;
    strobe_event_count = 0;
    z80_step(&z);
    const unsigned long want_slot =
        masks[mi] == 0 ? entry + 1 : strobe_slot_0xd(entry);
    if (z.cycle.step_first_sample_tstate != want_slot) {
      printf("*** ERROR nmi mask=%X entry=%lu: sample slot %lu (want %lu)\n",
          masks[mi], entry, z.cycle.step_first_sample_tstate, want_slot);
      failed = 1;
    }
  }
  return failed;
}

// Masks with several free phases: the slot is the first free slot at or
// after entry T plus one, which is also where the first M1 fetch samples.
static int check_sample_slot_rows(void) {
  int failed = 0;
  static const struct { unsigned mask; unsigned long entry, want; } rows[] = {
    {0x1, 3, 5}, {0x3, 0, 2}, {0x3, 3, 6}, {0x5, 1, 3},
    {0x5, 3, 5}, {0x9, 2, 5}, {0x9, 3, 5}, {0xD, 2, 5},
  };
  for (size_t ri = 0; ri < sizeof rows / sizeof rows[0]; ri++) {
    z80 z;
    z80_init(&z);
    z.memory_read = strobe_rb;
    z.memory_write = strobe_wb;
    z.io_request = strobe_request;
    io_cpu = &z;
    memset(memory, 0, MEMORY_SIZE);
    memory[0x1000] = 0x00; // NOP
    z.pc = 0x1000;
    z.sp = 0xF000;
    z.t_counter = rows[ri].entry;
    z.periodic_wait_mask = (uint8_t)rows[ri].mask;
    strobe_cpu = &z;
    strobe_event_count = 0;
    z80_step(&z);
    if (z.cycle.step_first_sample_tstate != rows[ri].want) {
      printf("*** ERROR slot mask=%X entry=%lu: slot %lu (want %lu)\n",
          rows[ri].mask, rows[ri].entry,
          z.cycle.step_first_sample_tstate, rows[ri].want);
      failed = 1;
    }
    if (strobe_event_count < 1 || strobe_events[0].kind != 'm' ||
        strobe_events[0].sample != rows[ri].want) {
      printf("*** ERROR slot mask=%X entry=%lu: first fetch samples %lu (want %lu)\n",
          rows[ri].mask, rows[ri].entry,
          strobe_event_count < 1 ? 9999 : strobe_events[0].sample, rows[ri].want);
      failed = 1;
    }
  }
  return failed;
}

static int im0_observed_bus;
static uint8_t im0_observe_read(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->read_purpose == Z80_READ_OPERAND && io_cpu->im0_active)
    im0_observed_bus = 1;
  return strobe_rb(userdata, cycle);
}

// An IM0 CALL acknowledged right after an OUT (n),A reads its operand
// bytes at the frozen PC through memory, never through a port callback:
// the acknowledge byte is 0xCD (CALL) and the operand bytes there are
// 0x00 0x00, so CALL 0000 lands the PC at zero with the IM0 reads seen.
static int check_im0_uses_bus(void) {
  const char* name = "im0 uses the bus";
  z80 z;
  z80_init(&z);
  z.memory_read = im0_observe_read;
  z.memory_write = strobe_wb;
  z.io_request = strobe_request;
  io_cpu = &z;
  memset(memory, 0, MEMORY_SIZE);
  memory[0x1000] = 0xD3; // OUT (n),A: the port cycle addresses (A<<8)|n
  memory[0x1001] = 0x34;
  z.pc = 0x1000;
  z.sp = 0xF000;
  z.a = 0x56;
  z.iff1 = 1; // the trailing check only acknowledges with iff1 set
  strobe_cpu = &z;
  strobe_event_count = 0;
  z80_step(&z);
  if (strobe_event_count < 1 ||
      strobe_events[strobe_event_count - 1].kind != 'o' ||
      strobe_events[strobe_event_count - 1].port != 0x5634) {
    printf("*** ERROR %s: OUT (n),A left no 'o' port 5634 event\n", name);
    return 1;
  }
  z.interrupt_mode = 0;
  stage_ack_byte(0xCD); // CALL: its operand bytes read at the frozen PC
  z80_gen_int(&z);
  im0_observed_bus = 0;
  strobe_event_count = 0;
  z80_step(&z);
  if (z.pc != 0x0000 || !im0_observed_bus) {
    printf("*** ERROR %s: pc %04X bus seen %d (want 0000 1)\n",
        name, z.pc, im0_observed_bus);
    return 1;
  }
  for (int i = 0; i < strobe_event_count; i++) {
    if (strobe_events[i].kind == 'i' || strobe_events[i].kind == 'o') {
      printf("*** ERROR %s: event %d ran a port callback during the IM0 acknowledge\n", name, i);
      return 1;
    }
  }
  return 0;
}

static int run_strobe_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  static const uint8_t nop[] = {0x00, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t ld_a_nn[] = {0x3A, 0x00, 0x20, 0, 0, 0, 0, 0};
  static const uint8_t ld_nn_a[] = {0x32, 0x00, 0x20, 0, 0, 0, 0, 0};
  static const uint8_t in_a_n[] = {0xDB, 0x34, 0, 0, 0, 0, 0, 0};
  static const uint8_t out_n_a[] = {0xD3, 0x34, 0, 0, 0, 0, 0, 0};
  static const uint8_t in_b_c[] = {0xED, 0x40, 0, 0, 0, 0, 0, 0};
  static const uint8_t out_c_b[] = {0xED, 0x41, 0, 0, 0, 0, 0, 0};
  static const uint8_t outi[] = {0xED, 0xA3, 0, 0, 0, 0, 0, 0};
  static const uint8_t ini[] = {0xED, 0xA2, 0, 0, 0, 0, 0, 0};
  static const uint8_t halt[] = {0x76, 0, 0, 0, 0, 0, 0, 0};
  for (int derived = 0; derived < 2; derived++) {
    r += check_strobe_shape("nop", nop, "m", 0, derived, 0, -1, -1, 0);
    r += check_strobe_shape("ld a,(nn)", ld_a_nn, "mrrr", 0, derived, 0, -1, -1, 0);
    r += check_strobe_shape("ld (nn),a", ld_nn_a, "mrrw", 0, derived, 0, -1, -1, 0);
    r += check_strobe_shape("in a,(n)", in_a_n, "mri", 'i', derived, 0, 16, 21, 0);
    r += check_strobe_shape("out (n),a", out_n_a, "mro", 'o', derived, 0, 16, 21, 0);
    r += check_strobe_shape("in b,(c)", in_b_c, "mi", 0, derived, 0, 10, 21, 1);
    r += check_strobe_shape("out (c),b", out_c_b, "mo", 0, derived, 0, 10, 21, 1);
    r += check_strobe_shape("outi", outi, "mro", 0, derived, 0, 24, 29, 1);
    r += check_strobe_shape("ini", ini, "miw", 0, derived, 0, 12, 21, 1);
    r += check_strobe_shape("halt", halt, "m", 0, derived, 1, -1, -1, 0);
  }
  r += check_sample_slot_rows();
  r += check_im0_uses_bus();
  r += check_strobe_ack_slot();
  printf("*** strobe windows test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: derived acknowledge charge
// Under Z80_CYC_FROM_WAIT_SLOTS every acknowledge charges its own span
// the way a step does, so the step total is the instruction span plus the
// acknowledge span (NOP 5/7/4, INC BC 4/6/4 for IM1/IM2/NMI; IM 0 RST
// 5/4, an injected CALL nn 6/5, a CB-prefixed byte 4/3).
static int check_ack_span(const char* name, int mode, int nmi, uint8_t op,
    uint8_t data, unsigned long exp_cyc, uint16_t exp_pc, int start_halted,
    uint8_t wait_mask) {
  z80 z;
  init_ack_cpu(&z);
  z80_set_timing(&z, &z80_timing_cpc);
  z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
  z.periodic_wait_mask = wait_mask;
  z.halted = (uint8_t)start_halted;
  z.interrupt_mode = (uint8_t)mode;
  z.i = 0x10;
  memory[0x0000] = op;
  memory[0x1020] = 0x34;
  memory[0x1021] = 0x12;
  if (nmi)
    z80_gen_nmi(&z);
  else {
    stage_ack_byte(data);
    z80_gen_int(&z);
  }
  // An injected prefix byte is its own step, so a prefixed injected
  // instruction needs follow-on steps: run to the end of the instruction,
  // as the chainim0 test does. Anything else finishes in one step.
  int steps = 0;
  do {
    z80_step(&z);
    steps += 1;
  } while (z.pending_prefix != Z80_PREFIX_NONE && steps < 4);
  if (z.cyc != exp_cyc || z.pc != exp_pc) {
    printf("*** ERROR %s: cyc %lu pc %04X (expected %lu %04X)\n",
        name, z.cyc, z.pc, exp_cyc, exp_pc);
    return 1;
  }
  return 0;
}

// A read callback that moves the WAIT mask to one with two free phases
// the first time it is called, i.e. during the step's opcode fetch.
static uint8_t rb_mask_change(void* userdata, const z80_bus_cycle_t* cycle) {
  ((z80*)userdata)->periodic_wait_mask = 0x5;
  return memory[cycle->address];
}

// A mask changed mid-step to one with no single free phase: the
// acknowledge keeps its table charge instead of aligning to a phase.
static int check_ack_mask_change_mode(int mode, uint8_t data,
    unsigned long expected, uint16_t exp_pc) {
  z80 z;
  init_ack_cpu(&z);
  z.memory_read = rb_mask_change;
  z.userdata = &z;
  z80_set_timing(&z, &z80_timing_cpc);
  z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
  z.periodic_wait_mask = 0xD;
  z.interrupt_mode = (uint8_t)mode;
  z.i = 0x10;
  stage_ack_byte(data); z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  // The NOP's derived period (1) plus the table charge.
  if (z.cyc != expected || z.pc != exp_pc) {
    printf("*** ERROR mask change mode %d: cyc %lu pc %04X (expected %lu %04X)\n",
        mode, z.cyc, z.pc, expected, exp_pc);
    r = 1;
  }
  // The accepted acknowledge relatches the step latch to its own
  // decision, so the latch reads table after both steps.
  if (z.cyc_derived_step != 0) {
    printf("*** ERROR mask change mode %d: cyc_derived_step %u (want 0)\n",
        mode, z.cyc_derived_step);
    r = 1;
  }
  return r;
}

static int check_ack_mask_change(void) {
  int r = 0;
  r += check_ack_mask_change_mode(1, 0xFF, 1 + z80_timing_cpc.int_ack_im1, 0x0038);
  // IM 0 on the same changed mask: the NOP's period, the acknowledge
  // overhead and the injected RST's own table charge.
  r += check_ack_mask_change_mode(0, 0xFF,
      1 + z80_timing_cpc.int_ack_im0 + z80_timing_cpc.cyc_00[0xFF], 0x0038);
  return r;
}

static int hold_added;
static uint8_t wb_hold_once(void* userdata, const z80_bus_cycle_t* cycle) {
  z80* const z = (z80*)userdata;
  if (!hold_added) {
    hold_added = 1;
    z80_add_wait_states(z, 4);
  }
  memory[cycle->address] = cycle->data_out;
  return 0;
}

// A host hold during an acknowledge's first push lands in the step's cycle
// count on the sampled-slots source, for IM 0 as for IM 1.
static int check_ack_hold(int mode, uint8_t data, unsigned long expected) {
  z80 z;
  init_ack_cpu(&z);
  z.memory_write = wb_hold_once;
  z.userdata = &z;
  z80_set_timing(&z, &z80_timing_cpc);
  z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
  z.periodic_wait_mask = 0xD;
  z.interrupt_mode = (uint8_t)mode;
  hold_added = 0;
  stage_ack_byte(data); z80_gen_int(&z);
  z80_step(&z);
  if (z.cyc != expected || z.pc != 0x0038 || !hold_added) {
    printf("*** ERROR ack hold mode %d: cyc %lu pc %04X held %d (expected %lu 0038 1)\n",
        mode, z.cyc, z.pc, hold_added, expected);
    return 1;
  }
  return 0;
}

// IM 0 with a prefixed injection: the CB byte is the first INTA, the
// follow-on byte (SET 0,(HL), 0xC6) a further acknowledge cycle. A
// host hold during the follow-on write must land in the step total, and
// the follow-on step latches the derived-source decision like any other.

static int check_im0_followon(const char* name, int hold, unsigned long exp_cyc,
    unsigned long exp_t) {
  z80 z;
  init_ack_cpu(&z);
  z.memory_write = wb_hold_once;
  z.userdata = &z;
  z80_set_timing(&z, &z80_timing_cpc);
  z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
  z.periodic_wait_mask = 0xD;
  z.interrupt_mode = 0;
  z.h = 0x40;
  z.l = 0;
  hold_added = hold ? 0 : 1; // 1: the callback adds no hold
  stage_ack_byte(0xCB);
  ack_follow_byte = 0xC6;
  z80_gen_int(&z);
  int steps = 0;
  do {
    z80_step(&z);
    steps += 1;
  } while ((z.im0_active || z.pending_prefix != Z80_PREFIX_NONE) && steps < 5);
  int r = 0;
  if (exp_cyc != 0 && (z.cyc != exp_cyc || z.t_counter != exp_t)) {
    printf("*** ERROR %s: cyc %lu t %lu (expected %lu %lu)\n",
        name, z.cyc, z.t_counter, exp_cyc, exp_t);
    r = 1;
  }
  if (z.cyc_derived_step != 1) {
    printf("*** ERROR %s: cyc_derived_step %u after the follow-on step (want 1)\n",
        name, z.cyc_derived_step);
    r = 1;
  }
  return r;
}

static int run_ackcyc_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int mismatches = 0;
  // The instruction span (NOP one period, INC BC two, the halted filler
  // one) plus the acknowledge span.
  mismatches += check_ack_span("nop im1", 1, 0, 0x00, 0xFF, 6, 0x0038, 0, 0xD);
  mismatches += check_ack_span("nop im2", 2, 0, 0x00, 0x20, 8, 0x1234, 0, 0xD);
  mismatches += check_ack_span("nop nmi", 0, 1, 0x00, 0xFF, 5, 0x0066, 0, 0xD);
  mismatches += check_ack_span("incbc im1", 1, 0, 0x03, 0xFF, 6, 0x0038, 0, 0xD);
  mismatches += check_ack_span("incbc im2", 2, 0, 0x03, 0x20, 8, 0x1234, 0, 0xD);
  mismatches += check_ack_span("incbc nmi", 0, 1, 0x03, 0xFF, 6, 0x0066, 0, 0xD);
  // A halted step runs one M1 cycle (4 T) before the trailing acknowledge, so
  // each total is one 4-T period above the acknowledge span: 6/8/5.
  mismatches += check_ack_span("halt im1", 1, 0, 0x76, 0xFF, 6, 0x0038, 1, 0xD);
  mismatches += check_ack_span("halt im2", 2, 0, 0x76, 0x20, 8, 0x1234, 1, 0xD);
  mismatches += check_ack_span("halt nmi", 0, 1, 0x76, 0xFF, 5, 0x0066, 1, 0xD);
  // IM 0: the derived NOP span and the off-bus NOP's own table charge,
  // i.e. NOP span 1 + acknowledge span 2.
  mismatches += check_ack_span("nop im0", 0, 0, 0x00, 0x00, 3, 0x0001, 0, 0xD);
  // IM 0 from its sampled span: the instruction span plus the
  // acknowledge span (RST 5/4, CALL nn 6/5, CB-prefixed byte 4/3).
  mismatches += check_ack_span("nop im0 rst", 0, 0, 0x00, 0xFF, 6, 0x0038, 0, 0xD);
  mismatches += check_ack_span("incbc im0", 0, 0, 0x03, 0xFF, 6, 0x0038, 0, 0xD);
  mismatches += check_ack_span("exsphl im0", 0, 0, 0xE3, 0xFF, 10, 0x0038, 0, 0xD);
  mismatches += check_ack_span("nop im0 call", 0, 0, 0x00, 0xCD, 7, 0x0000, 0, 0xD);
  mismatches += check_ack_span("incbc im0 call", 0, 0, 0x03, 0xCD, 7, 0x0000, 0, 0xD);
  mismatches += check_ack_span("nop im0 cb", 0, 0, 0x00, 0xCB, 5, 0x0001, 0, 0xD);
  mismatches += check_ack_span("incbc im0 cb", 0, 0, 0x03, 0xCB, 5, 0x0001, 0, 0xD);
  mismatches += check_im0_followon("im0 cb c6 hold", 1, 8, 31);
  mismatches += check_im0_followon("im0 cb c6", 0, 0, 0);
  mismatches += check_ack_hold(1, 0xFF, 7);
  mismatches += check_ack_hold(0, 0xFF, 7);
  mismatches += check_ack_mask_change();
  printf("*** acknowledge charge test: %s\n", mismatches == 0 ? "OK" : "FAILED");
  free(memory);
  return mismatches != 0;
}

// MARK: halt-state fetch
// A halted CPU issues one M1 read per step at the byte after HALT: the byte
// is discarded, PC stays, each step costs one NOP table charge and 4 T with
// one R increment, sampling WAIT in T2 like any opcode fetch.
static uint16_t halt_fetch_addrs[8];
static z80_read_kind_t halt_fetch_kinds[8];
static int halt_fetch_count;

static uint8_t halt_fetch_rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (halt_fetch_count < 8) {
    halt_fetch_addrs[halt_fetch_count] = cycle->address;
    halt_fetch_kinds[halt_fetch_count] =
        (z80_read_kind_t)cycle->read_purpose;
    halt_fetch_count += 1;
  }
  return memory[cycle->address];
}

static int check_halt_fetch(void) {
  const char* name = "halt fetch";
  z80 z;
  z80_init(&z);
  z.memory_read = halt_fetch_rb;
  z.memory_write = wb;
  z.io_request = io_request_test;
  io_cpu = &z;
  z80_set_timing(&z, &z80_timing_cpc);
  memset(memory, 0, MEMORY_SIZE);
  memory[0x0000] = 0x76; // HALT
  z.pc = 0;
  z.sp = 0xF000;
  z.r = 0x10;
  z80_step(&z);
  if (!z.halted || z.pc != 1) {
    printf("*** ERROR %s: after HALT halted %d pc %04X (want 1 0001)\n", name, z.halted, z.pc);
    return 1;
  }
  const unsigned long nop_charge = z80_timing_cpc.cyc_00[0x00];
  const unsigned long t0 = z.t_counter;
  const unsigned long cyc0 = z.cyc;
  const uint8_t r0 = z.r;
  halt_fetch_count = 0;
  for (int i = 0; i < 5; i++) {
    const unsigned long cycle_start = t0 + (unsigned long)i * 4;
    const unsigned long want_t = t0 + (unsigned long)(i + 1) * 4;
    const unsigned long want_cyc = cyc0 + (unsigned long)(i + 1) * nop_charge;
    const uint8_t want_r = (uint8_t)((r0 & 0x80) | (((r0 & 0x7F) + i + 1) & 0x7F));
    z80_step(&z);
    if (!z.halted || z.pc != 1) {
      printf("*** ERROR %s step %d: halted %d pc %04X (want 1 0001)\n", name, i, z.halted, z.pc);
      return 1;
    }
    if (z.cycle.first_tstate != cycle_start) {
      printf("*** ERROR %s step %d: bus start %lu (want %lu)\n", name, i, z.cycle.first_tstate, cycle_start);
      return 1;
    }
    if (z.cycle.wait_sample_tstate != cycle_start + 1) {
      printf("*** ERROR %s step %d: sample %lu (want %lu)\n", name, i, z.cycle.wait_sample_tstate, cycle_start + 1);
      return 1;
    }
    if (z.t_counter != want_t) {
      printf("*** ERROR %s step %d: t %lu (want %lu)\n", name, i, z.t_counter, want_t);
      return 1;
    }
    if (z.cyc != want_cyc) {
      printf("*** ERROR %s step %d: cyc %lu (want %lu)\n", name, i, z.cyc, want_cyc);
      return 1;
    }
    if (z.r != want_r) {
      printf("*** ERROR %s step %d: r %02X (want %02X)\n", name, i, z.r, want_r);
      return 1;
    }
  }
  if (halt_fetch_count != 5) {
    printf("*** ERROR %s: %d reads (want 5)\n", name, halt_fetch_count);
    return 1;
  }
  for (int i = 0; i < 5; i++) {
    if (halt_fetch_addrs[i] != 1 || halt_fetch_kinds[i] != Z80_READ_HALT_M1) {
      printf("*** ERROR %s read %d: addr %04X kind %d (want 0001 %d)\n", name, i,
          halt_fetch_addrs[i], (int)halt_fetch_kinds[i], (int)Z80_READ_HALT_M1);
      return 1;
    }
  }
  return 0;
}

static int run_haltfetch_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = check_halt_fetch();
  printf("*** halt fetch test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: refresh cycle
// The refresh cycle ends every M1 cycle: one hook call per M1 with I on the
// high byte and the refresh counter as it stood before this cycle's increment
// on the low byte. The hook runs after the M1 read part, so the record
// still names the M1 cycle: its T3 is the sample slot plus
// one. Operand, data and vector-table reads never call it.
#define REFRESH_MAX_CALLS 16
static uint16_t refresh_addrs[REFRESH_MAX_CALLS];
static unsigned long refresh_buses[REFRESH_MAX_CALLS];
static unsigned long refresh_slots[REFRESH_MAX_CALLS];
static int refresh_count;
static z80* refresh_cpu;

static uint8_t record_refresh(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (refresh_count < REFRESH_MAX_CALLS) {
    refresh_addrs[refresh_count] = cycle->address;
    refresh_buses[refresh_count] = cycle->first_tstate;
    refresh_slots[refresh_count] = cycle->wait_sample_tstate;
    refresh_count += 1;
  }
  return 0;
}

static void init_refresh_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  z->refresh = record_refresh;
  z80_set_timing(z, &z80_timing_cpc);
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
  z->i = 0x12;
  z->r = 0x85; // bit 7 set: the hook keeps it
  z->iff1 = 1;
  z->iff2 = 1;
  refresh_cpu = z;
  refresh_count = 0;
}

// The recorded stream counts the refresh counter up by one per M1, with I
// on the high byte and bit 7 kept: one call per M1 starting at the entry
// counter, each stamped at the M1's own start with its own clear sample
// slot (one T past it for a fetch with mask 0, three past for an INTA
// cycle, whose bit set ack_mask names).
static int check_refresh_stream(const char* name, int want_calls, uint8_t start_r, unsigned ack_mask) {
  if (refresh_count != want_calls) {
    printf("*** ERROR %s: %d refresh calls (want %d)\n", name, refresh_count, want_calls);
    return 1;
  }
  for (int i = 0; i < want_calls; i++) {
    const uint8_t want_r = (uint8_t)(0x80 | (((start_r & 0x7F) + i) & 0x7F));
    const uint16_t want_addr = (uint16_t)(0x1200 | want_r);
    if (refresh_addrs[i] != want_addr) {
      printf("*** ERROR %s call %d: addr %04X (want %04X)\n", name, i, refresh_addrs[i],
          want_addr);
      return 1;
    }
    const unsigned long want_sample = refresh_buses[i] + ((ack_mask >> i) & 1u ? 3 : 1);
    if (refresh_slots[i] != want_sample) {
      printf("*** ERROR %s call %d: sample %lu start %lu (want %lu)\n", name, i,
          refresh_slots[i], refresh_buses[i], want_sample);
      return 1;
    }
  }
  return 0;
}

static int check_refresh_plain(void) {
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0x00; // NOP
  z80_step(&z);
  int r = check_refresh_stream("plain nop", 1, 0x85, 0);
  if (z.r != 0x86) {
    printf("*** ERROR plain nop: r %02X (want 86)\n", z.r);
    r = 1;
  }
  return r;
}

static int check_refresh_prefix(void) {
  // DD 21 34 12: one call for the prefix byte's own fetch, one for the
  // opcode byte's, none for the two operand bytes.
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0x21;
  memory[0x0002] = 0x34;
  memory[0x0003] = 0x12;
  z80_step(&z); // DD prefix step
  z80_step(&z); // 21 step: fetch plus two operand reads
  return check_refresh_stream("dd prefix", 2, 0x85, 0);
}

static int check_refresh_ddcb(void) {
  // DD CB 05 46: one call for each prefix fetch; the tail step reads d
  // and op as operands and the (ix+d) byte as data, with no M1 and no call.
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0xDD;
  memory[0x0001] = 0xCB;
  memory[0x0002] = 0x05;
  memory[0x0003] = 0x46; // bit 0,(ix+5)
  z.ix = 0x4000;
  memory[0x4005] = 0x81;
  z80_step(&z); // DD
  z80_step(&z); // CB
  z80_step(&z); // tail: no M1
  return check_refresh_stream("ddcb tail", 2, 0x85, 0);
}

static int check_refresh_halt(void) {
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0x76; // HALT
  z80_step(&z); // executes HALT
  if (!z.halted || z.pc != 1) {
    printf("*** ERROR halt: after HALT halted %d pc %04X (want 1 0001)\n", z.halted, z.pc);
    return 1;
  }
  z80_step(&z); // halted: fetch call, PC unchanged
  z80_step(&z); // halted: fetch call
  if (z.pc != 1) {
    printf("*** ERROR halt: pc %04X (want 0001)\n", z.pc);
    return 1;
  }
  return check_refresh_stream("halt", 3, 0x85, 0);
}

static int check_refresh_nmi(void) {
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0x00; // NOP
  z80_gen_nmi(&z);
  z80_step(&z); // fetch plus the NMI acknowledge
  int r = check_refresh_stream("nmi", 2, 0x85, 0);
  if (z.pc != 0x66) {
    printf("*** ERROR nmi: pc %04X (want 0066)\n", z.pc);
    r = 1;
  }
  return r;
}

static int check_refresh_im1(void) {
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0x00; // NOP
  z.interrupt_mode = 1;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // fetch plus the IM 1 acknowledge
  int r = check_refresh_stream("im1", 2, 0x85, 0x2);
  if (z.pc != 0x38) {
    printf("*** ERROR im1: pc %04X (want 0038)\n", z.pc);
    r = 1;
  }
  return r;
}

static int check_refresh_im2(void) {
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0x00; // NOP
  memory[0x1200] = 0x34;
  memory[0x1201] = 0x12;
  z.interrupt_mode = 2;
  stage_ack_byte(0x00); z80_gen_int(&z);
  z80_step(&z); // fetch plus the IM 2 acknowledge (the two vector reads add no call)
  int r = check_refresh_stream("im2", 2, 0x85, 0x2);
  if (z.pc != 0x1234) {
    printf("*** ERROR im2: pc %04X (want 1234)\n", z.pc);
    r = 1;
  }
  return r;
}

static int check_refresh_im0(void) {
  // Mode 0 with a CB vector: the first INTA plus the fetched NOP, then the
  // follow-on INTA byte through the IM 0 bus. Three calls, R counting up.
  z80 z;
  init_refresh_cpu(&z);
  memory[0x0000] = 0x00; // NOP
  z.interrupt_mode = 0;
  stage_ack_byte(0xCB); z80_gen_int(&z);
  z80_step(&z); // fetch plus the first INTA, leaving the CB prefix pending
  if (z.pending_prefix != Z80_PREFIX_CB) {
    printf("*** ERROR im0: pending %02X (want CB)\n", z.pending_prefix);
    return 1;
  }
  z80_step(&z); // follow-on INTA byte (the default bus byte), executed at once
  return check_refresh_stream("im0", 3, 0x85, 0x6);
}

static int check_refresh_stretched(void) {
  // WAIT mask 0xD entered off the free phase: the T3 the hook's stamps
  // name follows the stretch (the sample slot plus one), not the cycle
  // start plus one.
  z80 z;
  init_refresh_cpu(&z);
  z.periodic_wait_mask = 0x0D;
  z.t_counter = 1; // entry + 1 is WAIT-busy: stretches to the free phase
  memory[0x0000] = 0x00; // NOP
  z80_step(&z);
  if (refresh_count != 1) {
    printf("*** ERROR stretched: %d refresh calls (want 1)\n", refresh_count);
    return 1;
  }
  if (refresh_slots[0] != refresh_buses[0] + 4) {
    printf("*** ERROR stretched: sample %lu start %lu (want start + 4)\n", refresh_slots[0],
        refresh_buses[0]);
    return 1;
  }
  if (refresh_addrs[0] != 0x1285) {
    printf("*** ERROR stretched: addr %04X (want 1285)\n", refresh_addrs[0]);
    return 1;
  }
  if (z.t_counter != 1 + 4 + 3) {
    printf("*** ERROR stretched: t %lu (want 8)\n", z.t_counter);
    return 1;
  }
  return 0;
}

static int run_refresh_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_refresh_plain();
  r += check_refresh_prefix();
  r += check_refresh_ddcb();
  r += check_refresh_halt();
  r += check_refresh_nmi();
  r += check_refresh_im1();
  r += check_refresh_im2();
  r += check_refresh_im0();
  r += check_refresh_stretched();
  printf("*** refresh cycle test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: halt line
// The HALT output pin: one call per level change, never otherwise. The
// fall lands on the T4 clock fall of the HALT's own fetch (2 * (T4) + 1
// half-T); the rise lands on the clock fall in the last T of the last
// halt-state cycle (2 * int_sample_point + 1), half a T after the rising
// edge that sampled the interrupt.
#define HALT_MAX_CALLS 8
static int halt_line_calls;
static bool halt_line_levels[HALT_MAX_CALLS];
static unsigned long halt_line_edges[HALT_MAX_CALLS];
static unsigned long halt_line_buses[HALT_MAX_CALLS];
static unsigned long halt_line_slots[HALT_MAX_CALLS];
static unsigned long halt_line_samples[HALT_MAX_CALLS];
static z80* halt_line_cpu;

static void record_halt_line(void* userdata, bool low, unsigned long edge_half_tstates) {
  (void)userdata;
  if (halt_line_calls < HALT_MAX_CALLS) {
    halt_line_levels[halt_line_calls] = low;
    halt_line_edges[halt_line_calls] = edge_half_tstates;
    halt_line_buses[halt_line_calls] = halt_line_cpu->cycle.first_tstate;
    halt_line_slots[halt_line_calls] = halt_line_cpu->cycle.wait_sample_tstate;
    halt_line_samples[halt_line_calls] = halt_line_cpu->int_sample_point;
    halt_line_calls += 1;
  }
}

static void init_halt_cpu(z80* const z) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  z->halt_line = record_halt_line;
  z80_set_timing(z, &z80_timing_cpc);
  memset(memory, 0, MEMORY_SIZE); // NOPs everywhere
  z->pc = 0;
  z->sp = 0xF000;
  halt_line_cpu = z;
  halt_line_calls = 0;
}

static int check_halt_fall(void) {
  const char* name = "halt fall";
  z80 z;
  init_halt_cpu(&z);
  memory[0x0000] = 0x76; // HALT
  z80_step(&z);
  if (!z.halted || z.pc != 1) {
    printf("*** ERROR %s: after HALT halted %d pc %04X (want 1 0001)\n", name, z.halted, z.pc);
    return 1;
  }
  if (halt_line_calls != 1 || !halt_line_levels[0]) {
    printf("*** ERROR %s: %d calls (want 1 low)\n", name, halt_line_calls);
    return 1;
  }
  // The T4 clock fall of the HALT's own fetch.
  if (halt_line_edges[0] != 2 * (halt_line_slots[0] + 2) + 1) {
    printf("*** ERROR %s: edge %lu (want 2 * (sample + 2) + 1 = %lu)\n", name,
        halt_line_edges[0], 2 * (halt_line_slots[0] + 2) + 1);
    return 1;
  }
  // Three halted steps: no edge, no further call.
  for (int i = 0; i < 3; i++)
    z80_step(&z);
  if (halt_line_calls != 1) {
    printf("*** ERROR %s: %d calls after 3 halted steps (want 1)\n", name, halt_line_calls);
    return 1;
  }
  if (!z.halted) {
    printf("*** ERROR %s: left halt without an interrupt\n", name);
    return 1;
  }
  return 0;
}

static int check_halt_rise(const char* name, int nmi, int mode, uint8_t data, uint16_t exp_pc,
    uint16_t org) {
  z80 z;
  init_halt_cpu(&z);
  memory[org] = 0x76; // HALT
  if (mode == 2 && !nmi) {
    memory[0x0000] = 0x34; // IM 2 vector table (I is 0)
    memory[0x0001] = 0x12;
  }
  z.pc = org;
  z80_step(&z); // executes HALT: the fall call
  if (!z.halted || z.pc != (uint16_t)(org + 1)) {
    printf("*** ERROR %s: after HALT halted %d pc %04X (want 1 %04X)\n", name, z.halted, z.pc,
        org + 1);
    return 1;
  }
  if (halt_line_calls != 1) {
    printf("*** ERROR %s: %d calls after HALT (want 1)\n", name, halt_line_calls);
    return 1;
  }
  if (nmi)
    z80_gen_nmi(&z);
  else {
    z.interrupt_mode = (uint8_t)mode;
    z.iff1 = 1;
    z.iff2 = 1;
    stage_ack_byte(data); z80_gen_int(&z);
  }
  z80_step(&z); // a halt-state cycle, then the acknowledge at its end
  if (z.halted || z.pc != exp_pc) {
    printf("*** ERROR %s: after the acknowledge halted %d pc %04X (want 0 %04X)\n", name,
        z.halted, z.pc, exp_pc);
    return 1;
  }
  if (halt_line_calls != 2 || halt_line_levels[1]) {
    printf("*** ERROR %s: %d calls (want 2, second high)\n", name, halt_line_calls);
    return 1;
  }
  // The clock fall in the last T of the last halt-state cycle, half a T
  // after the rising edge that sampled the interrupt.
  if (halt_line_edges[1] != 2 * halt_line_samples[1] + 1) {
    printf("*** ERROR %s: edge %lu (want 2 * sample + 1 = %lu)\n", name, halt_line_edges[1],
        2 * halt_line_samples[1] + 1);
    return 1;
  }
  return 0;
}

static int check_halt_zero_width(void) {
  // EI ; HALT with /INT already low: accepted at HALT's own boundary, so
  // the fall and the rise carry the same tick, in that order.
  const char* name = "halt zero width";
  z80 z;
  init_halt_cpu(&z);
  memory[0x0000] = 0xFB; // EI
  memory[0x0001] = 0x76; // HALT
  z.interrupt_mode = 1;
  z.iff1 = 1;
  z.iff2 = 1;
  stage_ack_byte(0xFF); z80_gen_int(&z);
  z80_step(&z); // EI sets the hold-off
  z80_step(&z); // HALT runs, then the trailing check takes the pending INT
  if (halt_line_calls != 2 || !halt_line_levels[0] || halt_line_levels[1]) {
    printf("*** ERROR %s: %d calls (want low then high)\n", name, halt_line_calls);
    return 1;
  }
  if (halt_line_edges[0] != halt_line_edges[1]) {
    printf("*** ERROR %s: fall %lu rise %lu (want the same edge)\n", name, halt_line_edges[0],
        halt_line_edges[1]);
    return 1;
  }
  return 0;
}

static int run_haltline_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  int r = 0;
  r += check_halt_fall();
  r += check_halt_rise("halt nmi", 1, 0, 0xFF, 0x0066, 0x0000);
  r += check_halt_rise("halt im1", 0, 1, 0xFF, 0x0038, 0x0000);
  r += check_halt_rise("halt im2", 0, 2, 0x00, 0x1234, 0x0100);
  r += check_halt_zero_width();
  printf("*** halt line test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: NMI edge during an interrupt response
// The NMI flip-flop is tested on the rise of the last T of every
// instruction and of every interrupt response: an edge that falls during
// a maskable response is taken at its end, off the handler address the
// response reached (the fetch there is discarded, its opcode does not
// run). An edge that falls during an NMI response itself, from its M1
// to the last T of its second push, is lost; from the handler's first T
// it counts again. The raise helpers call z80_gen_nmi from the callback
// of a named cycle; offsets are T from the acknowledge's first T, with
// no WAIT mask. Rows are the netlist traces: INTA at 0; mode 1 / RST
// pushes at 7,10 and the discarded M1 at 13; mode 2 pushes at 7,10,
// vector reads at 13,16, M1 at 19; CALL nn operand reads at 6,9, pushes
// at 13,16, M1 at 19.
static z80* nmiend_cpu;
static unsigned long nmiend_response_start_tstate;
static int nmiend_response_start_set;
static long nmiend_raise_offset;             // raise offset from nmiend_response_start_tstate, -1: never
static int nmiend_raised;
static int nmiend_write_count;     // writes seen by the wrapper
static int nmiend_raise_on_write;  // write number to raise on, 0: never
static int nmiend_raise_on_handler_fetch;
static int nmiend_call_armed;        // the bus answers CALL operands at 0001
static int nmiend_call_reads;

static void nmiend_note_cycle(const z80_bus_cycle_t* cycle) {
  if (nmiend_raise_offset >= 0 && nmiend_response_start_set && !nmiend_raised &&
      (long)cycle->first_tstate == (long)nmiend_response_start_tstate + nmiend_raise_offset) {
    z80_gen_nmi(nmiend_cpu);
    nmiend_raised = 1;
  }
}

static uint8_t nmiend_rb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  if (nmiend_raise_on_handler_fetch && cycle->read_purpose == Z80_READ_M1 &&
      cycle->address == 0x0066) {
    nmiend_raise_on_handler_fetch = 0;
    z80_gen_nmi(nmiend_cpu);
    nmiend_raised = 1;
  }
  nmiend_note_cycle(cycle);
  if (nmiend_call_armed && cycle->read_purpose == Z80_READ_OPERAND &&
      cycle->address == 0x0001) {
    // IM0 CALL: both operand reads show the frozen PC, so the device
    // answers them: 34h first, 12h second -- CALL 1234h.
    return nmiend_call_reads++ == 0 ? 0x34 : 0x12;
  }
  return memory[cycle->address];
}

static uint8_t nmiend_wb(void* userdata, const z80_bus_cycle_t* cycle) {
  (void)userdata;
  nmiend_note_cycle(cycle);
  nmiend_write_count += 1;
  if (nmiend_raise_on_write > 0 && nmiend_write_count == nmiend_raise_on_write) {
    nmiend_raise_on_write = 0;
    z80_gen_nmi(nmiend_cpu);
    nmiend_raised = 1;
  }
  memory[cycle->address] = cycle->data_out;
  return 0;
}

static uint8_t nmiend_io(void* userdata, const z80_bus_cycle_t* cycle) {
  if (cycle->lines_low == Z80_CYCLE_INTERRUPT_ACKNOWLEDGE) {
    if (!nmiend_response_start_set) {
      nmiend_response_start_tstate = cycle->first_tstate;
      nmiend_response_start_set = 1;
    }
    nmiend_note_cycle(cycle);
    return answer_ack_cycle();
  }
  return io_request_test(userdata, cycle);
}

static void init_nmiend_cpu(z80* const z) {
  init_ack_cpu(z);
  z->memory_read = nmiend_rb;
  z->memory_write = nmiend_wb;
  z->io_request = nmiend_io;
  nmiend_cpu = z;
  nmiend_response_start_tstate = 0;
  nmiend_response_start_set = 0;
  nmiend_raise_offset = -1;
  nmiend_raised = 0;
  nmiend_write_count = 0;
  nmiend_raise_on_write = 0;
  nmiend_raise_on_handler_fetch = 0;
  nmiend_call_armed = 0;
  nmiend_call_reads = 0;
}

enum nmiend_shape {
  NMIEND_MODE1,
  NMIEND_MODE0_RST38,
  NMIEND_MODE2,
  NMIEND_MODE0_CALL
};

// The four response shapes of the table. NMIEND_MODE1: mode 1.
// NMIEND_MODE0_RST38: mode 0 with RST 38h on the bus. NMIEND_MODE2:
// mode 2, the table giving 0038h. NMIEND_MODE0_CALL: mode 0 CALL 1234h
// off the bus (operands at the frozen PC 0001). Returns the handler
// address the response reaches.
static uint16_t nmiend_setup(z80* const z, enum nmiend_shape shape) {
  z->a = 0x55; // a marker: an executed discarded fetch would change it
  switch (shape) {
  case NMIEND_MODE1:
    z->interrupt_mode = 1;
    stage_ack_byte(0xFF);
    memory[0x0038] = 0x3C; // inc a at the handler: must not run
    return 0x0038;
  case NMIEND_MODE0_RST38:
    z->interrupt_mode = 0;
    stage_ack_byte(0xFF);
    memory[0x0038] = 0x3C;
    return 0x0038;
  case NMIEND_MODE2:
    z->interrupt_mode = 2;
    z->i = 0x00;
    stage_ack_byte(0x38);
    memory[0x0038] = 0x38; // vector low byte (jr c if ever executed)
    return 0x0038;
  case NMIEND_MODE0_CALL:
    z->interrupt_mode = 0;
    stage_ack_byte(0xCD);
    nmiend_call_armed = 1; // nmiend_rb answers 34h then 12h at 0001
    memory[0x1234] = 0x3C;
    return 0x1234;
  }
  return 0; // no other shape
}

// Last T of the response, as an offset from its first T: 13 T responses
// (mode 1, RST) end at 12; 19 T ones (mode 2, CALL) at 18.
static long nmiend_last_t(enum nmiend_shape shape) {
  return (shape == NMIEND_MODE2 || shape == NMIEND_MODE0_CALL) ? 18 : 12;
}

static int nmiend_expect_taken(const char* name, const z80* const z,
    uint16_t handler) {
  if (z->pc != 0x0066 || pushed_return(z) != handler || z->sp != 0xEFFC ||
      z->iff1 || z->iff2 || z->nmi_pending || z->int_pending || z->a != 0x55) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X iff %d%d nmi %d int %d"
           " a %02X (expected 0066 %04X EFFC 0 0 0 0 55)\n",
        name, z->pc, pushed_return(z), z->sp, z->iff1, z->iff2,
        z->nmi_pending, z->int_pending, z->a, handler);
    return 1;
  }
  return 0;
}

// In-step check: the edge raised at offset `at` is taken by the core's
// own second test at the response's end.
static int check_nmi_at_response_end(const char* name, enum nmiend_shape shape, long at) {
  z80 z;
  init_nmiend_cpu(&z);
  const uint16_t handler = nmiend_setup(&z, shape);
  nmiend_raise_offset = at;
  z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (at >= 0 && !nmiend_raised) {
    printf("*** ERROR %s: the edge was never raised\n", name);
    r = 1;
  }
  r += nmiend_expect_taken(name, &z, handler);
  return r;
}

// Host-driven check: the first check runs the maskable response and
// leaves the sample point at its last T; the second check takes the NMI
// that remains. The response adds two R increments (the INTA and the
// discarded fetch), the interrupted instruction's own fetch excluded.
static int check_nmi_host_second(const char* name, enum nmiend_shape shape, long at) {
  z80 z;
  init_nmiend_cpu(&z);
  const uint16_t handler = nmiend_setup(&z, shape);
  z.int_check_by_host = 1;
  nmiend_raise_offset = at;
  z80_gen_int(&z);
  z80_step(&z); // the NOP only; the host checks
  const unsigned long r_after_step = z.r;
  z80_check_interrupt(&z);
  int r = 0;
  if (!nmiend_response_start_set ||
      (long)z.int_sample_point != (long)nmiend_response_start_tstate + nmiend_last_t(shape)) {
    printf("*** ERROR %s: sample point %lu after the response (expected %lu)\n",
        name, z.int_sample_point, nmiend_response_start_tstate + (unsigned long)nmiend_last_t(shape));
    r = 1;
  }
  z80_check_interrupt(&z);
  if (at >= 0 && !nmiend_raised) {
    printf("*** ERROR %s: the edge was never raised\n", name);
    r = 1;
  }
  r += nmiend_expect_taken(name, &z, handler);
  if (z.r != r_after_step + 2) {
    printf("*** ERROR %s: r %02X after both checks (expected %02X)\n", name,
        (unsigned)(z.r & 0xff), (unsigned)((r_after_step + 2) & 0xff));
    r = 1;
  }
  return r;
}

// Control: no edge inside the response, the plain maskable acknowledge.
static int check_nmi_none_in_response(const char* name, enum nmiend_shape shape) {
  z80 z;
  init_nmiend_cpu(&z);
  const uint16_t handler = nmiend_setup(&z, shape);
  z80_gen_int(&z);
  z80_step(&z);
  if (z.pc != handler || pushed_return(&z) != 0x0001 || z.sp != 0xEFFE ||
      z.iff1 || z.iff2 || z.nmi_pending || z.int_pending) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X iff %d%d nmi %d int %d"
           " (expected %04X 0001 EFFE 0 0 0 0)\n", name, z.pc,
        pushed_return(&z), z.sp, z.iff1, z.iff2, z.nmi_pending, z.int_pending,
        handler);
    return 1;
  }
  return 0;
}

// Boundary, CALL shape, host-driven: an edge before the sample rise is
// taken by the second check at once (pushed is the CALL target): the
// first half raises it at offset 16, the second push's first T (trace
// T 17). An edge inside the last T is raised after that check, so one
// handler instruction runs first and the pushed address is one past it.
static int check_nmi_boundary_call(void) {
  const char* name = "nmi before the call sample";
  int r = check_nmi_host_second(name, NMIEND_MODE0_CALL, 16);
  {
    z80 z;
    init_nmiend_cpu(&z);
    nmiend_setup(&z, NMIEND_MODE0_CALL);
    memory[0x1234] = 0x00; // the handler instruction is a NOP here
    z.int_check_by_host = 1;
    z80_gen_int(&z);
    z80_step(&z);
    z80_check_interrupt(&z); // the CALL response; sample point at its last T
    z80_check_interrupt(&z); // nothing pending: no second entry yet
    if (z.pc != 0x1234 || z.sp != 0xEFFE || z.nmi_pending) {
      printf("*** ERROR %s: after the second check pc %04X sp %04X nmi %d"
             " (expected 1234 EFFE 0)\n", "nmi inside the call last T",
          z.pc, z.sp, z.nmi_pending);
      return 1;
    }
    z80_gen_nmi(&z); // the fall is in before the handler's first
                     // instruction runs
    z80_step(&z); // one handler NOP runs: pc 1235
    z80_check_interrupt(&z);
    if (z.pc != 0x0066 || pushed_return(&z) != 0x1235 || z.sp != 0xEFFC) {
      printf("*** ERROR %s: pc %04X pushed %04X sp %04X"
             " (expected 0066 1235 EFFC)\n", "nmi inside the call last T",
          z.pc, pushed_return(&z), z.sp);
      return 1;
    }
  }
  return r;
}

// EI handed over in mode 0 sets the hold-off, so only NMI may follow:
// the edge raised in the INTA cycle is still taken at the response's
// end. NMI leaves IFF2 as EI set it.
static int check_nmi_after_ei_handed(void) {
  const char* name = "nmi after ei handed over";
  z80 z;
  init_nmiend_cpu(&z);
  z.interrupt_mode = 0;
  stage_ack_byte(0xFB); // ei on the bus
  nmiend_raise_offset = 0;
  z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (!nmiend_raised) {
    printf("*** ERROR %s: the edge was never raised\n", name);
    r = 1;
  }
  // The handed-over EI pushes nothing; the NMI's push alone drops SP.
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0001 || z.sp != 0xEFFE ||
      z.iff1 || !z.iff2 || z.nmi_pending) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X iff %d%d nmi %d"
           " (expected 0066 0001 EFFE 0 1 0)\n", name, z.pc,
        pushed_return(&z), z.sp, z.iff1, z.iff2, z.nmi_pending);
    r = 1;
  }
  return r;
}

// A prefix byte handed over in mode 0 is not the end of the response:
// no sample move and no NMI test there. The edge is taken at the
// follow-on instruction's own end.
static int check_nmi_not_at_prefix(void) {
  const char* name = "nmi not at a handed-over prefix";
  z80 z;
  init_nmiend_cpu(&z);
  z.interrupt_mode = 0;
  z.int_check_by_host = 1;
  stage_ack_byte(0xDD);
  ack_follow_byte = 0x00; // the follow-on opcode after the prefix: NOP
  nmiend_raise_offset = 0;
  z80_gen_int(&z);
  z80_step(&z); // the NOP at 0000
  const unsigned long sample_before = z.int_sample_point;
  z80_check_interrupt(&z); // DD handed over
  int r = 0;
  if (z.pc != 0x0001 || z.sp != 0xF000 || z.pending_prefix != Z80_PREFIX_DD ||
      !z.nmi_pending || z.int_sample_point != sample_before) {
    printf("*** ERROR %s: pc %04X sp %04X prefix %d nmi %d sample %lu"
           " (expected 0001 F000 DD 1 %lu)\n", name, z.pc, z.sp,
        z.pending_prefix, z.nmi_pending, z.int_sample_point, sample_before);
    r = 1;
  }
  z80_step(&z); // the follow-on byte at the frozen PC runs (DD 00)
  z80_check_interrupt(&z);
  // Neither the handed-over prefix nor the follow-on NOP pushes; the
  // NMI's push alone drops SP.
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0001 || z.sp != 0xEFFE ||
      z.nmi_pending) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X nmi %d"
        " (expected 0066 0001 EFFE 0)\n", name, z.pc, pushed_return(&z),
        z.sp, z.nmi_pending);
    r = 1;
  }
  return r;
}

// HALT ended by INT, edge raised in the INTA: the pin rises once, at
// the first sample point (the end of the halt-state cycle: fetch T
// 4..7, sample 7, edge 15). The NMI then pushes the handler address.
static int check_nmi_halt_ended(const char* name, int mode0_rst) {
  z80 z;
  init_nmiend_cpu(&z);
  z.halt_line = record_halt_line;
  halt_line_cpu = &z;
  halt_line_calls = 0;
  z80_set_timing(&z, &z80_timing_cpc);
  memory[0x0000] = 0x76; // halt
  z80_step(&z); // the fall
  z.interrupt_mode = mode0_rst ? 0 : 1;
  z.iff1 = 1;
  z.iff2 = 1;
  stage_ack_byte(0xFF);
  nmiend_raise_offset = 0;
  z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (halt_line_calls != 2 || !halt_line_levels[0] || halt_line_levels[1] ||
      halt_line_samples[1] != 7 || halt_line_edges[1] != 15) {
    printf("*** ERROR %s: %d halt calls, sample %lu edge %lu"
           " (expected 2 calls, sample 7, edge 15)\n", name, halt_line_calls,
        halt_line_calls > 1 ? halt_line_samples[1] : 0,
        halt_line_calls > 1 ? halt_line_edges[1] : 0);
    r = 1;
  }
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0038 || z.sp != 0xEFFC ||
      z.halted) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X halted %d"
           " (expected 0066 0038 EFFC 0)\n", name, z.pc, pushed_return(&z),
        z.sp, z.halted);
    r = 1;
  }
  return r;
}

// HALT handed over in mode 0 with the edge in the INTA: the pin falls
// inside the acknowledge, then rises at the new sample point (the
// acknowledge's last T: INTA T 4..9, sample 9, edge 19; the fall lands
// on the same edge). The pushed PC is the frozen one, unchanged.
static int check_nmi_halt_handed(void) {
  const char* name = "nmi with halt handed over";
  z80 z;
  init_nmiend_cpu(&z);
  z.halt_line = record_halt_line;
  halt_line_cpu = &z;
  halt_line_calls = 0;
  z.interrupt_mode = 0;
  z.iff1 = 1;
  z.iff2 = 1;
  stage_ack_byte(0x76); // halt on the bus
  nmiend_raise_offset = 0;
  z80_gen_int(&z);
  z80_step(&z);
  int r = 0;
  if (halt_line_calls != 2 || !halt_line_levels[0] || halt_line_levels[1] ||
      halt_line_samples[1] != 9 || halt_line_edges[1] != 19 ||
      halt_line_edges[0] != halt_line_edges[1]) {
    printf("*** ERROR %s: %d halt calls, sample %lu edges %lu %lu"
           " (expected 2 calls, sample 9, edges 19 19)\n", name,
        halt_line_calls,
        halt_line_calls > 1 ? halt_line_samples[1] : 0,
        halt_line_calls > 0 ? halt_line_edges[0] : 0,
        halt_line_calls > 1 ? halt_line_edges[1] : 0);
    r = 1;
  }
  // The handed-over HALT pushes nothing; the NMI's push alone drops SP.
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0001 || z.sp != 0xEFFE ||
      z.halted) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X halted %d"
           " (expected 0066 0001 EFFE 0)\n", name, z.pc, pushed_return(&z),
        z.sp, z.halted);
    r = 1;
  }
  return r;
}

// An edge raised in either push of an NMI response is lost: one entry.
static int check_nmi_edge_in_nmi_response(const char* name, int on_write) {
  z80 z;
  init_nmiend_cpu(&z);
  nmiend_raise_on_write = on_write;
  z80_gen_nmi(&z);
  z80_step(&z); // NOP at 0000, then the NMI response
  int r = 0;
  if (!nmiend_raised) {
    printf("*** ERROR %s: the edge was never raised\n", name);
    r = 1;
  }
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0001 || z.sp != 0xEFFE ||
      z.nmi_pending) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X nmi %d"
           " (expected 0066 0001 EFFE 0)\n", name, z.pc, pushed_return(&z),
        z.sp, z.nmi_pending);
    r = 1;
  }
  return r;
}

// An edge raised in the handler's first fetch counts again: the second
// entry follows that instruction, pushing the address after it.
static int check_nmi_at_handler_fetch(void) {
  const char* name = "nmi at the handler fetch";
  z80 z;
  init_nmiend_cpu(&z);
  z80_gen_nmi(&z);
  z80_step(&z); // NOP at 0000; NMI taken, pc 0066
  nmiend_raise_on_handler_fetch = 1;
  z80_step(&z); // the NOP at 0066 runs; the edge is taken at its end
  if (z.pc != 0x0066 || pushed_return(&z) != 0x0067 || z.sp != 0xEFFC ||
      z.nmi_pending) {
    printf("*** ERROR %s: pc %04X pushed %04X sp %04X nmi %d"
           " (expected 0066 0067 EFFC 0)\n", name, z.pc, pushed_return(&z),
        z.sp, z.nmi_pending);
    return 1;
  }
  return 0;
}

// Combined lengths on the sampled-slots source, CPC timing, mask 0xD:
// the interrupted instruction's span plus the combined response span
// (9/8 us mode 1, 11/10 mode 2, 10/9 CALL after NOP / INC BC).
static int check_ack_nmi_span(const char* name, enum nmiend_shape shape, uint8_t op,
    unsigned long exp_cyc) {
  z80 z;
  init_nmiend_cpu(&z);
  z80_set_timing(&z, &z80_timing_cpc);
  z80_set_cyc_source(&z, Z80_CYC_FROM_WAIT_SLOTS);
  z.periodic_wait_mask = 0xD;
  const uint16_t handler = nmiend_setup(&z, shape);
  memory[0x0000] = op;
  nmiend_raise_offset = 0;
  z80_gen_int(&z);
  z80_step(&z);
  if (z.cyc != exp_cyc || z.pc != 0x0066 || pushed_return(&z) != handler) {
    printf("*** ERROR %s: cyc %lu pc %04X pushed %04X (expected %lu 0066 %04X)\n",
        name, z.cyc, z.pc, pushed_return(&z), exp_cyc, handler);
    return 1;
  }
  return 0;
}

static int run_nmiend_test(void) {
  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }
  static const long offsets_mode1[] = {0, 7, 10};
  static const long offsets_mode2[] = {0, 7, 10, 13, 16};
  static const long offsets_call[] = {0, 6, 9, 13, 16};
  static const char* shape_names[] = {"mode1", "mode0 rst", "mode2",
      "mode0 call"};
  int r = 0;
  for (int i = 0; i < 4; i++) {
    const enum nmiend_shape shape = (enum nmiend_shape)i;
    const long* offsets = shape == NMIEND_MODE2 ? offsets_mode2
        : shape == NMIEND_MODE0_CALL ? offsets_call : offsets_mode1;
    const int count = (shape == NMIEND_MODE2 || shape == NMIEND_MODE0_CALL) ? 5 : 3;
    char name[64];
    for (int j = 0; j < count; j++) {
      snprintf(name, sizeof name, "%s raise at %ld", shape_names[i],
          offsets[j]);
      r += check_nmi_at_response_end(name, shape, offsets[j]);
      snprintf(name, sizeof name, "%s host raise at %ld", shape_names[i],
          offsets[j]);
      r += check_nmi_host_second(name, shape, offsets[j]);
    }
    snprintf(name, sizeof name, "%s no edge", shape_names[i]);
    r += check_nmi_none_in_response(name, shape);
  }
  r += check_nmi_boundary_call();
  r += check_nmi_after_ei_handed();
  r += check_nmi_not_at_prefix();
  r += check_nmi_halt_ended("halt ended mode1", 0);
  r += check_nmi_halt_ended("halt ended mode0 rst", 1);
  r += check_nmi_halt_handed();
  r += check_nmi_edge_in_nmi_response("nmi edge in first push", 1);
  r += check_nmi_edge_in_nmi_response("nmi edge in second push", 2);
  r += check_nmi_at_handler_fetch();
  r += check_ack_nmi_span("span mode1 nop", NMIEND_MODE1, 0x00, 10);
  r += check_ack_nmi_span("span mode1 incbc", NMIEND_MODE1, 0x03, 10);
  r += check_ack_nmi_span("span mode2 nop", NMIEND_MODE2, 0x00, 12);
  r += check_ack_nmi_span("span mode2 incbc", NMIEND_MODE2, 0x03, 12);
  r += check_ack_nmi_span("span call nop", NMIEND_MODE0_CALL, 0x00, 11);
  r += check_ack_nmi_span("span call incbc", NMIEND_MODE0_CALL, 0x03, 11);
  printf("*** nmi at response end test: %s\n", r == 0 ? "OK" : "FAILED");
  free(memory);
  return r != 0;
}

// MARK: test runner
static int run_test(
    z80* const z, const char* filename, unsigned long cyc_expected) {
  z80_init(z);
  z->memory_read = rb;
  z->memory_write = wb;
  z->io_request = io_request_test;
  io_cpu = z;
  memset(memory, 0, MEMORY_SIZE);

  if (load_file(filename, 0x100) != 0) {
    return 1;
  }
  printf("*** TEST: %s\n", filename);

  z->pc = 0x100;

  // inject "out 1,a" at 0x0000 (signal to stop the test)
  memory[0x0000] = 0xD3;
  memory[0x0001] = 0x00;

  // inject "in a,0" at 0x0005 (signal to output some characters)
  memory[0x0005] = 0xDB;
  memory[0x0006] = 0x00;
  memory[0x0007] = 0xC9;

  long nb_instructions = 0;

  test_finished = 0;
  while (!test_finished) {
    nb_instructions += 1;

    // warning: the following line will output dozens of GB of data.
    // z80_debug_output(z);

    z80_step(z);
  }

  long long diff = cyc_expected - z->cyc;
  printf("\n*** %lu instructions executed on %lu cycles"
         " (expected=%lu, diff=%lld)\n\n",
      nb_instructions, z->cyc, cyc_expected, diff);

  return cyc_expected != z->cyc;
}

int main(int argc, char** argv) {
  if (argc > 1 && strcmp(argv[1], "outiport") == 0) {
    return run_outi_port_test();
  }
  if (argc > 1 && strcmp(argv[1], "inimemptr") == 0) {
    return run_ini_memptr_test();
  }
  if (argc > 1 && strcmp(argv[1], "memptr") == 0) {
    return run_memptr_test();
  }
  if (argc > 1 && strcmp(argv[1], "blockxy") == 0) {
    return run_blockxy_test();
  }
  if (argc > 1 && strcmp(argv[1], "ioflags") == 0) {
    return run_ioflags_test();
  }
  if (argc > 1 && strcmp(argv[1], "eidelay") == 0) {
    return run_ei_delay_test();
  }
  if (argc > 1 && strcmp(argv[1], "retiiff") == 0) {
    return run_reti_iff_test();
  }
  if (argc > 1 && strcmp(argv[1], "strayr") == 0) {
    return run_stray_r_test();
  }
  if (argc > 1 && strcmp(argv[1], "chainlong") == 0) {
    return run_chain_long_test();
  }
  if (argc > 1 && strcmp(argv[1], "chainim0") == 0) {
    return run_chain_im0_test();
  }
  if (argc > 1 && strcmp(argv[1], "prefixstep") == 0) {
    return run_prefix_step_test();
  }
  if (argc > 1 && strcmp(argv[1], "qlatch") == 0) {
    return run_qlatch_test();
  }
  if (argc > 1 && strcmp(argv[1], "ldairbug") == 0) {
    return run_ld_a_ir_bug_test();
  }
  if (argc > 1 && strcmp(argv[1], "pushorder") == 0) {
    return run_push_order_test();
  }
  if (argc > 1 && strcmp(argv[1], "im2order") == 0) {
    return run_im2order_test();
  }
  if (argc > 1 && strcmp(argv[1], "im2latch") == 0) {
    return run_im2latch_test();
  }
  if (argc > 1 && strcmp(argv[1], "hostcheck") == 0) {
    return run_hostcheck_test();
  }
  if (argc > 1 && strcmp(argv[1], "hostequiv") == 0) {
    return run_hostequiv_test();
  }
  if (argc > 1 && strcmp(argv[1], "cycsource") == 0) {
    return run_cyc_source_test();
  }
  if (argc > 1 && strcmp(argv[1], "waitcharge") == 0) {
    return run_wait_charge_test();
  }
  if (argc > 1 && strcmp(argv[1], "strobe") == 0) {
    return run_strobe_test();
  }
  if (argc > 1 && strcmp(argv[1], "ackcyc") == 0) {
    return run_ackcyc_test();
  }
  if (argc > 1 && strcmp(argv[1], "haltfetch") == 0) {
    return run_haltfetch_test();
  }
  if (argc > 1 && strcmp(argv[1], "refresh") == 0) {
    return run_refresh_test();
  }
  if (argc > 1 && strcmp(argv[1], "haltline") == 0) {
    return run_haltline_test();
  }
  if (argc > 1 && strcmp(argv[1], "nmiend") == 0) {
    return run_nmiend_test();
  }

  memory = malloc(MEMORY_SIZE);
  if (memory == NULL) {
    return 1;
  }

  z80 cpu;

  // the following cycle counts have been retrieved from z80emu
  // (https://github.com/anotherlin/z80emu) for those exact roms
  //
  // An optional argv[1] runs just one of the three (they're independent,
  // so a test runner can schedule them as separate parallel processes);
  // with no argument, all three run sequentially as upstream's ./z80_tests did.
  const char* which = argc > 1 ? argv[1] : NULL;
  int r = 0;
  if (which && strcmp(which, "prelim") != 0 && strcmp(which, "zexdoc") != 0 &&
      strcmp(which, "zexall") != 0) {
    // Every named suite returns above; down here only the three rom
    // exercisers are valid, so an unknown name must fail loudly instead
    // of running nothing and exiting 0.
    fprintf(stderr, "unknown suite: %s (expected prelim, zexdoc or zexall)\n", which);
    free(memory);
    return 1;
  }
  if (!which || strcmp(which, "prelim") == 0)
    r += run_test(&cpu, "roms/prelim.com", 8721LU);
  if (!which || strcmp(which, "zexdoc") == 0)
    r += run_test(&cpu, "roms/zexdoc.cim", 46734978649LU);
  if (!which || strcmp(which, "zexall") == 0)
    r += run_test(&cpu, "roms/zexall.cim", 46734978649LU);

  free(memory);
  if (!which) {
    r += run_outi_port_test();
    r += run_ini_memptr_test();
    r += run_memptr_test();
    r += run_blockxy_test();
    r += run_ioflags_test();
    r += run_ei_delay_test();
    r += run_reti_iff_test();
    r += run_stray_r_test();
    r += run_chain_long_test();
    r += run_chain_im0_test();
    r += run_prefix_step_test();
    r += run_qlatch_test();
    r += run_ld_a_ir_bug_test();
    r += run_haltfetch_test();
    r += run_haltline_test();
    r += run_nmiend_test();
    r += run_refresh_test();
    r += run_cyc_source_test();
    r += run_wait_charge_test();
  }
  return r != 0;
}
