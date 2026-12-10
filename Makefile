bin = z80_tests
src = $(filter-out z80_tstate_test.c z80_buscycle_test.c, $(wildcard *.c))
obj = $(src:.c=.o)
CFLAGS = -g -Wall -Wextra -O2 -std=c99 -pedantic
LDFLAGS =

.PHONY: all clean tstate_test buscycle_test

all: $(bin)

$(bin): $(obj)
	$(CC) -o $@ $^ $(LDFLAGS)

# Bus-cycle timing test: kept out of src (it has its own main and needs
# the new T counter interface), built on demand only.
tstate_test: z80_tstate_test.o z80.o z80_timing_generic.o z80_timing_cpc.o
	$(CC) -o $@ $^ $(LDFLAGS)

# Bus-cycle ledger: the Z0 baseline of every bus cycle the core issues,
# kept out of src like the T-state test (own main, own expectations).
buscycle_test: z80_buscycle_test.o z80.o z80_timing_generic.o z80_timing_cpc.o
	$(CC) -o $@ $^ $(LDFLAGS)

clean:
	-rm $(bin) tstate_test buscycle_test $(obj) z80_tstate_test.o z80_buscycle_test.o
