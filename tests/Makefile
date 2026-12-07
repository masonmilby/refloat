# forks/refloat/tests/Makefile — host-gcc harness for the pure AGR cores
CC ?= gcc
CFLAGS := -Wall -Wextra -Werror -std=c11 -D_GNU_SOURCE -g -include stddef.h -I./host_compat -I../src
CORE_SRC :=
CORE_SRC += ../src/agr_chord.c
CORE_SRC += ../src/agr_pitch_ring.c
CORE_SRC += ../src/agr_control.c
CORE_SRC += ../src/agr_cal_core.c
CORE_SRC += ../src/agr.c
CORE_SRC += ../src/conf/buffer.c
CORE_SRC += host_compat/host_stubs.c
TESTS := $(patsubst %.c,%,$(wildcard test_*.c))

all: $(TESTS)

%: %.c $(CORE_SRC) $(wildcard ../src/*.h ../src/conf/*.h host_compat/*.h) t.h
	$(CC) $(CFLAGS) -o $@ $< $(CORE_SRC) -lm

run: all
	@fail=0; for t in $(TESTS); do echo "== $$t"; ./$$t || fail=1; done; exit $$fail

clean:
	rm -f $(TESTS)
	@for f in test_*; do \
	    if [ -x "$$f" ] && [ ! -e "$$f.c" ]; then rm -f "$$f"; fi; \
	done

.PHONY: all run clean
