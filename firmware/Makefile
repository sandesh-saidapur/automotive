# Rear brake-by-wire ECU firmware (host build).
#   make test    build and run the unit tests
#   make lib     shared library for the Python software-in-the-loop harness
#   make check   static analysis: cppcheck (with the MISRA C:2012 addon) and clang-tidy
#   make all     all of the above

CC      ?= gcc
BUILD   := build
SRC     := src/bbw_can.c src/bbw_ctrl.c
INC     := -Iinclude
WARN    := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion \
           -Wshadow -Wdouble-promotion -Wfloat-equal -Wcast-qual -Wstrict-prototypes \
           -Wmissing-prototypes -Wundef -Wswitch-default -Wswitch-enum
CFLAGS  ?= -O2
CFLAGS  += $(WARN) $(INC)

.PHONY: all test lib check clean

all: test lib check

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_bbw: $(SRC) tests/test_bbw.c tests/minitest.h include/*.h | $(BUILD)
	$(CC) $(CFLAGS) -Wno-float-equal -Wno-missing-prototypes $(SRC) tests/test_bbw.c -lm -o $@

test: $(BUILD)/test_bbw
	./$(BUILD)/test_bbw

lib: $(BUILD)/libbbw.so

$(BUILD)/libbbw.so: $(SRC) tests/host_shim.c include/*.h | $(BUILD)
	$(CC) $(CFLAGS) -fPIC -shared $(SRC) tests/host_shim.c -o $@

check:
	cppcheck --std=c99 --enable=warning,style,performance,portability --error-exitcode=1 \
	    --inline-suppr --addon=misra --suppress=missingIncludeSystem \
	    --suppressions-list=misra_deviations.txt $(INC) src/
	clang-tidy $(SRC) --quiet --warnings-as-errors='*' \
	    --checks='-*,bugprone-*,cert-*,clang-analyzer-*,-bugprone-easily-swappable-parameters' \
	    -- $(INC) -std=c99

clean:
	rm -rf $(BUILD)
