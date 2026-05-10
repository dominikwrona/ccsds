CC      := gcc
CFLAGS  := -Wall -Wextra -O2 -MMD -MP
# -MMD -MP: auto-generate .d dependency files so that changes to ccsds.h
# trigger a recompile of every object that includes it.

# Per-binary link libraries
TG_LIBS  := -lm
GS_LIBS  := -lncurses -lpthread -lm

BINS := telemetry_generator ground_station test_ccsds
OBJS := ccsds.o telemetry_generator.o ground_station.o test_ccsds.o
DEPS := $(OBJS:.o=.d)

# ── Targets ──────────────────────────────────────────────────────────────────

.PHONY: all spacecraft ground test clean help

all: telemetry_generator ground_station test_ccsds   ## build everything

spacecraft: telemetry_generator                       ## spacecraft process only
ground:     ground_station                            ## ground station only

telemetry_generator: telemetry_generator.o ccsds.o
	$(CC) $(CFLAGS) -o $@ $^ $(TG_LIBS)

ground_station: ground_station.o ccsds.o
	$(CC) $(CFLAGS) -o $@ $^ $(GS_LIBS)

test_ccsds: test_ccsds.o ccsds.o
	$(CC) $(CFLAGS) -o $@ $^

test: test_ccsds                                      ## build and run unit tests
	./test_ccsds

# ── Generic rules ─────────────────────────────────────────────────────────────

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

# ── Housekeeping ──────────────────────────────────────────────────────────────

clean:                                                ## remove all build artefacts
	rm -f $(BINS) $(OBJS) $(DEPS)

help:                                                 ## show this message
	@grep -hE '^[a-zA-Z_-]+:.*##' $(MAKEFILE_LIST) \
	  | awk 'BEGIN {FS = ":.*##"}; {printf "  %-20s %s\n", $$1, $$2}'

# Pull in auto-generated header dependencies (silently ignored on first build).
-include $(DEPS)
