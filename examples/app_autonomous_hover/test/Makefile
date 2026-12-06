# Host unit tests (no Crazyflie, no cross compiler).
#   make -C test             build and run everything
#   make -C test core-check  verify the vendored core against its checksums
#   make -C test clean
#
# Three test programs, then the Python tools' self-tests on their output:
#   test_inspection  the simulation's own unit tests of the InspectionDrone
#                    core, unchanged, against the copy in ../src/inspection
#   test_ahover      the platform's pure modules (gesture, preflight, envelope
#                    monitor, failsafe, ring log, protocol)
#   test_hal         the hardware adapter, and whole flights: the real core
#                    driven through the adapter by a small kinematic model

CC ?= cc
CFLAGS = -std=gnu11 -Wall -Wextra -Wdouble-promotion -Werror -O1 -g -I../src
# The flags the simulation builds the core with (Makefile_reallife).
CORE_CFLAGS = -std=c99 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -O2

CORE_DIR = ../src/inspection
CORE_SRCS = $(CORE_DIR)/ranger_reallife.c $(CORE_DIR)/margin_estimator_reallife.c \
            $(CORE_DIR)/channel_governor_reallife.c $(CORE_DIR)/actuation_reallife.c \
            $(CORE_DIR)/monitors_reallife.c $(CORE_DIR)/inspection_drone_reallife.c
PURE_SRCS = ../src/ahover_safety.c ../src/ahover_trigger.c ../src/ahover_ringlog.c \
            ../src/ahover_proto.c ../src/ahover_rangestats.c ../src/ahover_hal.c
HEADERS = $(wildcard ../src/*.h) $(wildcard $(CORE_DIR)/*.h)

PYTHON ?= python3

.PHONY: run core-check tools clean
run: core-check build/test_inspection build/test_ahover build/test_hal
	./build/test_inspection
	./build/test_ahover
	./build/test_hal
	@$(MAKE) --no-print-directory tools

# The Mac-side tools against what the C code just wrote: protocol packets, a
# log image, and the logs of three model flights.
tools:
	$(PYTHON) ../tools/ahover_ble.py selftest --sample-dir build | head -1
	$(PYTHON) ../tools/ahover_download_log.py --from-file build/sample_log.raw --csv build/sample_log.csv | tail -1
	$(PYTHON) ../tools/insp_check_flight.py --selftest --sample-dir build
	$(PYTHON) ../tools/insp_plot_flight.py --selftest --sample-dir build
	$(PYTHON) ../tools/ahover_usb.py selftest

# The core must be the code that passed in the simulation, byte for byte.
core-check:
	@cd $(CORE_DIR) && shasum -a 256 -c --quiet CORE.sha256 && echo "core: identical to the vendored simulation sources"
	@cd inspection && shasum -a 256 -c --quiet TEST.sha256

build/test_inspection: inspection/test_inspection_reallife.c $(CORE_SRCS) $(HEADERS) | build
	$(CC) $(CORE_CFLAGS) -I$(CORE_DIR) -o $@ inspection/test_inspection_reallife.c $(CORE_SRCS) -lm

build/test_ahover: test_ahover.c $(PURE_SRCS) $(CORE_SRCS) $(HEADERS) | build
	$(CC) $(CFLAGS) -o $@ test_ahover.c $(PURE_SRCS) $(CORE_SRCS) -lm

build/test_hal: test_hal.c $(PURE_SRCS) $(CORE_SRCS) $(HEADERS) | build
	$(CC) $(CFLAGS) -o $@ test_hal.c $(PURE_SRCS) $(CORE_SRCS) -lm

build:
	mkdir -p build

clean:
	rm -rf build
