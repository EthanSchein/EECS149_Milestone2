# Host unit tests (no Crazyflie, no cross compiler).
#   make -C test             build and run everything
#   make -C test core-check  verify the vendored core against its checksums
#   make -C test clean
#
# Five test programs, then the Python tools' self-tests on their output:
#   test_inspection  the simulation's own unit tests of the InspectionDrone
#                    core (plus the A9 threshold change, README section 2),
#                    against the copy in ../src/inspection
#   test_ahover      the platform's pure modules (gesture, preflight, envelope
#                    monitor, failsafe, ring log, protocol, platform contracts)
#   test_hal         the hardware adapter, and whole flights: the real core
#                    driven through the adapter by a small kinematic model
#   test_flight      the flight task's state machine and the command link,
#                    the real files on stubbed firmware: the Bluetooth start,
#                    its refusals, missions in a row, emergency stop, the
#                    estimator reset and its convergence
#   test_kalman      the convergence criterion on the firmware's real Kalman
#                    filter (needs the CMSIS submodule, else skipped:
#                    git submodule update --init vendor/CMSIS)

CC ?= cc
CFLAGS = -std=gnu11 -Wall -Wextra -Wdouble-promotion -Werror -O1 -g -I../src
# The flags the simulation builds the core with (Makefile_reallife).
CORE_CFLAGS = -std=c99 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -O2

CORE_DIR = ../src/inspection
CORE_SRCS = $(CORE_DIR)/ranger_reallife.c $(CORE_DIR)/margin_estimator_reallife.c \
            $(CORE_DIR)/channel_governor_reallife.c $(CORE_DIR)/actuation_reallife.c \
            $(CORE_DIR)/monitors_reallife.c $(CORE_DIR)/inspection_drone_reallife.c
PURE_SRCS = ../src/ahover_safety.c ../src/ahover_trigger.c ../src/ahover_ringlog.c \
            ../src/ahover_proto.c ../src/ahover_rangestats.c ../src/ahover_hal.c \
            ../src/ahover_contracts.c ../src/ahover_start.c
HEADERS = $(wildcard ../src/*.h) $(wildcard $(CORE_DIR)/*.h)

PYTHON ?= python3
FW = ../../..

.PHONY: run core-check vars-check kalman tools clean
run: core-check vars-check build/test_inspection build/test_ahover build/test_hal build/test_flight build/test_flight_options
	./build/test_inspection
	./build/test_ahover
	./build/test_hal
	./build/test_flight
	./build/test_flight_options
	@$(MAKE) --no-print-directory kalman
	@$(MAKE) --no-print-directory tools

# The Mac-side tools against what the C code just wrote: protocol packets, a
# log image, and the logs of five model flights.
tools:
	$(PYTHON) ../tools/ahover_ble.py selftest --sample-dir build > build/ble_selftest.txt; st=$$?; head -1 build/ble_selftest.txt; exit $$st
	$(PYTHON) ../tools/ahover_download_log.py --from-file build/sample_log.raw --csv build/sample_log.csv > build/download_log.txt; st=$$?; tail -1 build/download_log.txt; exit $$st
	$(PYTHON) ../tools/insp_check_flight.py --selftest --sample-dir build
	$(PYTHON) ../tools/insp_plot_flight.py --selftest --sample-dir build
	$(PYTHON) ../tools/insp_sensor_accuracy.py --selftest --sample-dir build
	$(PYTHON) ../tools/ahover_usb.py selftest
	$(PYTHON) ../tools/wind_envelope.py --vbat 2.95 > build/wind_envelope.txt; st=$$?; head -1 build/wind_envelope.txt; exit $$st
	$(PYTHON) ../tools/ahover_download_log.py --from-file build/sample_flight_pass.raw --csv build/sample_flight_pass.csv > /dev/null
	$(PYTHON) ../tools/insp_wind_forces.py build/sample_flight_pass.csv > build/wind_forces.txt; st=$$?; head -1 build/wind_forces.txt; exit $$st

# The core must be the vendored code exactly: the simulation's, plus the
# changes listed in README section 2 (to be made in the simulation as well).
core-check:
	@cd $(CORE_DIR) && shasum -a 256 -c --quiet CORE.sha256 && echo "core: identical to the vendored sources (CORE.sha256)"
	@cd inspection && shasum -a 256 -c --quiet TEST.sha256

# Every log variable and parameter the app looks up by name must be declared by
# the firmware (the stubs accept any name). The firmware build checks the image.
vars-check:
	$(PYTHON) ../tools/check_vars.py --source $(FW)

build/test_inspection: inspection/test_inspection_reallife.c $(CORE_SRCS) $(HEADERS) | build
	$(CC) $(CORE_CFLAGS) -I$(CORE_DIR) -o $@ inspection/test_inspection_reallife.c $(CORE_SRCS) -lm

build/test_ahover: test_ahover.c $(PURE_SRCS) $(CORE_SRCS) $(HEADERS) | build
	$(CC) $(CFLAGS) -o $@ test_ahover.c $(PURE_SRCS) $(CORE_SRCS) -lm

build/test_hal: test_hal.c $(PURE_SRCS) $(CORE_SRCS) $(HEADERS) | build
	$(CC) $(CFLAGS) -o $@ test_hal.c $(PURE_SRCS) $(CORE_SRCS) -lm

# The flight task and the command link themselves (ahover_flight.c and
# ahover_link.c, compiled into the test), against host stubs of the firmware
# (stubs/) and a model drone and supervisor; as a flight image. The firmware's
# own warning set: -Wextra is not used for these files in the firmware either,
# and clang's tautological-compare (on `USB_CHECK_MASK && ...`, a constant by
# design) is not a warning arm-gcc gives.
FLIGHT_CFLAGS = -std=gnu11 -Wall -Wdouble-promotion -Werror -O1 -g -Istubs -I../src -DAHOVER_FLIGHT_BUILD=1 \
                -Wno-tautological-constant-compare
FLIGHT_GLUE = ../src/ahover_flight.c ../src/ahover_link.c ../src/ahover_datalog.c ../src/ahover_watchdog.c
build/test_flight: test_flight.c $(FLIGHT_GLUE) $(PURE_SRCS) $(CORE_SRCS) $(HEADERS) $(wildcard stubs/*.h) | build
	$(CC) $(FLIGHT_CFLAGS) -o $@ test_flight.c ../src/ahover_datalog.c ../src/ahover_watchdog.c $(PURE_SRCS) $(CORE_SRCS) -lm

# The image built with INSP_NO_BATTERY=1 INSP_FLOW_FROM=0.25 INSP_FLOW_LOW_STEPS=5.
build/test_flight_options: build/test_flight
	$(CC) $(FLIGHT_CFLAGS) -DAHOVER_BATTERY_CHECKS=0 -DAHOVER_CFG_FLOW_FROM_M=0.25 -DAHOVER_FLOW_LOW_STEPS=5 -o $@ test_flight.c ../src/ahover_datalog.c ../src/ahover_watchdog.c $(PURE_SRCS) $(CORE_SRCS) -lm

# The filter's own sources, with the firmware's headers. -w: they are not ours.
DSP = $(FW)/vendor/CMSIS/CMSIS/DSP
KF_SRCS = $(addprefix $(FW)/src/modules/src/kalman_core/,kalman_core.c mm_flow.c mm_tof.c) \
          $(addprefix $(DSP)/Source/,CommonTables/arm_common_tables.c FastMathFunctions/arm_cos_f32.c \
          FastMathFunctions/arm_sin_f32.c MatrixFunctions/arm_mat_mult_f32.c MatrixFunctions/arm_mat_trans_f32.c \
          MatrixFunctions/arm_mat_scale_f32.c)
KF_CFLAGS = -std=gnu11 -O2 -w -DUNIT_TEST_MODE -DCONFIG_PLATFORM_CF2 -Istubs/kalman -I$(FW)/vendor/CMSIS/CMSIS/Core/Include \
            -I$(DSP)/Include $(addprefix -I$(FW)/src/,hal/interface utils/interface utils/interface/lighthouse \
            modules/interface modules/interface/kalman_core config drivers/interface platform/interface)

ifeq ($(wildcard $(DSP)/Include/arm_math.h),)
kalman:
	@echo "test_kalman SKIPPED: no CMSIS (git submodule update --init vendor/CMSIS)"
else
kalman: build/test_kalman
	./build/test_kalman
endif

build/test_kalman: test_kalman.c ../src/ahover_safety.c $(KF_SRCS) $(HEADERS) | build
	$(CC) $(KF_CFLAGS) -o $@ test_kalman.c ../src/ahover_safety.c $(KF_SRCS) -lm

build:
	mkdir -p build

clean:
	rm -rf build
