# Autonomous hover app (EECS 149, milestone 1) - out-of-tree Crazyflie app.
#
# The firmware uses Kbuild. This Makefile only selects the build mode and then
# hands over to the firmware's out-of-tree helper (tools/make/oot.mk), which
# builds the *whole* firmware plus this app into ./build.
#
#   make                      -> BENCH image  (motors can never be commanded)
#   make AHOVER_FLIGHT=1      -> FLIGHT image (can arm and fly)
#
# Optional compile-time defaults (runtime params in group "ahover" can still
# change them before a flight):
#   AHOVER_HEIGHT=1.0  AHOVER_HOVER_S=10  AHOVER_UP_MPS=0.25
#   AHOVER_DOWN_MPS=0.2  AHOVER_SAMPLE_HZ=10
# Onboard log size in 44-byte records (see src/ahover_config.h):
#   AHOVER_LOG_CCM=180  AHOVER_LOG_RAM=120
#
# After a successful build the image is copied to cf2_ahover_bench.bin or
# cf2_ahover_flight.bin so the file name always says which mode it is.

CRAZYFLIE_BASE := ../..

# app-config is merged into build/.config on every build (see oot.mk).
OOT_CONFIG := $(PWD)/app-config

AHOVER_FLIGHT ?= 0
ifeq ($(AHOVER_FLIGHT),1)
AHOVER_MODE := flight
else
AHOVER_MODE := bench
endif

# Variables are read by src/Kbuild inside the firmware's sub-make.
export AHOVER_FLIGHT AHOVER_HEIGHT AHOVER_HOVER_S AHOVER_UP_MPS AHOVER_DOWN_MPS AHOVER_SAMPLE_HZ AHOVER_LOG_CCM AHOVER_LOG_RAM

$(info [ahover] Building $(AHOVER_MODE) image)

.DEFAULT_GOAL := ahover

include $(CRAZYFLIE_BASE)/tools/make/oot.mk

.PHONY: ahover
ahover: all
	@cp build/cf2.bin cf2_ahover_$(AHOVER_MODE).bin
	@echo "[ahover] $(AHOVER_MODE) image: $(CURDIR)/cf2_ahover_$(AHOVER_MODE).bin"
