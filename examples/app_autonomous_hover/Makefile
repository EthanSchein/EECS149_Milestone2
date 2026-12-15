# InspectionDrone app (EECS 149, milestone 2) - out-of-tree Crazyflie app.
# The simulation's wall-following controller and its assume-guarantee
# contracts (src/inspection/) on the real drone.
#
# The firmware uses Kbuild. This Makefile only selects the build mode and then
# hands over to the firmware's out-of-tree helper (tools/make/oot.mk), which
# builds the *whole* firmware plus this app into ./build.
#
#   make                      -> BENCH image  (motors can never be commanded)
#   make AHOVER_FLIGHT=1      -> FLIGHT image (can arm and fly)
#
# Optional compile-time mission defaults (runtime params in group "insp" can
# still change them before a flight):
#   INSP_CRUISE=0.3  INSP_END_X=3.0  INSP_MISSION_S=15
#   INSP_WALL=1.5   (distance held from the wall, m; default 0.5, at most 1.7)
#   INSP_FLOW_FROM=0.25  (height from which takeoff checks the flow quality, m; default 0.1, at most 0.3)
#   INSP_FLOW_LOW_STEPS=5  (low flow quality readings in a row that land it, 10 per second; default 1, at most 5)
#   INSP_WIND_ALONG=1.0  INSP_WIND_CROSS=0.5  INSP_WIND_VERT=0
#                       (wind measured at the flight line, m/s, cross + toward the wall; default 0. The drone
#                       cannot sense wind: this is contract W's assumption, README section 4.3)
#   INSP_NO_BATTERY=1   (testing only: ignore the battery voltage altogether)
# Onboard log size in 72-byte records (see src/ahover_config.h):
#   AHOVER_LOG_CCM=130  AHOVER_LOG_RAM=200
#
# Flash the image just built over USB DFU (README section 17 says how to enter
# DFU mode). The address is fixed here: 0x08004000, after the bootloader.
#   make dfu                  -> cf2_insp_bench.bin
#   make dfu AHOVER_FLIGHT=1  -> cf2_insp_flight.bin
#
# After a successful build the image is copied to cf2_insp_bench.bin or
# cf2_insp_flight.bin so the file name always says which mode it is. (The
# milestone-1 hover images, cf2_ahover_*.bin, are a different firmware and are
# left alone.)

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
export AHOVER_FLIGHT INSP_CRUISE INSP_END_X INSP_MISSION_S INSP_WALL INSP_FLOW_FROM INSP_FLOW_LOW_STEPS INSP_WIND_ALONG INSP_WIND_CROSS INSP_WIND_VERT INSP_NO_BATTERY AHOVER_LOG_CCM AHOVER_LOG_RAM

$(info [ahover] Building $(AHOVER_MODE) image)

.DEFAULT_GOAL := ahover

include $(CRAZYFLIE_BASE)/tools/make/oot.mk

.PHONY: ahover
ahover: all
	@python3 tools/check_vars.py --elf build/cf2.elf
	@cp build/cf2.bin cf2_insp_$(AHOVER_MODE).bin
	@echo "[ahover] $(AHOVER_MODE) image: $(CURDIR)/cf2_insp_$(AHOVER_MODE).bin"

# 0x08000000-0x08003FFF is Bitcraze's bootloader: never written.
DFU_ADDRESS := 0x08004000

.PHONY: dfu
dfu:
	@test -f cf2_insp_$(AHOVER_MODE).bin || { echo "[ahover] cf2_insp_$(AHOVER_MODE).bin not built yet"; exit 1; }
	@echo "[ahover] flashing the $(AHOVER_MODE) image to $(DFU_ADDRESS)"
	dfu-util -d 0483:df11 -a 0 -s $(DFU_ADDRESS):leave -D cf2_insp_$(AHOVER_MODE).bin
