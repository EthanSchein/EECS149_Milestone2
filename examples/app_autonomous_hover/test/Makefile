# Host unit tests for the pure modules (no Crazyflie, no cross compiler).
#   make -C test        build and run
#   make -C test clean

CC ?= cc
CFLAGS = -std=gnu11 -Wall -Wextra -Wdouble-promotion -Werror -O1 -g -I../src
SRCS = test_ahover.c ../src/ahover_safety.c ../src/ahover_trigger.c ../src/ahover_ringlog.c ../src/ahover_proto.c ../src/ahover_rangestats.c

.PHONY: run clean
run: build/test_ahover
	cd . && ./build/test_ahover

build/test_ahover: $(SRCS) $(wildcard ../src/*.h) | build
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lm

build:
	mkdir -p build

clean:
	rm -rf build
