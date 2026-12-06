# Plain make. Targets: all | test | run | float | embedded-check | clean
CC      ?= gcc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Wpedantic -Iinclude
LIB     := src/linalg.c src/quat.c src/riccati.c src/rng.c src/scheduler.c src/config.c src/sensor.c src/controller.c src/dynamics.c src/actuator.c src/logger.c
B       := build_out
all: $(B)/mission_computer $(B)/test_riccati
$(B)/mission_computer: $(LIB) src/main.c include/mc.h
	@mkdir -p $(B); $(CC) $(CFLAGS) $(LIB) src/main.c -o $@ -lm
$(B)/test_riccati: $(LIB) tests/test_riccati.c include/mc.h
	@mkdir -p $(B); $(CC) $(CFLAGS) $(LIB) tests/test_riccati.c -o $@ -lm
test: $(B)/test_riccati
	$(B)/test_riccati
run: $(B)/mission_computer
	$(B)/mission_computer --config config/default.cfg --out $(B)/mission_out.csv
float:
	@mkdir -p $(B); $(CC) $(CFLAGS) -DMC_USE_FLOAT $(LIB) src/main.c -o $(B)/mission_computer_f32 -lm
embedded-check:
	$(CC) $(CFLAGS) -DMC_USE_FLOAT -DMC_RTOS -fsyntax-only -Iembedded/stubs -Iembedded/src embedded/src/tasks.c embedded/src/main_embedded.c src/controller.c src/actuator.c src/riccati.c src/linalg.c src/quat.c
	@echo "embedded sources compile OK (stub FreeRTOS)"
clean:
	rm -f $(B)/mission_computer $(B)/test_riccati $(B)/mission_computer_f32
