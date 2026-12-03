# Linux / WSL / macOS. Windows 使用 build.ps1。
CC ?= cc
CFLAGS := -std=c99 -O2 -Wall -Wextra -Werror -pedantic
CPPFLAGS := -Ialgo -Iapp -Ibsp -Isim_pc
CORE := $(wildcard algo/*.c) app/chassis_app.c
HEADERS := $(wildcard algo/*.h app/*.h bsp/*.h sim_pc/*.h)
SIM := $(wildcard sim_pc/*.c)

.PHONY: all verify
all: tests/test_algo sim_pc/mecanum_sim

tests/test_algo: tests/test_algo.c tests/test_app.c $(CORE) $(HEADERS)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -lm -o $@

sim_pc/mecanum_sim: $(CORE) $(SIM) $(HEADERS)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(filter %.c,$^) -lm -o $@

verify: all
	./tests/test_algo
	./sim_pc/mecanum_sim --headless
	python3 tools/plot_verify.py
