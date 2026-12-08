XC8 ?= $(lastword $(sort $(wildcard /opt/microchip/xc8/v*/bin/xc8-cc)))
DFP ?= $(lastword $(sort $(wildcard $(HOME)/.mchp_packs/Microchip/PIC12-16F1xxx_DFP/*/xc8)))
CPU := 12LF1552
SRC := $(wildcard src/*.c)
HEX := build/keyfob.hex

.PHONY: all test clean

all: $(HEX)

$(HEX): $(SRC) $(wildcard src/*.h)
	@mkdir -p build
	$(XC8) -mcpu=$(CPU) -mdfp=$(DFP) -O2 -mreserve=rom@0x780:0x7FF -Isrc -o build/keyfob.elf $(SRC)

test: build/vector_test
	./build/vector_test | diff - <(python3 tools/provision.py vector) && echo "C matches Python reference"

build/vector_test: tests/vector_test.c src/xtea.c src/packet.c
	@mkdir -p build
	cc -std=c99 -Wall -Wextra -Werror -Isrc -o $@ $^

clean:
	rm -rf build

SHELL := /bin/bash
