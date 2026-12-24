# Devices for the Shanling Q2. `make` builds the card app into dist/.devices/ and dist/devices.zip
# (needs the Q2 sysroot, see README); `make check` builds tests/check.c for this computer and runs
# it under ASan and UBSan.
SYSROOT ?= $(HOME)/.cache/q2/sysroot
CC_Q2 = clang -D_GNU_SOURCE --target=mipsel-linux-gnu --sysroot=$(SYSROOT) -march=mips32r2 -mabi=32 -mfp64 -mnan=2008 -mabs=2008
CFLAGS = -std=gnu11 -O2 -Wall -Wextra -Werror -Wno-unused-parameter -fno-strict-aliasing
LDFLAGS_Q2 = -m elf32ltsmip -e __start --dynamic-linker /lib/ld-linux-mipsn8.so.1 --image-base=0x400000 -z noexecstack \
             --hash-style=sysv --build-id=none -s
Q2_LIBS = $(SYSROOT)/lib/libc.so.6 $(SYSROOT)/lib/libdl.so.2 --no-as-needed $(SYSROOT)/lib/ld-linux-mipsn8.so.1
HOST_CFLAGS = -std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -D_GNU_SOURCE -fsanitize=address,undefined \
              -fno-sanitize-recover=all
DIST = dist/.devices

all: $(DIST)/q2-devices $(DIST)/q2app $(DIST)/run dist/devices.zip

build/q2/le.o: CFLAGS += $(shell pkg-config --cflags-only-I gio-2.0)
build/q2/devices.o build/host/check build/host/le: src/keyboard-usb.h src/menu.h
build/q2/le.o build/q2/devices.o: src/le.h
build/q2/%.o: src/%.c src/keyboard.h
	@mkdir -p build/q2
	$(CC_Q2) $(CFLAGS) -c $< -o $@
$(DIST)/q2-devices: build/q2/devices.o build/q2/keyboard.o build/q2/le.o build/q2/crt-q2.o
	@mkdir -p $(DIST)
	ld.lld $(LDFLAGS_Q2) -o $@ $^ $(Q2_LIBS)
$(DIST)/q2app: q2app
	@mkdir -p $(DIST)
	cp $< $@
$(DIST)/run: run
	@mkdir -p $(DIST)
	cp $< $@
	chmod 755 $@
dist/devices.zip: $(DIST)/q2-devices $(DIST)/q2app $(DIST)/run
	cd dist && rm -f devices.zip && zip -qX devices.zip .devices/q2app .devices/run .devices/q2-devices
	@ls -l $@

build/host/check: tests/check.c src/devices.c src/keyboard.c src/keyboard.h src/le.h
	@mkdir -p build/host
	cc $(HOST_CFLAGS) -DTYPING_SOCKET='"/tmp/q2-devices-check/typing"' -o $@ tests/check.c src/keyboard.c
check: build/host/check
	sh -n run
	./build/host/check

clean:
	rm -rf build dist
.PHONY: all check clean

build/host/le: tests/le.c src/devices.c src/keyboard.c src/keyboard.h src/le.c src/le.h
	@mkdir -p build/host
	cc $(HOST_CFLAGS) -DTYPING_SOCKET='"typing.sock"' $(shell pkg-config --cflags gio-2.0) -o $@ tests/le.c src/keyboard.c src/le.c -ldl
check-le: build/host/le
	dbus-run-session -- python3 tests/le.py ./build/host/le
.PHONY: check-le
