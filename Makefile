# Devices for the Shanling Q2. `make` builds the card app into dist/.devices/ and dist/devices.zip
# (needs the Q2 sysroot, see README); `make check` builds tests/check.c for this computer and runs
# it under ASan and UBSan.
SYSROOT ?= $(HOME)/.cache/q2/sysroot
CC_Q2 = clang -D_GNU_SOURCE --target=mipsel-linux-gnu --sysroot=$(SYSROOT) -march=mips32r2 -mabi=32 -mfp64 -mnan=2008 -mabs=2008
CFLAGS = -std=gnu11 -O2 -Wall -Wextra -Werror -Wno-unused-parameter -fno-strict-aliasing
LDFLAGS_Q2 = -m elf32ltsmip -e __start --dynamic-linker /lib/ld-linux-mipsn8.so.1 --image-base=0x400000 -z noexecstack \
             --hash-style=sysv --build-id=none -s
Q2_LIBS = $(SYSROOT)/lib/libc.so.6 $(SYSROOT)/lib/libdbus-1.so.3 --no-as-needed $(SYSROOT)/lib/ld-linux-mipsn8.so.1
HOST_CFLAGS = -std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -D_GNU_SOURCE -fsanitize=address,undefined \
              -fno-sanitize-recover=all
DIST = dist/.devices
KEYBOARD = src/keyboard-le.h src/keyboard-usb.h src/dbus.h
HOST_DBUS = $(firstword $(wildcard /usr/lib/*/libdbus-1.so.3 /usr/lib64/libdbus-1.so.3))

all: $(DIST)/q2-devices $(DIST)/q2app $(DIST)/run dist/devices.zip

build/q2/%.o: src/%.c
	@mkdir -p build/q2
	$(CC_Q2) $(CFLAGS) -c $< -o $@
$(DIST)/q2-devices: build/q2/devices.o build/q2/crt-q2.o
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

build/q2/devices.o: $(KEYBOARD)
build/host/check: tests/check.c src/devices.c $(KEYBOARD) include/q2_keyboard.h
	@mkdir -p build/host
	cc $(HOST_CFLAGS) -o $@ tests/check.c $(HOST_DBUS)
check: build/host/check
	sh -n run
	./build/host/check

clean:
	rm -rf build dist
.PHONY: all check clean
