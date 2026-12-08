# Desktop builds. Android uses jni/ with ndk-build.
#   make                                   -> varvara_libretro.so (host)
#   make CC=aarch64-linux-gnu-gcc          -> Linux arm64
#   make platform=win CC=x86_64-w64-mingw32-gcc -> varvara_libretro.dll
CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra
platform ?= unix

ifeq ($(platform),win)
  TARGET := varvara_libretro.dll
  LDFLAGS += -shared -static-libgcc -Wl,--no-undefined
else
  TARGET := varvara_libretro.so
  CFLAGS += -fPIC -fvisibility=hidden
  LDFLAGS += -shared -Wl,--no-undefined
endif

$(TARGET): varvara_libretro.c libretro.h
	$(CC) $(CFLAGS) -o $@ varvara_libretro.c $(LDFLAGS) -lm

libretro.h:
	curl -fsSL -o $@ https://raw.githubusercontent.com/libretro/libretro-common/master/include/libretro.h

clean:
	rm -f varvara_libretro.so varvara_libretro.dll

.PHONY: clean
