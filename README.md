# Varvara (Uxn) — libretro core

A single-file libretro core for the [Uxn/Varvara](https://wiki.xxiivv.com/site/varvara) computer by Hundred Rabbits. Runs `.rom` files such as Orca, Left, Noodle, Varaboy, games and demos.

## Supported devices

| Device | Status |
|---|---|
| System | Palette, expansion (fill/copy, 16 banks), metadata (logged), debug, halt → closes content |
| Console | Output goes to the RetroArch log; typed keys go to console-only ROMs as stdin |
| Screen | Two layers, pixel/fill, 1bpp/2bpp sprites, auto/repeat, runtime resize (up to 2048×2048) |
| Audio | 4 channels, ADSR (15ths of a second), note-off release, looping/one-shot, interpolation, click-free crossfade, end-of-note vectors |
| Controller | RetroPad + keyboard, built-in on-screen keyboard, players 2–4 via the player port (option) |
| Mouse | Touchscreen, real mouse + wheel, or right stick with R1/L1 clicks |
| File ×2 | Read/write/append/delete/stat and directory listing, sandboxed to one folder |
| Datetime | Local time |

Save states, rewind and run-ahead are supported (states are ~1.8 MB, deterministic). Open files are closed when a state is loaded.

## Controls

| RetroPad | Varvara |
|---|---|
| A / B / Select / Start | Ctrl / Alt / Shift / Home |
| D-pad | Arrows |
| Right stick | Move mouse cursor |
| R1 / L1 | Mouse left / right click |
| L3 | On-screen keyboard (button configurable) |

On-screen keyboard: D-pad moves, A types, B backspace, Y shift, X space, Start enter; or just tap keys on a touchscreen.

## Install (Android)

```
RetroArch/
├── cores/varvara_libretro_android.so   ← "Install core" from file, or copy here
├── info/varvara_libretro.info
└── saves/varvara/                      ← created automatically (if "Save folder" option is used)
ROMs/Varvara/*.rom                      ← anywhere you like
```

No BIOS or system files are needed.

Core options: **File device folder** (ROM folder or `saves/varvara`), **Right-stick cursor speed**, **On-screen keyboard button**, **Controllers 2-4**.

Screen size limit: 1024×1024.

## Building

`libretro.h` is downloaded from libretro-common at build time.

- Android: `ndk-build NDK_PROJECT_PATH=. APP_BUILD_SCRIPT=jni/Android.mk NDK_APPLICATION_MK=jni/Application.mk`
- Linux: `make` (or `make CC=aarch64-linux-gnu-gcc` for arm64)
- Windows: `make platform=win CC=x86_64-w64-mingw32-gcc`

GitHub Actions builds every platform on push and publishes a `latest` release from `main`.

## Tests

`test/test.tal` is a self-checking ROM (CPU opcodes, expansion, file device, input, audio, drawing). It is assembled by `test/tinyasm.py` and run headless through `test/harness.c`. CI fails if any check prints `F`.
