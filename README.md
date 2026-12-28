# GBA-Emulator
## W.I.P. Loads ROMS to memory and can now run a basic execution loop. 
Basic display capabilities, working on adding display from rom file instead from debug code. Use `Alt+r` to change back to the debug display. It requires a `.gba` rom to function. SDL2 dev library is required to build. The `arm.gba`, `thumb.gba`, `memory.gba`, `bios.gba`, `hello.gba`, `stripes.gba` and `shades.gba` ROMs from the jsmolka/gba-tests repo pass.

Interrupts, DMA, timers and the BIOS functions (`SWI`) are emulated, so no BIOS file is needed. The sound BIOS functions do nothing.

All video modes (0-5) are rendered, including the rotated/scaled backgrounds, sprites (every shape and size, rotation/scaling, priorities), windows and color blending. Mosaic and the sprite-per-line limit are not emulated.

Cartridge saving is not emulated yet.

## Controls
The keys are fixed and follow their positions on a QWERTY keyboard, so the keyboard language does not matter.

| GBA | Keyboard |
| --- | --- |
| D-pad | Arrow keys |
| A | `Z` |
| B | `X` |
| L | `A` |
| R | `D` |
| Start | `Enter` |
| Select | `Shift` |

The keypad interrupt is not emulated.

## To compile simply use the make file
```
make
```

## Run Debug Logging:      
* Run with full logging:
```‎
./gba_emulator roms/test.gba --debug=full
```
‎
* Run with minimal logging:
```
./gba_emulator roms/test.gba --debug=minimal
```
* Run with no extra logging:

```
./gba_emulator roms/test.gba --debug=none

```
* No debug outputalso :
```
./gba_emulator roms/test.gba
```
* New debugger only:
```
./gba_emulator roms/test.gba --debug=normal
```
* Legacy debug only:
```
./gba_emulator roms/test.gba --legacy-debug
```
* Both debug systems: 
```
./gba_emulator roms/test.gba --debug=normal --legacy-debug
```
* Debug to console as well as file: 
```
./gba_emulator roms/test.gba --debug-console
```
* Specify a custom log file:
```
./gba_emulator roms/test.gba --log-file=my_debug_output.log
```
