# GBA-Emulator
## W.I.P. Can run ROMS with sound, keyboard and controller input, and savestates
It can now run regular gba roms. It requires a `.gba` rom to function. SDL2 and a C++17 compiler are required to build. The `arm.gba`, `thumb.gba`, `memory.gba`, `bios.gba`, `hello.gba`, `stripes.gba`, `shades.gba`, `sram.gba`, `flash64.gba`, `flash128.gba` and `none.gba` ROMs from the jsmolka/gba-tests repo pass.

Interrupts, DMA, timers and the BIOS functions (`SWI`) are emulated, so no BIOS file is needed.

Sound is emulated: the four Game Boy channels and both DMA sample channels, at 32768 Hz. It also sets the emulator's speed (59.73 fps); without a sound device a timer does. Of the BIOS sound functions only `SoundBias` is implemented, not the built-in sound driver.

All video modes (0-5) are rendered, including the rotated/scaled backgrounds, sprites (every shape and size, rotation/scaling, priorities), windows and color blending. Mosaic and the sprite-per-line limit are not emulated.

SRAM, Flash (64K and 128K) and EEPROM (512 bytes and 8K) cartridge saves are emulated. The type comes from the ID string in the ROM (the EEPROM size from how the game accesses it), and the save is kept next to the ROM as a raw `.sav` file (`game.gba` → `game.sav`). It is written once a second when changed, and on quit.

## Running
Double-click the emulator (on Linux, its icon after `make install`) and pick a game with **File → Load ROM...** (`Ctrl+O`). The window can be resized or maximized; the picture keeps its 3:2 shape. **Settings → Fullscreen** or `F11` switches fullscreen (`Esc` leaves it); the menu bar then shows when the mouse moves. **File → Exit** quits.

A ROM can still be given on the command line: `./gba_emulator game.gba`

## Emulation
The **Emulation** menu and its hotkeys:

| Action | Hotkey |
| --- | --- |
| Pause | `Ctrl+P` |
| Fast forward | hold `Tab` |
| Rewind | hold `` ` `` (backtick) |
| Stop (close the game) | `Ctrl+W` |
| Save state | `F5` |
| Load state | `F9` |
| Next state slot | `F1` |

Fast forward runs as fast as the computer can, without sound. Rewind goes back up to 30 seconds. Picked from the menu, either stays on until picked again.

There are 9 savestate slots, kept next to the ROM as `game.state1` to `game.state9`. Only this emulator can read them, with the same ROM. Loading a state does not roll back the game's own save (as in mGBA), and rewinding leaves the `.sav` file as it was until the game saves again.

## Controls
**Settings → Controls...** opens a window that names the connected controller and rebinds any GBA button, fast forward and rewind: click a binding, then press the new key or controller button (`Esc` cancels). The game is paused while the window is open. Changes are saved at once, to `~/.local/share/GBA Emulator/controls.txt` on Linux and `%APPDATA%\GBA Emulator\controls.txt` on Windows.

The defaults:

| GBA | Keyboard | Xbox controller |
| --- | --- | --- |
| D-pad | Arrow keys | D-pad, left stick |
| A | `Z` | A |
| B | `X` | B |
| L | `A` | LB |
| R | `D` | RB |
| Start | `Enter` | Menu |
| Select | `Shift` | View |
| Fast forward | `Tab` | none |
| Rewind | `` ` `` | none |

`F1`, `F5`, `F9` and `F11` cannot be bound.

Keys follow their positions on a QWERTY keyboard, so the keyboard language does not matter. The controller defaults are mGBA's. Keyboard and controller work at the same time. The keypad interrupt is not emulated.

### Controllers
Any controller that SDL recognises works, plugged in before or while the emulator runs. For Xbox Series X|S:
* Windows: USB, Bluetooth and the Xbox Wireless Adapter work as they are.
* Linux: USB and Bluetooth use the kernel's own drivers. The Xbox Wireless Adapter needs the third-party [xone](https://github.com/dlundqvist/xone) driver.

## To compile simply use the make file
The menus use [Dear ImGui](https://github.com/ocornut/imgui), included in `third_party/imgui`.

### Linux
Install the tools (Fedora, or Ubuntu/Debian):
```
sudo dnf install gcc-c++ make git SDL2-devel zenity
sudo apt install build-essential git libsdl2-dev zenity
```
then build:
```
make
make install
```
`make install` adds the emulator to the applications menu and puts an icon on the desktop; `make uninstall` removes them. GNOME (Fedora's default) shows no desktop icons: open **GBA Emulator** from Activities instead. The Load ROM window needs `zenity` or `kdialog`.

### Windows 10/11
Open the newest successful run of [Windows build](https://github.com/TheMojaveCourier/GBA-Emulator/actions/workflows/windows.yml?query=branch%3Amain) while signed in to GitHub, download `gba_emulator.exe` under **Artifacts** and double-click it. It needs no DLLs or other files. It is not signed, so Windows may warn the first time: **More info** → **Run anyway**. Downloads expire after 90 days; **Run workflow** on that page builds a new one.

To build it yourself instead, install [MSYS2](https://www.msys2.org), then in its **UCRT64** terminal:
```
pacman -Syu
pacman -S --needed git make mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-sdl2-compat
git clone https://github.com/TheMojaveCourier/GBA-Emulator
cd GBA-Emulator
make
```

## Run Debug Logging:      
`debug.log` is only written with `--debug=minimal` (or a higher level), `--debug-console` or `--log-file`. The Windows build opens no console; redirect its output to read it: `./gba_emulator.exe game.gba --debug-console > out.txt 2>&1`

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
