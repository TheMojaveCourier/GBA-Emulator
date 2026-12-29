#include <iostream>
#include "memory.h"
#include "cpu.h"
#include "ppu.h"
#include "display.h"
#include "input.h"
#include "controls.h"
#include "audio.h"
#include "debug.h"
#include "file_dialog.h"
#include "rewind.h"
#include "savestate.h"
#include <filesystem>
#include <fstream>
#include <memory>
#include <vector>
#include <stdexcept>
#include <iomanip>
#include <SDL2/SDL.h>

namespace fs = std::filesystem;

std::vector<uint8_t> loadROM(const fs::path& path) {
    std::error_code error;
    const uintmax_t size = fs::file_size(path, error);
    if (error) {
        throw std::runtime_error("Failed to open ROM: " + path.u8string());
    }
    // The cartridge's address space holds 32 MB
    if (size == 0 || size > 32 * 1024 * 1024) {
        throw std::runtime_error("Not a GBA ROM: " + path.u8string());
    }

    std::ifstream file(path, std::ios::binary);
    std::vector<uint8_t> rom(size);
    if (!file.read(reinterpret_cast<char*>(rom.data()), size)) {
        throw std::runtime_error("Failed to read ROM: " + path.u8string());
    }
    return rom;
}

struct Options {
    fs::path rom;  // loaded at startup, if given
    DebugTracer::TraceLevel level = DebugTracer::NONE;
    bool legacyDebug = false;
    bool debugConsole = false;  // Default to file-only for new debugger
    std::string logFile;
};

Options parseArguments(int argc, char* argv[]) {
    Options options;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "--legacy-debug") options.legacyDebug = true;
        else if (arg == "--debug=none") options.level = DebugTracer::NONE;
        else if (arg == "--debug=minimal") options.level = DebugTracer::MINIMAL;
        else if (arg == "--debug=normal") options.level = DebugTracer::NORMAL;
        else if (arg == "--debug=verbose") options.level = DebugTracer::VERBOSE;
        else if (arg == "--debug=full") options.level = DebugTracer::FULL;
        else if (arg == "--debug-console") options.debugConsole = true;
        else if (arg.find("--log-file=") == 0) options.logFile = arg.substr(11);
        else if (!arg.empty() && arg[0] != '-') options.rom = fs::u8path(arg);  // SDL gives UTF-8
    }
    return options;
}

// The loaded game. Destroying it writes its save.
struct Game {
    Memory memory;
    CPU cpu{memory};
    PPU ppu{memory};
    DebugTracer tracer;
    fs::path path;     // of the ROM; savestates go beside it
    uint64_t romHash;  // so that another game's state is not loaded

    Game(const std::vector<uint8_t>& rom, const fs::path& path, const Options& options)
        : tracer(cpu, &memory, options.level), path(path), romHash(hashRom(rom)) {
        memory.debugLogVRAM(true);
        memory.loadRom(rom);
        memory.save().open(path);
        memory.debugLogVRAMWrites(true);
        memory.debugLogDISPCNTWrites(true);
        memory.setDebugEnabled(options.legacyDebug);
        cpu.enableLegacyDebug(options.legacyDebug);
        ppu.setDebugEnabled(options.legacyDebug);

        memory.setDebugger(&tracer);
        tracer.setConsoleOutput(options.debugConsole);
        // Only when debugging: started from its icon it would leave debug.log behind
        if (options.level != DebugTracer::NONE || options.debugConsole || !options.logFile.empty()) {
            tracer.setLogFile(options.logFile.empty() ? "debug.log" : options.logFile);
        }
        cpu.setDebugger(&tracer);
        ppu.setDebugger(&tracer);

        // Add breakpoints for key functions/memory points
        tracer.addBreakpoint(0x8000000);  // ROM entry point
        tracer.addBreakpoint(0x80000c0);  // Key position observed in logs
        tracer.addBreakpoint(0x8000ab0);  // First function call

        // If you want to see the memory state at initialization
        if (options.level >= DebugTracer::NORMAL) {
            tracer.dumpMemoryRange(0x3007fc0, 0x3007fe8);  // Stack memory region
            tracer.dumpMemoryRange(0x4000000, 0x4000010);  // IO registers
        }

        cpu.reset();
    }

    // Runs until the next frame is drawn; false if the CPU crashed
    bool runFrame() {
        while (!ppu.is_frame_ready() && !cpu.hasCrashed()) {
            int cycles_ran = cpu.step();
            ppu.step(cycles_ran);
            memory.tickTimers(cycles_ran);
            memory.sound().step(cycles_ran);
        }
        ppu.frame_rendered();
        return !cpu.hasCrashed();
    }

    void capture(std::vector<uint8_t>& state) { captureState(state, cpu, memory, ppu); }
    bool restore(const std::vector<uint8_t>& state, bool restoreSave) {
        return restoreState(state, cpu, memory, ppu, restoreSave);
    }
};

int main(int argc, char* argv[]) {
    try {
        const Options options = parseArguments(argc, argv);

        Display display;
        EmulationState& emulation = display.emulation;
        Input input;
        ControlsWindow controls(input);
        Audio audio(APU::SAMPLE_RATE);
        FileDialog dialog;
        std::unique_ptr<Game> game;
        fs::path lastRom;  // where Load ROM starts
        Rewind rewind;     // the last seconds of the game
        std::vector<uint8_t> state;

        const auto unload = [&] {
            game.reset();  // writes the save
            rewind.clear();
            emulation.loaded = emulation.paused = emulation.fastForward = emulation.rewind = false;
            display.update(nullptr);
        };
        const auto load = [&](const fs::path& path) {
            try {
                const std::vector<uint8_t> rom = loadROM(path);
                unload();  // writes the old save, which the new game may read
                game = std::make_unique<Game>(rom, path, options);
                emulation.loaded = true;
                std::error_code error;
                lastRom = fs::absolute(path, error);
            } catch (const std::exception& e) {
                display.showError(e.what());
            }
        };
        // Draws the picture that follows a state, without moving past it
        const auto show = [&](const std::vector<uint8_t>& from) {
            game->restore(from, true);
            game->runFrame();
            display.update(game->ppu.get_pixel_buffer());
            game->restore(from, true);
            game->memory.sound().samples.clear();
        };
        const auto saveState = [&] {
            game->capture(state);
            const std::string error = writeStateFile(statePath(game->path, emulation.slot), game->romHash, state);
            if (error.empty()) display.notify("Saved state " + std::to_string(emulation.slot));
            else display.showError(error);
        };
        const auto loadState = [&] {
            const fs::path file = statePath(game->path, emulation.slot);
            std::error_code error;
            if (!fs::exists(file, error)) {
                display.notify("State slot " + std::to_string(emulation.slot) + " is empty");
                return;
            }
            const std::string problem = readStateFile(file, game->romHash, state);
            if (!problem.empty()) {
                display.showError(problem);
                return;
            }
            std::vector<uint8_t> before;
            game->capture(before);
            // The battery save is left as it is, as in mGBA
            if (!game->restore(state, false)) {
                game->restore(before, true);
                display.showError(file.filename().u8string() + " is damaged");
                return;
            }
            game->capture(state);
            show(state);
            display.notify("Loaded state " + std::to_string(emulation.slot));
        };
        if (!options.rom.empty()) load(options.rom);
        
        int frames = 0;
        uint32_t lastPresent = 0;        // when fast forward last drew, in SDL ticks
        bool restoreFullscreen = false;  // left while the file window is open
        while (!display.should_close()) {
            SDL_Event event;
            while (SDL_PollEvent(&event)) {
                input.handleEvent(event);
                if (!controls.handleEvent(event)) display.handleEvent(event);
            }

            if (display.take(Request::LoadRom) && !dialog.isOpen()) {
#ifndef _WIN32
                // zenity and kdialog could open behind a fullscreen window
                if (display.isFullscreen()) {
                    display.setFullscreen(false);
                    restoreFullscreen = true;
                }
#endif
                display.present();  // closes the menu before the dialog covers it
                const std::string error = dialog.open(display.handle(), lastRom);
                if (!error.empty()) display.showError(error);
            }
            if (const auto chosen = dialog.poll()) load(*chosen);
            if (restoreFullscreen && !dialog.isOpen()) {
                display.setFullscreen(true);
                restoreFullscreen = false;
            }
            if (display.take(Request::Controls)) {
                const std::string error = controls.open(display.handle());
                if (!error.empty()) display.showError(error);
            }
            if (display.take(Request::Stop) && game) unload();
            if (display.take(Request::NextSlot) && game) {
                emulation.slot = emulation.slot % 9 + 1;
                std::error_code error;
                const bool used = fs::exists(statePath(game->path, emulation.slot), error);
                display.notify("State slot " + std::to_string(emulation.slot) + (used ? "" : " (empty)"));
            }
            if (display.take(Request::SaveState) && game) saveState();
            if (display.take(Request::LoadState) && game) loadState();
            emulation.fastForwardKey = input.keyNames(FAST_FORWARD);
            emulation.rewindKey = input.keyNames(REWIND);

            // Paused until a ROM is loaded, while one is being chosen and while
            // the controls are being changed
            if (!game || dialog.isOpen() || controls.isOpen()) {
                display.present();
                controls.present();
                SDL_Delay(16);
                continue;
            }

            const uint16_t held = input.pressed();
            if (emulation.rewind || (held & (1 << REWIND))) {
                // The save file keeps what it had before rewinding
                game->memory.save().flush();
                emulation.paused = false;
                if (rewind.stepBack()) {
                    show(rewind.newest());
                    game->memory.save().discardChanges();
                } else {
                    emulation.rewind = false;  // nothing older
                }
                display.present(true);
                audio.waitForNextFrame();
                continue;
            }
            if (emulation.paused) {
                display.present();
                SDL_Delay(16);
                continue;
            }

            Memory& memory = game->memory;
            PPU& ppu = game->ppu;
            memory.setIO16(0x130, 0x03FF & ~held);  // KEYINPUT: 0 = held
            
            // Check if debug toggle was requested
            if (display.checkDebugToggle()) {
                ppu.toggle_debug_mode();
            }
            
            if (!game->runFrame()) {
                std::cerr << "[MAIN] CPU crashed; stopping emulation loop.\n";
                unload();
                display.setFullscreen(false);
                display.showError("The game crashed and was closed.");
                continue;
            }
            game->capture(state);
            rewind.push(state);
            display.update(ppu.get_pixel_buffer());

            if (emulation.fastForward || (held & (1 << FAST_FORWARD))) {
                // As fast as possible: no sound, and drawn at most every 16 ms
                if (SDL_GetTicks() - lastPresent >= 16) {
                    lastPresent = SDL_GetTicks();
                    display.present(true);
                }
            } else {
                display.present(true);
                // Playing the frame's sound also holds the emulator at 59.73 fps
                audio.play(memory.sound().samples);
            }
            memory.sound().samples.clear();
            
            // Once a second, so a crash loses little (quitting saves too)
            if (++frames % 60 == 0) memory.save().flush();
        }
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "GBA Emulator", e.what(), nullptr);
        return 1;
    }
    return 0;
}
