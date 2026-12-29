#ifndef DISPLAY_H
#define DISPLAY_H

#include <cstdint>
#include <string>

// Forward declare SDL types to avoid including SDL headers in our header
struct SDL_Window;
struct SDL_Renderer;
struct SDL_Texture;
union SDL_Event;

// The Emulation menu's switches, also changed by hotkeys
struct EmulationState {
    bool loaded = false;       // a game is loaded
    bool paused = false;
    bool fastForward = false;  // from the menu; holding the key works too
    bool rewind = false;       // likewise
    int slot = 1;              // of savestates, 1-9
    std::string fastForwardKey, rewindKey;  // shown in the menu
};

// Menu items and hotkeys that main carries out
enum class Request { LoadRom, Controls, Stop, SaveState, LoadState, NextSlot };

// The window: a menu bar, with the game's picture scaled to fit below it
class Display {
public:
    Display();
    ~Display();

    // Takes a new picture, drawn by the next present(); nullptr removes it
    void update(const uint32_t* pixel_buffer);
    // In fullscreen, the menu bar is hidden while playing until the mouse moves
    void present(bool playing = false);
    bool should_close() const;
    void handleEvent(const SDL_Event& event);
    void setDebugEnabled(bool enable) { debugEnabled = enable; }
    bool checkDebugToggle() {
        bool result = debug_toggle_requested;
        debug_toggle_requested = false;
        return result;
    }
    // True once after the menu item or hotkey
    bool take(Request request) {
        const unsigned bit = 1u << static_cast<int>(request);
        const bool result = requests & bit;
        requests &= ~bit;
        return result;
    }
    void notify(const std::string& message);  // shows it over the picture for a moment
    bool isFullscreen() const;
    void setFullscreen(bool on);
    void showError(const std::string& message) const;
    SDL_Window* handle() const { return window; }

    EmulationState emulation;

private:
    void drawMenu();
    void request(Request request) { requests |= 1u << static_cast<int>(request); }

    SDL_Window* window;
    SDL_Renderer* renderer;
    SDL_Texture* texture;
    bool quit;
    bool debug_toggle_requested = false;
    unsigned requests = 0;
    bool has_picture = false;
    std::string notice;
    uint32_t notice_time = 0;  // when it appeared, in SDL ticks
    uint32_t mouse_time = 0;   // of the last mouse movement or click

    static const int SCREEN_WIDTH = 240;
    static const int SCREEN_HEIGHT = 160;
    static const int WINDOW_SCALE = 3;  // initial size
    static const int MENU_HEIGHT = 19;  // of the menu bar at 100% scaling
    bool debugEnabled = false;
};

#endif // DISPLAY_H
