#ifndef DISPLAY_H
#define DISPLAY_H

#include <cstdint>

// Forward declare SDL types to avoid including SDL headers in our header
struct SDL_Window;
struct SDL_Renderer;
struct SDL_Texture;

class Display {
public:
    Display();
    ~Display();

    void update(const uint32_t* pixel_buffer);
    bool should_close() const;
    void handle_events();
    // GBA buttons held on the keyboard, in KEYINPUT bit order (1 = held)
    uint16_t pressed_keys() const;
    void setDebugEnabled(bool enable) { debugEnabled = enable; }
    bool checkDebugToggle() {
        bool result = debug_toggle_requested;
        debug_toggle_requested = false;
        return result;
    }

private:
    SDL_Window* window;
    SDL_Renderer* renderer;
    SDL_Texture* texture;
    bool quit;
    bool debug_toggle_requested = false;

    static const int SCREEN_WIDTH = 240;
    static const int SCREEN_HEIGHT = 160;
    static const int WINDOW_SCALE = 3;
    bool debugEnabled = false;
};

#endif // DISPLAY_H
