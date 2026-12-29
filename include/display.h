#ifndef DISPLAY_H
#define DISPLAY_H

#include <cstdint>
#include <string>

// Forward declare SDL types to avoid including SDL headers in our header
struct SDL_Window;
struct SDL_Renderer;
struct SDL_Texture;
union SDL_Event;

// The window: a menu bar, with the game's picture scaled to fit below it
class Display {
public:
    Display();
    ~Display();

    // Takes a new picture, drawn by the next present(); nullptr removes it
    void update(const uint32_t* pixel_buffer);
    void present();
    bool should_close() const;
    void handleEvent(const SDL_Event& event);
    void setDebugEnabled(bool enable) { debugEnabled = enable; }
    bool checkDebugToggle() {
        bool result = debug_toggle_requested;
        debug_toggle_requested = false;
        return result;
    }
    // True once after File > Load ROM... or Ctrl+O
    bool checkLoadRequest() {
        bool result = load_requested;
        load_requested = false;
        return result;
    }
    // True once after Settings > Controls...
    bool checkControlsRequest() {
        bool result = controls_requested;
        controls_requested = false;
        return result;
    }
    void showError(const std::string& message) const;
    SDL_Window* handle() const { return window; }

private:
    SDL_Window* window;
    SDL_Renderer* renderer;
    SDL_Texture* texture;
    bool quit;
    bool debug_toggle_requested = false;
    bool load_requested = false;
    bool controls_requested = false;
    bool has_picture = false;

    static const int SCREEN_WIDTH = 240;
    static const int SCREEN_HEIGHT = 160;
    static const int WINDOW_SCALE = 3;  // initial size
    static const int MENU_HEIGHT = 19;  // of the menu bar at 100% scaling
    bool debugEnabled = false;
};

#endif // DISPLAY_H
