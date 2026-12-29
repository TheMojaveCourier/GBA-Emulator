#ifndef CONTROLS_H
#define CONTROLS_H

#include <SDL2/SDL.h>
#include <string>

struct ImGuiContext;
class Input;

// Settings > Controls: a second window for changing the bindings
class ControlsWindow {
public:
    explicit ControlsWindow(Input& input) : input(input) {}
    ~ControlsWindow() { close(); }

    // Shows the window over its parent. Returns why it could not, or "".
    std::string open(SDL_Window* parent);
    bool isOpen() const { return window != nullptr; }
    // True if the event was meant for this window only
    bool handleEvent(const SDL_Event& event);
    void present();

private:
    void close();
    bool capture(const SDL_Event& event);
    void draw();

    Input& input;
    SDL_Window* window = nullptr;
    SDL_Renderer* renderer = nullptr;
    ImGuiContext* context = nullptr;  // its own menus, apart from the main window's
    int waiting = -1;                 // GBA button waiting for a new input, or -1
    bool waiting_pad = false;         // for a controller input rather than a key
    bool close_requested = false;
};

#endif // CONTROLS_H
