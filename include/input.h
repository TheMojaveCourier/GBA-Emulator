#ifndef INPUT_H
#define INPUT_H

#include <SDL2/SDL.h>
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

// The GBA's buttons, numbered like their bits in KEYINPUT, then the emulator's
// own actions that can be bound too
enum GbaButton {
    GBA_A, GBA_B, GBA_SELECT, GBA_START, GBA_RIGHT, GBA_LEFT, GBA_UP, GBA_DOWN, GBA_R, GBA_L, GBA_BUTTONS,
    FAST_FORWARD = GBA_BUTTONS, REWIND, INPUT_BUTTONS
};

// A controller button, or one direction of a stick or trigger
struct PadInput {
    SDL_GameControllerButton button = SDL_CONTROLLER_BUTTON_INVALID;
    SDL_GameControllerAxis axis = SDL_CONTROLLER_AXIS_INVALID;
    int direction = 0;  // of the axis: 1 or -1

    bool operator==(const PadInput& other) const {
        return button == other.button && axis == other.axis && direction == other.direction;
    }
};

// The keyboard and controller bindings, and the connected controllers
class Input {
public:
    Input();  // the default bindings, changed by the saved ones
    ~Input();

    // Opens and closes controllers as they are plugged in and removed
    void handleEvent(const SDL_Event& event);
    // GBA buttons held, in KEYINPUT bit order (1 = held), then fast forward and rewind
    uint16_t pressed() const;
    std::string controllerNames() const;  // "" if none is connected

    static const char* buttonName(int button);
    std::string keyNames(int button) const;
    std::string padNames(int button) const;
    bool leftStick() const { return left_stick; }

    // Replace what a button is bound to, taking the input from any other button.
    // These save the bindings.
    void bindKey(int button, SDL_Scancode key);
    void bindPad(int button, const PadInput& input);
    void setLeftStick(bool on);
    void reset();

private:
    void useDefaults();
    void load();
    void save() const;

    std::array<std::vector<SDL_Scancode>, INPUT_BUTTONS> keys;
    std::array<std::vector<PadInput>, INPUT_BUTTONS> pad;
    bool left_stick = true;  // the left stick moves the D-pad
    std::vector<SDL_GameController*> controllers;
    std::filesystem::path file;  // where the bindings are saved
};

#endif // INPUT_H
