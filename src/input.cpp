#include "input.h"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {

// Names in the settings file, which cannot contain spaces
const char* const NAMES[INPUT_BUTTONS] = {"A",  "B",    "Select", "Start", "Right", "Left",
                                          "Up", "Down", "R",      "L",     "FastForward", "Rewind"};

// How far a stick or trigger has to move to count as pressed (mGBA's value)
const int PRESS_THRESHOLD = 0x4000;

// Gives a key or controller input to a button, taking it from any other
template <typename Bindings, typename Code>
void assign(Bindings& bindings, int button, const Code& code) {
    for (auto& list : bindings) list.erase(std::remove(list.begin(), list.end(), code), list.end());
    bindings[button].push_back(code);
}

bool isHeld(SDL_GameController* controller, const PadInput& input) {
    if (input.button != SDL_CONTROLLER_BUTTON_INVALID) {
        return SDL_GameControllerGetButton(controller, input.button);
    }
    return SDL_GameControllerGetAxis(controller, input.axis) * input.direction > PRESS_THRESHOLD;
}

// As written in the settings file: SDL's name, with a direction for axes
std::string padCode(const PadInput& input) {
    if (input.button != SDL_CONTROLLER_BUTTON_INVALID) {
        const char* name = SDL_GameControllerGetStringForButton(input.button);
        return name ? name : "?";
    }
    const char* name = SDL_GameControllerGetStringForAxis(input.axis);
    return std::string(input.direction > 0 ? "+" : "-") + (name ? name : "?");
}

bool parsePad(const std::string& code, PadInput& input) {
    if (code[0] == '+' || code[0] == '-') {
        input.axis = SDL_GameControllerGetAxisFromString(code.c_str() + 1);
        input.direction = code[0] == '+' ? 1 : -1;
        return input.axis != SDL_CONTROLLER_AXIS_INVALID;
    }
    input.button = SDL_GameControllerGetButtonFromString(code.c_str());
    return input.button != SDL_CONTROLLER_BUTTON_INVALID;
}

// As printed on an Xbox controller
std::string padLabel(const PadInput& input) {
    const bool positive = input.direction > 0;
    switch (input.axis) {
        case SDL_CONTROLLER_AXIS_LEFTX: return positive ? "Left stick right" : "Left stick left";
        case SDL_CONTROLLER_AXIS_LEFTY: return positive ? "Left stick down" : "Left stick up";
        case SDL_CONTROLLER_AXIS_RIGHTX: return positive ? "Right stick right" : "Right stick left";
        case SDL_CONTROLLER_AXIS_RIGHTY: return positive ? "Right stick down" : "Right stick up";
        case SDL_CONTROLLER_AXIS_TRIGGERLEFT: return "LT";
        case SDL_CONTROLLER_AXIS_TRIGGERRIGHT: return "RT";
        default: break;
    }
    switch (input.button) {
        case SDL_CONTROLLER_BUTTON_A: return "A";
        case SDL_CONTROLLER_BUTTON_B: return "B";
        case SDL_CONTROLLER_BUTTON_X: return "X";
        case SDL_CONTROLLER_BUTTON_Y: return "Y";
        case SDL_CONTROLLER_BUTTON_BACK: return "View";
        case SDL_CONTROLLER_BUTTON_GUIDE: return "Xbox";
        case SDL_CONTROLLER_BUTTON_START: return "Menu";
        case SDL_CONTROLLER_BUTTON_LEFTSTICK: return "Left stick click";
        case SDL_CONTROLLER_BUTTON_RIGHTSTICK: return "Right stick click";
        case SDL_CONTROLLER_BUTTON_LEFTSHOULDER: return "LB";
        case SDL_CONTROLLER_BUTTON_RIGHTSHOULDER: return "RB";
        case SDL_CONTROLLER_BUTTON_DPAD_UP: return "D-pad Up";
        case SDL_CONTROLLER_BUTTON_DPAD_DOWN: return "D-pad Down";
        case SDL_CONTROLLER_BUTTON_DPAD_LEFT: return "D-pad Left";
        case SDL_CONTROLLER_BUTTON_DPAD_RIGHT: return "D-pad Right";
        default: return padCode(input);
    }
}

}  // namespace

Input::Input() {
    useDefaults();
    if (char* folder = SDL_GetPrefPath("", "GBA Emulator")) {
        file = std::filesystem::u8path(folder) / "controls.txt";
        SDL_free(folder);
        load();
    }
}

Input::~Input() {
    for (SDL_GameController* controller : controllers) SDL_GameControllerClose(controller);
}

// The keys are physical positions (scancodes), so the keyboard language does not
// matter. The controller bindings are mGBA's defaults, and so are Tab to fast
// forward and ` to rewind; a controller has no button for those until given one.
void Input::useDefaults() {
    keys = {{{SDL_SCANCODE_Z},
             {SDL_SCANCODE_X},
             {SDL_SCANCODE_LSHIFT, SDL_SCANCODE_RSHIFT},
             {SDL_SCANCODE_RETURN, SDL_SCANCODE_KP_ENTER},
             {SDL_SCANCODE_RIGHT},
             {SDL_SCANCODE_LEFT},
             {SDL_SCANCODE_UP},
             {SDL_SCANCODE_DOWN},
             {SDL_SCANCODE_D},
             {SDL_SCANCODE_A},
             {SDL_SCANCODE_TAB},
             {SDL_SCANCODE_GRAVE}}};
    const SDL_GameControllerButton buttons[GBA_BUTTONS] = {
        SDL_CONTROLLER_BUTTON_A,          SDL_CONTROLLER_BUTTON_B,
        SDL_CONTROLLER_BUTTON_BACK,       SDL_CONTROLLER_BUTTON_START,
        SDL_CONTROLLER_BUTTON_DPAD_RIGHT, SDL_CONTROLLER_BUTTON_DPAD_LEFT,
        SDL_CONTROLLER_BUTTON_DPAD_UP,    SDL_CONTROLLER_BUTTON_DPAD_DOWN,
        SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, SDL_CONTROLLER_BUTTON_LEFTSHOULDER};
    for (int i = 0; i < GBA_BUTTONS; i++) pad[i] = {{buttons[i]}};
    pad[FAST_FORWARD].clear();
    pad[REWIND].clear();
    left_stick = true;
}

// Lines like "key A 29" or "pad L leftshoulder"; buttons not listed keep their defaults
void Input::load() {
    std::ifstream in(file);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream words(line);
        std::string kind, name;
        words >> kind >> name;
        if (kind == "left-stick") {
            left_stick = name != "off";
            continue;
        }
        const auto found = std::find(std::begin(NAMES), std::end(NAMES), name);
        if (found == std::end(NAMES)) continue;
        const int button = static_cast<int>(found - std::begin(NAMES));
        if (kind == "key") {
            keys[button].clear();
            int code;
            while (words >> code) {
                if (code > 0 && code < SDL_NUM_SCANCODES) assign(keys, button, static_cast<SDL_Scancode>(code));
            }
        } else if (kind == "pad") {
            pad[button].clear();
            std::string code;
            while (words >> code) {
                PadInput input;
                if (parsePad(code, input)) assign(pad, button, input);
            }
        }
    }
}

void Input::save() const {
    if (file.empty()) return;
    std::ofstream out(file);
    out << "left-stick " << (left_stick ? "on" : "off") << '\n';
    for (int i = 0; i < INPUT_BUTTONS; i++) {
        out << "key " << NAMES[i];
        for (SDL_Scancode key : keys[i]) out << ' ' << static_cast<int>(key);
        out << "\npad " << NAMES[i];
        for (const PadInput& input : pad[i]) out << ' ' << padCode(input);
        out << '\n';
    }
    if (!out.flush()) std::cerr << "[INPUT] Cannot save the controls to " << file.u8string() << std::endl;
}

void Input::handleEvent(const SDL_Event& event) {
    if (event.type == SDL_CONTROLLERDEVICEADDED) {
        SDL_GameController* controller = SDL_GameControllerOpen(event.cdevice.which);
        if (!controller) {
            std::cerr << "[INPUT] Cannot open controller: " << SDL_GetError() << std::endl;
        } else if (std::find(controllers.begin(), controllers.end(), controller) != controllers.end()) {
            SDL_GameControllerClose(controller);  // was already open
        } else {
            controllers.push_back(controller);
            const char* name = SDL_GameControllerName(controller);
            std::cout << "[INPUT] Controller connected: " << (name ? name : "unknown") << std::endl;
        }
    } else if (event.type == SDL_CONTROLLERDEVICEREMOVED) {
        const auto removed = std::find_if(controllers.begin(), controllers.end(), [&](SDL_GameController* controller) {
            return SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(controller)) == event.cdevice.which;
        });
        if (removed != controllers.end()) {
            SDL_GameControllerClose(*removed);
            controllers.erase(removed);
        }
    }
}

uint16_t Input::pressed() const {
    const Uint8* keyboard = SDL_GetKeyboardState(nullptr);
    uint16_t held = 0;
    for (int i = 0; i < INPUT_BUTTONS; i++) {
        for (SDL_Scancode key : keys[i]) {
            if (keyboard[key]) held |= 1 << i;
        }
        for (SDL_GameController* controller : controllers) {
            for (const PadInput& input : pad[i]) {
                if (isHeld(controller, input)) held |= 1 << i;
            }
        }
    }
    if (left_stick) {
        for (SDL_GameController* controller : controllers) {
            const int x = SDL_GameControllerGetAxis(controller, SDL_CONTROLLER_AXIS_LEFTX);
            const int y = SDL_GameControllerGetAxis(controller, SDL_CONTROLLER_AXIS_LEFTY);
            if (x > PRESS_THRESHOLD) held |= 1 << GBA_RIGHT;
            if (x < -PRESS_THRESHOLD) held |= 1 << GBA_LEFT;
            if (y > PRESS_THRESHOLD) held |= 1 << GBA_DOWN;
            if (y < -PRESS_THRESHOLD) held |= 1 << GBA_UP;
        }
    }
    // A real D-pad cannot hold opposite directions; like mGBA, report neither
    const uint16_t horizontal = 1 << GBA_RIGHT | 1 << GBA_LEFT;
    const uint16_t vertical = 1 << GBA_UP | 1 << GBA_DOWN;
    if ((held & horizontal) == horizontal) held &= ~horizontal;
    if ((held & vertical) == vertical) held &= ~vertical;
    return held;
}

std::string Input::controllerNames() const {
    std::string names;
    for (SDL_GameController* controller : controllers) {
        const char* name = SDL_GameControllerName(controller);
        names += (names.empty() ? "" : ", ") + std::string(name ? name : "unknown");
    }
    return names;
}

const char* Input::buttonName(int button) {
    return button == FAST_FORWARD ? "Fast forward" : NAMES[button];
}

std::string Input::keyNames(int button) const {
    std::string names;
    for (SDL_Scancode key : keys[button]) {
        // A lone ` is barely visible
        std::string name = key == SDL_SCANCODE_GRAVE ? "Backtick" : SDL_GetScancodeName(key);
        // '#' would be read as part of the menu's widget ID
        if (name.empty() || name.find('#') != std::string::npos) name = "Key " + std::to_string(key);
        names += (names.empty() ? "" : ", ") + name;
    }
    return names.empty() ? "-" : names;
}

std::string Input::padNames(int button) const {
    std::string names;
    for (const PadInput& input : pad[button]) names += (names.empty() ? "" : ", ") + padLabel(input);
    return names.empty() ? "-" : names;
}

void Input::bindKey(int button, SDL_Scancode key) {
    keys[button].clear();
    assign(keys, button, key);
    save();
}

void Input::bindPad(int button, const PadInput& input) {
    pad[button].clear();
    assign(pad, button, input);
    save();
}

void Input::setLeftStick(bool on) {
    left_stick = on;
    save();
}

void Input::reset() {
    useDefaults();
    save();
}
