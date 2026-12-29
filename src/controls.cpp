#include "controls.h"
#include "input.h"
#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"
#include <algorithm>
#include <cfloat>
#include <cstdlib>

namespace {

// Further than a button press needs, so that brushing a stick does not bind it
const int CAPTURE_THRESHOLD = 0x6000;

// Keys the emulator uses itself
bool isHotkey(SDL_Scancode key) {
    return key == SDL_SCANCODE_F1 || key == SDL_SCANCODE_F5 || key == SDL_SCANCODE_F9 || key == SDL_SCANCODE_F11;
}

// The window an event belongs to; 0 for those of no window (controllers, quit...)
Uint32 windowOf(const SDL_Event& event) {
    switch (event.type) {
        case SDL_WINDOWEVENT: return event.window.windowID;
        case SDL_KEYDOWN:
        case SDL_KEYUP: return event.key.windowID;
        case SDL_TEXTINPUT: return event.text.windowID;
        case SDL_MOUSEMOTION: return event.motion.windowID;
        case SDL_MOUSEBUTTONDOWN:
        case SDL_MOUSEBUTTONUP: return event.button.windowID;
        case SDL_MOUSEWHEEL: return event.wheel.windowID;
        default: return 0;
    }
}

}  // namespace

std::string ControlsWindow::open(SDL_Window* parent) {
    if (window) {
        SDL_RaiseWindow(window);
        return "";
    }
    const ImGuiStyle style = ImGui::GetStyle();  // the main window's, with its screen scaling
    const float scale = style.FontScaleDpi;
    const int display = std::max(0, SDL_GetWindowDisplayIndex(parent));
    Uint32 flags = SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE;
    // Otherwise it can open behind a fullscreen game
    if (SDL_GetWindowFlags(parent) & SDL_WINDOW_FULLSCREEN) flags |= SDL_WINDOW_ALWAYS_ON_TOP;
    window = SDL_CreateWindow("Controls", SDL_WINDOWPOS_CENTERED_DISPLAY(display),
                              SDL_WINDOWPOS_CENTERED_DISPLAY(display), int(480 * scale), int(440 * scale), flags);
    if (window) renderer = SDL_CreateRenderer(window, -1, 0);
    if (!renderer) {
        const std::string error = std::string("Cannot open the Controls window: ") + SDL_GetError();
        close();
        return error;
    }
    SDL_SetWindowModalFor(window, parent);  // keeps it in front, where supported

    ImGuiContext* previous = ImGui::GetCurrentContext();
    context = ImGui::CreateContext();
    ImGui::SetCurrentContext(context);
    ImGui::GetIO().IniFilename = nullptr;
    ImGui::GetIO().LogFilename = nullptr;
    ImGui::GetStyle() = style;
    ImGui_ImplSDL2_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer2_Init(renderer);
    ImGui::SetCurrentContext(previous);
    return "";
}

void ControlsWindow::close() {
    if (context) {
        ImGuiContext* previous = ImGui::GetCurrentContext();
        ImGui::SetCurrentContext(context);
        ImGui_ImplSDLRenderer2_Shutdown();
        ImGui_ImplSDL2_Shutdown();
        ImGui::DestroyContext(context);
        ImGui::SetCurrentContext(previous);
        context = nullptr;
    }
    if (renderer) SDL_DestroyRenderer(renderer);
    if (window) SDL_DestroyWindow(window);
    renderer = nullptr;
    window = nullptr;
    waiting = -1;
    close_requested = false;
}

// Takes the next key or controller input as the new binding. Escape cancels.
bool ControlsWindow::capture(const SDL_Event& event) {
    if (event.type == SDL_KEYDOWN && event.key.windowID == SDL_GetWindowID(window)) {
        if (!event.key.repeat) {
            const SDL_Scancode key = event.key.keysym.scancode;
            if (key == SDL_SCANCODE_ESCAPE) {
                waiting = -1;
            } else if (!waiting_pad && !isHotkey(key)) {
                input.bindKey(waiting, key);
                waiting = -1;
            }
        }
        return true;
    }
    if (!waiting_pad) return false;

    PadInput pressed;
    if (event.type == SDL_CONTROLLERBUTTONDOWN && event.cbutton.button < SDL_CONTROLLER_BUTTON_MAX) {
        pressed.button = static_cast<SDL_GameControllerButton>(event.cbutton.button);
    } else if (event.type == SDL_CONTROLLERAXISMOTION && std::abs(event.caxis.value) > CAPTURE_THRESHOLD &&
               // The left stick is taken while it moves the D-pad
               !(input.leftStick() && (event.caxis.axis == SDL_CONTROLLER_AXIS_LEFTX ||
                                       event.caxis.axis == SDL_CONTROLLER_AXIS_LEFTY))) {
        pressed.axis = static_cast<SDL_GameControllerAxis>(event.caxis.axis);
        pressed.direction = event.caxis.value > 0 ? 1 : -1;
    } else {
        return false;
    }
    input.bindPad(waiting, pressed);
    waiting = -1;
    return true;
}

bool ControlsWindow::handleEvent(const SDL_Event& event) {
    if (!window) return false;
    if (waiting >= 0 && capture(event)) return true;

    const Uint32 target = windowOf(event);
    const bool ours = target == SDL_GetWindowID(window);
    if (target && !ours) return false;
    if (ours && event.type == SDL_WINDOWEVENT && event.window.event == SDL_WINDOWEVENT_CLOSE) {
        close();
        return true;
    }
    ImGuiContext* previous = ImGui::GetCurrentContext();
    ImGui::SetCurrentContext(context);
    ImGui_ImplSDL2_ProcessEvent(&event);
    ImGui::SetCurrentContext(previous);
    return ours;
}

void ControlsWindow::present() {
    if (!window) return;
    ImGuiContext* previous = ImGui::GetCurrentContext();
    ImGui::SetCurrentContext(context);
    ImGui_ImplSDLRenderer2_NewFrame();
    ImGui_ImplSDL2_NewFrame();
    ImGui::NewFrame();
    draw();
    ImGui::Render();

    const ImGuiIO& io = ImGui::GetIO();
    SDL_RenderSetScale(renderer, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer);
    ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer);
    SDL_RenderPresent(renderer);
    ImGui::SetCurrentContext(previous);

    if (close_requested) close();
}

void ControlsWindow::draw() {
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
    ImGui::Begin("Controls", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);

    const std::string names = input.controllerNames();
    ImGui::TextWrapped("Controller: %s", names.empty() ? "none connected" : names.c_str());

    if (ImGui::BeginTable("bindings", 3, ImGuiTableFlags_BordersInnerH)) {
        ImGui::TableSetupColumn("Button", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Keyboard");
        ImGui::TableSetupColumn("Controller");
        ImGui::TableHeadersRow();
        for (int button : {GBA_UP, GBA_DOWN, GBA_LEFT, GBA_RIGHT, GBA_A, GBA_B, GBA_L, GBA_R, GBA_START, GBA_SELECT,
                           FAST_FORWARD, REWIND}) {
            ImGui::PushID(button);
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(Input::buttonName(button));
            for (bool pad : {false, true}) {
                ImGui::TableNextColumn();
                std::string label;
                if (waiting == button && waiting_pad == pad) label = pad ? "Press a button..." : "Press a key...";
                else label = pad ? input.padNames(button) : input.keyNames(button);
                // "###" keeps the widget the same while its text changes
                label += pad ? "###pad" : "###key";
                if (ImGui::Button(label.c_str(), ImVec2(-FLT_MIN, 0))) {
                    waiting = button;
                    waiting_pad = pad;
                }
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    bool stick = input.leftStick();
    if (ImGui::Checkbox("Left stick moves the D-pad", &stick)) input.setLeftStick(stick);
    if (ImGui::Button("Reset to defaults")) {
        input.reset();
        waiting = -1;
    }
    ImGui::SameLine();
    if (ImGui::Button("Close")) close_requested = true;
    if (waiting >= 0) {
        ImGui::SameLine();
        ImGui::TextUnformatted("Esc cancels");
    }
    ImGui::End();
}
