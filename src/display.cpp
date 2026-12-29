#include "display.h"
#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"
#include <SDL2/SDL.h>
#include <algorithm>
#include <stdexcept>
#include <iostream>

Display::Display() : quit(false) {
#ifdef SDL_HINT_WINDOWS_DPI_AWARENESS
    // Otherwise Windows blurs the window on scaled screens
    SDL_SetHint(SDL_HINT_WINDOWS_DPI_AWARENESS, "permonitorv2");
#endif
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        throw std::runtime_error("SDL could not initialize! SDL_Error: " + std::string(SDL_GetError()));
    }
    // The keyboard still works without controllers
    if (SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER) < 0) {
        std::cerr << "Controllers unavailable: " << SDL_GetError() << std::endl;
    }

    float scale = 1.0f;
#ifdef _WIN32
    // Only Windows reports a reliable screen scaling
    scale = std::max(1.0f, ImGui_ImplSDL2_GetContentScaleForDisplay(0));
#endif

    window = SDL_CreateWindow("GBA Emulator", SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED,
                              int(SCREEN_WIDTH * WINDOW_SCALE * scale),
                              int((SCREEN_HEIGHT * WINDOW_SCALE + MENU_HEIGHT) * scale),
                              SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE);
    if (!window) {
        throw std::runtime_error("Window could not be created! SDL_Error: " + std::string(SDL_GetError()));
    }
    SDL_SetWindowMinimumSize(window, int(SCREEN_WIDTH * scale), int((SCREEN_HEIGHT + MENU_HEIGHT) * scale));

    // No vsync: the sound sets the speed, and waiting for the screen too would stall it
    renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (!renderer) {
        throw std::runtime_error("Renderer could not be created! SDL_Error: " + std::string(SDL_GetError()));
    }

    texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING,
                                SCREEN_WIDTH, SCREEN_HEIGHT);
    if (!texture) {
        throw std::runtime_error("Texture could not be created! SDL_Error: " + std::string(SDL_GetError()));
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;  // no imgui.ini wherever we happen to be started
    io.LogFilename = nullptr;
    ImGui::StyleColorsDark();
    ImGui::GetStyle().ScaleAllSizes(scale);
    ImGui::GetStyle().FontScaleDpi = scale;
    ImGui_ImplSDL2_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer2_Init(renderer);
}

Display::~Display() {
    ImGui_ImplSDLRenderer2_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImGui::DestroyContext();
    SDL_DestroyTexture(texture);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
}

void Display::update(const uint32_t* pixel_buffer) {
    has_picture = pixel_buffer != nullptr;
    if (!has_picture) return;

    static int frame_count = 0;
    frame_count++;
    
    if (debugEnabled && frame_count % 60 == 0) {
        std::cout << "[DISPLAY] Updated frame " << frame_count << std::endl;
        
        // In debug mode, verify a few sample pixels
        uint32_t sample1 = pixel_buffer[0];          // Top-left
        uint32_t sample2 = pixel_buffer[240*80+120]; // Middle
        
        std::cout << "[DISPLAY] Sample pixels: TL=0x" << std::hex << sample1 
                  << " MID=0x" << sample2 << std::dec << std::endl;
    }
    
    SDL_UpdateTexture(texture, nullptr, pixel_buffer, SCREEN_WIDTH * sizeof(uint32_t));
}

void Display::present(bool playing) {
    ImGui_ImplSDLRenderer2_NewFrame();
    ImGui_ImplSDL2_NewFrame();
    ImGui::NewFrame();

    const bool fullscreen = isFullscreen();
    const bool show_menu = !fullscreen || !playing || SDL_GetTicks() - mouse_time < 2000 ||
                           ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel);
    // In fullscreen the menu lies over the picture instead of pushing it down
    const float menuHeight = fullscreen ? 0 : ImGui::GetFrameHeight();
    if (show_menu) drawMenu();
    else ImGui::SetMouseCursor(ImGuiMouseCursor_None);
    if (!notice.empty() && SDL_GetTicks() - notice_time < 2000) {
        const ImVec2 size = ImGui::CalcTextSize(notice.c_str());
        const float pad = ImGui::GetStyle().FramePadding.x;
        const ImVec2 at(2 * pad, ImGui::GetIO().DisplaySize.y - size.y - 2 * pad);
        ImDrawList* draw = ImGui::GetForegroundDrawList();
        draw->AddRectFilled(ImVec2(at.x - pad, at.y - pad), ImVec2(at.x + size.x + pad, at.y + size.y + pad),
                            IM_COL32(0, 0, 0, 200));
        draw->AddText(at, IM_COL32_WHITE, notice.c_str());
    }
    ImGui::Render();

    const ImGuiIO& io = ImGui::GetIO();
    SDL_RenderSetScale(renderer, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer);
    if (has_picture) {
        // The largest 3:2 picture that fits below the menu, centred
        const float width = io.DisplaySize.x, height = io.DisplaySize.y - menuHeight;
        const float scale = std::min(width / SCREEN_WIDTH, height / SCREEN_HEIGHT);
        const SDL_FRect target = {(width - SCREEN_WIDTH * scale) / 2,
                                  menuHeight + (height - SCREEN_HEIGHT * scale) / 2,
                                  SCREEN_WIDTH * scale, SCREEN_HEIGHT * scale};
        SDL_RenderCopyF(renderer, texture, nullptr, &target);
    }
    ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer);
    SDL_RenderPresent(renderer);
}

void Display::drawMenu() {
    if (!ImGui::BeginMainMenuBar()) return;
    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("Load ROM...", "Ctrl+O")) request(Request::LoadRom);
        ImGui::Separator();
        if (ImGui::MenuItem("Exit")) quit = true;
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Emulation")) {
        ImGui::BeginDisabled(!emulation.loaded);
        ImGui::MenuItem("Pause", "Ctrl+P", &emulation.paused);
        const auto hold = [](const std::string& key) { return key.empty() ? key : "Hold " + key; };
        ImGui::MenuItem("Fast forward", hold(emulation.fastForwardKey).c_str(), &emulation.fastForward);
        ImGui::MenuItem("Rewind", hold(emulation.rewindKey).c_str(), &emulation.rewind);
        if (ImGui::MenuItem("Stop", "Ctrl+W")) request(Request::Stop);
        ImGui::Separator();
        if (ImGui::MenuItem("Save state", "F5")) request(Request::SaveState);
        if (ImGui::MenuItem("Load state", "F9")) request(Request::LoadState);
        if (ImGui::BeginMenu("State slot (F1)")) {
            for (int slot = 1; slot <= 9; slot++) {
                const std::string label = "Slot " + std::to_string(slot);
                if (ImGui::MenuItem(label.c_str(), nullptr, emulation.slot == slot)) emulation.slot = slot;
            }
            ImGui::EndMenu();
        }
        ImGui::EndDisabled();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Settings")) {
        if (ImGui::MenuItem("Controls...")) request(Request::Controls);
        if (ImGui::MenuItem("Fullscreen", "F11", isFullscreen())) setFullscreen(!isFullscreen());
        ImGui::EndMenu();
    }
    ImGui::EndMainMenuBar();
}

void Display::notify(const std::string& message) {
    notice = message;
    notice_time = SDL_GetTicks();
}

bool Display::isFullscreen() const {
    return SDL_GetWindowFlags(window) & SDL_WINDOW_FULLSCREEN;
}

void Display::setFullscreen(bool on) {
    // Desktop fullscreen: the screen keeps its resolution, the picture is scaled
    if (SDL_SetWindowFullscreen(window, on ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0) < 0) {
        std::cerr << "Cannot change fullscreen: " << SDL_GetError() << std::endl;
    }
}

void Display::showError(const std::string& message) const {
    std::cerr << message << std::endl;
    SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "GBA Emulator", message.c_str(), window);
}

void Display::handleEvent(const SDL_Event& e) {
    ImGui_ImplSDL2_ProcessEvent(&e);
    const Uint32 id = SDL_GetWindowID(window);
    if (e.type == SDL_QUIT) {
        quit = true;
    }
    // With the Controls window also open, closing this one sends no SDL_QUIT
    else if (e.type == SDL_WINDOWEVENT && e.window.windowID == id && e.window.event == SDL_WINDOWEVENT_CLOSE) {
        quit = true;
    }
    else if ((e.type == SDL_MOUSEMOTION && e.motion.windowID == id) ||
             (e.type == SDL_MOUSEBUTTONDOWN && e.button.windowID == id)) {
        mouse_time = SDL_GetTicks();
    }
    else if (e.type == SDL_KEYDOWN && e.key.windowID == id && !e.key.repeat) {
        const SDL_Scancode key = e.key.keysym.scancode;
        const bool ctrl = e.key.keysym.mod & KMOD_CTRL;
        if (ctrl && key == SDL_SCANCODE_O) request(Request::LoadRom);
        else if (ctrl && key == SDL_SCANCODE_P) emulation.paused = emulation.loaded && !emulation.paused;
        else if (ctrl && key == SDL_SCANCODE_W) request(Request::Stop);
        else if (key == SDL_SCANCODE_F1) request(Request::NextSlot);
        else if (key == SDL_SCANCODE_F5) request(Request::SaveState);
        else if (key == SDL_SCANCODE_F9) request(Request::LoadState);
        else if (key == SDL_SCANCODE_F11) setFullscreen(!isFullscreen());
        else if (key == SDL_SCANCODE_ESCAPE) setFullscreen(false);
        else if (e.key.keysym.sym == SDLK_r && (e.key.keysym.mod & KMOD_ALT)) debug_toggle_requested = true;
    }
}

bool Display::should_close() const {
    return quit;
}
