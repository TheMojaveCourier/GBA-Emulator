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

void Display::present() {
    ImGui_ImplSDLRenderer2_NewFrame();
    ImGui_ImplSDL2_NewFrame();
    ImGui::NewFrame();

    const float menuHeight = ImGui::GetFrameHeight();
    if (ImGui::BeginMainMenuBar()) {
        if (ImGui::BeginMenu("File")) {
            if (ImGui::MenuItem("Load ROM...", "Ctrl+O")) load_requested = true;
            ImGui::EndMenu();
        }
        ImGui::EndMainMenuBar();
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

void Display::showError(const std::string& message) const {
    std::cerr << message << std::endl;
    SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "GBA Emulator", message.c_str(), window);
}

void Display::handle_events() {
    SDL_Event e;
    static bool alt_pressed = false;
    
    while (SDL_PollEvent(&e) != 0) {
        ImGui_ImplSDL2_ProcessEvent(&e);
        if (e.type == SDL_QUIT) {
            quit = true;
        }
        else if (e.type == SDL_KEYDOWN) {
            if (e.key.keysym.scancode == SDL_SCANCODE_O && (e.key.keysym.mod & KMOD_CTRL) && !e.key.repeat) {
                load_requested = true;
            }
            // Track Alt key state
            if (e.key.keysym.sym == SDLK_LALT || e.key.keysym.sym == SDLK_RALT) {
                alt_pressed = true;
            }
            // Check for R key when Alt is pressed
            else if (alt_pressed && e.key.keysym.sym == SDLK_r) {
                debug_toggle_requested = true;
            }
        }
        else if (e.type == SDL_KEYUP) {
            // Release Alt key state
            if (e.key.keysym.sym == SDLK_LALT || e.key.keysym.sym == SDLK_RALT) {
                alt_pressed = false;
            }
        }
    }
}

uint16_t Display::pressed_keys() const {
    // Scancodes are physical key positions, so the keyboard language does not matter
    static const struct { SDL_Scancode key; uint16_t button; } bindings[] = {
        {SDL_SCANCODE_Z,        0x001},  // A
        {SDL_SCANCODE_X,        0x002},  // B
        {SDL_SCANCODE_LSHIFT,   0x004},  // Select
        {SDL_SCANCODE_RSHIFT,   0x004},
        {SDL_SCANCODE_RETURN,   0x008},  // Start
        {SDL_SCANCODE_KP_ENTER, 0x008},
        {SDL_SCANCODE_RIGHT,    0x010},
        {SDL_SCANCODE_LEFT,     0x020},
        {SDL_SCANCODE_UP,       0x040},
        {SDL_SCANCODE_DOWN,     0x080},
        {SDL_SCANCODE_D,        0x100},  // R
        {SDL_SCANCODE_A,        0x200},  // L
    };
    const Uint8* state = SDL_GetKeyboardState(nullptr);
    uint16_t pressed = 0;
    for (const auto& binding : bindings) {
        if (state[binding.key]) pressed |= binding.button;
    }
    // A real D-pad cannot hold opposite directions; like mGBA, report neither
    if ((pressed & 0x030) == 0x030) pressed &= ~0x030;
    if ((pressed & 0x0C0) == 0x0C0) pressed &= ~0x0C0;
    return pressed;
}

bool Display::should_close() const {
    return quit;
}
