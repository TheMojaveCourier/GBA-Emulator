#include "display.h"
#include <SDL2/SDL.h>
#include <stdexcept>
#include <iostream>

Display::Display() : quit(false) {
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        throw std::runtime_error("SDL could not initialize! SDL_Error: " + std::string(SDL_GetError()));
    }

    window = SDL_CreateWindow("GBA Emulator", SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED,
                              SCREEN_WIDTH * WINDOW_SCALE, SCREEN_HEIGHT * WINDOW_SCALE, SDL_WINDOW_SHOWN);
    if (!window) {
        throw std::runtime_error("Window could not be created! SDL_Error: " + std::string(SDL_GetError()));
    }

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
}

Display::~Display() {
    SDL_DestroyTexture(texture);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
}

void Display::update(const uint32_t* pixel_buffer) {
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
    SDL_RenderClear(renderer);
    SDL_RenderCopy(renderer, texture, nullptr, nullptr);
    SDL_RenderPresent(renderer);
}

void Display::handle_events() {
    SDL_Event e;
    static bool alt_pressed = false;
    
    while (SDL_PollEvent(&e) != 0) {
        if (e.type == SDL_QUIT) {
            quit = true;
        }
        else if (e.type == SDL_KEYDOWN) {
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
