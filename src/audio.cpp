#include "audio.h"
#include <SDL2/SDL.h>
#include <iostream>

namespace {
// Sound waiting to be played: higher adds delay, lower risks crackling
constexpr uint32_t MAX_QUEUED_BYTES = 1536 * 2 * sizeof(int16_t);
}

Audio::Audio(int sampleRate) {
    SDL_AudioSpec spec = {};
    spec.freq = sampleRate;
    spec.format = AUDIO_S16SYS;
    spec.channels = 2;
    spec.samples = 512;

    if (SDL_InitSubSystem(SDL_INIT_AUDIO) == 0) {
        device = SDL_OpenAudioDevice(nullptr, 0, &spec, nullptr, 0);
    }
    if (!device) {
        std::cerr << "[AUDIO] No sound: " << SDL_GetError() << std::endl;
        return;
    }
    SDL_PauseAudioDevice(device, 0);
}

Audio::~Audio() {
    if (device) SDL_CloseAudioDevice(device);
}

void Audio::play(const std::vector<int16_t>& samples) {
    if (!device) {
        waitForNextFrame();
        return;
    }

    SDL_QueueAudio(device, samples.data(), samples.size() * sizeof(int16_t));

    // The sound card drains the queue at the real speed, so waiting for it sets ours
    const uint32_t start = SDL_GetTicks();
    while (SDL_GetQueuedAudioSize(device) > MAX_QUEUED_BYTES) {
        if (SDL_GetTicks() - start > 500) {
            std::cerr << "[AUDIO] The sound device stopped playing" << std::endl;
            SDL_CloseAudioDevice(device);
            device = 0;
            return;
        }
        SDL_Delay(1);
    }
}

// A frame is 280896 cycles of the 16777216 Hz clock (59.73 per second)
void Audio::waitForNextFrame() {
    const uint64_t frequency = SDL_GetPerformanceFrequency();
    const uint64_t frameTicks = frequency * 280896 / 16777216;
    const uint64_t now = SDL_GetPerformanceCounter();

    nextFrame += frameTicks;
    if (now < nextFrame) {
        SDL_Delay((nextFrame - now) * 1000 / frequency);
    } else if (now - nextFrame > 4 * frameTicks) {
        nextFrame = now;  // too far behind: do not rush to catch up
    }
}
