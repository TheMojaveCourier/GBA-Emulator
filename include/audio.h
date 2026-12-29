// audio.h
#ifndef AUDIO_H
#define AUDIO_H

#include <cstdint>
#include <vector>

// Plays the emulated sound and keeps the emulator at the speed of a real GBA
class Audio {
public:
    explicit Audio(int sampleRate);
    ~Audio();
    // Queues one frame of interleaved stereo and waits until it is time for the next
    void play(const std::vector<int16_t>& samples);
    void waitForNextFrame();  // the same wait, for frames without sound (rewind)

private:
    uint32_t device = 0;     // SDL audio device, 0 if there is none
    uint64_t nextFrame = 0;  // used to pace the frames by the clock
};

#endif // AUDIO_H
