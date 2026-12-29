// apu.h
#ifndef APU_H
#define APU_H

#include <array>
#include <cstdint>
#include <vector>

class StateStream;

// Sound: the four Game Boy style (PSG) channels and the two DMA sample FIFOs,
// as described in GBATEK, "GBA Sound Controller"
class APU {
public:
    static constexpr int SAMPLE_RATE = 32768;  // the GBA's default output rate

    explicit APU(uint8_t* io) : io(io) {}
    // A byte written to the sound registers, 0x060-0x0A7
    void write(uint32_t offset, uint8_t value);
    // Advances by `cycles`, appending the finished stereo frames to `samples`
    void step(int cycles);
    // Timer 0 or 1 overflowed: plays the next byte of the FIFOs it drives.
    // Returns the FIFOs that want more data (bit 0 = A, bit 1 = B).
    int timerOverflow(int timer);
    void serialize(StateStream& state);

    std::vector<int16_t> samples;  // interleaved left/right, cleared by the caller

private:
    struct Channel {  // square 1, square 2, wave or noise
        bool on = false;
        bool high = false;      // square and noise output
        int length = 0;
        int volume = 0;         // envelope volume (not used by the wave channel)
        int envelopeTimer = 0;
        int cycles = 0;         // not yet turned into waveform steps
        int position = 0;       // duty step, wave digit or noise shift register
    };

    struct Fifo {
        std::array<uint8_t, 32> data{};
        int first = 0;
        int size = 0;
        int8_t sample = 0;      // the byte being played
    };

    uint8_t* io;  // the IO register bytes, which this class owns for 0x060-0x0A7
    Channel channels[4];
    Fifo fifos[2];
    uint8_t waveRam[2][16] = {};
    int sweepFrequency = 0;
    int sweepTimer = 0;
    bool sweepEnabled = false;
    int sampleCycles = 0;
    int sequencerSamples = 0;
    int sequencerStep = 0;

    bool enabled() const { return io[0x84] & 0x80; }
    bool dacEnabled(int channel) const;
    int frequency(int channel) const;
    void trigger(int channel);
    void clockSequencer();
    void clockSweep();
    int sweepTarget() const;
    void advance(int channel);
    int level(int channel) const;
    void mix();
    void updateStatus();
    void updateWaveWindow();
};

#endif // APU_H
