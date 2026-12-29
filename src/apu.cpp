#include "apu.h"
#include "state.h"
#include <algorithm>

namespace {

constexpr int CYCLES_PER_SAMPLE = 16777216 / APU::SAMPLE_RATE;

// Byte offsets of each PSG channel's registers
constexpr uint32_t LENGTH[4]    = {0x62, 0x68, 0x72, 0x78};  // also the square duty
constexpr uint32_t ENVELOPE[4]  = {0x63, 0x69, 0x73, 0x79};  // wave: volume only
constexpr uint32_t FREQUENCY[4] = {0x64, 0x6C, 0x74, 0x7C};
constexpr uint32_t CONTROL[4]   = {0x65, 0x6D, 0x75, 0x7D};

// The eight steps of each square wave duty, first step in bit 7
constexpr uint8_t DUTY[4] = {0x01, 0x81, 0x87, 0x7E};

}  // namespace

void APU::serialize(StateStream& state) {
    for (Channel& c : channels) state.values(c.on, c.high, c.length, c.volume, c.envelopeTimer, c.cycles, c.position);
    for (Fifo& f : fifos) state.values(f.data, f.first, f.size, f.sample);
    state.values(waveRam, sweepFrequency, sweepTimer, sweepEnabled, sampleCycles, sequencerSamples, sequencerStep);
}

void APU::write(uint32_t offset, uint8_t value) {
    // While the master switch is off, the PSG registers stay zero
    if (offset <= 0x81 && !enabled()) return;

    if (offset >= 0xA0) {  // FIFO A at 0xA0-0xA3, FIFO B at 0xA4-0xA7
        Fifo& fifo = fifos[(offset >> 2) & 1];
        if (fifo.size < 32) fifo.data[(fifo.first + fifo.size++) % 32] = value;
        return;
    }
    if (offset >= 0x90) {  // the CPU sees the wave bank that is not being played
        waveRam[!(io[0x70] & 0x40)][offset - 0x90] = value;
        io[offset] = value;
        return;
    }
    if (offset == 0x84) {  // only the master switch is writable
        if (!(value & 0x80)) {
            std::fill(io + 0x60, io + 0x82, 0);
            for (Channel& channel : channels) channel = Channel();
            updateWaveWindow();
        } else if (!enabled()) {
            sequencerStep = 0;
        }
        io[0x84] = value & 0x80;
        updateStatus();
        return;
    }
    if (offset == 0x83) {  // the FIFO reset bits are not stored
        if (value & 0x08) fifos[0].size = 0;
        if (value & 0x80) fifos[1].size = 0;
        value &= ~0x88;
    }

    io[offset] = value;

    const int index = (offset - 0x60) / 8;  // PSG channel of the registers below 0x80
    switch (offset) {
        case 0x62: case 0x68: case 0x78:
            channels[index].length = 64 - (value & 0x3F);
            break;
        case 0x72:
            channels[2].length = 256 - value;
            break;
        case 0x63: case 0x69: case 0x79: case 0x70:
            if (!dacEnabled(index)) channels[index].on = false;
            if (offset == 0x70) updateWaveWindow();
            break;
        case 0x65: case 0x6D: case 0x75: case 0x7D:
            io[offset] = value & 0x7F;  // the trigger bit is write-only
            if (value & 0x80) trigger(index);
            break;
    }
    updateStatus();
}

void APU::step(int cycles) {
    sampleCycles += cycles;
    while (sampleCycles >= CYCLES_PER_SAMPLE) {
        sampleCycles -= CYCLES_PER_SAMPLE;
        if (++sequencerSamples == SAMPLE_RATE / 512) {  // the sequencer runs at 512 Hz
            sequencerSamples = 0;
            clockSequencer();
        }
        for (int i = 0; i < 4; i++) advance(i);
        mix();
    }
}

int APU::timerOverflow(int timer) {
    if (!enabled()) return 0;

    int wanted = 0;
    for (int i = 0; i < 2; i++) {
        const int control = io[0x83] >> (i * 4);  // right, left, timer select
        if (!(control & 3) || ((control >> 2) & 1) != timer) continue;

        Fifo& fifo = fifos[i];
        fifo.sample = 0;
        if (fifo.size) {
            fifo.sample = static_cast<int8_t>(fifo.data[fifo.first]);
            fifo.first = (fifo.first + 1) % 32;
            fifo.size--;
        }
        if (fifo.size <= 16) wanted |= 1 << i;
    }
    return wanted;
}

bool APU::dacEnabled(int index) const {
    // Initial volume 0 with a decreasing envelope switches the channel off
    return index == 2 ? io[0x70] & 0x80 : io[ENVELOPE[index]] & 0xF8;
}

int APU::frequency(int index) const {
    return io[FREQUENCY[index]] | ((io[CONTROL[index]] & 7) << 8);
}

void APU::trigger(int index) {
    Channel& channel = channels[index];
    channel.on = dacEnabled(index);
    if (!channel.length) channel.length = index == 2 ? 256 : 64;
    channel.cycles = 0;

    if (index == 2) {
        channel.position = 0;
    } else {
        channel.volume = io[ENVELOPE[index]] >> 4;
        channel.envelopeTimer = io[ENVELOPE[index]] & 7;
    }
    if (index == 3) {
        channel.position = (io[0x7C] & 0x08) ? 0x7F : 0x7FFF;
        channel.high = false;
    }
    if (index == 0) {
        const int time = (io[0x60] >> 4) & 7, shift = io[0x60] & 7;
        sweepFrequency = frequency(0);
        sweepTimer = time ? time : 8;
        sweepEnabled = time || shift;
        if (shift && sweepTarget() > 2047) channel.on = false;
    }
}

void APU::clockSequencer() {
    if (!enabled()) return;
    sequencerStep = (sequencerStep + 1) & 7;

    if (!(sequencerStep & 1)) {  // length counters, 256 Hz
        for (int i = 0; i < 4; i++) {
            Channel& channel = channels[i];
            if ((io[CONTROL[i]] & 0x40) && channel.length && --channel.length == 0) {
                channel.on = false;
            }
        }
    }
    if (sequencerStep == 2 || sequencerStep == 6) clockSweep();  // 128 Hz
    if (sequencerStep == 7) {  // envelopes, 64 Hz
        for (int i : {0, 1, 3}) {
            Channel& channel = channels[i];
            const int period = io[ENVELOPE[i]] & 7;
            if (!period || --channel.envelopeTimer > 0) continue;
            channel.envelopeTimer = period;
            const int next = channel.volume + ((io[ENVELOPE[i]] & 0x08) ? 1 : -1);
            if (next >= 0 && next <= 15) channel.volume = next;
        }
    }
    updateStatus();
}

int APU::sweepTarget() const {
    const int change = sweepFrequency >> (io[0x60] & 7);
    return (io[0x60] & 0x08) ? sweepFrequency - change : sweepFrequency + change;
}

void APU::clockSweep() {
    if (!sweepEnabled || --sweepTimer > 0) return;
    const int time = (io[0x60] >> 4) & 7;
    sweepTimer = time ? time : 8;
    if (!time) return;

    const int target = sweepTarget();
    if (target > 2047) {
        channels[0].on = false;
    } else if (io[0x60] & 7) {
        sweepFrequency = target;
        io[0x64] = target & 0xFF;
        io[0x65] = (io[0x65] & ~0x07) | (target >> 8);
        if (sweepTarget() > 2047) channels[0].on = false;
    }
}

// Moves a channel's waveform on by the time of one output sample
void APU::advance(int index) {
    Channel& channel = channels[index];
    if (!channel.on) return;

    int period;  // cycles per waveform step
    if (index == 3) {
        const int ratio = io[0x7C] & 7;
        period = (ratio ? 64 * ratio : 32) << (io[0x7C] >> 4);
    } else {
        period = (index == 2 ? 8 : 16) * (2048 - frequency(index));
    }
    channel.cycles += CYCLES_PER_SAMPLE;
    int steps = channel.cycles / period;
    channel.cycles %= period;

    if (index == 3) {
        while (steps--) {
            channel.high = channel.position & 1;
            channel.position >>= 1;
            if (channel.high) channel.position ^= (io[0x7C] & 0x08) ? 0x60 : 0x6000;
        }
    } else if (index == 2) {
        channel.position = (channel.position + steps) % ((io[0x70] & 0x20) ? 64 : 32);
    } else {
        channel.position = (channel.position + steps) & 7;
        channel.high = (DUTY[io[LENGTH[index]] >> 6] >> (7 - channel.position)) & 1;
    }
}

// Current output of a PSG channel, centred on zero: up to +-60
int APU::level(int index) const {
    const Channel& channel = channels[index];
    if (!channel.on) return 0;
    if (index != 2) return (channel.high ? 4 : -4) * channel.volume;

    // 32 digits of the selected bank, then of the other one in 64 digit mode
    const int bank = ((io[0x70] >> 6) ^ (channel.position >> 5)) & 1;
    const uint8_t byte = waveRam[bank][(channel.position >> 1) & 15];
    const int digit = (channel.position & 1) ? byte & 0x0F : byte >> 4;

    static constexpr int volumes[4] = {0, 4, 2, 1};  // mute, 100%, 50%, 25%
    const int volume = (io[0x73] & 0x80) ? 3 : volumes[(io[0x73] >> 5) & 3];
    return (digit * 2 - 15) * volume;
}

void APU::mix() {
    int left = 0, right = 0;
    if (enabled()) {
        for (int i = 0; i < 4; i++) {
            const int output = level(i);
            if (io[0x81] & (0x01 << i)) right += output;
            if (io[0x81] & (0x10 << i)) left += output;
        }
        // Master volume, then the PSG ratio of 25, 50 or 100%
        const int shift = 4 - std::min(io[0x82] & 3, 2);
        left = (left * (((io[0x80] >> 4) & 7) + 1)) >> shift;
        right = (right * ((io[0x80] & 7) + 1)) >> shift;

        for (int i = 0; i < 2; i++) {
            const int output = fifos[i].sample * ((io[0x82] & (0x04 << i)) ? 4 : 2);
            if (io[0x83] & (0x01 << (i * 4))) right += output;
            if (io[0x83] & (0x02 << (i * 4))) left += output;
        }
    }

    // Like the hardware, add the bias and clip to 10 bits
    const int bias = (io[0x88] | (io[0x89] << 8)) & 0x3FF;
    for (int side : {left, right}) {
        samples.push_back((std::clamp(side + bias, 0, 0x3FF) - bias) * 48);
    }
}

// SOUNDCNT_X bits 0-3 show which PSG channels are playing
void APU::updateStatus() {
    uint8_t status = io[0x84] & 0x80;
    for (int i = 0; i < 4; i++) {
        if (channels[i].on) status |= 1 << i;
    }
    io[0x84] = status;
}

void APU::updateWaveWindow() {
    std::copy_n(waveRam[!(io[0x70] & 0x40)], 16, io + 0x90);
}
