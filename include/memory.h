// memory.h
#ifndef MEMORY_H
#define MEMORY_H

#include <cstdint>
#include <vector>
#include <stdexcept>
#include "apu.h"
#include "debug.h"
#include "save.h"

// Memory-mapped IO registers
constexpr uint32_t REG_DISPCNT  = 0x04000000;  // Display control
constexpr uint32_t REG_VCOUNT   = 0x04000006;  // Vertical counter
constexpr uint32_t REG_IE       = 0x04000200;  // Interrupt Enable
constexpr uint32_t REG_IF       = 0x04000202;  // Interrupt Flags
constexpr uint32_t REG_IME      = 0x04000208;  // Interrupt Master Enable
constexpr uint32_t REG_BG0CNT   = 0x04000008;
constexpr uint32_t REG_BG1CNT   = 0x0400000A;
constexpr uint32_t REG_BG2CNT   = 0x0400000C;
constexpr uint32_t REG_BG3CNT   = 0x0400000E;
constexpr uint32_t REG_DISPSTAT = 0x04000004;

// Interrupt bits in IE/IF
constexpr uint16_t IRQ_VBLANK = 1 << 0;
constexpr uint16_t IRQ_HBLANK = 1 << 1;
constexpr uint16_t IRQ_VCOUNT = 1 << 2;
constexpr uint16_t IRQ_TIMER0 = 1 << 3;  // timers 0-3 use bits 3-6
constexpr uint16_t IRQ_DMA0   = 1 << 8;  // DMA 0-3 use bits 8-11

// DMA start timing (DMAxCNT_H bits 12-13)
constexpr int DMA_IMMEDIATE = 0;
constexpr int DMA_VBLANK = 1;
constexpr int DMA_HBLANK = 2;
constexpr int DMA_SPECIAL = 3;  // sound FIFO refills on DMA 1 and 2

// Forward declaration instead of including cpu.h
class CPU;
class StateStream;

class Memory {
public:
    Memory();
    uint8_t read8(uint32_t address);
    uint16_t read16(uint32_t address);
    uint32_t read32(uint32_t address);
    void write8(uint32_t address, uint8_t value);
    void write16(uint32_t address, uint16_t value);
    void write32(uint32_t address, uint32_t value);
    void loadRom(const std::vector<uint8_t>& romData);
    void debugLogVRAMWrites(bool enable) { debugVRAM = enable; }
    void debugLogDISPCNTWrites(bool enable) { debugDISPCNT = enable; }
    void debugLogVRAM(bool enable) { debugVRAM = enable; }
    void setDebugEnabled(bool enable) { debugEnabled = enable; }
    void setDebugger(DebugTracer* tracer) { debugger = tracer; }
    // Timer tick method to call in main loop
    void tickTimers(int cycles);
    // Run the enabled DMA channels waiting for this start timing
    void triggerDMA(int timing);
    void raiseInterrupt(uint16_t mask);
    APU& sound() { return apu; }
    SaveMemory& save() { return saveMemory; }
    // RAM, registers, sound and save chip, for savestates and rewind
    void serialize(StateStream& state, bool restoreSave);

    // Affine reference points written since the last call, so the PPU can
    // reload them. Bits 0-3 are BG2X, BG2Y, BG3X, BG3Y.
    uint8_t takeAffineWrites() {
        const uint8_t written = affineWrites;
        affineWrites = 0;
        return written;
    }

    // IO register access for the emulated hardware (no write side effects)
    uint16_t io16(uint32_t offset) const;
    void setIO16(uint32_t offset, uint16_t value);
    uint16_t pendingInterrupts() const { return io16(0x200) & io16(0x202) & 0x3FFF; }

    // Instruction fetch from the BIOS; updates the value seen by data reads
    uint32_t fetchBios(uint32_t address);
    void setBiosLatch(uint32_t value) { biosLatch = value; }
    
private:
    std::vector<uint8_t> bios;
    std::vector<uint8_t> wramOnboard;
    std::vector<uint8_t> wramOnChip;
    std::vector<uint8_t> ioRegisters;
    std::vector<uint8_t> paletteRam;
    std::vector<uint8_t> vram;
    std::vector<uint8_t> oam;
    std::vector<uint8_t> rom;
    APU apu;  // keeps its registers in ioRegisters, so it is declared after it
    SaveMemory saveMemory;
    bool debugDISPCNT = false;
    bool debugVRAM = false;
    bool debugEnabled = false;
    DebugTracer* debugger = nullptr;
    // Outside the BIOS, its reads return the last opcode fetched from it
    uint32_t biosLatch = 0xE129F000;  // value after startup
    uint8_t affineWrites = 0;

    // Byte pointer for the RAM regions (with hardware mirroring), or nullptr
    uint8_t* ramAt(uint32_t address);
    // Pointer to `size` readable bytes at an aligned address, or nullptr
    const uint8_t* readable(uint32_t address, uint32_t size);
    uint32_t biosWord(uint32_t address) const;
    void writeIO8(uint32_t offset, uint8_t value);
    void writeIO16(uint32_t offset, uint16_t value);
    void writeDMAControl(int id, uint16_t value);
    uint32_t dmaAddress(int id, bool destination) const;
    uint32_t dmaCount(int id) const;
    void runDMA(int id);
    void refillSoundFifos(int wanted);  // bit 0 = FIFO A, bit 1 = FIFO B

    // Timers: the live counter is kept in the TMxCNT_L IO register
    uint16_t timer_reload[4] = {0};
    uint32_t timer_cycles[4] = {0};  // cycles not yet turned into ticks

    // Internal DMA registers, latched when a channel is enabled
    struct DMA_State {
        uint32_t source;
        uint32_t destination;
        uint32_t count;
    };

    DMA_State dma[4] = {};
};

#endif // MEMORY_H
