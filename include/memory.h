// memory.h
#ifndef MEMORY_H
#define MEMORY_H

#include <cstdint>
#include <vector>
#include <stdexcept>
#include "debug.h"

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
// Forward declaration instead of including cpu.h
class CPU;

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
    void setIME(bool value);
    bool getIME() const;
    void setDebugEnabled(bool enable) { debugEnabled = enable; }
    void setDebugger(DebugTracer* tracer) { debugger = tracer; }
    void executeDMA(int dma_id);
    // Timer tick method to call in main loop
    void tickTimers(int cycles);
    void raiseInterrupt(uint16_t mask);
    
private:
    std::vector<uint8_t> bios;
    std::vector<uint8_t> wramOnboard;
    std::vector<uint8_t> wramOnChip;
    std::vector<uint8_t> ioRegisters;
    std::vector<uint8_t> paletteRam;
    std::vector<uint8_t> vram;
    std::vector<uint8_t> oam;
    std::vector<uint8_t> rom;
    bool debugDISPCNT = false;
    bool debugVRAM = false;
    bool debugEnabled = false;
    DebugTracer* debugger = nullptr;
    bool ime = false;
    
    bool isValidWriteAddress(uint32_t address) const;
    
    // Timer related fields
    uint16_t timer_value[4] = {0};
    uint16_t timer_reload[4] = {0};
    bool timer_running[4] = {false};
    
    // Optional: DMA state tracking
    struct DMA_State {
        uint32_t source;
        uint32_t destination;
        uint16_t control;
        bool active;
    };
    
    DMA_State dma[4];
};

#endif // MEMORY_H
