#include "memory.h"
#include "debug.h"
#include "state.h"
#include <iostream>
#include <stdexcept>
#include <iomanip>

namespace {

// Save memory, at 0x0E000000-0x0FFFFFFF. Its bus is 8 bits wide, so wider
// accesses use only the byte at the unaligned address.
bool isSaveAddress(uint32_t address) {
    return (address & 0x0E000000) == 0x0E000000;
}

}  // namespace

Memory::Memory()
    : bios(16 * 1024),
      wramOnboard(256 * 1024),  // Fixed size (256KB)
      wramOnChip(32 * 1024),    // Fixed size (32KB)
      ioRegisters(1 * 1024),
      paletteRam(1 * 1024),
      vram(96 * 1024),
      oam(1 * 1024),
      rom(),
      apu(ioRegisters.data()) {
    // Minimal BIOS: only the IRQ handler, which calls the function at [0x03007FFC].
    // The word at 0x144 is what BIOS reads return after an interrupt.
    static const struct { uint32_t address, opcode; } code[] = {
        {0x018, 0xEA000042},  // b     0x128
        {0x128, 0xE92D500F},  // stmfd sp!, {r0-r3, r12, lr}
        {0x12C, 0xE3A00301},  // mov   r0, #0x04000000
        {0x130, 0xE28FE000},  // add   lr, pc, #0
        {0x134, 0xE510F004},  // ldr   pc, [r0, #-4]
        {0x138, 0xE8BD500F},  // ldmfd sp!, {r0-r3, r12, lr}
        {0x13C, 0xE25EF004},  // subs  pc, lr, #4
        {0x144, 0xE55EC002},
    };
    for (const auto& word : code) {
        for (int i = 0; i < 4; i++) {
            bios[word.address + i] = (word.opcode >> (i * 8)) & 0xFF;
        }
    }

    setIO16(0x130, 0x03FF);  // KEYINPUT: 0 means pressed, so no button is held

    // The BIOS leaves the BG2/BG3 matrices (PA and PD) as identity
    for (uint32_t offset : {0x020, 0x026, 0x030, 0x036}) {
        setIO16(offset, 0x0100);
    }
    setIO16(0x088, 0x0200);  // and the sound bias at its middle level
}

void Memory::serialize(StateStream& state, bool restoreSave) {
    for (auto* region : {&wramOnboard, &wramOnChip, &ioRegisters, &paletteRam, &vram, &oam}) {
        state.bytes(region->data(), region->size());
    }
    state.values(biosLatch, affineWrites, timer_reload, timer_cycles, dma);
    apu.serialize(state);
    saveMemory.serialize(state, restoreSave);
}

uint8_t* Memory::ramAt(uint32_t address) {
    switch ((address >> 24) & 0x0F) {
        case 0x2: return &wramOnboard[address & 0x3FFFF];
        case 0x3: return &wramOnChip[address & 0x7FFF];
        case 0x5: return &paletteRam[address & 0x3FF];
        case 0x6: {
            // 96KB, mirrored every 128KB with 0x18000-0x1FFFF repeating 0x10000-0x17FFF
            uint32_t offset = address & 0x1FFFF;
            if (offset >= 0x18000) offset -= 0x8000;
            return &vram[offset];
        }
        case 0x7: return &oam[address & 0x3FF];
        default:  return nullptr;
    }
}

const uint8_t* Memory::readable(uint32_t address, uint32_t size) {
    if (address >= 0x08000000 && address < 0x0E000000) {
        // Cartridge ROM, mirrored at 0x08, 0x0A and 0x0C
        uint32_t offset = address & 0x01FFFFFF;
        return offset + size <= rom.size() ? &rom[offset] : nullptr;
    }
    if (address >= 0x04000000 && address < 0x04000400) {
        return &ioRegisters[address & 0x3FF];
    }
    return ramAt(address);
}

uint8_t Memory::read8(uint32_t address) {
    address &= 0x0FFFFFFF;
    if (address < 0x4000) {
        return (biosLatch >> ((address & 3) * 8)) & 0xFF;
    }
    if (isSaveAddress(address)) return saveMemory.read(address);
    const uint8_t* p = readable(address, 1);
    return p ? p[0] : 0;
}

uint16_t Memory::read16(uint32_t address) {
    if (isSaveAddress(address)) return saveMemory.read(address) * 0x0101;
    address &= 0x0FFFFFFE;
    if (saveMemory.isEeprom(address)) return saveMemory.readEepromBit();
    if (address < 0x4000) {
        return (biosLatch >> ((address & 2) * 8)) & 0xFFFF;
    }
    const uint8_t* p = readable(address, 2);
    return p ? p[0] | (p[1] << 8) : 0;
}

uint32_t Memory::read32(uint32_t address) {
    if (isSaveAddress(address)) return saveMemory.read(address) * 0x01010101u;
    address &= 0x0FFFFFFC;
    if (address < 0x4000) {
        return biosLatch;
    }
    const uint8_t* p = readable(address, 4);
    return p ? p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<uint32_t>(p[3]) << 24) : 0;
}

uint32_t Memory::biosWord(uint32_t address) const {
    address &= 0x3FFC;
    return bios[address] | (bios[address + 1] << 8) | (bios[address + 2] << 16) |
           (static_cast<uint32_t>(bios[address + 3]) << 24);
}

uint32_t Memory::fetchBios(uint32_t address) {
    biosLatch = biosWord(address + 8);  // the pipeline has already fetched this far
    return biosWord(address);
}

void Memory::write8(uint32_t address, uint8_t value) {
    address &= 0x0FFFFFFF;
    if (debugger) {
        debugger->traceMemoryAccess(address, value, true, 1);
    }

    switch (address >> 24) {
        case 0x02:
        case 0x03:
            *ramAt(address) = value;
            break;
        case 0x04:
            if (address < 0x04000400) writeIO8(address & 0x3FF, value);
            break;
        case 0x05:
            // 8-bit writes to palette RAM store the byte in both halves
            write16(address, value * 0x0101);
            break;
        case 0x06: {
            // Same for BG VRAM, but OBJ VRAM ignores 8-bit writes
            uint32_t objStart = (io16(0x000) & 7) >= 3 ? 0x14000 : 0x10000;
            if (static_cast<uint32_t>(ramAt(address) - vram.data()) < objStart) {
                write16(address, value * 0x0101);
            }
            break;
        }
        case 0x0E:
        case 0x0F:
            saveMemory.write(address, value);
            break;
        // ROM is read-only and OAM ignores 8-bit writes
    }
}

void Memory::write16(uint32_t address, uint16_t value) {
    if (isSaveAddress(address)) {
        saveMemory.write(address, value >> (8 * (address & 1)));
        return;
    }
    address &= 0x0FFFFFFE;  // halfword accesses are force-aligned

    if (debugger) {
        if (address >= 0x05000000 && address < 0x05000400) {
            debugger->tracePaletteWrite(address, value);
            debugger->traceMemoryAccess(address, value, true, 2);
        } else if (address >= 0x06000000 && address < 0x06018000) {
            debugger->traceVRAMWrite(address, value);
            debugger->traceMemoryAccess(address, value, true, 2);
        } else if (address == REG_DISPCNT) {
            debugger->traceDisplayControl(value);
        } else if (address >= REG_BG0CNT && address <= REG_BG3CNT) {
            debugger->traceBGControl((address - REG_BG0CNT) / 2, value);
        }
    }

    if (address >= 0x04000000 && address < 0x04000400) {
        writeIO16(address & 0x3FF, value);
    } else if (uint8_t* p = ramAt(address)) {
        p[0] = value & 0xFF;
        p[1] = value >> 8;
    }
}

void Memory::write32(uint32_t address, uint32_t value) {
    if (isSaveAddress(address)) {
        saveMemory.write(address, value >> (8 * (address & 3)));
        return;
    }
    // STR ignores address bits 0-1 and stores the data unrotated (only loads rotate)
    address &= 0x0FFFFFFC;

    if (address >= 0x04000000 && address < 0x04000400) {
        if (debugger) {
            debugger->traceMemoryAccess(address, value, true, 4);
        }
        // Low half first, so e.g. a DMA count is set before its control starts it
        writeIO16(address & 0x3FF, value & 0xFFFF);
        writeIO16((address & 0x3FF) + 2, value >> 16);
    } else if (uint8_t* p = ramAt(address)) {
        for (int i = 0; i < 4; i++) {
            p[i] = (value >> (i * 8)) & 0xFF;
        }
    } else if (debugger) {
        debugger->traceMemoryAccess(address, value, true, 4);
    }
}

uint16_t Memory::io16(uint32_t offset) const {
    return ioRegisters[offset] | (ioRegisters[offset + 1] << 8);
}

void Memory::setIO16(uint32_t offset, uint16_t value) {
    ioRegisters[offset] = value & 0xFF;
    ioRegisters[offset + 1] = value >> 8;
}

void Memory::raiseInterrupt(uint16_t mask) {
    setIO16(0x202, io16(0x202) | mask);
}

void Memory::writeIO8(uint32_t offset, uint8_t value) {
    if (offset >= 0x060 && offset < 0x0A8) {  // the sound registers work byte by byte
        apu.write(offset, value);
        return;
    }

    uint32_t reg = offset & ~1u;
    int shift = (offset & 1) * 8;

    if (reg == 0x202) {
        // IF: only the written byte may acknowledge interrupts
        writeIO16(reg, value << shift);
        return;
    }

    // TMxCNT_L reads return the counter, so merge with the reload value instead
    bool timerReload = reg >= 0x100 && reg < 0x110 && !(reg & 2);
    uint16_t current = timerReload ? timer_reload[(reg - 0x100) / 4] : io16(reg);
    writeIO16(reg, (current & ~(0xFF << shift)) | (value << shift));
}

void Memory::writeIO16(uint32_t offset, uint16_t value) {
    if (offset >= 0x060 && offset < 0x0A8) {
        apu.write(offset, value & 0xFF);
        apu.write(offset + 1, value >> 8);
        return;
    }

    switch (offset) {
        case 0x004:  // DISPSTAT: bits 0-2 are read-only status flags
            value = (value & ~0x0007) | (io16(offset) & 0x0003);
            if ((value >> 8) == io16(0x006)) value |= 0x0004;  // VCounter match follows LYC at once
            break;
        case 0x006:  // VCOUNT
        case 0x130:  // KEYINPUT
            return;
        case 0x028: case 0x02A: case 0x02C: case 0x02E:  // BG2X, BG2Y
        case 0x038: case 0x03A: case 0x03C: case 0x03E:  // BG3X, BG3Y
            affineWrites |= 1 << (((offset >> 4) - 2) * 2 + ((offset >> 2) & 1));
            break;
        case 0x100: case 0x104: case 0x108: case 0x10C:  // TMxCNT_L
            timer_reload[(offset - 0x100) / 4] = value;
            return;
        case 0x102: case 0x106: case 0x10A: case 0x10E:  // TMxCNT_H
            if ((value & 0x80) && !(io16(offset) & 0x80)) {
                int id = (offset - 0x102) / 4;
                setIO16(offset - 2, timer_reload[id]);
                timer_cycles[id] = 0;
            }
            break;
        case 0x0BA: case 0x0C6: case 0x0D2: case 0x0DE:  // DMAxCNT_H
            writeDMAControl((offset - 0x0BA) / 12, value);
            return;
        case 0x202:  // IF: writing 1 acknowledges the interrupt
            value = io16(offset) & ~value;
            break;
    }
    setIO16(offset, value);
}

void Memory::writeDMAControl(int id, uint16_t value) {
    uint32_t offset = 0x0BA + id * 12;
    bool wasEnabled = io16(offset) & 0x8000;
    setIO16(offset, value);
    if (wasEnabled || !(value & 0x8000)) return;

    // Enabling a channel latches its address and count registers
    dma[id].source = dmaAddress(id, false);
    dma[id].destination = dmaAddress(id, true);
    dma[id].count = dmaCount(id);
    if (((value >> 12) & 3) == DMA_IMMEDIATE) runDMA(id);
}

uint32_t Memory::dmaAddress(int id, bool destination) const {
    uint32_t offset = 0x0B0 + id * 12 + (destination ? 4 : 0);
    uint32_t address = io16(offset) | (static_cast<uint32_t>(io16(offset + 2)) << 16);
    // DMA0 cannot read the cartridge, and only DMA3 can write to it
    bool cartridge = destination ? id == 3 : id != 0;
    return address & (cartridge ? 0x0FFFFFFF : 0x07FFFFFF);
}

uint32_t Memory::dmaCount(int id) const {
    uint32_t count = io16(0x0B8 + id * 12) & (id == 3 ? 0xFFFF : 0x3FFF);
    if (count) return count;
    return id == 3 ? 0x10000 : 0x4000;
}

void Memory::triggerDMA(int timing) {
    for (int id = 0; id < 4; id++) {
        uint16_t control = io16(0x0BA + id * 12);
        if ((control & 0x8000) && ((control >> 12) & 3) == timing) {
            runDMA(id);
        }
    }
}

void Memory::refillSoundFifos(int wanted) {
    for (int id = 1; id <= 2; id++) {
        uint16_t control = io16(0x0BA + id * 12);
        if (!(control & 0x8000) || ((control >> 12) & 3) != DMA_SPECIAL) continue;

        uint32_t destination = dma[id].destination;
        if ((destination == 0x040000A0 && (wanted & 1)) ||
            (destination == 0x040000A4 && (wanted & 2))) {
            runDMA(id);
        }
    }
}

void Memory::runDMA(int id) {
    static const int direction[4] = {1, -1, 0, 1};  // increment, decrement, fixed, increment

    uint32_t offset = 0x0BA + id * 12;
    uint16_t control = io16(offset);
    // A sound FIFO refill moves 4 words to a fixed address, whatever the registers say
    bool fifo = (id == 1 || id == 2) && ((control >> 12) & 3) == DMA_SPECIAL;
    bool word = fifo || (control & 0x0400);
    uint32_t unit = word ? 4 : 2;
    int destControl = fifo ? 2 : (control >> 5) & 3;  // 3 = increment, reload on repeat

    DMA_State& channel = dma[id];
    channel.source &= ~(unit - 1);
    channel.destination &= ~(unit - 1);

    // Cartridge ROM sources always increment
    bool fromRom = channel.source >= 0x08000000 && channel.source < 0x0E000000;
    uint32_t sourceStep = (fromRom ? 1 : direction[(control >> 7) & 3]) * unit;
    uint32_t destStep = direction[destControl] * unit;

    if (debugEnabled) {
        std::cout << "[DMA] " << id << " src=0x" << std::hex << channel.source
                  << " dst=0x" << channel.destination << " ctrl=0x" << control
                  << std::dec << " count=" << channel.count << "\n";
    }

    const uint32_t count = fifo ? 4 : channel.count;
    // The EEPROM needs the whole transfer: its length gives the address width
    const bool toEeprom = saveMemory.isEeprom(channel.destination);
    std::vector<uint8_t> eepromBits;
    for (uint32_t i = 0; i < count; i++) {
        if (toEeprom)  eepromBits.push_back(read16(channel.source) & 1);
        else if (word) write32(channel.destination, read32(channel.source));
        else           write16(channel.destination, read16(channel.source));
        channel.source += sourceStep;
        channel.destination += destStep;
    }
    if (toEeprom) saveMemory.sendEepromCommand(eepromBits);

    // Repeating VBlank/HBlank transfers stay enabled for the next trigger
    if ((control & 0x0200) && ((control >> 12) & 3) != DMA_IMMEDIATE) {
        channel.count = dmaCount(id);
        if (destControl == 3) channel.destination = dmaAddress(id, true);
    } else {
        setIO16(offset, control & ~0x8000);
    }

    if (control & 0x4000) {
        raiseInterrupt(IRQ_DMA0 << id);
    }
}

void Memory::tickTimers(int cycles) {
    static const int prescalerShift[4] = {0, 6, 8, 10};  // 1, 64, 256, 1024 cycles
    uint32_t overflows = 0;  // of the previous timer, used by count-up mode

    for (int i = 0; i < 4; i++) {
        uint16_t control = io16(0x102 + i * 4);
        if (!(control & 0x80)) {
            overflows = 0;
            continue;
        }

        uint32_t ticks;
        if (i > 0 && (control & 0x04)) {
            ticks = overflows;
        } else {
            int shift = prescalerShift[control & 3];
            timer_cycles[i] += cycles;
            ticks = timer_cycles[i] >> shift;
            timer_cycles[i] &= (1u << shift) - 1;
        }

        uint32_t counter = io16(0x100 + i * 4) + ticks;
        overflows = 0;
        while (counter > 0xFFFF) {
            counter = counter - 0x10000 + timer_reload[i];
            overflows++;
        }
        setIO16(0x100 + i * 4, counter);

        if (overflows && (control & 0x40)) {
            raiseInterrupt(IRQ_TIMER0 << i);
        }
        if (i < 2) {  // timers 0 and 1 clock the sound FIFOs
            for (uint32_t n = 0; n < overflows; n++) {
                if (int wanted = apu.timerOverflow(i)) refillSoundFifos(wanted);
            }
        }
    }
}

void Memory::loadRom(const std::vector<uint8_t>& romData) {
    if (romData.empty()) {
        throw std::runtime_error("Attempted to load empty ROM data");
    }

    rom = romData;
    rom.resize((rom.size() + 3) & ~size_t(3), 0);  // keeps aligned reads in bounds
    saveMemory.detect(rom);

    if (debugEnabled) {
        std::cout << "ROM loaded. Size: " << romData.size() << " bytes" << std::endl;
        std::cout << "First 32 bytes:";
        for (size_t i = 0; i < 32 && i < rom.size(); i++) {
            if (i % 8 == 0) std::cout << "\n  ";
            std::cout << "0x" << std::hex << std::setw(2) << std::setfill('0')
                      << (int)rom[i] << " ";
        }
        std::cout << std::dec << std::endl;
    }
}
