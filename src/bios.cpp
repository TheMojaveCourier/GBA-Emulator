// High-level emulation of the BIOS functions called with SWI (see GBATEK, "BIOS Functions")
#include "cpu.h"
#include "debug.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace {

constexpr uint32_t BIOS_IRQ_FLAGS = 0x03007FF8;  // set by the game's IRQ handler

// Multiplication that wraps like the ARM MUL instruction
int32_t mul(int32_t a, int32_t b) {
    return static_cast<int32_t>(static_cast<uint32_t>(a) * static_cast<uint32_t>(b));
}

// The BIOS polynomial: tangent in 1.14 fixed point to an angle, 0x10000 = full turn
int32_t arcTan(int32_t tan) {
    static const int32_t coefficients[] = {0x390, 0x91C, 0xFB6, 0x16AA, 0x2081, 0x3651, 0xA2F9};
    const int32_t a = -(mul(tan, tan) >> 14);
    int32_t b = 0xA9;
    for (int32_t c : coefficients) b = (mul(b, a) >> 14) + c;
    return static_cast<int16_t>(mul(tan, b) >> 16);
}

uint16_t arcTan2(int32_t x, int32_t y) {
    if (y == 0) return x >= 0 ? 0 : 0x8000;
    if (x == 0) return y >= 0 ? 0x4000 : 0xC000;

    // arcTan only covers +-45 degrees, so divide by the larger coordinate
    const long long absX = std::llabs(x), absY = std::llabs(y);
    if (absX > absY || (absX == absY && !(x < 0 && y < 0))) {
        const int32_t base = x < 0 ? 0x8000 : (y < 0 ? 0x10000 : 0);
        return base + arcTan(mul(y, 0x4000) / x);
    }
    return (y > 0 ? 0x4000 : 0xC000) - arcTan(mul(x, 0x4000) / y);
}

// PA..PD for a rotation by the upper 8 bits of `angle` with 8.8 fixed point scales
void affineMatrix(uint16_t angle, int16_t scaleX, int16_t scaleY, float (&m)[4]) {
    const float theta = (angle >> 8) / 128.f * 3.14159265358979323846;
    const float sx = scaleX / 256.f, sy = scaleY / 256.f;
    m[0] = std::cos(theta) * sx;
    m[1] = std::sin(theta) * -sx;
    m[2] = std::sin(theta) * sy;
    m[3] = std::cos(theta) * sy;
}

}  // namespace

void CPU::handleSWI(uint8_t swiNumber) {
    if (debugger) {
        debugger->traceInterrupt(swiNumber);
    }
    switch (swiNumber) {
        case 0x00: softReset(); break;
        case 0x01: registerRamReset(getRegister(0)); break;
        case 0x02:  // Halt
        case 0x03:  // Stop
        case 0x27:  // CustomHalt
            halted = true;
            break;
        case 0x04: intrWait(getRegister(0) & 1, getRegister(1)); break;
        case 0x05:  // VBlankIntrWait
            setRegister(0, 1);
            setRegister(1, IRQ_VBLANK);
            intrWait(true, IRQ_VBLANK);
            break;
        case 0x06: divide(getRegister(0), getRegister(1)); break;  // Div
        case 0x07: divide(getRegister(1), getRegister(0)); break;  // DivArm
        case 0x08: setRegister(0, sqrt(getRegister(0))); break;
        case 0x09: setRegister(0, arcTan(getRegister(0))); break;
        case 0x0A:
            setRegister(0, arcTan2(getRegister(0), getRegister(1)));
            setRegister(3, 0x170);
            break;
        case 0x0B: cpuSet(false); break;
        case 0x0C: cpuSet(true); break;  // CpuFastSet
        case 0x0D:  // GetBiosChecksum
            setRegister(0, 0xBAAE187F);
            setRegister(1, 1);
            setRegister(3, 0x4000);
            break;
        case 0x0E: bgAffineSet(); break;
        case 0x0F: objAffineSet(); break;
        case 0x10: bitUnPack(); break;
        case 0x11: case 0x12: case 0x13: case 0x14:
        case 0x15: case 0x16: case 0x17: case 0x18:
            decompress(swiNumber);
            break;
        case 0x19: {  // SoundBias: level 0x200, or 0 to save power
            const uint16_t upper = readMemory16(0x04000088) & 0xC000;
            writeMemory16(0x04000088, upper | (getRegister(0) ? 0x200 : 0));
            break;
        }
        case 0x1F: {  // MidiKey2Freq
            const uint32_t frequency = readMemory32(getRegister(0) + 4);
            const float steps = 180.f - getRegister(1) - getRegister(2) / 256.f;
            setRegister(0, static_cast<uint32_t>(frequency / std::exp2(steps / 12.f)));
            break;
        }
        case 0x26:  // HardReset
            reset();
            branchTaken = true;
            break;
        default:
            // The BIOS sound driver (0x1A-0x2A) does nothing: games bring their own
            if (swiNumber < 0x1A || swiNumber > 0x2A) {
                std::cout << "[SWI] Unhandled SWI number: " << static_cast<int>(swiNumber) << std::endl;
            }
            break;
    }
    memory.setBiosLatch(0xE3A02004);  // what BIOS reads return after a SWI
}

void CPU::softReset() {
    const bool toEwram = readMemory8(0x03007FFA) != 0;
    for (uint32_t address = 0x03007E00; address < 0x03008000; address += 4) {
        writeMemory32(address, 0);  // stacks, IRQ handler pointer and flags
    }
    writeMemory16(REG_IME, 0);
    reset();
    if (toEwram) pc = 0x02000000;
    branchTaken = true;
}

void CPU::registerRamReset(uint32_t flags) {
    const auto clear = [this](uint32_t start, uint32_t end) {
        for (uint32_t address = start; address < end; address += 4) writeMemory32(address, 0);
    };

    writeMemory16(REG_DISPCNT, 0x0080);  // forced blank
    if (flags & 0x01) clear(0x02000000, 0x02040000);
    if (flags & 0x02) clear(0x03000000, 0x03007E00);  // keeps the stacks
    if (flags & 0x04) clear(0x05000000, 0x05000400);
    if (flags & 0x08) clear(0x06000000, 0x06018000);
    if (flags & 0x10) clear(0x07000000, 0x07000400);
    if (flags & 0x20) {  // serial
        writeMemory16(0x04000128, 0);
        writeMemory16(0x0400012A, 0);
        writeMemory16(0x04000134, 0x8000);
        writeMemory16(0x04000140, 0);
        clear(0x04000150, 0x04000158);
    }
    if (flags & 0x40) {  // sound
        clear(0x04000060, 0x04000084);
        writeMemory16(0x04000084, 0);
        writeMemory16(0x04000088, 0x0200);
        clear(0x04000090, 0x040000A0);
    }
    if (flags & 0x80) {  // all other registers
        writeMemory16(REG_DISPSTAT, 0);
        clear(0x04000008, 0x04000058);
        clear(0x040000B0, 0x040000E0);
        clear(0x04000100, 0x04000110);
        for (uint32_t bgParameters : {0x04000020, 0x04000030}) {
            writeMemory16(bgParameters, 0x0100);      // PA
            writeMemory16(bgParameters + 6, 0x0100);  // PD
        }
        writeMemory16(REG_IE, 0);
        writeMemory16(REG_IF, 0xFFFF);  // acknowledge everything
        writeMemory16(0x04000204, 0);   // WAITCNT
        writeMemory16(REG_IME, 0);
    }
}

// Sleeps until the game's IRQ handler sets one of `flags` at 0x03007FF8.
// Execution stays on the SWI, so it checks again after every interrupt.
void CPU::intrWait(bool discardOld, uint16_t flags) {
    const bool resumed = intrWaitAddress == pc;
    if (!resumed) {
        writeMemory16(REG_IME, 1);
    }
    const uint16_t set = readMemory16(BIOS_IRQ_FLAGS);
    writeMemory16(BIOS_IRQ_FLAGS, set & ~flags);
    if ((set & flags) && (resumed || !discardOld)) {
        intrWaitAddress = 0;
        return;
    }
    intrWaitAddress = pc;
    halted = true;
    branchTaken = true;
}

void CPU::divide(int32_t numerator, int32_t denominator) {
    int32_t quotient, remainder;
    if (denominator == 0) {
        quotient = numerator < 0 ? -1 : 1;  // the real BIOS can hang here
        remainder = numerator;
    } else if (numerator == INT32_MIN && denominator == -1) {
        quotient = INT32_MIN;
        remainder = 0;
    } else {
        quotient = numerator / denominator;
        remainder = numerator % denominator;
    }
    setRegister(0, quotient);
    setRegister(1, remainder);
    const uint32_t magnitude = quotient;
    setRegister(3, quotient < 0 ? 0u - magnitude : magnitude);
}

// SWI 0x08: integer square root
uint32_t CPU::sqrt(uint32_t value) {
    uint32_t result = 0;
    uint32_t bit = 1u << 30;
    while (bit > value) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return result;
}

void CPU::cpuSet(bool fast) {
    uint32_t source = getRegister(0);
    uint32_t dest = getRegister(1);
    const uint32_t mode = getRegister(2);
    if (source < 0x02000000) return;  // the BIOS refuses to copy itself

    uint32_t count = mode & 0x1FFFFF;
    const bool fill = mode & (1u << 24);
    const bool word = fast || (mode & (1u << 26));
    if (fast) count = (count + 7) & ~7u;

    const uint32_t unit = word ? 4 : 2;
    source &= ~(unit - 1);
    dest &= ~(unit - 1);
    uint32_t value = 0;
    for (uint32_t i = 0; i < count; i++, dest += unit) {
        if (!fill || i == 0) {
            value = word ? readMemory32(source) : readMemory16(source);
            source += unit;
        }
        if (word) writeMemory32(dest, value);
        else      writeMemory16(dest, value);
    }
}

void CPU::bgAffineSet() {
    uint32_t source = getRegister(0);
    uint32_t dest = getRegister(1);
    for (uint32_t i = getRegister(2); i > 0; i--, source += 20, dest += 16) {
        const float originX = static_cast<int32_t>(readMemory32(source)) / 256.f;
        const float originY = static_cast<int32_t>(readMemory32(source + 4)) / 256.f;
        const int16_t screenX = readMemory16(source + 8);
        const int16_t screenY = readMemory16(source + 10);
        float m[4];
        affineMatrix(readMemory16(source + 16), readMemory16(source + 12), readMemory16(source + 14), m);

        for (int k = 0; k < 4; k++) {
            writeMemory16(dest + k * 2, static_cast<int32_t>(m[k] * 256));
        }
        writeMemory32(dest + 8, static_cast<int32_t>((originX - (m[0] * screenX + m[1] * screenY)) * 256));
        writeMemory32(dest + 12, static_cast<int32_t>((originY - (m[2] * screenX + m[3] * screenY)) * 256));
    }
}

void CPU::objAffineSet() {
    uint32_t source = getRegister(0);
    uint32_t dest = getRegister(1);
    const uint32_t stride = getRegister(3);  // 2 for plain arrays, 8 for OAM
    for (uint32_t i = getRegister(2); i > 0; i--, source += 8) {
        float m[4];
        affineMatrix(readMemory16(source + 4), readMemory16(source), readMemory16(source + 2), m);
        for (int k = 0; k < 4; k++, dest += stride) {
            writeMemory16(dest, static_cast<int32_t>(m[k] * 256));
        }
    }
}

void CPU::bitUnPack() {
    const uint32_t source = getRegister(0);
    uint32_t dest = getRegister(1);
    const uint32_t info = getRegister(2);
    const uint32_t length = readMemory16(info);
    const uint32_t sourceWidth = readMemory8(info + 2);
    const uint32_t destWidth = readMemory8(info + 3);
    const uint32_t offset = readMemory32(info + 4);  // bit 31: also add it to zeros

    const auto powerOfTwo = [](uint32_t n) { return n && !(n & (n - 1)); };
    if (!powerOfTwo(sourceWidth) || sourceWidth > 8 || !powerOfTwo(destWidth) || destWidth > 32) return;

    uint32_t word = 0, filled = 0;
    for (uint32_t i = 0; i < length; i++) {
        const uint32_t byte = readMemory8(source + i);
        for (uint32_t bit = 0; bit < 8; bit += sourceWidth) {
            uint32_t value = (byte >> bit) & ((1u << sourceWidth) - 1);
            if (value || (offset & 0x80000000)) value += offset & 0x7FFFFFFF;
            word |= value << filled;
            filled += destWidth;
            if (filled == 32) {
                writeMemory32(dest, word);
                dest += 4;
                word = filled = 0;
            }
        }
    }
}

// SWIs 0x11-0x18: LZ77, Huffman, run-length and difference filters
void CPU::decompress(uint8_t swiNumber) {
    uint32_t source = getRegister(0);
    const uint32_t dest = getRegister(1);
    if (source < 0x02000000) return;

    const uint32_t header = readMemory32(source);
    const uint32_t size = header >> 8;
    source += 4;
    std::vector<uint8_t> data;
    uint32_t unit = 1;  // bytes per write to the destination; VRAM needs 2 or 4

    switch (swiNumber) {
        case 0x11:    // LZ77, 8-bit writes
        case 0x12: {  // LZ77, 16-bit writes
            uint32_t flags = 0, blocks = 0;
            while (data.size() < size) {
                if (!blocks) {
                    flags = readMemory8(source++);
                    blocks = 8;
                }
                if (flags & 0x80) {
                    const uint32_t first = readMemory8(source);
                    const uint32_t distance = (((first & 0xF) << 8) | readMemory8(source + 1)) + 1;
                    source += 2;
                    for (uint32_t n = (first >> 4) + 3; n > 0 && data.size() < size; n--) {
                        // The window can reach back before the destination
                        const uint32_t at = data.size();
                        data.push_back(distance <= at ? data[at - distance] : readMemory8(dest + at - distance));
                    }
                } else {
                    data.push_back(readMemory8(source++));
                }
                flags <<= 1;
                blocks--;
            }
            unit = swiNumber == 0x11 ? 1 : 2;
            break;
        }
        case 0x13: {  // Huffman
            const uint32_t bits = header & 0xF;
            if (bits != 4 && bits != 8) return;
            const uint32_t root = source + 1;
            uint32_t stream = source + 2 + readMemory8(source) * 2;
            uint32_t node = root, word = 0, filled = 0;
            while (data.size() < size) {
                const uint32_t input = readMemory32(stream);
                stream += 4;
                for (int i = 31; i >= 0 && data.size() < size; i--) {
                    const uint8_t value = readMemory8(node);
                    const uint32_t branch = (input >> i) & 1;
                    const uint32_t child = (node & ~1u) + (value & 0x3F) * 2 + 2 + branch;
                    if (!(value & (branch ? 0x40 : 0x80))) {  // not a leaf
                        node = child;
                        continue;
                    }
                    word |= (readMemory8(child) & ((1u << bits) - 1)) << filled;
                    filled += bits;
                    node = root;
                    if (filled == 32) {
                        for (int k = 0; k < 4; k++) data.push_back(word >> (k * 8));
                        word = filled = 0;
                    }
                }
            }
            unit = 4;
            break;
        }
        case 0x14:  // run-length, 8-bit writes
        case 0x15:  // run-length, 16-bit writes
            while (data.size() < size) {
                const uint8_t flag = readMemory8(source++);
                if (flag & 0x80) {
                    const uint8_t value = readMemory8(source++);
                    for (int n = (flag & 0x7F) + 3; n > 0 && data.size() < size; n--) data.push_back(value);
                } else {
                    for (int n = flag + 1; n > 0 && data.size() < size; n--) data.push_back(readMemory8(source++));
                }
            }
            unit = swiNumber == 0x14 ? 1 : 2;
            break;
        default: {  // difference filters: 8-bit (0x16, 0x17) and 16-bit (0x18)
            const uint32_t width = swiNumber == 0x18 ? 2 : 1;
            uint16_t value = 0;
            while (data.size() < size) {
                value += width == 2 ? readMemory16(source) : readMemory8(source);
                source += width;
                data.push_back(value & 0xFF);
                if (width == 2) data.push_back(value >> 8);
            }
            unit = swiNumber == 0x16 ? 1 : 2;
            break;
        }
    }

    for (size_t i = 0; i + unit <= data.size(); i += unit) {
        if (unit == 1) {
            writeMemory8(dest + i, data[i]);
        } else if (unit == 2) {
            writeMemory16(dest + i, data[i] | (data[i + 1] << 8));
        } else {
            writeMemory32(dest + i, data[i] | (data[i + 1] << 8) | (data[i + 2] << 16) |
                                    (static_cast<uint32_t>(data[i + 3]) << 24));
        }
    }
}
