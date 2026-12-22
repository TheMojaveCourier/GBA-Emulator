#include "cpu.h"
#include "debug.h" 
#include <iostream>
#include <iomanip>
#include <stdexcept>

// Popcount fallback
#if defined(__GNUC__) || defined(__clang__)
#define popcount __builtin_popcount
#else
int popcount(uint32_t i) {
    i = i - ((i >> 1) & 0x55555555);
    i = (i & 0x33333333) + ((i >> 2) & 0x33333333);
    return (((i + (i >> 4)) & 0x0F0F0F0F) * 0x01010101) >> 24;
}
#endif

CPU::CPU(Memory& mem) : memory(mem), legacyDebugEnabled(false) {
    reset();
}

// --- Crash diagnostics: rolling instruction trace ---
namespace {
    struct TraceEntry { uint32_t pc, sp, lr; bool thumb; uint32_t opcode; };
    constexpr size_t WINDOW_SIZE = 400;
    TraceEntry g_ring[WINDOW_SIZE];
    size_t g_ringPos = 0;

    inline void recordTrace(uint32_t pc, uint32_t sp, uint32_t lr, bool thumb, uint32_t opcode) {
        g_ring[g_ringPos % WINDOW_SIZE] = { pc, sp, lr, thumb, opcode };
        g_ringPos++;
    }

    void dumpTraceWindow() {
        std::cerr << "=== TRACE WINDOW (last " << WINDOW_SIZE << " instrs before PC=0) ===\n";
        for (size_t i = 0; i < WINDOW_SIZE; i++) {
            size_t idx = (g_ringPos + i) % WINDOW_SIZE;
            auto& e = g_ring[idx];
            std::cerr << (e.thumb ? "T " : "A ") << "PC=0x" << std::hex << e.pc
                       << " SP=0x" << e.sp << " LR=0x" << e.lr
                       << " op=0x" << e.opcode << std::dec << "\n";
        }
    }
}

void CPU::reset() {
    for (int i = 0; i < 13; ++i) { r[i] = 0; }
    for (int i = 0; i < 5; ++i) { fiqHigh[i] = 0; }
    for (int i = 0; i < 6; ++i) { bankedSp[i] = bankedLr[i] = bankedSpsr[i] = 0; }
    cpsr = SVC_MODE | F_FLAG | I_FLAG;
    bankedSp[bankOf(USR_MODE)] = 0x03007F00;
    bankedSp[bankOf(SVC_MODE)] = 0x03007FE0;
    bankedSp[bankOf(IRQ_MODE)] = 0x03007FA0;
    pc = 0x08000000;
    ime = false; halted = false;
}

int CPU::bankOf(uint32_t mode) {
    switch (mode & MODE_MASK) {
        case FIQ_MODE: return 1;
        case IRQ_MODE: return 2;
        case SVC_MODE: return 3;
        case ABT_MODE: return 4;
        case UND_MODE: return 5;
        default: return 0; // USR, SYS
    }
}

uint32_t CPU::getRegister(int reg) const {
    if (reg == PC) return pc + (isThumbMode() ? 4 : 8);
    if (reg == SP) return bankedSp[bankOf(cpsr)];
    if (reg == LR) return bankedLr[bankOf(cpsr)];
    if (reg >= 8 && (cpsr & MODE_MASK) == FIQ_MODE) return fiqHigh[reg - 8];
    return r[reg];
}
void CPU::setRegister(int reg, uint32_t value) {
    if (reg == PC) {
        if (value == 0) {
            std::cerr << "[PC-ZERO] setRegister(PC,0) while executing from pc=0x"
                      << std::hex << pc << std::dec << "\n";
        }
        pc = value & (isThumbMode() ? ~1u : ~3u);
        branchTaken = true;
    }
    else if (reg == SP) bankedSp[bankOf(cpsr)] = value;
    else if (reg == LR) bankedLr[bankOf(cpsr)] = value;
    else if (reg >= 8 && (cpsr & MODE_MASK) == FIQ_MODE) fiqHigh[reg - 8] = value;
    else r[reg] = value;
}
uint32_t CPU::getSpsr() const { return bankOf(cpsr) ? bankedSpsr[bankOf(cpsr)] : cpsr; }

void CPU::setSpsr(uint32_t value) { if (bankOf(cpsr)) bankedSpsr[bankOf(cpsr)] = value; }

void CPU::switchMode(CpuMode newMode) { cpsr = (cpsr & ~MODE_MASK) | newMode; }

int CPU::step() {
    uint32_t currentExecutingAddress = pc;
    uint32_t a = pc & 0x0FFFFFFF;
    bool exec_ok =
        (a >= 0x02000000 && a < 0x03000000) || // EWRAM
        (a >= 0x03000000 && a < 0x04000000) || // IWRAM
        (a >= 0x08000000 && a < 0x0E000000);   // ROM
    
    // Temporary: detect exit from known VBlank wait loop
    static bool loggedExit = false;
    if (!loggedExit && pc == 0x080000f4) { // instruction right after the loop
        std::cerr << "[LOOP-EXIT] VBlank wait loop exited, PC=0x" << std::hex << pc << std::dec << "\n";
        loggedExit = true;
    }
    
    if (!exec_ok) {
        if (legacyDebugEnabled) {
            std::cerr << "[cpu.cpp:" << __LINE__ << "]: PC outside executable range: 0x"
                      << std::hex << pc << std::dec << "\n";
        }
        handleUndefinedInstruction();
        return 1;
    }

    if (debuggerCheckBreakpoint(pc)) {
        debuggerDumpRegisters();
    }

    checkAndHandleInterrupts();

    if (halted) {
        return 4;
    }

    if (currentExecutingAddress != pc) return 1; // interrupt redirected PC; let next step() handle it

    branchTaken = false; // reset before decode/execute

    if (isThumbMode()) {
        uint16_t opcode = fetchThumbOpcode();

        recordTrace(pc, getRegister(SP), getRegister(LR), true, opcode);

        debuggerTraceInstruction(pc, opcode, true);

        if (legacyDebugEnabled) {
            std::cout << "[cpu.cpp:" << __LINE__ << "]: " << "Thumb PC: 0x" << std::hex << pc
                       << " Opcode: 0x" << std::setw(4) << std::setfill('0') << opcode << std::dec << std::endl;
        }

        bool handled = decodeThumb(opcode);
        if (!handled) {
            handleUndefinedInstruction();
            return 1;
        }

        if (!branchTaken) {
            pc += 2;
        }
    }
    else {
        uint32_t opcode = fetchArmOpcode();

        recordTrace(pc, getRegister(SP), getRegister(LR), false, opcode);

        if (opcode == 0x00000000) {
            std::cerr << "[UNDEF] ARM fetched 0x00000000 at PC=0x"
                      << std::hex << pc << " CPSR=0x" << cpsr << std::dec << "\n";
            dumpTraceWindow();
            halted = true;
            return 1;
        }

        debuggerTraceInstruction(pc, opcode, false);

        if (legacyDebugEnabled) {
            std::cout << "[cpu.cpp:" << __LINE__ << "]: " << "ARM   PC: 0x" << std::hex << pc
                       << " Opcode: 0x" << std::setw(8) << std::setfill('0') << opcode << std::dec << std::endl;
        }

        if (checkCondition(opcode >> 28)) {
            bool handled = decodeArm(opcode);
            if (!handled) {
                handleUndefinedInstruction();
                return 1;
            }
        }

        if (!branchTaken) {
            pc += 4;
        }
    }

    return 1;
}

bool CPU::decodeArm(uint32_t opcode) {
    
    // SWI
    if ((opcode & 0x0F000000) == 0x0F000000) {
        handleSWI((opcode >> 16) & 0xFF);
        return true;
    }
    
    // BX / BLX (register) basic detect (you only implement BX right now)
    if ((opcode & 0x0FFFFFF0) == 0x012FFF10) {
        handleBranchExchange(opcode);
        return true;
    }

    // MRS: transfer PSR -> register
    if ((opcode & 0x0FBF0FFF) == 0x010F0000) {
        handleMrs(opcode);   // implement separately; don't route to handleMsr
        return true;
    }

    // MSR (register or immediate), any field mask
    if ((opcode & 0x0FB0FFF0) == 0x0120F000 || (opcode & 0x0FB0F000) == 0x0320F000) {
        handleMsr(opcode);
        return true;
    }

    // Branch
    if (((opcode >> 25) & 0b111) == 0b101) {
        handleBranch(opcode);
        return true;
    }

    // Multiplies (bits 7-4 = 1001) overlap the halfword transfer space, so test them first
    if ((opcode & 0x0FC000F0) == 0x00000090) {
        handleMultiply(opcode);
        return true;
    }

    if ((opcode & 0x0F8000F0) == 0x00800090) {
        handleMultiplyLong(opcode);
        return true;
    }

    // SWP/SWPB, which also sits in the halfword transfer space
    if ((opcode & 0x0FB00FF0) == 0x01000090) {
        handleSwap(opcode);
        return true;
    }

    // Halfword data transfer (LDRH/STRH/LDRSB/LDRSH)
    if ((opcode & 0x0E000090) == 0x00000090) {
        handleHalfwordDataTransfer(opcode);
        return true;
    }

    // Single data transfer (LDR/STR)
    if (((opcode >> 26) & 0b11) == 0b01) {
        handleLoadStore(opcode);
        return true;
    }

    // Block data transfer (LDM/STM)
    if (((opcode >> 25) & 0b111) == 0b100) {
        handleBlockDataTransfer(opcode);
        return true;
    }

    // Data processing (fallback for class 00)
    if (((opcode >> 26) & 0b11) == 0b00) {
        handleDataProcessing(opcode);
        return true;
    }

    std::cerr << "[cpu.cpp:" << __LINE__ << "]: Unhandled ARM Opcode 0x"
              << std::hex << opcode << " at PC=0x" << (pc - 4) << std::dec << "\n";
    return false;
}


// ARM7TDMI misaligned loads (GBATEK "Memory Data Alignment")
uint32_t CPU::loadWord(uint32_t address) {
    const uint32_t value = readMemory32(address);
    const uint32_t shift = (address & 3) * 8;
    return shift ? (value >> shift) | (value << (32 - shift)) : value;
}

uint32_t CPU::loadHalf(uint32_t address) {
    const uint32_t value = readMemory16(address & ~1u);
    return (address & 1) ? (value >> 8) | (value << 24) : value;
}

uint32_t CPU::loadSignedHalf(uint32_t address) {
    // A misaligned LDRSH sign-extends only the addressed byte
    if (address & 1) return static_cast<uint32_t>(static_cast<int8_t>(readMemory8(address)));
    return static_cast<uint32_t>(static_cast<int16_t>(readMemory16(address)));
}

// LDRH/STRH/LDRSB/LDRSH
void CPU::handleHalfwordDataTransfer(uint32_t opcode) {
    const bool pre = (opcode >> 24) & 1;
    const bool up = (opcode >> 23) & 1;
    const bool immediate = (opcode >> 22) & 1;
    const bool writeback = !pre || ((opcode >> 21) & 1);
    const bool load = (opcode >> 20) & 1;
    const uint32_t rn = (opcode >> 16) & 0xF;
    const uint32_t rd = (opcode >> 12) & 0xF;
    const uint32_t type = (opcode >> 5) & 0x3; // 1=halfword, 2=signed byte, 3=signed halfword

    const uint32_t offset = immediate ? (((opcode >> 4) & 0xF0) | (opcode & 0xF))
                                      : getRegister(opcode & 0xF);
    const uint32_t base = getRegister(rn);
    const uint32_t indexed = up ? base + offset : base - offset;
    const uint32_t address = pre ? indexed : base;

    if (load) {
        uint32_t value;
        if (type == 1) value = loadHalf(address);
        else if (type == 2) value = static_cast<uint32_t>(static_cast<int8_t>(readMemory8(address)));
        else value = loadSignedHalf(address);
        // Writeback first: a loaded Rd wins over the updated base
        if (writeback) setRegister(rn, indexed);
        setRegister(rd, value);
    } else {
        if (type == 1) writeMemory16(address, (rd == PC ? pc + 12 : getRegister(rd)) & 0xFFFF);
        if (writeback) setRegister(rn, indexed);
    }
}

void CPU::handleSwap(uint32_t opcode) {
    const bool byte = (opcode >> 22) & 1;
    const uint32_t address = getRegister((opcode >> 16) & 0xF);
    const uint32_t source = getRegister(opcode & 0xF);
    const uint32_t value = byte ? readMemory8(address) : loadWord(address);
    if (byte) writeMemory8(address, source & 0xFF);
    else writeMemory32(address, source);
    setRegister((opcode >> 12) & 0xF, value);
}

void CPU::handleMultiply(uint32_t opcode) {
    bool accumulate = (opcode >> 21) & 1;  // A bit - accumulate flag
    bool setFlags = (opcode >> 20) & 1;    // S bit - set condition codes
    uint8_t rd = (opcode >> 16) & 0xF;     // Destination register
    uint8_t rn = (opcode >> 12) & 0xF;     // Accumulate register (if A=1)
    uint8_t rs = (opcode >> 8) & 0xF;      // First operand register
    uint8_t rm = opcode & 0xF;             // Second operand register
    
    if (legacyDebugEnabled) {
        std::cout << "[MULTIPLY] " << (accumulate ? "MLA" : "MUL") 
                  << (setFlags ? "S" : "") << " r" << (int)rd 
                  << ", r" << (int)rm << ", r" << (int)rs;
        
        if (accumulate) {
            std::cout << ", r" << (int)rn;
        }
        std::cout << std::endl;
    }
    
    uint32_t op1 = getRegister(rm);
    uint32_t op2 = getRegister(rs);
    uint32_t result;
    
    if (accumulate) {
        uint32_t acc = getRegister(rn);
        result = op1 * op2 + acc;
    } else {
        result = op1 * op2;
    }
    
    setRegister(rd, result);
    
    if (setFlags) {
        updateNZFlags(result);
        // C flag is set to a meaningless value for MUL/MLA
        // V flag is unaffected
    }
}

void CPU::handleMultiplyLong(uint32_t opcode) {
    bool signed_mul = (opcode >> 22) & 1;  // U bit - unsigned (0) or signed (1)
    bool accumulate = (opcode >> 21) & 1;  // A bit - accumulate
    bool setFlags = (opcode >> 20) & 1;    // S bit - set condition codes
    uint8_t rdHi = (opcode >> 16) & 0xF;   // High word of destination
    uint8_t rdLo = (opcode >> 12) & 0xF;   // Low word of destination
    uint8_t rs = (opcode >> 8) & 0xF;      // First operand
    uint8_t rm = opcode & 0xF;             // Second operand
    
    if (legacyDebugEnabled) {
        std::cout << "[MULTIPLY_LONG] " << (signed_mul ? "S" : "U") 
                  << (accumulate ? "MLAL" : "MULL") 
                  << (setFlags ? "S" : "") << " r" << (int)rdLo 
                  << ", r" << (int)rdHi << ", r" << (int)rm << ", r" << (int)rs << std::endl;
    }
    
    uint32_t op1 = getRegister(rm);
    uint32_t op2 = getRegister(rs);
    uint64_t result;
    
    if (signed_mul) {
        // Signed multiply
        result = (int64_t)(int32_t)op1 * (int64_t)(int32_t)op2;
    } else {
        // Unsigned multiply
        result = (uint64_t)op1 * (uint64_t)op2;
    }
    
    if (accumulate) {
        // Add the 64-bit accumulator (rdHi:rdLo)
        uint64_t acc = ((uint64_t)getRegister(rdHi) << 32) | getRegister(rdLo);
        result += acc;
    }
    
    // Split result into high and low words
    uint32_t resultLo = (uint32_t)(result & 0xFFFFFFFF);
    uint32_t resultHi = (uint32_t)(result >> 32);
    
    setRegister(rdLo, resultLo);
    setRegister(rdHi, resultHi);
    
    if (setFlags) {
        // Update N and Z flags based on the 64-bit result
        cpsr &= ~(N_FLAG | Z_FLAG);
        if (result == 0) cpsr |= Z_FLAG;
        if (resultHi & 0x80000000) cpsr |= N_FLAG;
        // C and V flags are set to meaningless values
    }
}

void CPU::handleBlockDataTransfer(uint32_t opcode) {
    const bool P = (opcode >> 24) & 1;   // pre/post
    const bool U = (opcode >> 23) & 1;   // up/down
    const bool S = (opcode >> 22) & 1;   // PSR restore / user bank
    const bool W = (opcode >> 21) & 1;   // writeback
    const bool L = (opcode >> 20) & 1;   // load/store
    blockTransfer((opcode >> 16) & 0xF, opcode & 0xFFFF, L, P, U, W, S);
}

// LDM/STM, also used by THUMB PUSH/POP/LDMIA/STMIA
void CPU::blockTransfer(uint32_t rn, uint32_t list, bool load, bool pre, bool up, bool writeback, bool sBit) {
    uint32_t size = 0;
    for (int i = 0; i < 16; ++i) size += ((list >> i) & 1) * 4;
    // An empty list transfers R15 but moves the base by 0x40
    if (list == 0) {
        list = 1u << PC;
        size = 0x40;
    }

    const uint32_t base = getRegister(rn);
    const uint32_t newBase = up ? base + size : base - size;
    // The lowest register always goes to the lowest address
    uint32_t address = up ? base : newBase;
    if (pre == up) address += 4;

    // S bit, unless an LDM loads R15, transfers the user mode registers
    const uint32_t oldMode = cpsr & MODE_MASK;
    const bool userBank = sBit && !(load && (list & (1u << PC)));
    if (userBank) switchMode(SYS_MODE);

    if (load && writeback) setRegister(rn, newBase); // a loaded base overrides this

    bool first = true;
    for (int i = 0; i < 16; ++i) {
        if (!(list & (1u << i))) continue;
        if (load) {
            const uint32_t value = readMemory32(address);
            if (i == PC && sBit) cpsr = getSpsr(); // exception return
            setRegister(i, value);
        } else {
            writeMemory32(address, i == PC ? pc + (isThumbMode() ? 6 : 12) : getRegister(i));
            // STM stores the old base only if it is the first register in the list
            if (first && writeback) setRegister(rn, newBase);
            first = false;
        }
        address += 4;
    }

    if (userBank) switchMode(static_cast<CpuMode>(oldMode));
}

// Operand 2 shifter (GBATEK "ARM Opcodes: Data Processing").
// `carry` is the C flag on entry and the shifter carry-out on return.
static uint32_t barrelShift(uint32_t value, uint32_t type, uint32_t amount,
                            bool immediateShift, bool& carry) {
    if (amount == 0) {
        if (!immediateShift || type == 0) return value;  // no shift, C unaffected
        if (type == 3) {                                 // ROR #0 encodes RRX
            uint32_t result = (uint32_t(carry) << 31) | (value >> 1);
            carry = value & 1;
            return result;
        }
        amount = 32;                                     // LSR #0 / ASR #0 encode #32
    }

    switch (type) {
        case 0: // LSL
            carry = amount <= 32 && ((value >> (32 - amount)) & 1);
            return amount < 32 ? value << amount : 0;
        case 1: // LSR
            carry = amount <= 32 && ((value >> (amount - 1)) & 1);
            return amount < 32 ? value >> amount : 0;
        case 2: // ASR
            if (amount > 32) amount = 32;
            carry = (value >> (amount - 1)) & 1;
            return static_cast<uint32_t>(static_cast<int32_t>(value) >> (amount < 32 ? amount : 31));
        default: // ROR
            amount &= 31;
            if (amount) value = (value >> amount) | (value << (32 - amount));
            carry = value >> 31;
            return value;
    }
}

void CPU::handleDataProcessing(uint32_t opcode) {
    const uint32_t rn_idx = (opcode >> 16) & 0xF;
    const uint32_t rd_idx = (opcode >> 12) & 0xF;
    const bool setFlags = (opcode >> 20) & 1;
    const bool immediate = (opcode >> 25) & 1;
    const bool registerShift = !immediate && ((opcode >> 4) & 1);

    // R15 reads as instruction address + 8, or + 12 when the shift amount is in a register
    const uint32_t pc_value = pc + (registerShift ? 12 : 8);
    const uint32_t op1 = (rn_idx == PC) ? pc_value : getRegister(rn_idx);

    const bool carry_in = (cpsr & C_FLAG) != 0;
    bool carry = carry_in;
    bool overflow = (cpsr & V_FLAG) != 0;
    uint32_t op2;

    if (immediate) {
        const uint32_t imm = opcode & 0xFF;
        const uint32_t rot = ((opcode >> 8) & 0xF) * 2;
        op2 = imm;
        if (rot != 0) {
            op2 = (imm >> rot) | (imm << (32 - rot));
            carry = op2 >> 31;
        }
    } else {
        const uint32_t rm = opcode & 0xF;
        const uint32_t type = (opcode >> 5) & 0x3;
        const uint32_t amount = registerShift ? (getRegister((opcode >> 8) & 0xF) & 0xFF)
                                              : ((opcode >> 7) & 0x1F);
        const uint32_t value = (rm == PC) ? pc_value : getRegister(rm);
        op2 = barrelShift(value, type, amount, !registerShift, carry);
    }

    // All arithmetic ops are an add with carry; subtraction adds the inverted operand
    auto addWithCarry = [&](uint32_t a, uint32_t b, uint32_t c) {
        const uint64_t wide = uint64_t(a) + b + c;
        const uint32_t sum = static_cast<uint32_t>(wide);
        carry = wide >> 32;
        overflow = (~(a ^ b) & (a ^ sum)) >> 31;
        return sum;
    };

    const uint8_t opc = (opcode >> 21) & 0xF;
    uint32_t result = 0;
    bool write = !(opc >= 0x8 && opc <= 0xB);

    switch(opc) {
        case 0x0: result = op1 & op2; break;                          // AND
        case 0x1: result = op1 ^ op2; break;                          // EOR
        case 0x2: result = addWithCarry(op1, ~op2, 1); break;         // SUB
        case 0x3: result = addWithCarry(op2, ~op1, 1); break;         // RSB
        case 0x4: result = addWithCarry(op1, op2, 0); break;          // ADD
        case 0x5: result = addWithCarry(op1, op2, carry_in); break;   // ADC
        case 0x6: result = addWithCarry(op1, ~op2, carry_in); break;  // SBC
        case 0x7: result = addWithCarry(op2, ~op1, carry_in); break;  // RSC
        case 0x8: result = op1 & op2; break;                          // TST
        case 0x9: result = op1 ^ op2; break;                          // TEQ
        case 0xA: result = addWithCarry(op1, ~op2, 1); break;         // CMP
        case 0xB: result = addWithCarry(op1, op2, 0); break;          // CMN
        case 0xC: result = op1 | op2; break;                          // ORR
        case 0xD: result = op2; break;                                // MOV
        case 0xE: result = op1 & ~op2; break;                         // BIC
        case 0xF: result = ~op2; break;                               // MVN
    }
    
    if (setFlags && rd_idx == PC) {
        cpsr = getSpsr();
        switchMode((CpuMode)(cpsr & MODE_MASK));
    }
    else if (setFlags) {
        updateNZFlags(result);
        cpsr &= ~(C_FLAG | V_FLAG);
        if (carry) cpsr |= C_FLAG;
        if (overflow) cpsr |= V_FLAG;
    }
    if (write) {
        setRegister(rd_idx, result);
        if (rd_idx == PC) branchTaken = true;  //covers plain "MOV PC, LR" etc.
    }

}

// ARM Single Data Transfer: LDR/STR (immediate or shifted register offset)
void CPU::handleLoadStore(uint32_t opcode) {
    const uint32_t rn = (opcode >> 16) & 0xF;
    const uint32_t rd = (opcode >> 12) & 0xF;

    const bool I = (opcode >> 25) & 1; // 0=imm12, 1=register (shifted) offset
    const bool P = (opcode >> 24) & 1; // 1=pre-index, 0=post-index
    const bool U = (opcode >> 23) & 1; // 1=add, 0=sub
    const bool B = (opcode >> 22) & 1; // 1=byte, 0=word
    const bool W = (opcode >> 21) & 1; // writeback (post-index always writes back)
    const bool L = (opcode >> 20) & 1; // 1=load, 0=store

    uint32_t offset = opcode & 0xFFF;
    if (I) {
        bool carry = (cpsr & C_FLAG) != 0; // used by RRX; flags are not updated
        offset = barrelShift(getRegister(opcode & 0xF), (opcode >> 5) & 0x3, (opcode >> 7) & 0x1F, true, carry);
    }

    const uint32_t base = getRegister(rn); // R15 reads as instruction address + 8
    const uint32_t indexed = U ? base + offset : base - offset;
    const uint32_t address = P ? indexed : base;
    const bool writeback = !P || W;

    if (L) {
        const uint32_t data = B ? readMemory8(address) : loadWord(address);
        // Writeback first: a loaded Rd wins over the updated base
        if (writeback) setRegister(rn, indexed);
        setRegister(rd, data);
    } else {
        // A stored R15 is instruction address + 12
        const uint32_t data = (rd == PC) ? pc + 12 : getRegister(rd);
        if (B) writeMemory8(address, data & 0xFF);
        else   writeMemory32(address, data);
        if (writeback) setRegister(rn, indexed);
    }
}

void CPU::checkAndHandleInterrupts(){
    // IRQ exception entry is not implemented yet; a pending interrupt only ends a halt
    if (ime && !(cpsr & I_FLAG) && (readMemory16(REG_IE) & readMemory16(REG_IF))) {
        halted = false;
    }
}

void CPU::handleUndefinedInstruction() {
    // If BIOS not present, halt to avoid infinite exception recursion
    bool hasBios = false;
    if (!hasBios) {
        std::cerr << "[HALT-SOURCE] Undefined instr at PC=0x" << std::hex << pc
                  << " CPSR=0x" << cpsr << std::dec << "\n";
        halted = true;
        return;
    }
    setSpsr(cpsr);
    switchMode(UND_MODE);
    setRegister(LR, pc - (isThumbMode() ? 2 : 4));

    cpsr &= ~T_BIT;
    cpsr |= I_FLAG;

    pc = 0x00000004;
}


bool CPU::isValidMemoryAddress(uint32_t address) const {
    // ROM region
    if (address >= 0x08000000 && address < 0x0E000000) {
        return false;  // Can't write to ROM
    }
    
    // I/O registers (0x04000000-0x04000400)
    if (address >= 0x04000000 && address < 0x04000400) {
        return true;  // Allow I/O register writes
    }
    
    // Valid regions
    return (address >= 0x02000000 && address < 0x03000000) ||  // WRAM
           (address >= 0x03000000 && address < 0x04000000) ||  // IWRAM
           (address >= 0x05000000 && address < 0x06000000) ||  // Palette
           (address >= 0x06000000 && address < 0x07000000) ||  // VRAM
           (address >= 0x07000000 && address < 0x08000000);    // OAM
}

void CPU::handleSWI(uint8_t swiNumber) {
    //std::cout << "[SWI] Handling SWI #" << (int)swiNumber << " at PC=0x" << std::hex << pc << std::dec << std::endl;
    if (debugger) {
        debugger->traceInterrupt(swiNumber);
    }
    switch (swiNumber) {
        case 0x00: // SoftReset
          std::cout << "[SWI] SoftReset (disabled for now)" << std::endl;
          //reset(); disabled for w.i.p. stages
          break;
        
        case 0x04: // IntrWait
            {
                // IntrWait(bool discard_current, uint16_t wait_flags)
                bool discard_current = getRegister(0) & 1;
                uint16_t wait_flags = getRegister(1) & 0xFFFF;
                
                std::cout << "[SWI] IntrWait: discard_current=" << discard_current 
                          << " wait_flags=0x" << std::hex << wait_flags << std::dec << std::endl;
                
                // Immediately return - in real hardware this would wait for interrupts
                // For now, just pretend an interrupt occurred
                ime = true;
                uint16_t if_flags = readMemory16(REG_IF);
                writeMemory16(REG_IF, if_flags | 1); // Set VBlank flag
            }
            break;
            
        /*case 0x05: // VBlankIntrWait old
            {
                std::cout << "[SWI] VBlankIntrWait" << std::endl;
                
                // This is equivalent to IntrWait(true, 1)
                // For now, just pretend a VBlank interrupt occurred
                ime = true;
                uint16_t if_flags = readMemory16(REG_IF);
                writeMemory16(REG_IF, if_flags | 1); // Set VBlank flag
                
                // In a real emulator, you'd wait for the PPU to signal VBlank
                // But for now, just pretend it happened
            }
            break;
        */
        case 0x05: // VBlankIntrWait
          std::cerr << "[HALT-SOURCE] SWI5 VBlankIntrWait at PC=0x" << std::hex << pc << std::dec << "\n";
          ime = true;
          halted = true;
          break;
          
        case 0x06: // Div
            {
                // Division: r0 / r1, quotient in r0, remainder in r1
                int32_t numerator = getRegister(0);
                int32_t denominator = getRegister(1);
                
                if (denominator == 0) {
                    // Division by zero returns specific values
                    setRegister(0, 0);  // Quotient
                    setRegister(1, numerator);  // Remainder
                } else {
                    setRegister(0, numerator / denominator);  // Quotient
                    setRegister(1, numerator % denominator);  // Remainder
                }
            }
            break;
            
        case 0x08: // Sqrt
            {
                // Square root of r0, result in r0
                uint32_t value = getRegister(0);
                setRegister(0, sqrt(value));
            }
            break;
            
        case 0x01: // RegisterRamReset
            std::cout << "[SWI] RegisterRamReset" << std::endl;
            // Clear memory areas based on r0
            break;
            
        case 0x0E: // BgAffineSet
        case 0x0F: // ObjAffineSet
            std::cout << "[SWI] AffineSet" << std::endl;
            // These are math operations for transformations
            // For now, we'll skip implementation
            break;
            
        default:
            std::cout << "[SWI] Unhandled SWI number: " << (int)swiNumber << std::endl;
            break;
    }
}

// Helper function for square root (SWI 0x08)
uint32_t CPU::sqrt(uint32_t value) {
    if (value == 0) return 0;
    
    // Simple square root implementation using binary search
    // This is a common algorithm used in GBA BIOS implementations
    uint32_t res = 0;
    uint32_t bit = 1 << 30;  // The second-to-top bit is set
    
    // Find the highest bit set
    while (bit > value) {
        bit >>= 2;
    }
    
    // Perform the binary search
    while (bit != 0) {
        if (value >= res + bit) {
            value -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    
    return res;
}

void CPU::handleBranch(uint32_t opcode) {
    int32_t offset = ((int32_t)((opcode & 0xFFFFFF) << 8)) >> 6;
    bool link = (opcode >> 24) & 1;

    uint32_t target = pc + 8 + offset;  // ARM branch target formula: correct, uses pipelined PC+8

    if (link) {
        setRegister(LR, pc + 4);        // correct link value: next instruction after BL
    }
    setRegister(PC, target);
    branchTaken = true;
}

void CPU::handleBranchExchange(uint32_t opcode){
    branchExchange(getRegister(opcode & 0xF));
}

// BX: bit 0 of the target selects THUMB state
void CPU::branchExchange(uint32_t target) {
    if (target & 1) cpsr |= T_BIT;
    else cpsr &= ~T_BIT;
    setRegister(PC, target);
}

void CPU::handleMsr(uint32_t opcode) {
    uint32_t value;
    if (opcode & (1u << 25)) {
        const uint32_t imm = opcode & 0xFF, rot = ((opcode >> 8) & 0xF) * 2;
        value = rot ? (imm >> rot) | (imm << (32 - rot)) : imm;
    } else {
        value = getRegister(opcode & 0xF);
    }

    // Field mask bits 16-19 select the control, extension, status and flags bytes
    uint32_t mask = 0;
    for (int i = 0; i < 4; ++i) {
        if (opcode & (1u << (16 + i))) mask |= 0xFFu << (i * 8);
    }

    if (opcode & (1u << 22)) {
        setSpsr((getSpsr() & ~mask) | (value & mask));
    } else {
        if ((cpsr & MODE_MASK) == USR_MODE) mask &= 0xFF000000;
        mask &= ~T_BIT; // only BX changes state
        cpsr = ((cpsr & ~mask) | (value & mask)) | 0x10; // mode bit 4 always reads as 1
    }
}

void CPU::handleMrs(uint32_t opcode) {
    bool spsr = (opcode >> 22) & 1;          // 0 = CPSR, 1 = SPSR
    uint32_t rd = (opcode >> 12) & 0xF;
    uint32_t value = spsr ? getSpsr() : cpsr;
    setRegister(rd, value);
}

// THUMB ALU operations (format 4)
void CPU::handleThumbAlu(uint16_t opcode) {
    const uint32_t rd = opcode & 0x7;
    const uint32_t a = getRegister(rd);
    const uint32_t b = getRegister((opcode >> 3) & 0x7);
    const bool c = (cpsr & C_FLAG) != 0;

    auto result = [&](uint32_t value) {
        updateNZFlags(value);
        setRegister(rd, value);
    };
    auto shift = [&](uint32_t type) {
        bool carry = c;
        result(barrelShift(a, type, b & 0xFF, false, carry));
        setCarry(carry);
    };

    switch ((opcode >> 6) & 0xF) {
        case 0x0: result(a & b); break;                          // AND
        case 0x1: result(a ^ b); break;                          // EOR
        case 0x2: shift(0); break;                               // LSL
        case 0x3: shift(1); break;                               // LSR
        case 0x4: shift(2); break;                               // ASR
        case 0x5: setRegister(rd, addSetFlags(a, b, c)); break;  // ADC
        case 0x6: setRegister(rd, addSetFlags(a, ~b, c)); break; // SBC
        case 0x7: shift(3); break;                               // ROR
        case 0x8: updateNZFlags(a & b); break;                   // TST
        case 0x9: setRegister(rd, addSetFlags(0, ~b, 1)); break; // NEG
        case 0xA: addSetFlags(a, ~b, 1); break;                  // CMP
        case 0xB: addSetFlags(a, b, 0); break;                   // CMN
        case 0xC: result(a | b); break;                          // ORR
        case 0xD: result(a * b); break;                          // MUL
        case 0xE: result(a & ~b); break;                         // BIC
        case 0xF: result(~b); break;                             // MVN
    }
}

// THUMB decoder, formats numbered as in GBATEK "THUMB Instruction Set"
bool CPU::decodeThumb(uint16_t opcode) {
    const uint32_t rd = opcode & 0x7;
    const uint32_t rs = (opcode >> 3) & 0x7;
    const uint32_t r8 = (opcode >> 8) & 0x7;  // Rd of the formats with an 8-bit immediate
    const uint32_t imm8 = opcode & 0xFF;
    const uint32_t imm5 = (opcode >> 6) & 0x1F;
    const bool load = (opcode & 0x0800) != 0;

    switch (opcode >> 13) {
        case 0b000:
            if ((opcode & 0x1800) == 0x1800) { // 2: add/subtract
                const uint32_t field = (opcode >> 6) & 0x7;
                const uint32_t value = (opcode & 0x0400) ? field : getRegister(field);
                setRegister(rd, (opcode & 0x0200) ? addSetFlags(getRegister(rs), ~value, 1)
                                                  : addSetFlags(getRegister(rs), value, 0));
            } else { // 1: move shifted register
                bool carry = (cpsr & C_FLAG) != 0;
                const uint32_t value = barrelShift(getRegister(rs), (opcode >> 11) & 0x3, imm5, true, carry);
                setCarry(carry);
                updateNZFlags(value);
                setRegister(rd, value);
            }
            return true;

        case 0b001: // 3: move/compare/add/subtract immediate
            switch ((opcode >> 11) & 0x3) {
                case 0: setRegister(r8, imm8); updateNZFlags(imm8); break;              // MOV
                case 1: addSetFlags(getRegister(r8), ~imm8, 1); break;                  // CMP
                case 2: setRegister(r8, addSetFlags(getRegister(r8), imm8, 0)); break;  // ADD
                case 3: setRegister(r8, addSetFlags(getRegister(r8), ~imm8, 1)); break; // SUB
            }
            return true;

        case 0b010:
            if ((opcode & 0x1C00) == 0x0000) { // 4: ALU operations
                handleThumbAlu(opcode);
            } else if ((opcode & 0x1C00) == 0x0400) { // 5: hi register operations/BX
                const uint32_t hd = rd | ((opcode >> 4) & 0x8);
                const uint32_t value = getRegister((opcode >> 3) & 0xF);
                switch ((opcode >> 8) & 0x3) {
                    case 0: setRegister(hd, getRegister(hd) + value); break; // ADD
                    case 1: addSetFlags(getRegister(hd), ~value, 1); break;  // CMP
                    case 2: setRegister(hd, value); break;                   // MOV
                    case 3: branchExchange(value); break;                    // BX
                }
            } else if ((opcode & 0x1800) == 0x0800) { // 6: load PC-relative
                setRegister(r8, readMemory32((getRegister(PC) & ~2u) + imm8 * 4));
            } else { // 7/8: load/store with register offset
                const uint32_t address = getRegister(rs) + getRegister((opcode >> 6) & 0x7);
                switch ((opcode >> 9) & 0x7) {
                    case 0: writeMemory32(address, getRegister(rd)); break;          // STR
                    case 1: writeMemory16(address, getRegister(rd) & 0xFFFF); break; // STRH
                    case 2: writeMemory8(address, getRegister(rd) & 0xFF); break;    // STRB
                    case 3: setRegister(rd, static_cast<int8_t>(readMemory8(address))); break; // LDSB
                    case 4: setRegister(rd, loadWord(address)); break;               // LDR
                    case 5: setRegister(rd, loadHalf(address)); break;               // LDRH
                    case 6: setRegister(rd, readMemory8(address)); break;            // LDRB
                    case 7: setRegister(rd, loadSignedHalf(address)); break;         // LDSH
                }
            }
            return true;

        case 0b011: { // 9: load/store with immediate offset
            const bool byte = (opcode & 0x1000) != 0;
            const uint32_t address = getRegister(rs) + imm5 * (byte ? 1 : 4);
            if (load) setRegister(rd, byte ? readMemory8(address) : loadWord(address));
            else if (byte) writeMemory8(address, getRegister(rd) & 0xFF);
            else writeMemory32(address, getRegister(rd));
            return true;
        }

        case 0b100:
            if ((opcode & 0x1000) == 0) { // 10: load/store halfword
                const uint32_t address = getRegister(rs) + imm5 * 2;
                if (load) setRegister(rd, loadHalf(address));
                else writeMemory16(address, getRegister(rd) & 0xFFFF);
            } else { // 11: load/store SP-relative
                const uint32_t address = getRegister(SP) + imm8 * 4;
                if (load) setRegister(r8, loadWord(address));
                else writeMemory32(address, getRegister(r8));
            }
            return true;

        case 0b101:
            if ((opcode & 0x1000) == 0) { // 12: get address relative to PC or SP
                const uint32_t base = load ? getRegister(SP) : getRegister(PC) & ~2u;
                setRegister(r8, base + imm8 * 4);
            } else if ((opcode & 0x0F00) == 0x0000) { // 13: add offset to SP
                const uint32_t offset = (opcode & 0x7F) * 4;
                setRegister(SP, (opcode & 0x80) ? getRegister(SP) - offset : getRegister(SP) + offset);
            } else if ((opcode & 0x0600) == 0x0400) { // 14: PUSH/POP (STMDB SP!/LDMIA SP!)
                const uint32_t extra = (opcode & 0x0100) ? 1u << (load ? PC : LR) : 0;
                blockTransfer(SP, imm8 | extra, load, !load, load, true, false);
            } else {
                return false;
            }
            return true;

        case 0b110: {
            if ((opcode & 0x1000) == 0) { // 15: multiple load/store (LDMIA/STMIA)
                blockTransfer(r8, imm8, load, false, true, true, false);
                return true;
            }
            const uint32_t cond = (opcode >> 8) & 0xF;
            if (cond == 0xE) return false;
            if (cond == 0xF) handleSWI(imm8); // 17: SWI
            else if (checkCondition(cond)) {  // 16: conditional branch
                setRegister(PC, getRegister(PC) + static_cast<int8_t>(imm8) * 2);
            }
            return true;
        }

        default: {
            const uint32_t imm11 = opcode & 0x7FF;
            const int32_t offset = static_cast<int32_t>(imm11 << 21) >> 21;
            switch ((opcode >> 11) & 0x3) {
                case 0: // 18: unconditional branch
                    setRegister(PC, getRegister(PC) + offset * 2);
                    return true;
                case 2: // 19: BL, first half
                    setRegister(LR, getRegister(PC) + (static_cast<uint32_t>(offset) << 12));
                    return true;
                case 3: { // 19: BL, second half
                    const uint32_t target = getRegister(LR) + imm11 * 2;
                    setRegister(LR, (pc + 2) | 1);
                    setRegister(PC, target);
                    return true;
                }
                default: // the BLX suffix is ARMv5
                    return false;
            }
        }
    }
}

// --- Helper Implementations ---

void CPU::updateNZFlags(uint32_t result) {
    cpsr &= ~(N_FLAG | Z_FLAG);
    if (result == 0) cpsr |= Z_FLAG;
    if (result & N_FLAG) cpsr |= N_FLAG;
}
void CPU::setCarry(bool carry) {
    if (carry) cpsr |= C_FLAG;
    else cpsr &= ~C_FLAG;
}
// Adds with carry and sets NZCV; subtraction is a + ~b + 1
uint32_t CPU::addSetFlags(uint32_t a, uint32_t b, uint32_t carry) {
    const uint64_t wide = uint64_t(a) + b + carry;
    const uint32_t result = static_cast<uint32_t>(wide);
    updateNZFlags(result);
    setCarry(wide >> 32);
    cpsr &= ~V_FLAG;
    if (~(a ^ b) & (a ^ result) & N_FLAG) cpsr |= V_FLAG;
    return result;
}
bool CPU::checkCondition(uint32_t cond) const {
    bool n = cpsr & N_FLAG, z = cpsr & Z_FLAG, c = cpsr & C_FLAG, v = cpsr & V_FLAG;
    bool result;
    switch (cond) {
        case 0x0: result = z; break;
        case 0x1: result = !z; break;
        case 0x2: result = c; break;
        case 0x3: result = !c; break;
        case 0x4: result = n; break;
        case 0x5: result = !n; break;
        case 0x6: result = v; break;
        case 0x7: result = !v; break;
        case 0x8: result = c && !z; break;
        case 0x9: result = !c || z; break;
        case 0xA: result = n == v; break;
        case 0xB: result = n != v; break;
        case 0xC: result = !z && (n == v); break;
        case 0xD: result = z || (n != v); break;
        case 0xE: result = true; break;
        default: result = false; break;
    }
    
    return result;
}

uint8_t CPU::readMemory8(uint32_t address) { 
    uint8_t value = memory.read8(address); 
    debuggerTraceMemoryAccess(address, value, false, 1);
    return value;
}

uint16_t CPU::readMemory16(uint32_t address) { 
    uint16_t value = memory.read16(address); 
    debuggerTraceMemoryAccess(address, value, false, 2);
    return value;
}

uint32_t CPU::readMemory32(uint32_t address) { 
    uint32_t value = memory.read32(address); 
    debuggerTraceMemoryAccess(address, value, false, 4);
    return value;
}

void CPU::writeMemory8(uint32_t address, uint8_t value) { 
    debuggerTraceMemoryAccess(address, value, true, 1);
    memory.write8(address, value); 
}

void CPU::writeMemory16(uint32_t address, uint16_t value) { 
    debuggerTraceMemoryAccess(address, value, true, 2);
    memory.write16(address, value); 
}

void CPU::writeMemory32(uint32_t address, uint32_t value) { 
    debuggerTraceMemoryAccess(address, value, true, 4);
    memory.write32(address, value); 
}
uint32_t CPU::fetchArmOpcode() { return readMemory32(pc); }
uint16_t CPU::fetchThumbOpcode() { return readMemory16(pc); }
