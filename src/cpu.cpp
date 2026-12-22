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
    cpsr = SVC_MODE | F_FLAG | I_FLAG;
    sp_usr = 0x03007F00; sp_svc = 0x03007FE0; sp_irq = 0x03007FA0;
    lr_usr = 0; lr_svc = 0; lr_irq = 0;
    spsr_svc = 0; spsr_irq = 0;
    pc = 0x08000000;
    ime = false; halted = false;
}

uint32_t CPU::getRegister(int reg) const {
    if (reg < 13) return r[reg];
    if (reg == PC) return pc + (isThumbMode() ? 4 : 8);
    switch (cpsr & MODE_MASK) {
        case SVC_MODE: if (reg == SP) return sp_svc; else if (reg == LR) return lr_svc; break;
        case IRQ_MODE: if (reg == SP) return sp_irq; else if (reg == LR) return lr_irq; break;
        default: if (reg == SP) return sp_usr; else if (reg == LR) return lr_usr; break;
    }
    return 0;
}
void CPU::setRegister(int reg, uint32_t value) {
    if (reg < 13) { r[reg] = value; return; }
    if (reg == PC) {
        if (value == 0) {
            std::cerr << "[PC-ZERO] setRegister(PC,0) while executing from pc=0x"
                      << std::hex << pc << std::dec << "\n";
        }
        pc = value; return;
    }
    switch (cpsr & MODE_MASK) {
        case SVC_MODE: if (reg == SP) sp_svc = value; else if (reg == LR) lr_svc = value; break;
        case IRQ_MODE: if (reg == SP) sp_irq = value; else if (reg == LR) lr_irq = value; break;
        default: if (reg == SP) sp_usr = value; else if (reg == LR) lr_usr = value; break;
    }
}
uint32_t CPU::getSpsr() const { switch (cpsr & MODE_MASK) { case SVC_MODE: return spsr_svc; case IRQ_MODE: return spsr_irq; default: return cpsr; } }

void CPU::setSpsr(uint32_t value) { switch (cpsr & MODE_MASK) { case SVC_MODE: spsr_svc = value; break; case IRQ_MODE: spsr_irq = value; break; default: break; } }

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

        if (opcode == 0x0000) {
            std::cerr << "[UNDEF] THUMB fetched 0x0000 at PC=0x"
                      << std::hex << pc << " CPSR=0x" << cpsr << std::dec << "\n";
            dumpTraceWindow();
            halted = true;
            return 1;
        }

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

    // MSR (register)
    if ((opcode & 0x0FBFF000) == 0x0129F000 && (opcode & 0x00000FF0) == 0x00000000) {
        handleMsr(opcode);
        return true;
    }

    // MSR (immediate)
    if ((opcode & 0x0FBFF000) == 0x0329F000) {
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


// Function to handle halfword data transfers
void CPU::handleHalfwordDataTransfer(uint32_t opcode) {
    bool pre_indexed = (opcode >> 24) & 1;
    bool up = (opcode >> 23) & 1;
    bool immediate = (opcode >> 22) & 1;
    bool writeback = (opcode >> 21) & 1;
    bool load = (opcode >> 20) & 1;
    uint8_t rn = (opcode >> 16) & 0xF;  // Base register
    uint8_t rd = (opcode >> 12) & 0xF;  // Source/destination register
    
    uint32_t offset;
    if (immediate) {
        // Immediate offset: 4 bits in [11:8] and 4 bits in [3:0]
        offset = ((opcode >> 4) & 0xF0) | (opcode & 0xF);
    } else {
        // Register offset
        offset = getRegister(opcode & 0xF);
    }
    
    uint32_t address = getRegister(rn);
    
    // Apply offset based on addressing mode
    if (pre_indexed) {
        address = up ? address + offset : address - offset;
    }
    
    if (load) {
        // LDRH
        uint16_t value = readMemory16(address);
        setRegister(rd, value);
    } else {
        // STRH
        writeMemory16(address, getRegister(rd) & 0xFFFF);
    }
    
    // Handle post-indexed addressing and writeback
    if (!pre_indexed) {
        setRegister(rn, up ? address + offset : address - offset);
    } else if (writeback) {
        setRegister(rn, address);
    }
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
    const bool S = (opcode >> 22) & 1;   // PSR/user banked (ignored for now)
    const bool W = (opcode >> 21) & 1;   // writeback
    const bool L = (opcode >> 20) & 1;   // load/store
    const uint32_t rn = (opcode >> 16) & 0xF;
    uint16_t reglist = opcode & 0xFFFF;

    (void)S;

    uint32_t base = getRegister(rn);
    if (rn == PC) base = pc + 8; // pipelined PC in ARM state

    // ARM quirk: empty reglist transfers PC (r15) once.
    // It also uses a transfer count of 1 for address calculation and writeback.
    bool empty_list = (reglist == 0);
    int count = empty_list ? 1 : 0;

    if (!empty_list) {
        for (int i = 0; i < 16; i++) {
            if (reglist & (1u << i)) count++;
        }
    }

    // Compute start address (your mapping is correct)
    uint32_t addr = base;
    if (U) {
        // Increment
        addr = P ? (base + 4) : base;                 // IB : IA
    } else {
        // Decrement
        addr = P ? (base - 4 * count) : (base - 4 * (count - 1)); // DB : DA
    }

    auto do_load_reg = [&](int rIndex, uint32_t value) {
          if (rIndex == PC) {
              if (value == 0) {
                  std::cerr << "[PC-ZERO] LDM loaded PC=0 from pc=0x" << std::hex << pc << std::dec << "\n";
                  dumpTraceWindow();
              }
              pc = value & ~1u;
              if (value & 1u) cpsr |= T_BIT;
              else            cpsr &= ~T_BIT;
          } else {
              setRegister(rIndex, value);
          }
      };

    auto do_store_reg = [&](int rIndex) {
        uint32_t value = getRegister(rIndex);

        // STM storing PC uses a pipelined value (commonly PC+12 for STM, PC+8 for most others).
        // We'll approximate it. Your core uses 'pc' as current executing address.
        if (rIndex == PC) {
            value = pc + 12;
        }

        writeMemory32(addr, value);
    };

    if (empty_list) {
        // Transfer PC only
        if (L) {
            uint32_t value = readMemory32(addr);
            do_load_reg(PC, value);
            branchTaken = true;
        } else {
            do_store_reg(PC);
        }
        addr += 4;
    } else {
        // Normal reglist transfer: ascending order, addr += 4 each reg
        for (int rIndex = 0; rIndex < 16; rIndex++) {
            if (!(reglist & (1u << rIndex))) continue;

            if (L) {
                uint32_t value = readMemory32(addr);
                do_load_reg(rIndex, value);
                if (rIndex == PC) branchTaken = true;   // ADD THIS
            } else {
                do_store_reg(rIndex);
            }

            addr += 4;
        }
    }

    // Writeback
    // Writeback happens when W=1 (and always happens effectively for post-indexed forms on many assemblers,
    // but architecturally W controls it).
    if (W) {
        uint32_t new_base = U ? (base + 4 * count) : (base - 4 * count);

        // If LDM and base register is in reglist, writeback is suppressed on some cores.
        // Keep your original guard.
        if (!(L && !empty_list && (reglist & (1u << rn)))) {
            setRegister(rn, new_base);
        }
    }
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

// ARM Single Data Transfer: LDR/STR (immediate or register offset)
// Handles:
// - pre/post indexing
// - add/sub offset
// - writeback
// - byte/word transfers
// - register offset with barrel shifter (incl. RRX)
// Notes / TODOs (accuracy later):
// - Unaligned word loads/stores on ARM7TDMI have specific rotate behavior.
// - When Rn == PC or Rd == PC there are pipeline nuances.
// - When writeback and Rd==Rn with load, behavior is special (UNPREDICTABLE on some cores).
void CPU::handleLoadStore(uint32_t opcode) {
    const uint32_t rn = (opcode >> 16) & 0xF;
    const uint32_t rd = (opcode >> 12) & 0xF;

    const bool I = (opcode >> 25) & 1; // 0=imm12, 1=register (shifted) offset
    const bool P = (opcode >> 24) & 1; // 1=pre-index, 0=post-index
    const bool U = (opcode >> 23) & 1; // 1=add, 0=sub
    const bool B = (opcode >> 22) & 1; // 1=byte, 0=word
    const bool W = (opcode >> 21) & 1; // writeback (in pre-index); in post-index it must write back
    const bool L = (opcode >> 20) & 1; // 1=load, 0=store

    uint32_t base = getRegister(rn);
    if (rn == PC) {
        // PC is pipelined in ARM state (your core uses pc as executing address)
        base = pc + 8;
    }

    // Compute offset
    uint32_t offset = 0;
    if (!I) {
        // immediate offset (imm12)
        offset = opcode & 0xFFF;
    } else {
        // register offset with optional shift
        const uint32_t rm = opcode & 0xF;
        uint32_t rm_val = getRegister(rm);
        if (rm == PC) rm_val = pc + 8;

        const uint32_t shift_type = (opcode >> 5) & 0x3;   // 0=LSL,1=LSR,2=ASR,3=ROR
        const uint32_t shift_imm  = (opcode >> 7) & 0x1F;  // immediate shift amount

        offset = rm_val;

        if (shift_imm == 0) {
            // Special cases when shift_imm == 0
            switch (shift_type) {
                case 0: // LSL #0 => no change
                    break;

                case 1: // LSR #0 => LSR #32
                    offset = 0;
                    break;

                case 2: // ASR #0 => ASR #32 (all bits = sign bit)
                    offset = (offset & 0x80000000u) ? 0xFFFFFFFFu : 0u;
                    break;

                case 3: { // ROR #0 => RRX
                    const uint32_t carry_in = (cpsr & C_FLAG) ? 1u : 0u;
                    offset = (carry_in << 31) | (offset >> 1);
                    break;
                }
            }
        } else {
            // Normal shift
            switch (shift_type) {
                case 0: // LSL
                    offset = offset << shift_imm;
                    break;
                case 1: // LSR
                    offset = offset >> shift_imm;
                    break;
                case 2: // ASR
                    offset = static_cast<uint32_t>(static_cast<int32_t>(offset) >> shift_imm);
                    break;
                case 3: // ROR
                    offset = (offset >> shift_imm) | (offset << (32 - shift_imm));
                    break;
            }
        }
    }

    // Effective address
    uint32_t addr = base;
    uint32_t base_plus_off = U ? (base + offset) : (base - offset);

    if (P) {
        // pre-index: address is base +/- offset
        addr = base_plus_off;
    } else {
        // post-index: address is base, writeback uses base +/- offset after transfer
        addr = base;
    }

    // Transfer
    if (L) {
        if (B) {
            uint32_t data = readMemory8(addr);
            setRegister(rd, data);
        } else {
            uint32_t data = readMemory32(addr);
            setRegister(rd, data);
        }
    } else {
        uint32_t data = getRegister(rd);
        if (rd == PC) {
            // storing PC stores the pipelined value (approx pc+8) in ARM state
            data = pc + 8;
        }

        if (B) writeMemory8(addr, data & 0xFF);
        else   writeMemory32(addr, data);
    }

    // Writeback rules:
    // - Post-index (P=0): always write back.
    // - Pre-index (P=1): write back only if W=1.
    if (!P || W) {
        setRegister(rn, base_plus_off);
    }
}

void CPU::checkAndHandleInterrupts(){
    if (ime && !(cpsr & I_FLAG)) {
        uint16_t ie = readMemory16(REG_IE);
        uint16_t iflag = readMemory16(REG_IF);
        if (ie & iflag) {
            halted = false;                 // wake up
            setSpsr(cpsr);
            switchMode(IRQ_MODE);
            setRegister(LR, pc + (isThumbMode() ? 2 : 4));
            cpsr |= I_FLAG;
            cpsr &= ~T_BIT;

            // HLE: don't jump into fake BIOS. Directly acknowledge and return.
            // Real BIOS at 0x18 pushes r0-r3,r12,lr; reads IE/IF via 0x03FFFFF8 mirror;
            // calls user handler ptr at 0x03007FFC; on return does mode switch back
            // and "SUBS PC,LR,#4" (restores CPSR from SPSR_irq).
            cpsr = getSpsr();                // restore caller's CPSR/mode
            switchMode((CpuMode)(cpsr & MODE_MASK));
            pc = getRegister(LR) - 4;        // resume where it was interrupted
        }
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
    uint32_t rn_val = getRegister(opcode & 0xF);
    if (rn_val == 0) std::cerr << "[PC-ZERO] BX to 0 from pc=0x" << std::hex << pc << std::dec << "\n";
    if(rn_val & 1)cpsr|=T_BIT; else cpsr&=~T_BIT;
    pc = rn_val & ~1;
    branchTaken = true;
}

void CPU::handleMsr(uint32_t opcode) {
    bool to_spsr = (opcode>>22)&1;
    std::cout << "[MSR] PC=0x" << std::hex << pc
          << " opcode=0x" << opcode
          << " CPSR(before)=0x" << cpsr << std::dec << "\n";
    if((opcode&(1<<25))==0){
        uint32_t mask=(opcode>>16)&0xF; uint32_t rm_val=getRegister(opcode&0xF);
        if(to_spsr)setSpsr(rm_val); else { if((mask&1)) cpsr = (cpsr&0xFFFFFF00)|(rm_val&0xFF); }
    } else { //imm
        uint32_t imm=opcode&0xFF, rot=((opcode>>8)&0xF)*2; uint32_t val=(imm>>rot)|(imm<<(32-rot));
        if(!to_spsr) cpsr=(cpsr&~0xFF000000)|(val&0xFF000000);
    }
}

void CPU::handleMrs(uint32_t opcode) {
    bool spsr = (opcode >> 22) & 1;          // 0 = CPSR, 1 = SPSR
    uint32_t rd = (opcode >> 12) & 0xF;
    uint32_t value = spsr ? getSpsr() : cpsr;
    setRegister(rd, value);
}

void CPU::dumpROMArea(uint32_t address, int num_bytes = 32) {
    std::cout << "\n=== ROM DUMP around 0x" << std::hex << address << " ===" << std::dec << std::endl;
    
    uint32_t start_addr = address & 0xFFFFFFFE;  // Align to even address
    for (int i = -16; i < num_bytes; i += 2) {
        uint32_t addr = start_addr + i;
        if (addr >= 0x8000000 && addr < 0x10000000) {
            uint16_t data = readMemory16(addr);
            std::cout << "0x" << std::hex << std::setw(8) << std::setfill('0') << addr 
                      << ": 0x" << std::setw(4) << data;
            
            // Add instruction interpretation
            if (addr == address) std::cout << " <-- CURRENT";
            if ((data & 0xF800) == 0xF000) std::cout << " [BL_FIRST]";
            if ((data & 0xF800) == 0xF800) std::cout << " [BL_SECOND]";
            if ((data & 0xF000) == 0xD000) std::cout << " [COND_BRANCH]";
            
            std::cout << std::dec << std::endl;
        }
    }
    std::cout << "=== END ROM DUMP ===" << std::endl << std::endl;
}

// THUMB implementation 
bool CPU::decodeThumb(uint16_t opcode) {
    //std::cout << "[DECODE_THUMB] Enter: PC=0x" << std::hex << pc 
    //          << " opcode=0x" << std::setw(4) << std::setfill('0') << opcode << std::dec << std::endl;
    
    // Format 1/2: Move shifted register (0x0000-0x07FF)
    if (((opcode >> 11) & 0b11111) <= 0b00010) {
        uint8_t opcode_type = (opcode >> 11) & 0x3;  // 00: LSL, 01: LSR, 10: ASR
        uint8_t offset = (opcode >> 6) & 0x1F;       // 5-bit immediate for shift amount
        uint8_t rs = (opcode >> 3) & 0x7;            // Source register
        uint8_t rd = opcode & 0x7;                   // Destination register
        
        uint32_t value = getRegister(rs);
        uint32_t result = 0;
        bool carry_out = cpsr & C_FLAG;  // Default to current carry flag
        
        switch (opcode_type) {
            case 0: // LSL
                if (offset == 0) {
                    result = value;
                } else {
                    carry_out = (value >> (32 - offset)) & 1;
                    result = value << offset;
                }
                break;
            case 1: // LSR
                if (offset == 0) {  // Special case: LSR #32
                    carry_out = value >> 31;
                    result = 0;
                } else {
                    carry_out = (value >> (offset - 1)) & 1;
                    result = value >> offset;
                }
                break;
            case 2: // ASR
                if (offset == 0) {  // Special case: ASR #32
                    carry_out = value >> 31;
                    result = (value & 0x80000000) ? 0xFFFFFFFF : 0;
                } else {
                    carry_out = (value >> (offset - 1)) & 1;
                    // Arithmetic shift maintains sign bit
                    result = ((int32_t)value) >> offset;
                }
                break;
        }
        
        setRegister(rd, result);
        
        // Update flags
        updateNZFlags(result);
        if (carry_out) cpsr |= C_FLAG;
        else cpsr &= ~C_FLAG;
        
        //std::cout << "[DECODE_THUMB] Exit: Format 1/2 completed" << std::endl;
        return true;
    }
    
    // Format 3: Add/subtract (0x1800-0x1FFF)
    else if (((opcode >> 11) & 0b11111) == 0b00011) {
		handleThumbAddSubtract(opcode);
		return true;
	}
		
    // Format 4/5: MOV/CMP/ADD/SUB immediate (0x2000-0x3FFF)
    else if (((opcode >> 13) & 0b111) == 0b001) {
        uint8_t op = (opcode >> 11) & 0x3;
        uint8_t rd = (opcode >> 8) & 0x7;
        uint8_t imm8 = opcode & 0xFF;
        
        uint32_t rd_val = getRegister(rd);
        uint32_t result;
        
        switch (op) {
            case 0: // MOV
                result = imm8;
                setRegister(rd, result);
                break;
            case 1: // CMP
                result = rd_val - imm8;
                updateCVFlagsForSub(rd_val, imm8, result);
                break;
            case 2: // ADD
                result = rd_val + imm8;
                setRegister(rd, result);
                updateCVFlagsForAdd(rd_val, imm8, result);
                break;
            case 3: // SUB
                result = rd_val - imm8;
                setRegister(rd, result);
                updateCVFlagsForSub(rd_val, imm8, result);
                break;
        }
        
        updateNZFlags(result);
        
        //std::cout << "[DECODE_THUMB] Exit: Format 4/5 completed" << std::endl;
        return true;
    }
    
    // Format 6: ALU operations (0x4000-0x43FF)
    else if ((opcode & 0xFFC0) == 0x4000) {
        uint8_t op = (opcode >> 6) & 0xF;
        uint8_t rs = (opcode >> 3) & 0x7;
        uint8_t rd = opcode & 0x7;
        
        uint32_t rd_val = getRegister(rd);
        uint32_t rs_val = getRegister(rs);
        uint32_t result = 0;
        
        switch (op) {
            case 0x0: // AND
                result = rd_val & rs_val;
                setRegister(rd, result);
                break;
            case 0x1: // EOR (XOR)
                result = rd_val ^ rs_val;
                setRegister(rd, result);
                break;
            case 0x2: // LSL
                {
                    uint8_t shift = rs_val & 0xFF;
                    if (shift == 0) {
                        result = rd_val;
                    } else if (shift < 32) {
                        bool carry_out = (shift > 0) ? (rd_val >> (32 - shift)) & 1 : 0;
                        result = rd_val << shift;
                        if (carry_out) cpsr |= C_FLAG; else cpsr &= ~C_FLAG;
                    } else {
                        result = 0;
                        if (shift == 32) cpsr = (cpsr & ~C_FLAG) | ((rd_val & 1) ? C_FLAG : 0);
                        else cpsr &= ~C_FLAG;
                    }
                    setRegister(rd, result);
                }
                break;
            case 0x3: // LSR
                {
                    uint8_t shift = rs_val & 0xFF;
                    if (shift == 0) {
                        result = rd_val;
                    } else if (shift < 32) {
                        bool carry_out = (shift > 0) ? (rd_val >> (shift - 1)) & 1 : 0;
                        result = rd_val >> shift;
                        if (carry_out) cpsr |= C_FLAG; else cpsr &= ~C_FLAG;
                    } else {
                        result = 0;
                        if (shift == 32) cpsr = (cpsr & ~C_FLAG) | ((rd_val >> 31) ? C_FLAG : 0);
                        else cpsr &= ~C_FLAG;
                    }
                    setRegister(rd, result);
                }
                break;
            case 0x4: // ASR
                {
                    uint8_t shift = rs_val & 0xFF;
                    if (shift == 0) {
                        result = rd_val;
                    } else if (shift < 32) {
                        bool carry_out = (shift > 0) ? (rd_val >> (shift - 1)) & 1 : 0;
                        result = (int32_t)rd_val >> shift;
                        if (carry_out) cpsr |= C_FLAG; else cpsr &= ~C_FLAG;
                    } else {
                        result = (rd_val & 0x80000000) ? 0xFFFFFFFF : 0;
                        cpsr = (cpsr & ~C_FLAG) | ((rd_val >> 31) ? C_FLAG : 0);
                    }
                    setRegister(rd, result);
                }
                break;
            case 0x5: // ADC
                {
                    bool carry = (cpsr & C_FLAG) ? 1 : 0;
                    result = rd_val + rs_val + carry;
                    setRegister(rd, result);
                    updateCVFlagsForAdd(rd_val, rs_val + carry, result);
                }
                break;
            case 0x6: // SBC
                {
                    bool carry = (cpsr & C_FLAG) ? 1 : 0;
                    result = rd_val - rs_val - (!carry);
                    setRegister(rd, result);
                    updateCVFlagsForSub(rd_val, rs_val + (!carry), result);
                }
                break;
            case 0x7: // ROR
                {
                    uint8_t shift = rs_val & 0x1F;
                    if (shift == 0) {
                        result = rd_val;
                    } else {
                        result = (rd_val >> shift) | (rd_val << (32 - shift));
                        bool carry_out = (result >> 31) & 1;
                        if (carry_out) cpsr |= C_FLAG; else cpsr &= ~C_FLAG;
                    }
                    setRegister(rd, result);
                }
                break;
            case 0x8: // TST
                result = rd_val & rs_val;
                break;
            case 0x9: // NEG
                result = 0 - rs_val;
                setRegister(rd, result);
                updateCVFlagsForSub(0, rs_val, result);
                break;
            case 0xA: // CMP
                result = rd_val - rs_val;
                updateCVFlagsForSub(rd_val, rs_val, result);
                break;
            case 0xB: // CMN
                result = rd_val + rs_val;
                updateCVFlagsForAdd(rd_val, rs_val, result);
                break;
            case 0xC: // ORR
                result = rd_val | rs_val;
                setRegister(rd, result);
                break;
            case 0xD: // MUL
                result = rd_val * rs_val;
                setRegister(rd, result);
                break;
            case 0xE: // BIC
                result = rd_val & ~rs_val;
                setRegister(rd, result);
                break;
            case 0xF: // MVN
                result = ~rs_val;
                setRegister(rd, result);
                break;
        }
        
        updateNZFlags(result);
        
        //std::cout << "[DECODE_THUMB] Exit: Format 6 completed" << std::endl;
        return true;
    }
    
     // For MULS (0x4391)
    else if ((opcode & 0xFF80) == 0x4380) {  // MULS instruction (0x4340-0x437F)
        uint8_t rd = opcode & 0x7;
        uint8_t rm = (opcode >> 3) & 0x7;
        uint32_t result = getRegister(rd) * getRegister(rm);
        setRegister(rd, result);
        updateNZFlags(result);
        // Note: GBA MULS doesn't update carry or overflow flags
        
        //std::cout << "[DECODE_THUMB] Exit: MULS completed" << std::endl;
        return true;  // Add return to prevent falling through
    }
    
    // BX (Thumb): 0100 0111 0 Rm:4 000  -> mask 0xFF87 == 0x4700
    else if ((opcode & 0xFF87) == 0x4700) {
        uint8_t rm = (opcode >> 3) & 0xF;
        uint32_t target = getRegister(rm);
        if (target == 0) std::cerr << "[PC-ZERO] Thumb BX to 0 from pc=0x" << std::hex << pc << std::dec << "\n";
        if (target & 1u) cpsr |= T_BIT; else cpsr &= ~T_BIT;
        pc = target & ~1u;
        branchTaken = true;
        return true;
    }


    // High register operations (ADD/CMP/MOV): 0x4400-0x46FF
    else if ((opcode & 0xFC00) == 0x4400) {
        uint8_t op = (opcode >> 8) & 0x3;                  // 0=ADD,1=CMP,2=MOV,3=??? (BX handled above)
        uint8_t h1 = (opcode >> 7) & 0x1;                  // high bit of Rs
        uint8_t h2 = (opcode >> 6) & 0x1;                  // high bit of Rd
        uint8_t rs = ((opcode >> 3) & 0x7) | (h1 << 3);    // full 4-bit source reg
        uint8_t rd = (opcode & 0x7) | (h2 << 3);           // full 4-bit dest reg

        uint32_t rs_val = getRegister(rs);

        switch (op) {
            case 0: // ADD
                setRegister(rd, getRegister(rd) + rs_val);
                break;
            case 1: // CMP
                {
                    uint32_t rd_val = getRegister(rd);
                    uint32_t result = rd_val - rs_val;
                    updateNZFlags(result);
                    updateCVFlagsForSub(rd_val, rs_val, result);
                }
                break;
            case 2: // MOV
                // MOV to PC is effectively a branch (and may switch state via bit0)
                if (rd == PC) {
                    if (rs_val & 1u) cpsr |= T_BIT;
                    else             cpsr &= ~T_BIT;
                    pc = rs_val & ~1u;
                    branchTaken = true;
                } else {
                    setRegister(rd, rs_val);
                }
                break;
            case 3:
                // op=3 in this group is BX/BLX, which is handled above for BX.
                //Implement BLX later.
                break;
        }
        return true;
    }
    
    // Format 8: PC-relative LDR (0x4800-0x4FFF)
    else if ((opcode & 0xF800) == 0x4800) {
        uint8_t rd = (opcode >> 8) & 0x7;
        uint16_t imm8 = opcode & 0xFF;
        uint32_t addr = ((pc + 4) & ~2) + (imm8 << 2);  // PC is aligned to 4 bytes
        
        setRegister(rd, readMemory32(addr));
        
        //std::cout << "[DECODE_THUMB] Exit: PC-relative LDR completed" << std::endl;
        return true;
    }
    
    // Format 9: STR/LDR with immediate offset (0x6000-0x6FFF)
    else if ((opcode & 0xF000) == 0x6000) {
        uint8_t rd = opcode & 0x7;                    // destination register
        uint8_t rb = (opcode >> 3) & 0x7;            // base register
        uint32_t offset = (opcode >> 6) & 0x1F;      // 5-bit immediate offset
        bool is_load = (opcode >> 11) & 1;           // 1 for LDR, 0 for STR
        uint32_t addr = getRegister(rb) + (offset << 2); // offset is multiplied by 4

        if (is_load) {
            setRegister(rd, readMemory32(addr));
        } else {
            writeMemory32(addr, getRegister(rd));
        }
        
        //std::cout << "[DECODE_THUMB] Exit: Format 9 completed" << std::endl;
        return true;
    }
    
    // STRB/LDRB immediate (0x7000-0x7FFF)
    else if ((opcode & 0xF000) == 0x7000) {
        bool is_load = (opcode >> 11) & 1;
        uint8_t ro = (opcode >> 6) & 0x1F;   // imm5
        uint8_t rb = (opcode >> 3) & 0x7;
        uint8_t rd = opcode & 0x7;
        uint32_t addr = getRegister(rb) + ro; // byte offset

        if (is_load) setRegister(rd, readMemory8(addr));
        else         writeMemory8(addr, getRegister(rd) & 0xFF);
        return true;
    }

    // STRH/LDRH immediate (0x8000-0x8FFF)
    else if ((opcode & 0xF000) == 0x8000) {
        bool is_load = (opcode >> 11) & 1;
        uint8_t imm5 = (opcode >> 6) & 0x1F;
        uint8_t rb = (opcode >> 3) & 0x7;
        uint8_t rd = opcode & 0x7;
        uint32_t addr = getRegister(rb) + (imm5 << 1);

        if (is_load) setRegister(rd, readMemory16(addr));
        else         writeMemory16(addr, getRegister(rd) & 0xFFFF);
        return true;
    }

    // SP-relative STR/LDR (word) (0x9000-0x9FFF)
    else if ((opcode & 0xF000) == 0x9000) {
        bool is_load = (opcode >> 11) & 1;
        uint8_t rd = (opcode >> 8) & 0x7;
        uint8_t imm8 = opcode & 0xFF;
        uint32_t addr = getRegister(SP) + (imm8 << 2);

        if (is_load) setRegister(rd, readMemory32(addr));
        else         writeMemory32(addr, getRegister(rd));
        return true;
    }

    // Format 10-11: All other load/store operations (0x5000-0x5FFF, 0x7000-0x7FFF)
    else if ((opcode & 0xE000) == 0x5000) {
        uint8_t rd = opcode & 0x7;
        uint8_t rb = (opcode >> 3) & 0x7;
        uint32_t addr;
        
        if ((opcode & 0xF200) == 0x5000) {
            // Register offset
            uint8_t ro = (opcode >> 6) & 0x7;
            addr = getRegister(rb) + getRegister(ro);
        } else if ((opcode & 0xF000) == 0x8000) {
            // Immediate offset for H transfer
            addr = getRegister(rb) + (((opcode >> 6) & 0x1F) << 1);
        } else {
            // Immediate offset
            addr = getRegister(rb) + (((opcode >> 6) & 0x1F) << 2);
        }
        
        bool is_load = (opcode >> 11) & 1;
        uint8_t op = (opcode >> 10) & 3;
        
        if (is_load) {
            switch (op) {
                case 0: setRegister(rd, readMemory32(addr)); break;
                case 1: setRegister(rd, (int32_t)(int8_t)readMemory8(addr)); break;
                case 2: setRegister(rd, readMemory8(addr)); break;
                case 3: setRegister(rd, readMemory16(addr)); break;
            }
        } else {
            switch (op) {
                case 0: writeMemory32(addr, getRegister(rd)); break;
                case 1: writeMemory16(addr, getRegister(rd)); break;
                case 2: writeMemory8(addr, getRegister(rd)); break;
                case 3: writeMemory16(addr, getRegister(rd)); break;
            }
        }
        
        //std::cout << "[DECODE_THUMB] Exit: Format 10-11 completed" << std::endl;
        return true;
    }
    
    // Format 12: ADD Rd, PC/SP, #imm (0xA000-0xAFFF)
    else if ((opcode & 0xF000) == 0xA000) {
        uint8_t rd = (opcode >> 8) & 0x7;
        uint32_t imm = (opcode & 0xFF) << 2; // imm8 * 4

        uint32_t base;
        if (opcode & 0x0800) {
            // 0xA800-0xAFFF: ADD Rd, PC, #imm
            // Thumb PC value is (address of current instr + 4) aligned to 4
            base = (pc + 4) & ~3u;
        } else {
            // 0xA000-0xA7FF: ADD Rd, SP, #imm
            base = getRegister(SP);
        }

        setRegister(rd, base + imm);
        // Flags are NOT affected
        return true;
    }
    
    // Format 12-15: Stack operations and load/store multiple (0x9000-0xBFFF)
    else if ((opcode & 0xE000) == 0xB000) {
        if ((opcode & 0xF600) == 0xB400) {
            // PUSH/POP
            bool is_pop = (opcode >> 11) & 1;
            bool pc_lr = (opcode >> 8) & 1;
            uint8_t rlist = opcode & 0xFF;
            uint32_t sp = getRegister(SP);
            
            if (!is_pop) {
                if (pc_lr) {
                    sp -= 4;
                    writeMemory32(sp, getRegister(LR));
                }
                for (int i = 7; i >= 0; --i) {
                    if (rlist & (1 << i)) {
                        sp -= 4;
                        writeMemory32(sp, getRegister(i));
                    }
                }
            } else {
                for (int i = 0; i < 8; i++) {
                    if (rlist & (1 << i)) {
                        setRegister(i, readMemory32(sp));
                        sp += 4;
                    }
                }
                if (pc_lr) {
                    uint32_t popped = readMemory32(sp);
                    if (popped == 0) std::cerr << "[PC-ZERO] POP loaded PC=0 from pc=0x" << std::hex << pc << std::dec << "\n";
                    setRegister(PC, popped & ~1);
                    branchTaken = true;
                    sp += 4;
                }

            }
            setRegister(SP, sp);
        }
        else if ((opcode & 0xFF80) == 0xB080) {
            // ADD/SUB SP
            uint32_t sp = getRegister(SP);
            uint32_t imm = (opcode & 0x7F) << 2;
            setRegister(SP, (opcode & 0x80) ? sp - imm : sp + imm);
        }
        
        //std::cout << "[DECODE_THUMB] Exit: Format 12-15 completed" << std::endl;
        return true;
    }
    
    // Format 16: Load/store multiple (LDMIA/STMIA) (0xC000-0xCFFF)
    else if ((opcode & 0xF000) == 0xC000) {
        bool is_load = (opcode >> 11) & 1;
        uint8_t rb = (opcode >> 8) & 0x7;
        uint8_t rlist = opcode & 0xFF;

        uint32_t addr = getRegister(rb);
        uint32_t curr = addr;

        // Transfer r0-r7 in ascending order
        for (int r = 0; r < 8; r++) {
            if (!(rlist & (1u << r))) continue;

            if (is_load) {
                setRegister(r, readMemory32(curr));
            } else {
                writeMemory32(curr, getRegister(r));
            }
            curr += 4;
        }

        // If rlist == 0, ARM/Thumb have special behavior; for now treat as "no regs" and no writeback.
        //Revisit later if needed.
        if (rlist != 0) {
            setRegister(rb, curr); // writeback always to final address
        }

        return true;
    }
    
    // Format 17-18: Conditional branch and SWI (0xD000-0xDFFF)
    else if ((opcode & 0xF000) == 0xD000) {
        uint8_t cond = (opcode >> 8) & 0xF;
        if (cond == 0xF) {
             // Extract SWI number from the instruction
            uint8_t swiNumber = opcode & 0xFF;
            
            /*// Save state as if we were going to jump to BIOS
            setSpsr(cpsr);
            switchMode(SVC_MODE);
            setRegister(LR, getRegister(PC));*/
            
            // Instead of jumping to vector, call our handler
            handleSWI(swiNumber);
            
            // Don't modify PC, let the normal PC+2 happen
            //std::cout << "[DECODE_THUMB] Exit: SWI emulated" << std::endl;
            return true;
        } else {
            // Conditional branch
            int8_t offset = (int8_t)(opcode & 0xFF);
            uint32_t target = pc + 2 + (offset << 1);
            bool should_branch = checkCondition(cond);
            
            std::cout << "[COND_BRANCH] PC=0x" << std::hex << pc 
                      << " opcode=0x" << std::setw(4) << std::setfill('0') << opcode
                      << " cond=0x" << (int)cond << " offset=" << std::dec << (int)offset
                      << " target=0x" << std::hex << target 
                      << " CPSR=0x" << cpsr << " branch=" << should_branch << std::dec << std::endl;
            
            if (should_branch) {
                pc = target;
                branchTaken = true;
            }
            
            //std::cout << "[DECODE_THUMB] Exit: Conditional branch completed" << std::endl;
            return true;
        }
    }
    
    // Format 19-20: Branch and long branch with link (0xE000-0xFFFF)
    else if ((opcode & 0xE000) == 0xE000) {  // Branch and BL
        // First half of BL (0xF000-0xF7FF)
        if ((opcode & 0xF800) == 0xF000) {
            // Save high offset in LR (sign-extended)
            int32_t offset_high = (opcode & 0x7FF) << 12;
            if (offset_high & (1 << 22)) offset_high |= 0xFF800000;
            uint32_t lr_val = pc + 2 + offset_high;
            setRegister(LR, lr_val);
            
            /*std::cout << "[BL FIRST HALF] PC=0x" << std::hex << pc 
                      << " Opcode=0x" << std::setw(4) << std::setfill('0') << opcode
                      << " offset_high=0x" << offset_high 
                      << " LR_set_to=0x" << lr_val 
                      << " next_PC_should_be=0x" << (pc + 2) << std::dec << std::endl;
                      
            std::cout << "[DECODE_THUMB] Exit: BL first half completed" << std::endl;*/
            return true;
        }
        // Second half of BL (0xF800-0xFFFF)
        else if ((opcode & 0xF800) == 0xF800) {
            uint32_t oldLR = getRegister(LR);
            int32_t offset_low = (opcode & 0x7FF) << 1;
            uint32_t target = oldLR + offset_low;
            uint32_t ret_addr = (pc + 2) | 1;
            setRegister(LR, ret_addr);
            
            /*std::cout << "[BL SECOND HALF] PC=0x" << std::hex << pc
                      << " Opcode=0x" << std::setw(4) << std::setfill('0') << opcode
                      << " oldLR=0x" << oldLR 
                      << " offset_low=0x" << offset_low
                      << " target=0x" << target 
                      << " new_LR=0x" << ret_addr << std::dec << std::endl;*/
            
            // Check if this looks like a valid BL sequence
            if (oldLR == 0) {
                std::cerr << "[BL ERROR] LR was zero! Previous BL first half was likely skipped or not executed!" << std::endl;
                dumpROMArea(pc, 32);  // Dump ROM to see what's actually there
            }
            
            pc = target & ~1;
            branchTaken = true;
            //std::cout << "[DECODE_THUMB] Exit: BL second half completed" << std::endl;
            return true;
        }
        // Unconditional branch (0xE000-0xEFFF)
        else {
            int32_t offset = ((int32_t)((opcode & 0x7FF) << 21)) >> 20;
            uint32_t target = pc + 2 + offset;
            
            /*std::cout << "[THUMB BRANCH] PC=0x" << std::hex << pc 
                      << " Opcode=0x" << std::setw(4) << std::setfill('0') << opcode
                      << " offset=0x" << offset 
                      << " target=0x" << target << std::dec << std::endl;*/
                      
            pc = target;
            branchTaken = true; 
            //std::cout << "[DECODE_THUMB] Exit: Unconditional branch completed" << std::endl;
            return true;
        }
    }
   
    else {
        std::cerr << "[cpu.cpp:" << __LINE__ << "]: Unimplemented Thumb Opcode 0x" 
                  << std::hex << opcode << " at PC=0x" << (pc - 2) << std::dec << std::endl;
    }
    
    std::cout << "[DECODE_THUMB] Exit: Unhandled instruction" << std::endl;
    
    return false;
}

// --- Helper Implementations ---

void CPU::handleThumbAddSubtract(uint16_t opcode) {
    bool immediate_operand = (opcode >> 10) & 1;
    bool is_subtraction = (opcode >> 9) & 1;
    uint8_t rn_or_imm3 = (opcode >> 6) & 0x7;
    uint8_t rs = (opcode >> 3) & 0x7;
    uint8_t rd = opcode & 0x7;
    
    std::cout << "[THUMB_ADD_SUB] " << (is_subtraction ? "SUB" : "ADD") 
              << " r" << (int)rd << ", r" << (int)rs << ", "
              << (immediate_operand ? "#" : "r") << (int)rn_or_imm3 << std::endl;
    
    uint32_t op1 = getRegister(rs);
    uint32_t op2 = immediate_operand ? rn_or_imm3 : getRegister(rn_or_imm3);
    uint32_t result;
    
    if (is_subtraction) {
        result = op1 - op2;
        updateCVFlagsForSub(op1, op2, result);
    } else {
        result = op1 + op2;
        updateCVFlagsForAdd(op1, op2, result);
    }
    
    setRegister(rd, result);
    updateNZFlags(result);
}

void CPU::handleThumbBranchExchange(uint16_t opcode) {
    uint8_t rm = (opcode >> 3) & 0xF;
    uint32_t target = getRegister(rm);
    
    std::cout << "[THUMB_BX] BX r" << (int)rm << " -> 0x" << std::hex << target << std::dec << std::endl;
    
    if (target & 1) {
        // Branch to THUMB state
        cpsr |= T_BIT;
        pc = target & ~1;
    } else {
        // Branch to ARM state
        cpsr &= ~T_BIT;
        pc = target & ~3;
    }
}

void CPU::branch(uint32_t targetAddress, bool link) {
    if (link) {
        setRegister(LR, pc + 4);   // fixed: no longer uses getRegister(PC)
    }
    setRegister(PC, targetAddress);
    branchTaken = true;
}


void CPU::updateNZFlags(uint32_t result) {
    cpsr &= ~(N_FLAG | Z_FLAG);
    if (result == 0) cpsr |= Z_FLAG;
    if (result & N_FLAG) cpsr |= N_FLAG;
}
void CPU::updateCVFlagsForAdd(uint32_t op1, uint32_t op2, uint32_t result) {
    cpsr &= ~(C_FLAG | V_FLAG);
    if ((uint64_t)op1 + op2 > 0xFFFFFFFF) cpsr |= C_FLAG;
    if (~(op1 ^ op2) & (op1 ^ result) & N_FLAG) cpsr |= V_FLAG;
}
void CPU::updateCVFlagsForSub(uint32_t op1, uint32_t op2, uint32_t result) {
    cpsr &= ~(C_FLAG | V_FLAG);
    if (op1 >= op2) cpsr |= C_FLAG;
    if ((op1 ^ op2) & (op1 ^ result) & N_FLAG) cpsr |= V_FLAG;
}
bool CPU::checkCondition(uint32_t cond) const {
    bool n = cpsr & N_FLAG, z = cpsr & Z_FLAG, c = cpsr & C_FLAG, v = cpsr & V_FLAG;
    // Detailed flag debugging
    //std::cout << "[FLAG_DEBUG] CPSR=0x" << std::hex << cpsr << std::dec
    //          << " N=" << n << " Z=" << z << " C=" << c << " V=" << v << std::endl;
    bool result;
    switch (cond) {
        case 0x0: result = z; break;
        case 0x1: result = !z; break;
        case 0x2: result = c; break;
        case 0x3: result = !c; break;  // BCC - should be false when c=true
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
    if (cond == 0x3) {
        std::cout << "[BCC_DEBUG] cond=0x3 c=" << c << " !c=" << !c << " result=" << result << std::endl;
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
