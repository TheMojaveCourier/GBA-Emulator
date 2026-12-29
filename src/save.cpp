#include "save.h"
#include "state.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string_view>

void SaveMemory::detect(const std::vector<uint8_t>& rom) {
    struct Type { std::string_view id; Chip chip; uint32_t size; };
    static constexpr Type types[] = {
        {"SRAM_V", Chip::Sram, 32 * 1024},
        {"SRAM_F_V", Chip::Sram, 32 * 1024},  // FRAM, used like SRAM
        {"FLASH_V", Chip::Flash, 64 * 1024},
        {"FLASH512_V", Chip::Flash, 64 * 1024},
        {"FLASH1M_V", Chip::Flash, 128 * 1024},
        {"EEPROM_V", Chip::Eeprom, 512},  // grows to 8K if the game asks for that
    };

    // The strings are word aligned
    const std::string_view bytes(reinterpret_cast<const char*>(rom.data()), rom.size());
    for (size_t offset = 0; offset < bytes.size(); offset += 4) {
        for (const Type& type : types) {
            if (bytes.compare(offset, type.id.size(), type.id) != 0) continue;

            chip = type.chip;
            size = type.size;
            data.assign(size, 0xFF);  // a new chip reads as erased
            // A 32MB ROM leaves the EEPROM only its last 256 bytes
            eepromStart = rom.size() > 0x1000000 ? 0x0DFFFF00 : 0x0D000000;
            return;
        }
    }
}

void SaveMemory::open(const std::filesystem::path& romPath) {
    if (chip == Chip::None) return;
    path = std::filesystem::path(romPath).replace_extension(".sav");

    std::ifstream file(path, std::ios::binary);
    std::error_code error;
    if (file) {
        const std::vector<uint8_t> saved((std::istreambuf_iterator<char>(file)),
                                         std::istreambuf_iterator<char>());
        // Keep anything beyond the chip, such as clock data other emulators add
        if (saved.size() > data.size()) data.resize(saved.size());
        std::copy(saved.begin(), saved.end(), data.begin());
    } else if (std::filesystem::exists(path, error)) {
        std::cerr << "[SAVE] Cannot read " << path.u8string() << "; it will not be overwritten" << std::endl;
        path.clear();
    }
}

uint8_t SaveMemory::read(uint32_t address) const {
    if (chip == Chip::Sram) return data[address & 0x7FFF];  // mirrored every 32K
    if (chip != Chip::Flash) return 0xFF;

    const uint32_t offset = address & 0xFFFF;
    if (command == 0x90 && offset < 2) {
        // Manufacturer and device of a Sanyo 128K or Panasonic 64K chip, like mGBA
        static constexpr uint8_t sanyo[2] = {0x62, 0x13}, panasonic[2] = {0x32, 0x1B};
        return (size > 0x10000 ? sanyo : panasonic)[offset];
    }
    return data[bank + offset];
}

void SaveMemory::write(uint32_t address, uint8_t value) {
    if (chip == Chip::Sram) {
        data[address & 0x7FFF] = value;
        dirty = true;
    } else if (chip == Chip::Flash) {
        writeFlash(address & 0xFFFF, value);
    }
}

// Commands follow the unlock sequence: AA to 0x5555, then 55 to 0x2AAA
void SaveMemory::writeFlash(uint32_t offset, uint8_t value) {
    if (command == 0xA0) {  // program one byte
        data[bank + offset] = value;
        dirty = true;
        command = 0;
    } else if (command == 0xB0) {  // select the 64K bank
        if (offset == 0 && size > 0x10000) bank = (value & 1) * 0x10000;
        command = 0;
    } else if (unlockStep == 0) {
        if (offset == 0x5555 && value == 0xAA) unlockStep = 1;
    } else if (unlockStep == 1) {
        unlockStep = (offset == 0x2AAA && value == 0x55) ? 2 : 0;
    } else {
        unlockStep = 0;
        if (command == 0x80 && value == 0x30) {  // erase a 4K sector
            std::fill_n(data.begin() + bank + (offset & 0xF000), 0x1000, 0xFF);
            dirty = true;
            command = 0;
        } else if (offset == 0x5555) {
            if (command == 0x80 && value == 0x10) {  // erase the chip
                std::fill_n(data.begin(), size, 0xFF);
                dirty = true;
                command = 0;
            } else {
                command = value == 0xF0 ? 0 : value;  // F0 leaves the chip ID mode
            }
        }
    }
}

// "11", block number, "0" asks for a block; "10", block number, 64 data bits,
// "0" writes one. The block number has 6 bits on a 512 byte chip, 14 on 8K.
void SaveMemory::sendEepromCommand(const std::vector<uint8_t>& bits) {
    if (bits.size() < 2 || !bits[0]) return;
    const bool reading = bits[1];
    const size_t otherBits = reading ? 3 : 67;
    if (bits.size() != otherBits + 6 && bits.size() != otherBits + 14) return;
    const size_t addressBits = bits.size() - otherBits;

    uint32_t block = 0;
    for (size_t i = 0; i < addressBits; i++) block = (block << 1) | bits[2 + i];
    block &= 0x3FF;  // the 8K chip ignores the top 4 bits
    if (addressBits == 14 && data.size() < 8 * 1024) data.resize(8 * 1024, 0xFF);

    if (reading) {
        readBlock = block;
        readBits = 68;
        return;
    }
    uint8_t* bytes = &data[block * 8];
    std::fill_n(bytes, 8, 0);
    for (int i = 0; i < 64; i++) bytes[i / 8] |= bits[2 + addressBits + i] << (7 - i % 8);
    dirty = true;
    readBits = 0;
}

// After a read command: 4 bits to ignore, then the block, highest bit first.
// Otherwise the chip says it is ready. Writes are instant here, so never busy.
uint16_t SaveMemory::readEepromBit() {
    if (readBits == 0) return 1;
    if (--readBits >= 64) return 0;
    const int i = 63 - readBits;
    return (data[readBlock * 8 + i / 8] >> (7 - i % 8)) & 1;
}

void SaveMemory::serialize(StateStream& state, bool restoreData) {
    state.values(unlockStep, command, bank, readBlock, readBits);
    if (!state.reading() || restoreData) {
        state.sized(data);
    } else {
        std::vector<uint8_t> skipped;
        state.sized(skipped);
    }
    // An 8K EEPROM's state loaded before the game has made the chip grow to 8K
    if (state.reading() && readBlock * 8 + 8 > data.size()) readBits = 0;
}

void SaveMemory::flush() {
    if (!dirty || path.empty()) return;

    // Write beside the old file first, so a crash cannot leave half a save
    std::filesystem::path temporary = path;
    temporary += ".tmp";
    std::ofstream file(temporary, std::ios::binary);
    file.write(reinterpret_cast<const char*>(data.data()), data.size());
    file.close();

    std::error_code error;
    if (file) std::filesystem::rename(temporary, path, error);
    if (!file || error) {
        std::cerr << "[SAVE] Cannot write " << path.u8string() << std::endl;
        return;  // still dirty, so it is tried again
    }
    dirty = false;
}
