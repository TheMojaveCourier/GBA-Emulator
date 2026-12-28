#include "save.h"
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
        {"EEPROM_V", Chip::None, 0},
    };

    // The strings are word aligned
    const std::string_view bytes(reinterpret_cast<const char*>(rom.data()), rom.size());
    for (size_t offset = 0; offset < bytes.size(); offset += 4) {
        for (const Type& type : types) {
            if (bytes.compare(offset, type.id.size(), type.id) != 0) continue;

            chip = type.chip;
            size = type.size;
            data.assign(size, 0xFF);  // a new chip reads as erased
            if (chip == Chip::None) {
                std::cerr << "[SAVE] EEPROM saves are not emulated" << std::endl;
            }
            return;
        }
    }
}

void SaveMemory::open(const std::string& romPath) {
    if (chip == Chip::None) return;
    path = std::filesystem::path(romPath).replace_extension(".sav").string();

    std::ifstream file(path, std::ios::binary);
    std::error_code error;
    if (file) {
        const std::vector<uint8_t> saved((std::istreambuf_iterator<char>(file)),
                                         std::istreambuf_iterator<char>());
        // Keep anything beyond the chip, such as clock data other emulators add
        if (saved.size() > data.size()) data.resize(saved.size());
        std::copy(saved.begin(), saved.end(), data.begin());
    } else if (std::filesystem::exists(path, error)) {
        std::cerr << "[SAVE] Cannot read " << path << "; it will not be overwritten" << std::endl;
        path.clear();
    }
}

uint8_t SaveMemory::read(uint32_t address) const {
    if (chip == Chip::None) return 0xFF;
    if (chip == Chip::Sram) return data[address & 0x7FFF];  // mirrored every 32K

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

void SaveMemory::flush() {
    if (!dirty || path.empty()) return;

    // Write beside the old file first, so a crash cannot leave half a save
    const std::string temporary = path + ".tmp";
    std::ofstream file(temporary, std::ios::binary);
    file.write(reinterpret_cast<const char*>(data.data()), data.size());
    file.close();

    std::error_code error;
    if (file) std::filesystem::rename(temporary, path, error);
    if (!file || error) {
        std::cerr << "[SAVE] Cannot write " << path << std::endl;
        return;  // still dirty, so it is tried again
    }
    dirty = false;
}
