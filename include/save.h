// save.h
#ifndef SAVE_H
#define SAVE_H

#include <cstdint>
#include <string>
#include <vector>

// The cartridge's SRAM or Flash save memory at 0x0E000000, as described in
// GBATEK, "GBA Cart Backup". The bus is 8 bits wide.
class SaveMemory {
public:
    // Picks the chip from the ID string Nintendo's libraries put in the ROM
    void detect(const std::vector<uint8_t>& rom);
    // Loads the save file next to the ROM, if any; flush() writes it back
    void open(const std::string& romPath);
    uint8_t read(uint32_t address) const;
    void write(uint32_t address, uint8_t value);
    void flush();  // writes the file if the game changed the save
    ~SaveMemory() { flush(); }

private:
    enum class Chip { None, Sram, Flash };

    Chip chip = Chip::None;
    uint32_t size = 0;
    std::vector<uint8_t> data;
    std::string path;
    bool dirty = false;

    // Flash command state
    int unlockStep = 0;   // how much of the AA, 55 unlock sequence has arrived
    uint8_t command = 0;  // 0x80 erase, 0x90 chip ID, 0xA0 write byte, 0xB0 bank
    uint32_t bank = 0;    // 0x10000 for the second half of a 128K chip

    void writeFlash(uint32_t offset, uint8_t value);
};

#endif // SAVE_H
