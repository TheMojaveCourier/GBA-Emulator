// save.h
#ifndef SAVE_H
#define SAVE_H

#include <cstdint>
#include <filesystem>
#include <vector>

class StateStream;

// The cartridge's save memory, as described in GBATEK, "GBA Cart Backup":
// SRAM or Flash on an 8-bit bus at 0x0E000000, or a serial EEPROM in the
// third ROM mirror, at 0x0D000000.
class SaveMemory {
public:
    // Picks the chip from the ID string Nintendo's libraries put in the ROM
    void detect(const std::vector<uint8_t>& rom);
    // Loads the save file next to the ROM, if any; flush() writes it back
    void open(const std::filesystem::path& romPath);
    uint8_t read(uint32_t address) const;
    void write(uint32_t address, uint8_t value);

    bool isEeprom(uint32_t address) const {
        return chip == Chip::Eeprom && address >= eepromStart && address < 0x0E000000;
    }
    // A command is the bitstream of one DMA transfer, one bit per halfword
    void sendEepromCommand(const std::vector<uint8_t>& bits);
    uint16_t readEepromBit();

    void flush();  // writes the file if the game changed the save
    ~SaveMemory() { flush(); }

    // The chip's state; its contents are only read back if restoreData is set
    void serialize(StateStream& state, bool restoreData);
    void discardChanges() { dirty = false; }  // keep the file as it is (rewind)

private:
    enum class Chip { None, Sram, Flash, Eeprom };

    Chip chip = Chip::None;
    uint32_t size = 0;
    std::vector<uint8_t> data;
    std::filesystem::path path;
    bool dirty = false;

    // Flash command state
    int unlockStep = 0;   // how much of the AA, 55 unlock sequence has arrived
    uint8_t command = 0;  // 0x80 erase, 0x90 chip ID, 0xA0 write byte, 0xB0 bank
    uint32_t bank = 0;    // 0x10000 for the second half of a 128K chip

    // EEPROM state
    uint32_t eepromStart = 0;  // lowest address that reaches the chip
    uint32_t readBlock = 0;    // 8-byte block asked for
    int readBits = 0;          // bits of it still to be read

    void writeFlash(uint32_t offset, uint8_t value);
};

#endif // SAVE_H
