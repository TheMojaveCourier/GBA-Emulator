// savestate.h
#ifndef SAVESTATE_H
#define SAVESTATE_H

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

class CPU;
class Memory;
class PPU;

// Everything needed to continue the game from this point, the ROM aside
void captureState(std::vector<uint8_t>& state, CPU& cpu, Memory& memory, PPU& ppu);
// False if the bytes do not fit, which leaves the machine partly changed. The
// save chip's contents are only restored if restoreSave is set.
bool restoreState(const std::vector<uint8_t>& state, CPU& cpu, Memory& memory, PPU& ppu, bool restoreSave);

// Savestate files: game.state1 to game.state9 beside the ROM, so mGBA's .ss1
// files are not overwritten
std::filesystem::path statePath(const std::filesystem::path& rom, int slot);
uint64_t hashRom(const std::vector<uint8_t>& rom);
// These return what went wrong, or ""
std::string writeStateFile(const std::filesystem::path& path, uint64_t romHash, const std::vector<uint8_t>& state);
std::string readStateFile(const std::filesystem::path& path, uint64_t romHash, std::vector<uint8_t>& state);

#endif // SAVESTATE_H
