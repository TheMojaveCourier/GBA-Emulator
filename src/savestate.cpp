#include "savestate.h"
#include "cpu.h"
#include "memory.h"
#include "ppu.h"
#include "state.h"
#include <cstring>
#include <fstream>
#include <iterator>

namespace {

constexpr char MAGIC[8] = {'G', 'B', 'A', 'S', 'T', 'A', 'T', 'E'};
constexpr uint32_t VERSION = 1;  // raise it whenever the serialized fields change
constexpr size_t HEADER = sizeof(MAGIC) + sizeof(VERSION) + sizeof(uint64_t);

}  // namespace

void captureState(std::vector<uint8_t>& state, CPU& cpu, Memory& memory, PPU& ppu) {
    StateStream out(state);
    cpu.serialize(out);
    memory.serialize(out, true);
    ppu.serialize(out);
}

bool restoreState(const std::vector<uint8_t>& state, CPU& cpu, Memory& memory, PPU& ppu, bool restoreSave) {
    StateStream in(state.data(), state.size());
    cpu.serialize(in);
    memory.serialize(in, restoreSave);
    ppu.serialize(in);
    return in.complete();
}

std::filesystem::path statePath(const std::filesystem::path& rom, int slot) {
    return std::filesystem::path(rom).replace_extension(".state" + std::to_string(slot));
}

// FNV-1a
uint64_t hashRom(const std::vector<uint8_t>& rom) {
    uint64_t hash = 0xCBF29CE484222325;
    for (uint8_t byte : rom) hash = (hash ^ byte) * 0x100000001B3;
    return hash;
}

std::string writeStateFile(const std::filesystem::path& path, uint64_t romHash, const std::vector<uint8_t>& state) {
    // Write beside the old file first, so a crash cannot leave half a state
    std::filesystem::path temporary = path;
    temporary += ".tmp";
    std::ofstream file(temporary, std::ios::binary);
    file.write(MAGIC, sizeof(MAGIC));
    file.write(reinterpret_cast<const char*>(&VERSION), sizeof(VERSION));
    file.write(reinterpret_cast<const char*>(&romHash), sizeof(romHash));
    file.write(reinterpret_cast<const char*>(state.data()), state.size());
    file.close();

    std::error_code error;
    if (file) std::filesystem::rename(temporary, path, error);
    if (!file || error) return "Cannot write " + path.filename().u8string();
    return "";
}

std::string readStateFile(const std::filesystem::path& path, uint64_t romHash, std::vector<uint8_t>& state) {
    const std::string name = path.filename().u8string();
    std::ifstream file(path, std::ios::binary);
    if (!file) return "Cannot read " + name;
    const std::vector<uint8_t> contents((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    if (contents.size() < HEADER || std::memcmp(contents.data(), MAGIC, sizeof(MAGIC)) != 0) {
        return name + " is not a savestate";
    }
    uint32_t version = 0;
    uint64_t hash = 0;
    std::memcpy(&version, contents.data() + sizeof(MAGIC), sizeof(version));
    std::memcpy(&hash, contents.data() + sizeof(MAGIC) + sizeof(version), sizeof(hash));
    if (version != VERSION) return name + " is from another version of the emulator";
    if (hash != romHash) return name + " is from another game";
    state.assign(contents.begin() + HEADER, contents.end());
    return "";
}
