#ifndef PPU_H
#define PPU_H

#include <cstdint>
#include <vector>
#include "memory.h"
#include <iostream>

class DebugTracer;
class StateStream;

// GBA display dimensions
#define GBA_SCREEN_WIDTH 240
#define GBA_SCREEN_HEIGHT 160

// Memory addresses
#define VRAM_BASE 0x06000000
#define PALETTE_RAM 0x05000000
#define OAM_BASE 0x07000000

// IO registers
#define REG_BG0CNT 0x04000008
#define REG_BG1CNT 0x0400000A
#define REG_BG2CNT 0x0400000C
#define REG_BG3CNT 0x0400000E
#define REG_BG0HOFS 0x04000010
#define REG_BG0VOFS 0x04000012
#define REG_BG1HOFS 0x04000014
#define REG_BG1VOFS 0x04000016
#define REG_BG2HOFS 0x04000018
#define REG_BG2VOFS 0x0400001A
#define REG_BG3HOFS 0x0400001C
#define REG_BG3VOFS 0x0400001E
// Affine matrix and reference point of BG2; BG3's are 0x10 higher
#define REG_BG2PA 0x04000020
#define REG_BG2PB 0x04000022
#define REG_BG2PC 0x04000024
#define REG_BG2PD 0x04000026
#define REG_BG2X 0x04000028
#define REG_BG2Y 0x0400002C
// Windows and color effects; WIN1's bounds are 2 above WIN0's
#define REG_WIN0H 0x04000040
#define REG_WIN0V 0x04000044
#define REG_WININ 0x04000048
#define REG_WINOUT 0x0400004A
#define REG_BLDCNT 0x04000050
#define REG_BLDALPHA 0x04000052
#define REG_BLDY 0x04000054

class PPU {
public:
    PPU(Memory& mem);

    void step(int cycles);
    const uint32_t* get_pixel_buffer() const;
    bool is_frame_ready() const;
    void frame_rendered();
    void serialize(StateStream& state);  // the picture itself is redrawn, not kept
    void toggle_debug_mode() { 
        debug_enabled = !debug_enabled; 
        std::cout << "[PPU] Debug mode " << (debug_enabled ? "enabled" : "disabled") << std::endl;
    }
    bool is_debug_enabled() const { return debug_enabled; }
    void setDebugEnabled(bool enable) { debugEnabled = enable; }
    void setDebugger(DebugTracer* tracer) { debugger = tracer; }
    void triggerDiagnostics();

private:
    void start_hblank();
    void next_scanline();
    void render_scanline();
    void render_sprites_scanline(uint16_t dispcnt);
    void compose_scanline(uint16_t dispcnt, uint32_t* scanline_buffer);
    void dump_registers();
    
    // Rendering functions for different modes
    void render_tiled_scanline(uint16_t dispcnt);  // modes 0-2
    void render_mode3_scanline();
    void render_mode4_scanline();
    void render_bitmap_bg(uint16_t dispcnt);  // modes 3-5
    
    // Background rendering functions
    void render_text_bg(int bg_index);
    void render_affine_bg(int bg_index);
    void load_affine_references();
    void step_affine_references(uint16_t dispcnt);
    
    uint32_t convert_color(uint16_t gba_color);

    Memory& memory;
    std::vector<uint32_t> pixel_buffer;

    // Each layer is drawn into its own line, then they are composed into the
    // picture. Colors use bits 0-14, so NO_PIXEL marks transparency.
    static constexpr uint16_t NO_PIXEL = 0x8000;
    struct ObjPixel {
        uint16_t color;
        uint8_t priority;
        bool semi_transparent;
    };
    uint16_t bg_line[4][GBA_SCREEN_WIDTH];
    ObjPixel obj_line[GBA_SCREEN_WIDTH];
    bool obj_window[GBA_SCREEN_WIDTH];

    // Internal copies of BG2X, BG2Y, BG3X, BG3Y (8 fraction bits)
    int32_t affine_ref[4] = {0};

    int cycle_count;
    int current_scanline;
    bool in_hblank = false;
    bool frame_ready_flag;
    bool debug_enabled;
    int frame_count = 0;

    static const int CYCLES_PER_SCANLINE = 1232;
    static const int HBLANK_FLAG_CYCLE = 1006;  // DISPSTAT reports HBlank from here
    static const int HBLANK_CYCLES = 272;
    static const int SCANLINE_CYCLES = 960; // H-Draw
    static const int VISIBLE_HEIGHT = 160;
    static const int VBLANK_HEIGHT = 68;
    static const int TOTAL_HEIGHT = VISIBLE_HEIGHT + VBLANK_HEIGHT;
    
    //Debug
    bool debugEnabled = false;
    DebugTracer* debugger = nullptr;
};

#endif // PPU_H
