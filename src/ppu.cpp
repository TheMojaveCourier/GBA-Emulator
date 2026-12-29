#include "ppu.h"
#include "debug.h"
#include "state.h"
#include <algorithm>
#include <iostream>
#include <cstring>
#include <iomanip>

PPU::PPU(Memory& mem) : memory(mem), cycle_count(0), current_scanline(0), frame_ready_flag(false) {
    // Initialize pixel buffer (240x160 RGBA)
    pixel_buffer.resize(GBA_SCREEN_WIDTH * GBA_SCREEN_HEIGHT, 0);
    
    // Set debug flags to false by default
    debug_enabled = false;
    frame_count = 0;
    
    if (debugEnabled) {
        std::cout << "[PPU] Initialized with debug mode disabled" << std::endl;
    }
}

/*void PPU::step(int cycles) {
    cycle_count += cycles;

    while (cycle_count >= CYCLES_PER_SCANLINE) {
        cycle_count -= CYCLES_PER_SCANLINE;

        // Advance scanline FIRST
        current_scanline++;
        if (current_scanline >= TOTAL_HEIGHT) {
            current_scanline = 0;
            frame_ready_flag = true;
            frame_count++;
        }

        // Update VCOUNT (0..227)
        memory.write16(REG_VCOUNT, static_cast<uint16_t>(current_scanline));

        // Update DISPSTAT VBlank flag (bit 0)
        uint16_t dispstat = memory.read16(REG_DISPSTAT);

        if (current_scanline >= VISIBLE_HEIGHT) {
            // In VBlank (lines 160-227)
            dispstat |= 0x0001;
        } else {
            // Visible (lines 0-159)
            dispstat &= ~0x0001;
        }

        memory.write16(REG_DISPSTAT, dispstat);

        // Render visible scanlines (0..159)
        if (current_scanline < VISIBLE_HEIGHT) {
            render_scanline();
        }

        // Fire VBlank interrupt at start of VBlank (line 160)
        if (current_scanline == VISIBLE_HEIGHT) {
            memory.raiseInterrupt(0x0001); // VBlank
        }

        if (debug_enabled && (frame_count % 60 == 0) && current_scanline == 0) {
            dump_registers();
        }
    }
}*/

void PPU::step(int cycles) {
    cycle_count += cycles;

    while (true) {
        if (!in_hblank) {
            if (cycle_count < HBLANK_FLAG_CYCLE) break;
            in_hblank = true;
            start_hblank();
        }
        if (cycle_count < CYCLES_PER_SCANLINE) break;
        cycle_count -= CYCLES_PER_SCANLINE;
        in_hblank = false;
        next_scanline();
    }
}

void PPU::serialize(StateStream& state) {
    state.values(cycle_count, current_scanline, in_hblank, frame_ready_flag, affine_ref);
}

void PPU::start_hblank() {
    uint16_t dispstat = memory.io16(REG_DISPSTAT & 0x3FF) | 0x0002;
    memory.setIO16(REG_DISPSTAT & 0x3FF, dispstat);

    if (current_scanline < VISIBLE_HEIGHT) {
        render_scanline();
        memory.triggerDMA(DMA_HBLANK);
    }
    if (dispstat & 0x0010) {
        memory.raiseInterrupt(IRQ_HBLANK);
    }
}

void PPU::next_scanline() {
    current_scanline++;
    if (current_scanline >= TOTAL_HEIGHT) {
        current_scanline = 0;
        frame_ready_flag = true;
        frame_count++;
    }

    uint16_t dispstat = memory.io16(REG_DISPSTAT & 0x3FF) & ~0x0007;
    // The VBlank flag is set on lines 160-226, not on the last line
    if (current_scanline >= VISIBLE_HEIGHT && current_scanline < TOTAL_HEIGHT - 1) {
        dispstat |= 0x0001;
    }
    bool vcount_match = current_scanline == (dispstat >> 8);
    if (vcount_match) {
        dispstat |= 0x0004;
    }
    memory.setIO16(REG_DISPSTAT & 0x3FF, dispstat);
    memory.setIO16(REG_VCOUNT & 0x3FF, current_scanline);

    if (current_scanline == VISIBLE_HEIGHT) {
        if (dispstat & 0x0008) {
            memory.raiseInterrupt(IRQ_VBLANK);
        }
        memory.triggerDMA(DMA_VBLANK);
    }
    if (vcount_match && (dispstat & 0x0020)) {
        memory.raiseInterrupt(IRQ_VCOUNT);
    }
}

void PPU::dump_registers() {
    // If debug is disabled, don't do any of the logging
    if (!debugEnabled) {
        return;
    }
    
    // DISPCNT
    uint16_t dispcnt = memory.read16(REG_DISPCNT);
    std::cout << "DISPCNT = 0x" << std::hex << std::setw(4) << std::setfill('0') << dispcnt << std::dec 
              << " (Mode " << (dispcnt & 0x7) << ", ";
    if (dispcnt & 0x0100) std::cout << "BG0 ";
    if (dispcnt & 0x0200) std::cout << "BG1 ";
    if (dispcnt & 0x0400) std::cout << "BG2 ";
    if (dispcnt & 0x0800) std::cout << "BG3 ";
    std::cout << ")" << std::endl;
    
    // BG Control registers
    uint16_t bg0cnt = memory.read16(REG_BG0CNT);
    std::cout << "BG0CNT = 0x" << std::hex << std::setw(4) << std::setfill('0') << bg0cnt 
              << " (Priority " << ((bg0cnt >> 2) & 0x3)
              << ", CBB " << ((bg0cnt >> 2) & 0x3)
              << ", SBB " << ((bg0cnt >> 8) & 0x1F)
              << ")" << std::endl;
    
    // Dump first 16 palette entries
    std::cout << "Palette RAM:" << std::endl;
    for (int i = 0; i < 16; i++) {
        uint16_t color = memory.read16(PALETTE_RAM + i * 2);
        std::cout << "  [" << std::setw(2) << i << "]: 0x" << std::hex << std::setw(4) 
                  << color << " (";
        
        // Show RGB components
        int r = color & 0x1F;
        int g = (color >> 5) & 0x1F;
        int b = (color >> 10) & 0x1F;
        std::cout << "R:" << std::setw(2) << r << " G:" << std::setw(2) << g 
                  << " B:" << std::setw(2) << b << ")" << std::dec << std::endl;
    }
    
    // Dump tile data from the first character block
    std::cout << "Checking for tile data:" << std::endl;
    bool found_nonzero = false;
    for (int tile = 0; tile < 16 && !found_nonzero; tile++) {
        for (int y = 0; y < 8 && !found_nonzero; y++) {
            uint32_t addr = VRAM_BASE + tile * 32 + y * 4;
            uint32_t data = memory.read32(addr);
            if (data != 0) {
                found_nonzero = true;
                std::cout << "  Nonzero tile data found at tile " << tile 
                          << ", row " << y << ": 0x" << std::hex << data << std::dec << std::endl;
            }
        }
    }
    if (!found_nonzero) {
        std::cout << "  All checked tile data is zero" << std::endl;
    }
    
    // Check the first few screen entries in screen block 1 (where the ROM is writing)
    std::cout << "Screen entries (Block 1):" << std::endl;
    for (int i = 0; i < 8; i++) {
        uint16_t entry = memory.read16(VRAM_BASE + 0x4000 + i * 2);
        std::cout << "  [" << std::setw(2) << i << "]: 0x" << std::hex << std::setw(4) 
                  << entry << " (Tile: " << (entry & 0x3FF) 
                  << ", Palette: " << ((entry >> 12) & 0xF) << ")" << std::dec << std::endl;
    }
    
    std::cout << "=== END PPU REGISTERS ===\n" << std::endl;
}

void PPU::render_scanline() {
    // Get display control register
    uint16_t dispcnt = memory.read16(REG_DISPCNT);
    
    // Extract video mode (0-5)
    uint8_t mode = dispcnt & 0x7;
    
    load_affine_references();
    
    // The line buffer holds the composed RGBA picture
    uint32_t scanline_buffer[GBA_SCREEN_WIDTH];
    uint16_t backdrop_color = memory.read16(PALETTE_RAM);
    
    if (debugEnabled && current_scanline == 0 && frame_count % 60 == 0) {
        std::cout << "[PPU] Rendering in mode " << (int)mode 
                  << ", backdrop color = 0x" << std::hex << backdrop_color << std::dec << std::endl;
    }
    
    // Only use debug patterns if debug mode is enabled
    if (debug_enabled) {
        // Create a debug pattern based on frame count
        uint8_t pattern_type = (frame_count / 30) % 3;
        
        // Different debug patterns
        switch (pattern_type) {
            case 0: // RGB gradient
                for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
                    uint8_t r = x / 8 * 16;  // Horizontal gradient
                    uint8_t g = current_scanline / 8 * 16;  // Vertical gradient
                    uint8_t b = (x + current_scanline) / 16 * 16;  // Diagonal gradient
                    
                    scanline_buffer[x] = 0xFF000000 | (r << 16) | (g << 8) | b;
                }
                break;
                
            case 1: // Checkerboard
                for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
                    bool isWhite = ((x / 16) + (current_scanline / 16)) % 2 == 0;
                    scanline_buffer[x] = isWhite ? 0xFFFFFFFF : 0xFF000000;
                }
                break;
                
            case 2: // Rainbow
                for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
                    int hue = (x + current_scanline + frame_count) % 360;
                    float h = hue / 60.0f;
                    float s = 1.0f;
                    float v = 1.0f;
                    
                    // Simple HSV to RGB conversion
                    int i = (int)h;
                    float f = h - i;
                    float p = v * (1.0f - s);
                    float q = v * (1.0f - s * f);
                    float t = v * (1.0f - s * (1.0f - f));
                    
                    uint8_t r, g, b;
                    switch (i) {
                        case 0: r = v * 255; g = t * 255; b = p * 255; break;
                        case 1: r = q * 255; g = v * 255; b = p * 255; break;
                        case 2: r = p * 255; g = v * 255; b = t * 255; break;
                        case 3: r = p * 255; g = q * 255; b = v * 255; break;
                        case 4: r = t * 255; g = p * 255; b = v * 255; break;
                        default: r = v * 255; g = p * 255; b = q * 255; break;
                    }
                    
                    scanline_buffer[x] = 0xFF000000 | (r << 16) | (g << 8) | b;
                }
                break;
        }
    } else if (dispcnt & 0x0080) {
        // Forced blank shows white
        std::fill(scanline_buffer, scanline_buffer + GBA_SCREEN_WIDTH, 0xFFFFFFFF);
    } else {
        // Actual ROM graphics rendering based on video mode
        std::fill(&bg_line[0][0], &bg_line[0][0] + 4 * GBA_SCREEN_WIDTH, NO_PIXEL);
        std::fill(obj_line, obj_line + GBA_SCREEN_WIDTH, ObjPixel{NO_PIXEL, 0, false});
        std::fill(obj_window, obj_window + GBA_SCREEN_WIDTH, false);
        switch (mode) {
            case 0:
            case 1:
            case 2:
                render_tiled_scanline(dispcnt);
                break;
            case 3:
                render_mode3_scanline();
                break;
            case 4:
                render_mode4_scanline();
                break;
            case 5:
                render_bitmap_bg(dispcnt);
                break;
            default:
                std::cerr << "[PPU] Unsupported video mode: " << (int)mode << std::endl;
                break;
        }
        
        if (dispcnt & 0x1000) { // OBJ (sprites) enabled
            render_sprites_scanline(dispcnt);
        }
        compose_scanline(dispcnt, scanline_buffer);
    }
    
    // Copy the scanline buffer to the pixel buffer
    memcpy(
        pixel_buffer.data() + (current_scanline * GBA_SCREEN_WIDTH),
        scanline_buffer,
        GBA_SCREEN_WIDTH * sizeof(uint32_t)
    );

    step_affine_references(dispcnt);
}

void PPU::render_sprites_scanline(uint16_t dispcnt) {
    // Width and height by shape (square, horizontal, vertical) and size
    static const uint8_t sizes[3][4][2] = {
        {{8, 8}, {16, 16}, {32, 32}, {64, 64}},
        {{16, 8}, {32, 8}, {32, 16}, {64, 32}},
        {{8, 16}, {8, 32}, {16, 32}, {32, 64}},
    };
    const bool one_dimensional = dispcnt & 0x0040;

    // In OAM order, so that on equal priority the first sprite stays in front
    for (int sprite = 0; sprite < 128; sprite++) {
        const uint32_t oam_addr = OAM_BASE + sprite * 8;
        const uint16_t attr0 = memory.read16(oam_addr);
        const uint16_t attr1 = memory.read16(oam_addr + 2);
        const uint16_t attr2 = memory.read16(oam_addr + 4);

        const bool affine = attr0 & 0x0100;
        const bool double_size = affine && (attr0 & 0x0200);
        const int mode = (attr0 >> 10) & 0x3;  // normal, semi-transparent, window
        const int shape = attr0 >> 14;
        if ((!affine && (attr0 & 0x0200)) || mode == 3 || shape == 3) {
            continue;  // disabled or invalid
        }

        const int width = sizes[shape][attr1 >> 14][0];
        const int height = sizes[shape][attr1 >> 14][1];
        // Double size gives a rotated sprite room so that it is not clipped
        const int box_width = width << double_size;
        const int box_height = height << double_size;

        // Line of the sprite on this scanline; Y wraps at 256 and X at 512
        const int row = (current_scanline - (attr0 & 0xFF)) & 0xFF;
        if (row >= box_height) continue;
        int x = attr1 & 0x1FF;
        if (x >= 256) x -= 512;

        const int tile = attr2 & 0x3FF;
        // In bitmap modes the bitmap occupies the first 512 sprite tiles
        if ((dispcnt & 0x7) >= 3 && tile < 512) continue;

        const bool colors256 = attr0 & 0x2000;
        const uint8_t priority = (attr2 >> 10) & 0x3;
        // 16-color sprites pick one of 16 palettes
        const uint32_t palette = PALETTE_RAM + 0x200 + (colors256 ? 0 : (attr2 >> 12) * 32);

        // Texture position of the first pixel and its step per screen pixel,
        // with 8 fraction bits
        int tex_x, tex_y, step_x, step_y = 0;
        if (affine) {
            // The parameters of 32 matrices are interleaved with the sprites
            const uint32_t matrix = OAM_BASE + ((attr1 >> 9) & 0x1F) * 32 + 6;
            const int pa = static_cast<int16_t>(memory.read16(matrix));
            const int pb = static_cast<int16_t>(memory.read16(matrix + 8));
            const int pc = static_cast<int16_t>(memory.read16(matrix + 16));
            const int pd = static_cast<int16_t>(memory.read16(matrix + 24));
            // Rotate and scale around the center
            const int dx = -box_width / 2;
            const int dy = row - box_height / 2;
            tex_x = pa * dx + pb * dy + (width << 7);
            tex_y = pc * dx + pd * dy + (height << 7);
            step_x = pa;
            step_y = pc;
        } else {
            const bool h_flip = attr1 & 0x1000;
            const bool v_flip = attr1 & 0x2000;
            tex_x = (h_flip ? width - 1 : 0) << 8;
            tex_y = (v_flip ? height - 1 - row : row) << 8;
            step_x = h_flip ? -256 : 256;
        }

        for (int i = 0; i < box_width; i++, tex_x += step_x, tex_y += step_y) {
            const int screen_x = x + i;
            const int px = tex_x >> 8;
            const int py = tex_y >> 8;
            if (screen_x < 0 || screen_x >= GBA_SCREEN_WIDTH ||
                px < 0 || px >= width || py < 0 || py >= height) {
                continue;
            }

            // Tile numbers count 32-byte units, so 256-color tiles take two
            const int units = colors256 ? 2 : 1;
            int tile_num;
            if (one_dimensional) {
                tile_num = tile + ((py / 8) * (width / 8) + px / 8) * units;
            } else {
                // 2D mapping: a 32x32 grid of tiles that wraps within a row
                const int column = (colors256 ? tile & ~1 : tile) + (px / 8) * units;
                tile_num = ((tile + (py / 8) * 32) & 0x3E0) | (column & 0x1F);
            }
            const int pixel = (py % 8) * 8 + px % 8;
            const uint32_t offset = (tile_num * 32 + (colors256 ? pixel : pixel / 2)) & 0x7FFF;
            uint8_t color_index = memory.read8(VRAM_BASE + 0x10000 + offset);
            if (!colors256) color_index = (px & 1) ? color_index >> 4 : color_index & 0xF;

            if (mode == 2) {
                // Window sprites are invisible; their pixels form the OBJ window
                if (color_index != 0) obj_window[screen_x] = true;
                continue;
            }
            ObjPixel& target = obj_line[screen_x];
            if (target.color != NO_PIXEL && priority >= target.priority) continue;
            if (color_index != 0) {
                target.color = memory.read16(palette + color_index * 2) & 0x7FFF;
                target.semi_transparent = mode == 1;
            }
            // As on hardware, even a transparent pixel passes on its priority
            target.priority = priority;
        }
    }
}

// Is a position inside a window? One that ends before it starts wraps around.
static bool in_window(int position, uint16_t bounds) {
    const int start = bounds >> 8;
    const int end = bounds & 0xFF;
    return start <= end ? position >= start && position < end
                        : position >= start || position < end;
}

// Color effects work on the 8-bit channels, as in mGBA
static uint32_t blend_colors(uint32_t top, uint32_t under, int eva, int evb) {
    uint32_t result = 0xFF000000;
    for (int shift = 0; shift < 24; shift += 8) {
        const int channel = (((top >> shift) & 0xFF) * eva + ((under >> shift) & 0xFF) * evb) / 16;
        result |= std::min(channel, 255) << shift;
    }
    return result;
}

// Moves each channel towards `target` (255 brightens, 0 darkens) by evy/16
static uint32_t fade_color(uint32_t color, int target, int evy) {
    uint32_t result = 0xFF000000;
    for (int shift = 0; shift < 24; shift += 8) {
        const int channel = (color >> shift) & 0xFF;
        result |= (channel + (target - channel) * evy / 16) << shift;
    }
    return result;
}

void PPU::compose_scanline(uint16_t dispcnt, uint32_t* scanline_buffer) {
    // What each pixel may show: BG0-3 (bits 0-3), OBJ (4), color effects (5)
    const uint16_t winin = memory.read16(REG_WININ);
    const uint16_t winout = memory.read16(REG_WINOUT);
    uint8_t enabled[GBA_SCREEN_WIDTH];
    for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
        if (!(dispcnt & 0xE000)) enabled[x] = 0x3F;  // windows are off
        else if ((dispcnt & 0x8000) && obj_window[x]) enabled[x] = (winout >> 8) & 0x3F;
        else enabled[x] = winout & 0x3F;
    }
    for (int window = 1; window >= 0; window--) {  // WIN0 goes in front of WIN1
        if (!(dispcnt & (0x2000 << window)) ||
            !in_window(current_scanline, memory.read16(REG_WIN0V + window * 2))) {
            continue;
        }
        const uint16_t bounds = memory.read16(REG_WIN0H + window * 2);
        for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
            if (in_window(x, bounds)) enabled[x] = (winin >> (window * 8)) & 0x3F;
        }
    }

    // Backgrounds from front to back: by priority, then by number
    int order[4], priorities[4], count = 0;
    for (int priority = 0; priority < 4; priority++) {
        for (int bg = 0; bg < 4; bg++) {
            if ((memory.read16(REG_BG0CNT + bg * 2) & 0x3) == priority) {
                order[count] = bg;
                priorities[count++] = priority;
            }
        }
    }

    const uint16_t bldcnt = memory.read16(REG_BLDCNT);
    const int effect = (bldcnt >> 6) & 0x3;  // none, blend, brighten, darken
    const uint16_t bldalpha = memory.read16(REG_BLDALPHA);
    const int eva = std::min(bldalpha & 0x1F, 16);
    const int evb = std::min((bldalpha >> 8) & 0x1F, 16);
    const int evy = std::min(memory.read16(REG_BLDY) & 0x1F, 16);
    const uint16_t backdrop = memory.read16(PALETTE_RAM) & 0x7FFF;

    for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
        // The two front-most layers: 0-3 are BGs, 4 is OBJ and 5 the backdrop
        int layer[2] = {5, 5};
        uint16_t color[2] = {backdrop, backdrop};
        int found = 0;
        const ObjPixel& obj = obj_line[x];
        bool obj_pending = (enabled[x] & 0x10) && obj.color != NO_PIXEL;
        for (int i = 0; i <= 4 && found < 2; i++) {
            // A sprite goes in front of backgrounds with the same priority
            if (obj_pending && (i == 4 || obj.priority <= priorities[i])) {
                layer[found] = 4;
                color[found++] = obj.color;
                obj_pending = false;
            }
            if (i < 4 && found < 2) {
                const int bg = order[i];
                if ((enabled[x] & (1 << bg)) && bg_line[bg][x] != NO_PIXEL) {
                    layer[found] = bg;
                    color[found++] = bg_line[bg][x];
                }
            }
        }

        uint32_t result = convert_color(color[0]);
        const bool second_target = layer[0] != 5 && (bldcnt & (0x100 << layer[1]));
        if (layer[0] == 4 && obj.semi_transparent && second_target) {
            // Semi-transparent sprites blend whatever the mode and windows say
            result = blend_colors(result, convert_color(color[1]), eva, evb);
        } else if ((enabled[x] & 0x20) && (bldcnt & (1 << layer[0]))) {
            if (effect == 1 && second_target) {
                result = blend_colors(result, convert_color(color[1]), eva, evb);
            } else if (effect == 2) {
                result = fade_color(result, 255, evy);
            } else if (effect == 3) {
                result = fade_color(result, 0, evy);
            }
        }
        scanline_buffer[x] = result;
    }
}

// Modes 0-2: tile backgrounds
void PPU::render_tiled_scanline(uint16_t dispcnt) {
    // Backgrounds that exist in modes 0, 1 and 2, and which of those are affine
    static const uint8_t existing[3] = {0xF, 0x7, 0xC};
    static const uint8_t affine[3] = {0x0, 0x4, 0xC};
    const int mode = dispcnt & 0x7;
    const int enabled = (dispcnt >> 8) & existing[mode];

    if (debugEnabled && current_scanline == 0 && frame_count == 0) {
        std::cout << "[PPU] Mode " << mode << " BGs enabled: ";
        for (int bg = 0; bg < 4; bg++) {
            if (enabled & (1 << bg)) std::cout << "BG" << bg << " ";
        }
        std::cout << std::endl;
    }

    for (int bg = 0; bg < 4; bg++) {
        if (!(enabled & (1 << bg))) continue;
        if (affine[mode] & (1 << bg)) {
            render_affine_bg(bg);
        } else {
            render_text_bg(bg);
        }
    }
}

void PPU::render_text_bg(int bg_index) {
    // Read BG control register for this background
    uint16_t bg_cnt = memory.read16(REG_BG0CNT + bg_index * 2);
    
    // Extract BG parameters
    uint8_t char_base_block = (bg_cnt >> 2) & 0x3;
    uint8_t mosaic = (bg_cnt >> 6) & 0x1;
    uint8_t colors = (bg_cnt >> 7) & 0x1; // 0=16/16, 1=256/1
    uint8_t screen_base_block = (bg_cnt >> 8) & 0x1F;
    uint8_t screen_size = (bg_cnt >> 14) & 0x3;
    
    // Calculate base addresses
    uint32_t char_base_addr = VRAM_BASE + char_base_block * 0x4000;
    uint32_t screen_base_addr = VRAM_BASE + screen_base_block * 0x800;
    
    // Read scroll registers
    uint16_t h_offset = memory.read16(REG_BG0HOFS + bg_index * 4) & 0x1FF;
    uint16_t v_offset = memory.read16(REG_BG0VOFS + bg_index * 4) & 0x1FF;
    
    // Calculate screen size in tiles
    int screen_width, screen_height;
    switch (screen_size) {
        case 0: screen_width = 32; screen_height = 32; break;
        case 1: screen_width = 64; screen_height = 32; break;
        case 2: screen_width = 32; screen_height = 64; break;
        case 3: screen_width = 64; screen_height = 64; break;
    }
    
    // Calculate the pixel Y coordinate in the tilemap; scrolling wraps within the map
    int y = (current_scanline + v_offset) & (screen_height * 8 - 1);
    int tile_y = y & 7;
    int map_y = y >> 3;
    
    // For each pixel in the scanline
    for (int x = 0; x < GBA_SCREEN_WIDTH; x++) {
        // Calculate the pixel X coordinate in the tilemap
        int map_x = (x + h_offset) & (screen_width * 8 - 1);
        int tile_x = map_x & 7;
        int map_tile_x = map_x >> 3;
        
        // Calculate which section of the map we're in based on screen size
        int section_x = map_tile_x / 32;
        int section_y = map_y / 32;
        int section = section_y * (screen_width / 32) + section_x;
        
        // Get the map entry address
        uint32_t map_addr = screen_base_addr + (((map_y % 32) * 32) + (map_tile_x % 32)) * 2;
        if (section > 0) {
            map_addr += section * 0x800;
        }
        
        // Read the map entry
        uint16_t map_entry = memory.read16(map_addr);
        uint16_t tile_id = map_entry & 0x3FF;
        bool h_flip = (map_entry >> 10) & 1;
        bool v_flip = (map_entry >> 11) & 1;
        uint8_t palette_num = (map_entry >> 12) & 0xF;
        
        // Account for flipping
        uint8_t final_tile_x = h_flip ? (7 - tile_x) : tile_x;
        uint8_t final_tile_y = v_flip ? (7 - tile_y) : tile_y;
        
        // Calculate the address of the tile data
        uint32_t tile_addr;
        uint8_t color_index = 0;
        
        if (colors) {  // 256 colors / 1 palette
            tile_addr = char_base_addr + tile_id * 64 + final_tile_y * 8 + final_tile_x;
        } else {  // 16 colors / 16 palettes
            tile_addr = char_base_addr + tile_id * 32 + final_tile_y * 4 + (final_tile_x / 2);
        }
        if (tile_addr >= VRAM_BASE + 0x10000) {
            continue;  // backgrounds cannot reach the sprite tiles
        }
        
        if (colors) {
            color_index = memory.read8(tile_addr);
        } else {
            uint8_t tile_data = memory.read8(tile_addr);
            
            // Extract the correct 4 bits
            if (final_tile_x & 1) {
                color_index = tile_data >> 4;
            } else {
                color_index = tile_data & 0xF;
            }
            
            // Apply palette number if the color isn't transparent
            if (color_index != 0) {
                color_index += palette_num * 16;
            }
        }
        
        // Only draw if the color isn't transparent (0)
        if (color_index != 0) {
            bg_line[bg_index][x] = memory.read16(PALETTE_RAM + color_index * 2) & 0x7FFF;
        }
    }
}

// Modes 1 and 2: rotated/scaled tile backgrounds (BG2 and BG3)
void PPU::render_affine_bg(int bg_index) {
    const uint16_t bg_cnt = memory.read16(REG_BG0CNT + bg_index * 2);
    const uint32_t char_base_addr = VRAM_BASE + ((bg_cnt >> 2) & 0x3) * 0x4000;
    const uint32_t screen_base_addr = VRAM_BASE + ((bg_cnt >> 8) & 0x1F) * 0x800;
    const bool wraparound = bg_cnt & 0x2000;
    const int size = 128 << (bg_cnt >> 14);  // affine maps are square

    // PA and PC are the texture step for each screen pixel
    const uint32_t matrix = REG_BG2PA + (bg_index - 2) * 0x10;
    const int16_t pa = memory.read16(matrix);
    const int16_t pc = memory.read16(matrix + 4);
    int32_t ref_x = affine_ref[(bg_index - 2) * 2];
    int32_t ref_y = affine_ref[(bg_index - 2) * 2 + 1];

    for (int x = 0; x < GBA_SCREEN_WIDTH; x++, ref_x += pa, ref_y += pc) {
        int map_x = ref_x >> 8;
        int map_y = ref_y >> 8;
        if (wraparound) {
            map_x &= size - 1;
            map_y &= size - 1;
        } else if (map_x < 0 || map_x >= size || map_y < 0 || map_y >= size) {
            continue;
        }

        // Map entries are single bytes and tiles always use 256 colors
        const uint8_t tile_id = memory.read8(screen_base_addr + (map_y / 8) * (size / 8) + map_x / 8);
        const uint8_t color_index =
            memory.read8(char_base_addr + tile_id * 64 + (map_y % 8) * 8 + map_x % 8);
        if (color_index != 0) {
            bg_line[bg_index][x] = memory.read16(PALETTE_RAM + color_index * 2) & 0x7FFF;
        }
    }
}

// Modes 3-5: BG2 is a bitmap, rotated/scaled like an affine background
void PPU::render_bitmap_bg(uint16_t dispcnt) {
    if (!(dispcnt & 0x0400)) {
        return;  // BG2 disabled
    }

    const int mode = dispcnt & 0x7;
    const int width = mode == 5 ? 160 : 240;
    const int height = mode == 5 ? 128 : 160;
    // Modes 4 and 5 have two frames, selected by DISPCNT bit 4
    const uint32_t frame = VRAM_BASE + (mode != 3 && (dispcnt & 0x10) ? 0xA000 : 0);

    const int16_t pa = memory.read16(REG_BG2PA);
    const int16_t pc = memory.read16(REG_BG2PC);
    int32_t ref_x = affine_ref[0];
    int32_t ref_y = affine_ref[1];

    for (int x = 0; x < GBA_SCREEN_WIDTH; x++, ref_x += pa, ref_y += pc) {
        const int map_x = ref_x >> 8;
        const int map_y = ref_y >> 8;
        if (map_x < 0 || map_x >= width || map_y < 0 || map_y >= height) {
            continue;  // bitmaps never wrap around
        }

        const int pixel = map_y * width + map_x;
        if (mode == 4) {
            const uint8_t color_index = memory.read8(frame + pixel);
            if (color_index != 0) {
                bg_line[2][x] = memory.read16(PALETTE_RAM + color_index * 2) & 0x7FFF;
            }
        } else {
            bg_line[2][x] = memory.read16(frame + pixel * 2) & 0x7FFF;
        }
    }
}

// The PPU works on its own copy of the reference points. It is reloaded every
// frame and when the register is written, and advances by PB/PD on each line.
void PPU::load_affine_references() {
    static const uint32_t registers[4] = {REG_BG2X, REG_BG2Y, REG_BG2X + 0x10, REG_BG2Y + 0x10};
    uint8_t reload = memory.takeAffineWrites();
    if (current_scanline == 0) {
        reload = 0xF;
    }

    for (int i = 0; i < 4; i++) {
        if (reload & (1 << i)) {
            // Sign-extend the 28-bit value
            affine_ref[i] = static_cast<int32_t>(memory.read32(registers[i]) << 4) >> 4;
        }
    }
}

void PPU::step_affine_references(uint16_t dispcnt) {
    if ((dispcnt & 0x7) == 0) {
        return;
    }
    for (int i = 0; i < 2; i++) {  // BG2, BG3
        if (dispcnt & (0x0400 << i)) {
            const uint32_t matrix = REG_BG2PA + i * 0x10;
            affine_ref[i * 2] += static_cast<int16_t>(memory.read16(matrix + 2));      // PB
            affine_ref[i * 2 + 1] += static_cast<int16_t>(memory.read16(matrix + 6));  // PD
        }
    }
}

void PPU::render_mode3_scanline() {
    // In Mode 3, VRAM is treated as a 240x160 16-bit color framebuffer
    // Each pixel is a 16-bit direct color value (RGB555)
    
    // Debug display of first frame VRAM values
    if (debugEnabled && frame_count == 0 && current_scanline == 0) {
        std::cout << "[PPU] Mode 3 VRAM first few pixels: ";
        for (int i = 0; i < 8; i++) {
            uint16_t color = memory.read16(VRAM_BASE + i * 2);
            std::cout << "0x" << std::hex << color << " ";
        }
        std::cout << std::dec << std::endl;
    }
    
    render_bitmap_bg(memory.read16(REG_DISPCNT));
}

void PPU::render_mode4_scanline() {
    uint16_t dispcnt = memory.read16(REG_DISPCNT);
    
    // Determine which page/framebuffer to use (bit 4 of DISPCNT)
    uint32_t frame_offset = (dispcnt & 0x10) ? 0xA000 : 0;
    
    // Debug display of first frame VRAM values - use debugger instead of direct console output
    if (current_scanline == 0 && frame_count == 0 && debugger != nullptr) {
        // First frame, first scanline - good place for initial debug info
        std::stringstream ss;
        ss << "Mode 4 VRAM first few pixels (page " << (frame_offset ? "1" : "0") << "): ";
        
        for (int i = 0; i < 8; i++) {
            uint8_t index = memory.read8(VRAM_BASE + frame_offset + i);
            uint16_t color = memory.read16(PALETTE_RAM + index * 2);
            ss << "idx=" << (int)index << "->0x" << std::hex << color << " ";
        }
        
        // Use debugger's traceVRAMWrite or similar method
        debugger->traceMemoryAccess(VRAM_BASE + frame_offset, 0, false, 8);
    }
    
    // Enhanced debug - check beginning of every frame
    if (current_scanline == 0 && frame_count % 60 == 0 && debugger != nullptr) {
        debugger->tracePPUMode4State(dispcnt, frame_count);
        debugger->dumpPaletteContents();
        debugger->traceBitmapData(VRAM_BASE, 16, frame_offset);
    }
    
    render_bitmap_bg(dispcnt);
}

uint32_t PPU::convert_color(uint16_t gba_color) {
    // Convert GBA RGB555 color to RGBA8888
    uint8_t r = (gba_color & 0x1F) << 3;
    uint8_t g = ((gba_color >> 5) & 0x1F) << 3;
    uint8_t b = ((gba_color >> 10) & 0x1F) << 3;
    
    // Apply a small correction to make colors more accurate
    r |= r >> 5;
    g |= g >> 5;
    b |= b >> 5;
    
    return 0xFF000000 | (r << 16) | (g << 8) | b;
}

const uint32_t* PPU::get_pixel_buffer() const {
    return pixel_buffer.data();
}

bool PPU::is_frame_ready() const {
    return frame_ready_flag;
}

void PPU::frame_rendered() {
    frame_ready_flag = false;
}

void PPU::triggerDiagnostics() {
    if (debugger) {
        debugger->dumpVRAMContents();
        debugger->dumpPaletteContents();
        
        // Check multiple screen blocks where the tile map might be
        for (int block = 16; block <= 20; block++) {
            debugger->dumpTileMap(block);
        }
    }
}
