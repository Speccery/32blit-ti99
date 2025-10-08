// ti99_sdl.cpp - TI-99/4A emulator adapted for SDL
// Removes 32blit dependencies and simplifies rendering

#include "ti99_sdl.hpp"
#include <string>
#include <cstdio>
#include <chrono>
#include <cstring>  // for memset, memcpy, memcmp
#include <SDL2/SDL.h> // for SDL key constants

// Provide timing functions that were originally from 32blit
uint32_t now_us() {
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        now.time_since_epoch()).count();
    return static_cast<uint32_t>(duration);
}

uint32_t us_diff(uint32_t start, uint32_t end) {
    return end - start;
}

// Now include sys.hpp after defining the timing functions
#include "sys.hpp"

// Include external ROM data
extern "C" {
    extern const unsigned char rom994a_data[];
    extern const unsigned char grom994a_data[];
    extern const unsigned char rominvaders_data[];
    extern const unsigned char grominvaders_data[];
}

// Global screen object
ScreenSDL screen;

// TI Font data with canary values for corruption detection - packed in a single struct
struct FontDataWithCanaries {
    uint32_t start_canary;
    uint8_t font_data[96][8];
    uint32_t middle_canary;
    uint8_t font_width[96];
    uint32_t end_canary;
} font_storage = {
    0xDEADBEEF,  // start_canary
    {},          // font_data (will be initialized later)
    0xCAFEBABE,  // middle_canary  
    {8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 
     8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
     8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
     8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
     8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
     8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8},  // font_width
    0xBEEFCAFE   // end_canary
};

// Aliases for backward compatibility
uint8_t (&ti_font_data)[96][8] = font_storage.font_data;
uint8_t (&ti_font_width)[96] = font_storage.font_width;

#define TI_CPU_CLK (3000000)

// Our 256*192 framebuffer of 4 bits per pixels TMS9918 pixels.
uint8_t ti_rendered[TI_WIDTH/2*TI_HEIGHT];

// Write breakpoint protection for ti_rendered
static bool ti_rendered_write_protection_enabled = false;
static uint8_t ti_rendered_backup[TI_WIDTH/2*TI_HEIGHT];

// Frame saving functionality
static bool save_frames = false;  // Disable frame saving for now
static int frames_to_save = 200;  // Save first 200 frames

// BMP header structure
#pragma pack(push, 1)
struct BMPHeader {
    uint16_t signature = 0x4D42;  // "BM"
    uint32_t file_size;
    uint32_t reserved = 0;
    uint32_t data_offset = 54;
    uint32_t header_size = 40;
    uint32_t width;
    uint32_t height;
    uint16_t planes = 1;
    uint16_t bits_per_pixel = 24;
    uint32_t compression = 0;
    uint32_t image_size = 0;
    uint32_t x_pixels_per_meter = 0;
    uint32_t y_pixels_per_meter = 0;
    uint32_t colors_used = 0;
    uint32_t important_colors = 0;
};
#pragma pack(pop)

// Save ti_rendered buffer as BMP file
void save_frame_as_bmp(int frame_number) {
    if (!save_frames || frame_number > frames_to_save) return;
    
    char filename[256];
    snprintf(filename, sizeof(filename), "frame_%04d.bmp", frame_number);
    
    FILE* file = fopen(filename, "wb");
    if (!file) {
        printf("Failed to create BMP file: %s\n", filename);
        return;
    }
    
    // TI-99/4A color palette (16 colors)
    uint8_t ti_palette[16][3] = {
        {0, 0, 0},       // 0: Transparent/Black
        {0, 0, 0},       // 1: Black
        {33, 200, 66},   // 2: Medium Green
        {94, 220, 120},  // 3: Light Green
        {84, 85, 237},   // 4: Dark Blue
        {125, 118, 252}, // 5: Light Blue
        {212, 82, 77},   // 6: Dark Red
        {66, 235, 245},  // 7: Cyan
        {252, 85, 84},   // 8: Medium Red
        {255, 121, 120}, // 9: Light Red
        {212, 193, 84},  // 10: Dark Yellow
        {230, 206, 128}, // 11: Light Yellow
        {33, 176, 59},   // 12: Dark Green
        {201, 91, 186},  // 13: Magenta
        {204, 204, 204}, // 14: Gray
        {255, 255, 255}  // 15: White
    };
    
    BMPHeader header;
    header.width = TI_WIDTH;
    header.height = TI_HEIGHT;
    header.image_size = TI_WIDTH * TI_HEIGHT * 3;
    header.file_size = 54 + header.image_size;
    
    fwrite(&header, sizeof(BMPHeader), 1, file);
    
    // Write pixels (BMP format is bottom-up, so start from last row)
    for (int y = TI_HEIGHT - 1; y >= 0; y--) {
        for (int x = 0; x < TI_WIDTH; x += 2) {
            int byte_offset = y * (TI_WIDTH / 2) + (x / 2);
            uint8_t pixel_pair = ti_rendered[byte_offset];
            
            // Extract two 4-bit pixels
            uint8_t pixel1 = (pixel_pair >> 4) & 0xF;
            uint8_t pixel2 = pixel_pair & 0xF;
            
            // Write first pixel (BGR format for BMP)
            fputc(ti_palette[pixel1][2], file);  // B
            fputc(ti_palette[pixel1][1], file);  // G
            fputc(ti_palette[pixel1][0], file);  // R
            
            // Write second pixel
            fputc(ti_palette[pixel2][2], file);  // B
            fputc(ti_palette[pixel2][1], file);  // G
            fputc(ti_palette[pixel2][0], file);  // R
        }
    }
    
    fclose(file);
    printf("Saved frame %d as %s\n", frame_number, filename);
}

// Function to enable write protection on ti_rendered
void enable_ti_rendered_protection() {
    memcpy(ti_rendered_backup, ti_rendered, sizeof(ti_rendered));
    ti_rendered_write_protection_enabled = true;
    printf("*** TI_RENDERED WRITE PROTECTION ENABLED ***\n");
    printf("Buffer protected at address %p, size %d bytes\n", ti_rendered, (int)sizeof(ti_rendered));
}

// Function to check for unauthorized writes to ti_rendered
void check_ti_rendered_integrity() {
    if (!ti_rendered_write_protection_enabled) return;
    
    static int corruption_count = 0;
    
    for (int i = 0; i < (int)sizeof(ti_rendered); i++) {
        if (ti_rendered[i] != ti_rendered_backup[i]) {
            corruption_count++;
            printf("*** TI_RENDERED WRITE BREAKPOINT HIT ***\n");
            printf("Unauthorized write detected at offset %d (address %p)\n", i, &ti_rendered[i]);
            printf("Value changed from 0x%02X to 0x%02X\n", ti_rendered_backup[i], ti_rendered[i]);
            printf("Line %d, X offset %d\n", i / 128, i % 128);
            
            // Show surrounding context
            printf("Context (offset %d): ", i);
            for (int j = -4; j <= 4; j++) {
                int idx = i + j;
                if (idx >= 0 && idx < (int)sizeof(ti_rendered)) {
                    if (j == 0) printf("[%02X] ", ti_rendered[idx]);
                    else printf("%02X ", ti_rendered[idx]);
                }
            }
            printf("\n");
            
            // Update backup to avoid spam
            ti_rendered_backup[i] = ti_rendered[i];
            
            // After 10 corruptions, disable to avoid spam
            if (corruption_count >= 10) {
                printf("*** Too many write breakpoints hit, disabling protection ***\n");
                ti_rendered_write_protection_enabled = false;
            }
            
            break; // Only report first corruption per check
        }
    }
}
uint8_t full_screen_color = 0;
bool fill_full_screen = true;
bool debug_show_pixel = false;

uint32_t time_cpu = 0;      // time taken by CPU cycles between TMS9918 scanlines through the screen
FILE *debug_log = nullptr;
uint32_t bench_result = 0;

template<class X> struct averager_t {
    X values[16];
    int index;
    averager_t() {
        for(int i=0; i<16; i++)
            values[i] = 0;
        index = 0;
    }
    void new_value(X v) {
        values[index] = v;
        index = (index + 1) & 15;
    }
    X average() {
        X sum = 0 ;
        for(int i=0; i<16; i++)
            sum += values[i];
        return sum / 16;
    }
};

cpu_t cpu;

// Function to check for font data corruption
void check_font_corruption() {
    static int check_count = 0;
    check_count++;
    
    printf("=== CORRUPTION CHECK #%d ===\n", check_count);
    
    if (font_storage.start_canary != 0xDEADBEEF) {
        printf("*** CORRUPTION DETECTED: start_canary corrupted! Expected 0xDEADBEEF, got 0x%08X ***\n", 
               font_storage.start_canary);
    }
    if (font_storage.middle_canary != 0xCAFEBABE) {
        printf("*** CORRUPTION DETECTED: middle_canary corrupted! Expected 0xCAFEBABE, got 0x%08X ***\n", 
               font_storage.middle_canary);
    }
    if (font_storage.end_canary != 0xBEEFCAFE) {
        printf("*** CORRUPTION DETECTED: end_canary corrupted! Expected 0xBEEFCAFE, got 0x%08X ***\n", 
               font_storage.end_canary);
    }
    
    // Check entire font data array for corruption
    static uint8_t font_data_backup[96][8];
    static bool first_run = true;
    
    if (first_run) {
        memcpy(font_data_backup, ti_font_data, sizeof(ti_font_data));
        first_run = false;
        printf("Full font data backup created (%d bytes)\n", (int)sizeof(ti_font_data));
        printf("First char: %02X %02X %02X %02X %02X %02X %02X %02X\n", 
               font_data_backup[0][0], font_data_backup[0][1], font_data_backup[0][2], font_data_backup[0][3],
               font_data_backup[0][4], font_data_backup[0][5], font_data_backup[0][6], font_data_backup[0][7]);
    } else {
        // Check if any part of the font data has been corrupted
        bool corruption_found = false;
        for (int ch = 0; ch < 96; ch++) {
            if (memcmp(font_data_backup[ch], ti_font_data[ch], 8) != 0) {
                if (!corruption_found) {
                    printf("*** CORRUPTION DETECTED: Font data has changed! ***\n");
                    corruption_found = true;
                }
                printf("Character %d (ASCII %d '%c') corrupted:\n", ch, ch+32, (ch+32 >= 32 && ch+32 < 127) ? ch+32 : '?');
                printf("  Original: %02X %02X %02X %02X %02X %02X %02X %02X\n", 
                       font_data_backup[ch][0], font_data_backup[ch][1], font_data_backup[ch][2], font_data_backup[ch][3],
                       font_data_backup[ch][4], font_data_backup[ch][5], font_data_backup[ch][6], font_data_backup[ch][7]);
                printf("  Current:  %02X %02X %02X %02X %02X %02X %02X %02X\n", 
                       ti_font_data[ch][0], ti_font_data[ch][1], ti_font_data[ch][2], ti_font_data[ch][3],
                       ti_font_data[ch][4], ti_font_data[ch][5], ti_font_data[ch][6], ti_font_data[ch][7]);
            }
        }
        if (!corruption_found) {
            printf("Complete font data still intact (%d characters checked)\n", 96);
        }
    }
    
    // Show memory layout for debugging
    printf("Memory layout: font_storage @ %p\n", &font_storage);
    printf("  start_canary @ %p = 0x%08X\n", &font_storage.start_canary, font_storage.start_canary);
    printf("  font_data @ %p\n", &font_storage.font_data);
    printf("  middle_canary @ %p = 0x%08X\n", &font_storage.middle_canary, font_storage.middle_canary);
    printf("  font_width @ %p\n", &font_storage.font_width);
    printf("  end_canary @ %p = 0x%08X\n", &font_storage.end_canary, font_storage.end_canary);
    
    printf("=== END CHECK #%d ===\n", check_count);
    
    // Show memory layout of critical buffers
    if (check_count == 1) {
        printf("\n=== MEMORY LAYOUT ANALYSIS ===\n");
        printf("ti_rendered buffer:  %p - %p (%d bytes)\n", 
               ti_rendered, ti_rendered + sizeof(ti_rendered), (int)sizeof(ti_rendered));
        printf("font_storage:        %p - %p (%d bytes)\n", 
               &font_storage, ((char*)&font_storage) + sizeof(font_storage), (int)sizeof(font_storage));
        
        // Check for dangerous proximity between known buffers
        uintptr_t ti_start = (uintptr_t)ti_rendered;
        uintptr_t ti_end = ti_start + sizeof(ti_rendered);
        uintptr_t font_start = (uintptr_t)&font_storage;
        uintptr_t font_end = font_start + sizeof(font_storage);
        
        printf("\nProximity analysis:\n");
        printf("ti_rendered to font_storage: %ld bytes\n", 
               (long)(font_start > ti_end ? font_start - ti_end : ti_start - font_end));
        printf("=== END MEMORY LAYOUT ===\n\n");
    }
}

void show_pixel_RGB(uint8_t *p) {
#ifdef DEBUG_PRINT      
    printf("RGB=(%d,%d,%d)\n", p[0], p[1], p[2]);
#endif
}

uint8_t vdp_framebuf[16*1024];

uint32_t last_render_second=0; // timestamp of last full second
uint32_t last_render_cycles=0; // cycles at last time stamp
int      kHz = 3000;    // last computed kilohertz
float    fps = 10.0f;   // last computed fps
float    vdp_draws = 0;
uint32_t last_render_frames=0;
uint32_t render_frames=0;
uint32_t last_update_time = 0;
uint32_t last_drawn_frames = 0;

// Screen implementation
void ScreenSDL::clear() {
    if (data) {
        for (int i = 0; i < width * height; i++) {
            data[i] = 0xFF000000; // Black with full alpha
        }
    }
}

void ScreenSDL::set_pixel(int x, int y, uint32_t color) {
    if (data && x >= 0 && x < width && y >= 0 && y < height) {
        data[y * row_stride + x] = color;
    }
}

void ScreenSDL::rectangle(const Rect& rect) {
    uint32_t color = pen.to_rgba();
    for (int y = rect.y; y < rect.y + rect.h && y < height; y++) {
        for (int x = rect.x; x < rect.x + rect.w && x < width; x++) {
            if (x >= 0 && y >= 0) {
                set_pixel(x, y, color);
            }
        }
    }
}

void ScreenSDL::pixel(const Point& p) {
    set_pixel(p.x, p.y, pen.to_rgba());
}

void ScreenSDL::text(const std::string& str, const Point& pos) {
    // Proper bitmap font rendering using TI font data
    uint32_t color = pen.to_rgba();
    int x = pos.x;
    int y = pos.y;

    for (char c : str) {
        if (c >= 32 && c < 128) {
            // Get font data for this character (offset by 32 for printable chars)
            int char_index = c - 32;
            if (char_index >= 0 && char_index < 96) {  // Bounds check
                uint8_t *font_data = ti_font_data[char_index];
                int char_width = ti_font_width[char_index];
                
                // Clamp character width to reasonable bounds
                if (char_width > 8) char_width = 8;
                if (char_width < 1) char_width = 6;  // Default width
                
                // Render the character bitmap
                for (int dy = 0; dy < 8; dy++) {
                    if (y + dy >= 0 && y + dy < height) {  // Y bounds check
                        uint8_t row = font_data[dy];
                        for (int dx = 0; dx < char_width; dx++) {
                            if (x + dx >= 0 && x + dx < width) {  // X bounds check
                                if (row & (0x80 >> dx)) {  // Check if pixel is set
                                    set_pixel(x + dx, y + dy, color);
                                }
                            }
                        }
                    }
                }
                x += char_width; // Use proportional width
            } else {
                x += 6;  // Default advance for invalid characters
            }
        } else {
            // For non-printable characters, just advance by 6 pixels
            x += 6;
        }
        if (x >= width) break;
    }
}

///////////////////////////////////////////////////////////////////////////
//
// ti99_init()
//
// setup the emulator
//
void ti99_init() {
    printf("About to enter cpu.reset()\n");
    cpu.set_framebuffer(vdp_framebuf);
    cpu.reset();
    printf("Completed cpu.reset()\n");

    // Initialize keyboard matrix - TI-99/4A uses 0xFF for "no keys pressed"
    memset(cpu.keyboard, 0xFF, sizeof(cpu.keyboard));
    printf("Initialized keyboard matrix to 0xFF (no keys pressed)\n");

    last_render_second = 0;
    last_render_cycles = 0;
    last_render_frames = 0;
    render_frames = 0;
    last_update_time = 0;
    last_drawn_frames = 0;

    // Copy TI font data over from GROM.
    for(int ch=0; ch<96; ch++) {
        uint8_t *p = ti_font_data[ch];
        // For SDL, we use the normal horizontal bitmap layout (no rotation needed)
        // TI font data is 7 pixels high, we copy it directly
        for(int y=0; y<7; y++) {
            p[y] = grom994a_data[0x6B4+ch*7+y];
        }
        p[7] = 0; // Clear the 8th row since TI fonts are only 7 pixels high
    }
    // Make the TI font somewhat proportional.
    ti_font_width[0] = 3;   // Space is 3 pixels
    ti_font_width[':'-32] = 4;  // Colon is 4 pixels
    for(int i='0'; i<= '9'; i++)        // Make numbers 6 pixels wide
        ti_font_width[i-32] = 6;
    for(int i='A'; i<= 'Z'; i++) {   // Make A to Z 6 pixels wide
        ti_font_width[i-32] = 6;
        ti_font_width[i-32+'a'-'A'] = 6;
    }

#ifdef VERIFY
    printf("About to enter tursi_cpu.reset()\n");   
    tursi_cpu.reset();
    printf("Completed tursi_cpu.reset()\n");
#endif
}

///////////////////////////////////////////////////////////////////////////
//
// ti99_render(time, framebuffer, width, height)
//
// This function is called to perform rendering of the game. time is the 
// amount of milliseconds elapsed since the start of your game
//
void ti99_render(uint32_t time, uint32_t* framebuffer, int width, int height) {
    render_frames++;

    // Check for font corruption less frequently now that it's working
    if (render_frames % 200 == 0) {
        check_font_corruption();
    }

    // Set up our screen object
    screen.init(framebuffer, width, height);
    
    // Clear screen
    screen.clear();

    // Draw status bar at top (15 pixels high to avoid gaps)
    screen.pen = Color(255, 255, 255); // White
    screen.rectangle(Rect(0, 0, width, 15));
    
    screen.pen = Color(0, 0, 0); // Black text
    char s[50];
    snprintf(s, sizeof(s), "TI-99/4A %04X %s", cpu.get_pc(), cpu.is_stuck() ? "STUCK" : "");
    screen.text(s, Point(5, 4));
    
    snprintf(s, sizeof(s), "FPS: %d", (int)(fps + 0.5f));
    screen.text(s, Point(200, 4));

    if(fill_full_screen) {
        // Fill the main display area with one of TI's colors
        // Using simplified color lookup for now
        uint8_t ti_color = full_screen_color & 0xF;
        uint8_t r = (ti_color & 0x4) ? 255 : 0;
        uint8_t g = (ti_color & 0x2) ? 255 : 0;
        uint8_t b = (ti_color & 0x1) ? 255 : 0;
        
        screen.pen = Color(r, g, b);
        screen.rectangle(Rect(0, 15, TI_WIDTH, TI_HEIGHT));
        
        screen.pen = (r || g || b) ? Color(0,0,0) : Color(255,255,255);
        snprintf(s, sizeof(s), "color %d", full_screen_color);
        screen.text(s, Point(5, 20));
    } else {
        // Render the actual TI-99/4A display using the TMS9918 renderer
        // Set up the TMS9918 screen parameters for SDL with proper offset
        cpu.tms9918.screen.bounds.w = width;
        cpu.tms9918.screen.data = (uint8_t*)framebuffer;
        cpu.tms9918.screen.row_stride = width * 4; // 4 bytes per pixel (RGBA)
        cpu.tms9918.screen.format = tms9918_t::screen_t::RGBA32; // Use RGBA32 format
        
        // Debug: Check all 8 TMS9918 registers for changes
        static uint8_t last_regs[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        bool regs_changed = false;
        
        for (int i = 0; i < 8; i++) {
            if (cpu.tms9918.regs[i] != last_regs[i]) {
                if (!regs_changed) {
                    printf("VDP Register changes (frame %d):\n", render_frames);
                    regs_changed = true;
                }
                printf("  R%d: %02X -> %02X", i, last_regs[i], cpu.tms9918.regs[i]);
                
                // Decode register meanings
                switch(i) {
                    case 0: printf(" (M3=%d, EXTVID=%d, M4=%d)", 
                               (cpu.tms9918.regs[i] & 2) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 1) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 4) ? 1 : 0); break;
                    case 1: printf(" (16K=%d, BLANK=%d, IE=%d, M1=%d, M2=%d, SIZE=%d, MAG=%d)", 
                               (cpu.tms9918.regs[i] & 128) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 64) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 32) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 16) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 8) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 2) ? 1 : 0,
                               (cpu.tms9918.regs[i] & 1) ? 1 : 0); break;
                    case 2: printf(" (Name table: 0x%04X)", (cpu.tms9918.regs[i] & 0xF) << 10); break;
                    case 3: printf(" (Color table: 0x%04X)", cpu.tms9918.regs[i] << 6); break;
                    case 4: printf(" (Pattern table: 0x%04X)", (cpu.tms9918.regs[i] & 7) << 11); break;
                    case 5: printf(" (Sprite attr: 0x%04X)", (cpu.tms9918.regs[i] & 0x7F) << 7); break;
                    case 6: printf(" (Sprite pattern: 0x%04X)", (cpu.tms9918.regs[i] & 7) << 11); break;
                    case 7: printf(" (FG=%d, BG=%d)", (cpu.tms9918.regs[i] >> 4) & 0xF, cpu.tms9918.regs[i] & 0xF); break;
                }
                printf("\n");
                
                last_regs[i] = cpu.tms9918.regs[i];
            }
        }
        
        // Monitor VRAM writes to detect corruption source
        static uint32_t last_vram_writes = 0;
        static uint32_t last_vdp_writes = 0;
        static bool initial_screen_drawn = false;
        static uint32_t frames_since_init = 0;
        
        frames_since_init++;
        
        // Consider initial screen drawn after 60 frames (1 second at 60fps)
        if (frames_since_init > 60) {
            initial_screen_drawn = true;
        }
        
        if (initial_screen_drawn) {
            uint32_t current_vram_writes = cpu.tms9918.vram_writes;
            uint32_t current_vdp_writes = cpu.tms9918.vdp_writes;
            
            if (current_vram_writes > last_vram_writes || current_vdp_writes > last_vdp_writes) {
                printf("VRAM Activity (frame %d): VRAM writes +%d (total %d), VDP writes +%d (total %d)\n",
                       render_frames,
                       current_vram_writes - last_vram_writes, current_vram_writes,
                       current_vdp_writes - last_vdp_writes, current_vdp_writes);
                       
                // Also show current VRAM address being accessed
                printf("  Current VRAM addr: 0x%04X\n", cpu.tms9918.vram_addr);
                
                last_vram_writes = current_vram_writes;
                last_vdp_writes = current_vdp_writes;
            }
        } else {
            // Update counters during initialization without logging
            last_vram_writes = cpu.tms9918.vram_writes;
            last_vdp_writes = cpu.tms9918.vdp_writes;
        }
        
        // Check ti_rendered BEFORE TMS9918 render call
        static bool pre_render_corruption_logged = false;
        if (render_frames >= 180 && !pre_render_corruption_logged) {
            printf("=== PRE-RENDER CHECK (Frame %d) ===\n", render_frames);
            printf("ti_rendered before TMS9918 render (line 100): ");
            for (int x = 32; x < 42; x++) {
                printf("%02X ", ti_rendered[100 * 128 + x]);
            }
            printf("\n");
            pre_render_corruption_logged = true;
        }
        
        uint32_t t = cpu.tms9918.render(ti_rendered, 15);
        
        // Check ti_rendered AFTER TMS9918 render call
        static bool post_render_corruption_logged = false;
        if (render_frames >= 180 && !post_render_corruption_logged) {
            printf("=== POST-RENDER CHECK (Frame %d) ===\n", render_frames);
            printf("ti_rendered after TMS9918 render (line 100): ");
            for (int x = 32; x < 42; x++) {
                printf("%02X ", ti_rendered[100 * 128 + x]);
            }
            printf("\n");
            post_render_corruption_logged = true;
        }
        
        // Debug the TMS9918 rendering process when corruption is detected
        if (render_frames >= 180 && render_frames % 30 == 0) {
            printf("=== TMS9918 RENDER DEBUG (Frame %d) ===\n", render_frames);
            printf("TMS9918 state:\n");
            printf("  Mode: R0=0x%02X, R1=0x%02X\n", cpu.tms9918.regs[0], cpu.tms9918.regs[1]);
            printf("  Name table: 0x%04X\n", (cpu.tms9918.regs[2] & 0xF) << 10);
            printf("  Color table: 0x%04X\n", cpu.tms9918.regs[3] << 6);
            printf("  Pattern table: 0x%04X\n", (cpu.tms9918.regs[4] & 7) << 11);
            printf("  FG/BG colors: FG=%d, BG=%d\n", (cpu.tms9918.regs[7] >> 4) & 0xF, cpu.tms9918.regs[7] & 0xF);
            
            // Check if ti_rendered still has the corruption pattern
            bool corruption_in_ti_rendered = false;
            for (int y = 100; y < 110; y++) {
                for (int x = 32; x < 48; x++) {
                    uint8_t pixel_pair = ti_rendered[y * 128 + x];
                    if (pixel_pair == 0xC0 || pixel_pair == 0xE0 || pixel_pair == 0x00 || pixel_pair == 0xFF) {
                        corruption_in_ti_rendered = true;
                        break;
                    }
                }
                if (corruption_in_ti_rendered) break;
            }
            printf("  Corruption pattern in ti_rendered: %s\n", corruption_in_ti_rendered ? "YES" : "NO");
            
            // Sample a few bytes from the corrupted area
            printf("  ti_rendered samples (line 100): ");
            for (int x = 32; x < 42; x++) {
                printf("%02X ", ti_rendered[100 * 128 + x]);
            }
            printf("\n");
            printf("=== END TMS9918 DEBUG ===\n");
        }
        
        // Save frame as BMP for analysis
        save_frame_as_bmp(render_frames);
        
        // Enable write protection after initial setup (when screen shows "PRESS ANY KEY")
        static bool protection_setup = false;
        if (!protection_setup && render_frames > 5) {
            printf("*** ENABLING WRITE PROTECTION AT FRAME %d ***\n", render_frames);
            enable_ti_rendered_protection();
            protection_setup = true;
        } else if (!protection_setup && render_frames <= 5) {
            printf("DEBUG: Frame %d, waiting to enable protection\n", render_frames);
        }
        
        // Check for unauthorized writes to ti_rendered
        if (ti_rendered_write_protection_enabled) {
            check_ti_rendered_integrity();
        }
        
        // Debug: When corruption is detected, also check if it's in ti_rendered or during RGBA conversion
        static bool corruption_logged_this_frame = false;
        corruption_logged_this_frame = false;
        
        // Detect corruption by checking for invalid patterns rather than color count
        if (render_frames % 30 == 0) {  // Check every 30 frames
            bool corruption_detected = false;
            
            // Check for the specific vertical stripe pattern seen in the screenshot
            // Sample a few lines to look for alternating patterns that shouldn't exist
            for (int y = 100; y < 110; y++) {  // Sample 10 lines in the middle
                int pattern_changes = 0;
                uint8_t last_pixel = 0xFF;
                
                // Check for excessive pattern changes in a single line (vertical stripes)
                for (int x = 32; x < 96; x++) {  // 64-pixel sample
                    uint8_t pixel_pair = ti_rendered[y * 128 + x];
                    uint8_t pixel1 = (pixel_pair >> 4) & 0xF;
                    uint8_t pixel2 = pixel_pair & 0xF;
                    
                    if (last_pixel != 0xFF) {
                        if (pixel1 != last_pixel) pattern_changes++;
                        if (pixel2 != pixel1) pattern_changes++;
                    }
                    last_pixel = pixel2;
                }
                
                // If we see excessive pattern changes (>16 in 64 pixels), it's likely corruption
                if (pattern_changes > 16) {
                    printf("*** POTENTIAL CORRUPTION: Excessive pattern changes (%d) in line %d (frame %d) ***\n", 
                           pattern_changes, y, render_frames);
                    
                    // Show the actual data causing the corruption
                    printf("Raw ti_rendered data (line %d, bytes 32-47): ", y);
                    for (int x = 32; x < 48; x++) {
                        printf("%02X ", ti_rendered[y * 128 + x]);
                    }
                    printf("\n");
                    
                    corruption_detected = true;
                    corruption_logged_this_frame = true;
                    break;  // Don't spam, just report once per check
                }
            }
            
            // Also check for impossible color combinations per 8x8 cell
            if (!corruption_detected) {
                // Sample a few 8x8 character cells
                for (int cell_y = 6; cell_y < 18; cell_y += 4) {  // Every 4th row of chars
                    for (int cell_x = 4; cell_x < 28; cell_x += 8) {  // Every 8th column of chars
                        int colors_in_cell[16] = {0};
                        int unique_colors = 0;
                        
                        // Check one 8x8 character cell
                        for (int py = 0; py < 8; py++) {
                            for (int px = 0; px < 4; px++) {  // 4 bytes = 8 pixels
                                int y = cell_y * 8 + py;
                                int x = cell_x * 4 + px;
                                if (y < 192 && x < 128) {
                                    uint8_t pixel_pair = ti_rendered[y * 128 + x];
                                    uint8_t c1 = (pixel_pair >> 4) & 0xF;
                                    uint8_t c2 = pixel_pair & 0xF;
                                    
                                    if (colors_in_cell[c1] == 0) { colors_in_cell[c1] = 1; unique_colors++; }
                                    if (colors_in_cell[c2] == 0) { colors_in_cell[c2] = 1; unique_colors++; }
                                }
                            }
                        }
                        
                        // In text mode, each 8x8 cell should have at most 2 colors
                        if (unique_colors > 4) {  // Allow some margin for edge cases
                            printf("*** POTENTIAL CORRUPTION: %d colors in 8x8 cell at (%d,%d) (frame %d) ***\n", 
                                   unique_colors, cell_x, cell_y, render_frames);
                            corruption_detected = true;
                            break;
                        }
                    }
                    if (corruption_detected) break;
                }
            }
        }
        if(debug_show_pixel) {
            debug_show_pixel = false;
            show_pixel_RGB((uint8_t*)framebuffer + width * 40 * 4);
            show_pixel_RGB((uint8_t*)framebuffer + width * 40 * 4 + 12);
        }
        vdp_draws = t;
    }
}

///////////////////////////////////////////////////////////////////////////
//
// ti99_update(time)
//
// This is called to update the state of your game
//
void ti99_update(uint32_t time) {
    if(last_update_time == 0) {
        last_update_time = time;
        return;
    }
    
    uint32_t time_since_last_update = time - last_update_time;
    last_update_time = time;
    
    // CPU timing calculation - slow down for analysis
    uint32_t cycles_this_frame = (TI_CPU_CLK * time_since_last_update / 1000) / 4; // Run at 1/4 speed for analysis
    
    // Update statistics
    if (time > last_render_second + 1000) {
        uint32_t cycles_last_second = cpu.get_cycles() - last_render_cycles;
        kHz = cycles_last_second / 1000;
        fps = (render_frames - last_render_frames) * 1000.0f / (time - last_render_second);
        
        last_render_second = time;
        last_render_cycles = cpu.get_cycles();
        last_render_frames = render_frames;
    }
    
    // Run CPU cycles
    if (!cpu.is_stuck()) {
        fill_full_screen = false;  // Enable actual display rendering
        cpu.run_cpu(cycles_this_frame, ti_rendered, false);
    }
}

///////////////////////////////////////////////////////////////////////////
//
// Key handling functions
//
void ti99_key_pressed(int key) {
    // Map SDL keys to TI-99/4A keyboard matrix
    // TI-99/4A keyboard matrix: 0xFF = not pressed, clear bit = pressed
    switch(key) {
        case SDLK_SPACE:
            cpu.keyboard[7] &= ~(1 << 0);  // Space bar
            printf("Space pressed\n");
            break;
        case SDLK_RETURN:
            cpu.keyboard[6] &= ~(1 << 0);  // Enter key  
            printf("Enter pressed\n");
            break;
        case SDLK_1:
            cpu.keyboard[5] &= ~(1 << 4);  // '1' key
            printf("1 pressed\n");
            break;
        case SDLK_2:
            cpu.keyboard[1] &= ~(1 << 4);  // '2' key
            printf("2 pressed\n");
            break;
        // For now, treat any other key as "any key" to get past startup screen
        default:
            // Map most keys to space for "press any key" functionality
            cpu.keyboard[7] &= ~(1 << 0);  // Space bar
            printf("Any key (%d) pressed - mapped to space\n", key);
            break;
    }
}

void ti99_key_released(int key) {
    // Handle key release - set bit back to 1 (not pressed)
    switch(key) {
        case SDLK_SPACE:
            cpu.keyboard[7] |= (1 << 0);   // Space bar released
            printf("Space released\n");
            break;
        case SDLK_RETURN:
            cpu.keyboard[6] |= (1 << 0);   // Enter key released
            printf("Enter released\n");
            break;
        case SDLK_1:
            cpu.keyboard[5] |= (1 << 4);   // '1' key released
            printf("1 released\n");
            break;
        case SDLK_2:
            cpu.keyboard[1] |= (1 << 4);   // '2' key released
            printf("2 released\n");
            break;
        default:
            // Release space for "any key" functionality
            cpu.keyboard[7] |= (1 << 0);   // Space bar released
            printf("Any key (%d) released - unmapped from space\n", key);
            break;
    }
}