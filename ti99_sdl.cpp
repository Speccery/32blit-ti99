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

    // Check for font corruption more frequently to catch issues faster
    if (render_frames % 20 == 0) {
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
        
        // Debug: Check TMS9918 registers for mode switches
        static uint8_t last_reg0 = 0xFF, last_reg1 = 0xFF;
        uint8_t reg0 = cpu.tms9918.regs[0];
        uint8_t reg1 = cpu.tms9918.regs[1];
        
        if (reg0 != last_reg0 || reg1 != last_reg1) {
            printf("VDP Mode change: R0=%02X R1=%02X (was R0=%02X R1=%02X)\n", 
                   reg0, reg1, last_reg0, last_reg1);
            last_reg0 = reg0;
            last_reg1 = reg1;
        }
        
        uint32_t t = cpu.tms9918.render(ti_rendered, 15);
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
    
    // CPU timing calculation
    uint32_t cycles_this_frame = TI_CPU_CLK * time_since_last_update / 1000;
    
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