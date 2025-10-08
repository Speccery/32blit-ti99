// main.cpp - SDL-based main entry point for TI-99/4A emulator
// Replaces 32blit dependency with direct SDL usage

#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdint.h>
#include <chrono>
#include <cmath>
#include <cstring>
#include "ti99_sdl.hpp"

// Window dimensions - using TI-99/4A native resolution scaled up
const int WINDOW_WIDTH = TI_WIDTH * 3;   // 768  
const int WINDOW_HEIGHT = TI_HEIGHT * 3;  // 576

// Framebuffer dimensions - expanded from TI-99/4A native 256x192 to provide border area
const int FRAMEBUFFER_WIDTH = 320;
const int FRAMEBUFFER_HEIGHT = 240;

// SDL globals
SDL_Window* window = nullptr;
SDL_Renderer* renderer = nullptr;
SDL_Texture* framebuffer_texture = nullptr;

// Simple test framebuffer (will be replaced with emulator output later)
uint32_t framebuffer[FRAMEBUFFER_WIDTH * FRAMEBUFFER_HEIGHT];  // 320x240 to provide border area

// Simple counter for testing
static uint32_t frame_counter = 0;

bool init_sdl() {
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        printf("SDL could not initialize! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    window = SDL_CreateWindow("TI-99/4A Emulator",
                             SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED,
                             WINDOW_WIDTH, WINDOW_HEIGHT,
                             SDL_WINDOW_SHOWN);
    
    if (!window) {
        printf("Window could not be created! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (!renderer) {
        printf("Renderer could not be created! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    // Create texture for our framebuffer - use 320x240 to provide border area
    framebuffer_texture = SDL_CreateTexture(renderer,
                                           SDL_PIXELFORMAT_ARGB8888,
                                           SDL_TEXTUREACCESS_STREAMING,
                                           FRAMEBUFFER_WIDTH, FRAMEBUFFER_HEIGHT);
    
    if (!framebuffer_texture) {
        printf("Texture could not be created! SDL_Error: %s\n", SDL_GetError());
        return false;
    }

    return true;
}

void cleanup_sdl() {
    if (framebuffer_texture) {
        SDL_DestroyTexture(framebuffer_texture);
    }
    if (renderer) {
        SDL_DestroyRenderer(renderer);
    }
    if (window) {
        SDL_DestroyWindow(window);
    }
    SDL_Quit();
}

// Simple test pattern - draws a moving line and displays frame counter
void draw_test_pattern() {
    // Clear to dark blue
    for (int i = 0; i < FRAMEBUFFER_WIDTH * FRAMEBUFFER_HEIGHT; i++) {
        framebuffer[i] = 0xFF001133;  // ARGB: Alpha=255, R=0, G=17, B=51
    }
    
    // Draw a moving vertical line
    int line_x = (frame_counter / 2) % FRAMEBUFFER_WIDTH;
    for (int y = 0; y < FRAMEBUFFER_HEIGHT; y++) {
        framebuffer[y * FRAMEBUFFER_WIDTH + line_x] = 0xFF00FF00;  // Bright green line
    }
    
    // Draw a horizontal line showing frame counter position
    int line_y = (frame_counter / 4) % FRAMEBUFFER_HEIGHT;
    for (int x = 0; x < FRAMEBUFFER_WIDTH; x++) {
        framebuffer[line_y * FRAMEBUFFER_WIDTH + x] = 0xFFFF0000;  // Red line
    }
    
    // Draw some "digits" to show counter (very basic)
    int counter_display = frame_counter % 1000;
    int digit_x = 10;
    int digit_y = 10;
    
    // Simple 5x7 digit patterns (just showing the concept)
    for (int digit_pos = 0; digit_pos < 3; digit_pos++) {
        int digit = (counter_display / (int)(pow(10, 2 - digit_pos))) % 10;
        
        // Very basic digit rendering - just vertical bars for now
        for (int dy = 0; dy < 7; dy++) {
            for (int dx = 0; dx < 5; dx++) {
                if ((digit > 0 && dx == 0) || (digit > 5 && dx == 4)) {
                    int px = digit_x + digit_pos * 8 + dx;
                    int py = digit_y + dy;
                    if (px < FRAMEBUFFER_WIDTH && py < FRAMEBUFFER_HEIGHT) {
                        framebuffer[py * FRAMEBUFFER_WIDTH + px] = 0xFFFFFFFF; // White
                    }
                }
            }
        }
    }
}

void render_frame() {
    // Get current time for emulator
    auto current_time = std::chrono::high_resolution_clock::now();
    uint32_t current_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        current_time.time_since_epoch()).count();
    
    // Let the TI-99/4A emulator render to our framebuffer
    ti99_render(current_time_ms, framebuffer, FRAMEBUFFER_WIDTH, FRAMEBUFFER_HEIGHT);
    
    // Update texture with our framebuffer
    void* pixels;
    int pitch;
    SDL_LockTexture(framebuffer_texture, nullptr, &pixels, &pitch);
    memcpy(pixels, framebuffer, FRAMEBUFFER_WIDTH * FRAMEBUFFER_HEIGHT * sizeof(uint32_t));
    SDL_UnlockTexture(framebuffer_texture);
    
    // Clear renderer
    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer);
    
    // Render our framebuffer texture scaled to window size
    SDL_RenderCopy(renderer, framebuffer_texture, nullptr, nullptr);
    
    // Present to screen
    SDL_RenderPresent(renderer);
}

int main(int argc, char* argv[]) {
    printf("TI-99/4A Emulator starting...\n");
    
    if (!init_sdl()) {
        printf("Failed to initialize SDL!\n");
        return 1;
    }
    
    printf("SDL initialized successfully\n");
    printf("Window size: %dx%d\n", WINDOW_WIDTH, WINDOW_HEIGHT);
    printf("Framebuffer size: %dx%d\n", TI_WIDTH, TI_HEIGHT);
    
    // Initialize the TI-99/4A emulator
    printf("Initializing TI-99/4A emulator...\n");
    ti99_init();
    printf("TI-99/4A emulator initialized\n");
    
    // Main loop
    bool running = true;
    SDL_Event event;
    
    // 60 FPS timing
    const int FPS = 60;
    const int frame_delay = 1000 / FPS;  // milliseconds per frame
    
    auto last_time = std::chrono::high_resolution_clock::now();
    
    while (running) {
        auto current_time = std::chrono::high_resolution_clock::now();
        auto delta_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            current_time - last_time).count();
        
        // Handle events
        while (SDL_PollEvent(&event)) {
            switch (event.type) {
                case SDL_QUIT:
                    running = false;
                    break;
                case SDL_KEYDOWN:
                    if (event.key.keysym.sym == SDLK_ESCAPE) {
                        running = false;
                    } else {
                        ti99_key_pressed(event.key.keysym.sym);
                    }
                    break;
                case SDL_KEYUP:
                    ti99_key_released(event.key.keysym.sym);
                    break;
            }
        }
        
        // Update at 60Hz
        if (delta_time >= frame_delay) {
            frame_counter++;
            
            // Update the TI-99/4A emulator
            uint32_t current_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                current_time.time_since_epoch()).count();
            
            ti99_update(current_time_ms);
            
            render_frame();
            
            last_time = current_time;
            
            // Print status every second
            if (frame_counter % FPS == 0) {
                printf("Frame: %d (%.1f FPS)\n", frame_counter, 
                       1000.0f / (float)delta_time);
            }
        }
        
        // Small delay to prevent excessive CPU usage
        SDL_Delay(1);
    }
    
    printf("Shutting down...\n");
    cleanup_sdl();
    
    return 0;
}