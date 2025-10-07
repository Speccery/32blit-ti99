// ti99_sdl.hpp - TI-99/4A emulator header for SDL version
// Removes 32blit dependencies

#ifndef TI99_SDL_HPP
#define TI99_SDL_HPP

#include <cstring>  // memcpy
#include <stdint.h>
#include <stdio.h>
#include <string>

// Forward declarations for the main functions
void ti99_init();
void ti99_render(uint32_t time, uint32_t* framebuffer, int width, int height);
void ti99_update(uint32_t time);

// Key handling
void ti99_key_pressed(int key);
void ti99_key_released(int key);

// TI-99/4A display dimensions
#define TI_WIDTH 256
#define TI_HEIGHT 192

// Simplified structures to replace 32blit dependencies
struct Color {
    uint8_t r, g, b, a;
    Color(uint8_t red = 0, uint8_t green = 0, uint8_t blue = 0, uint8_t alpha = 255) 
        : r(red), g(green), b(blue), a(alpha) {}
    
    uint32_t to_rgba() const {
        return (a << 24) | (r << 16) | (g << 8) | b;
    }
};

struct Point {
    int x, y;
    Point(int px = 0, int py = 0) : x(px), y(py) {}
};

struct Rect {
    int x, y, w, h;
    Rect(int px = 0, int py = 0, int pw = 0, int ph = 0) : x(px), y(py), w(pw), h(ph) {}
};

// Simple screen abstraction to replace 32blit screen
class ScreenSDL {
public:
    uint32_t* data;
    int width, height;
    int row_stride;
    Color pen;
    uint8_t alpha;
    
    ScreenSDL() : data(nullptr), width(0), height(0), row_stride(0), pen(255,255,255), alpha(255) {}
    
    void init(uint32_t* buffer, int w, int h) {
        data = buffer;
        width = w;
        height = h;
        row_stride = w;
    }
    
    void clear();
    void rectangle(const Rect& rect);
    void pixel(const Point& p);
    void text(const std::string& str, const Point& pos);
    
private:
    void set_pixel(int x, int y, uint32_t color);
};

// Global screen object (similar to 32blit's screen)
extern ScreenSDL screen;

// Timing functions (replacing 32blit timing)
uint32_t now_us();
uint32_t us_diff(uint32_t start, uint32_t end);

#endif // TI99_SDL_HPP