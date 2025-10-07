# Makefile for TI-99/4A Emulator (SDL version)
# This replaces the CMake build system for a simpler approach

# Compiler and flags
CXX = g++
CC = gcc
CXXFLAGS = -std=c++11 -Wall -O2 -g
CFLAGS = -Wall -O2 -g

# SDL2 configuration
SDL_CFLAGS = $(shell pkg-config --cflags sdl2)
SDL_LIBS = $(shell pkg-config --libs sdl2)

# Include directories
INCLUDES = -I.

# Target executable
TARGET = ti99-emulator

# Build directory for object files
BUILD_DIR = build

# Source files
CXX_SOURCES = main.cpp ti99_sdl.cpp tms9900.cpp tms9918.cpp sys.cpp
C_SOURCES = 994arom.c 994agrom.c invadersrom.c invadersgrom.c multicolorrom.c

# Object files (placed in build directory)
CXX_OBJECTS = $(CXX_SOURCES:.cpp=.o)
C_OBJECTS = $(C_SOURCES:.c=.o)
OBJECTS = $(addprefix $(BUILD_DIR)/, $(CXX_OBJECTS) $(C_OBJECTS))

# Default target
all: $(TARGET)

# Create build directory
$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# Link the executable
$(TARGET): $(BUILD_DIR) $(OBJECTS)
	$(CXX) $(OBJECTS) -o $(TARGET) $(SDL_LIBS)

# Compile C++ files
$(BUILD_DIR)/%.o: %.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(SDL_CFLAGS) -c $< -o $@

# Compile C files
$(BUILD_DIR)/%.o: %.c
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

# Clean build files
clean:
	rm -rf $(BUILD_DIR) $(TARGET)

# Install SDL2 (for macOS with Homebrew)
install-deps:
	@echo "Installing SDL2 via Homebrew..."
	brew install sdl2

# Run the emulator
run: $(TARGET)
	./$(TARGET)

# Debug version with no optimization and more debug symbols
debug: CXXFLAGS = -std=c++11 -Wall -O0 -g3 -DDEBUG
debug: CFLAGS = -Wall -O0 -g3 -DDEBUG
debug: clean $(TARGET)

# Debug with Address Sanitizer (for memory debugging)
debug-asan: CXXFLAGS = -std=c++11 -Wall -O0 -g3 -DDEBUG -fsanitize=address
debug-asan: CFLAGS = -Wall -O0 -g3 -DDEBUG -fsanitize=address
debug-asan: SDL_LIBS += -fsanitize=address
debug-asan: clean $(TARGET)

# Print configuration
info:
	@echo "Compiler: $(CXX)"
	@echo "C++ Flags: $(CXXFLAGS)"
	@echo "SDL2 Flags: $(SDL_CFLAGS)"
	@echo "SDL2 Libs: $(SDL_LIBS)"
	@echo "Sources: $(CXX_SOURCES) $(C_SOURCES)"
	@echo "Target: $(TARGET)"

.PHONY: all clean install-deps run debug info