# Mobius Makefile
#
#   make            libmobius.a (the library) and mobius-check (its check)
#   make lib        just the library
#
# The library needs geometry-central (with Eigen), GLM and pugixml; the GPU
# part only OpenGL's headers (the functions are loaded at run time through
# the host's getProcAddress: gpu/gl.hpp). The check also needs SDL2, for an
# OpenGL context without a window.

CXX := g++
AR := ar
CXXFLAGS := -std=c++17 -Wall -Wextra -O2 -pthread
LIB_INCLUDES := $(shell pkg-config --cflags pugixml glm eigen3) -Isrc
TOOL_INCLUDES := $(LIB_INCLUDES) $(shell pkg-config --cflags sdl2)
TOOL_LDFLAGS := $(shell pkg-config --libs sdl2 pugixml) -lgeometry-central -pthread

BUILD_DIR := build
LIB := libmobius.a
CHECK := mobius-check

# The library's sources in src/ and its subfolders; includes are written
# from src/ (e.g. "surface/surface.hpp"). Each object goes to the same
# subfolder under build/.
LIB_SRCS := $(shell find src -name '*.cpp')
LIB_OBJS := $(LIB_SRCS:src/%.cpp=$(BUILD_DIR)/lib/%.o)
TOOL_SRCS := $(wildcard tools/*.cpp)
TOOL_OBJS := $(TOOL_SRCS:tools/%.cpp=$(BUILD_DIR)/tools/%.o)
HEADERS := $(shell find src tools -name '*.hpp')

.PHONY: all lib clean

all: $(LIB) $(CHECK)

lib: $(LIB)

$(LIB): $(LIB_OBJS)
	$(AR) rcs $@ $^

$(CHECK): $(TOOL_OBJS) $(LIB)
	$(CXX) $(TOOL_OBJS) $(LIB) -o $@ $(TOOL_LDFLAGS)

$(BUILD_DIR)/lib/%.o: src/%.cpp $(HEADERS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(LIB_INCLUDES) -c $< -o $@

$(BUILD_DIR)/tools/%.o: tools/%.cpp $(HEADERS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(TOOL_INCLUDES) -c $< -o $@

clean:
	rm -rf $(BUILD_DIR) $(LIB) $(CHECK)
