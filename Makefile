# Mobius Makefile
#
#   make            libmobius.a (the library) and mobius-check (its check)
#   make lib        just the library
#   make wasm       both for WebAssembly (the CPU's physics; Emscripten,
#                   in the dev shell): libmobius-wasm.a and mobius-check.js,
#                   run by Node (node mobius-check.js scene.json out.png)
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

# WebAssembly: the library without gpu/ (WebGL2 has no compute shaders),
# threads on Web Workers (-pthread; the pool started with the program, so
# no thread waits for the page's event loop to start). The libraries built
# for the web come from the dev shell (GC_WASM, PUGIXML_WASM: flake.nix).
# NODERAWFS: the check reads and writes the real files (Node only).
EMXX := em++
WASM_FLAGS := -std=c++17 -O2 -pthread
WASM_INCLUDES := -I$(GC_WASM)/include -I$(PUGIXML_WASM)/include -I$(EIGEN_INCLUDE) -I$(GLM_INCLUDE) -Isrc
WASM_LDFLAGS := -pthread -sPTHREAD_POOL_SIZE=navigator.hardwareConcurrency -sALLOW_MEMORY_GROWTH=1 \
	-sSTACK_SIZE=4MB -sNODERAWFS=1 -sEXIT_RUNTIME=1 -sENVIRONMENT=node
WASM_LIB := libmobius-wasm.a
WASM_CHECK := mobius-check.js
WASM_LIB_SRCS := $(filter-out src/gpu/%,$(LIB_SRCS))
WASM_LIB_OBJS := $(WASM_LIB_SRCS:src/%.cpp=$(BUILD_DIR)/wasm/lib/%.o)
WASM_TOOL_SRCS := $(filter-out tools/gpu_context.cpp,$(TOOL_SRCS))
WASM_TOOL_OBJS := $(WASM_TOOL_SRCS:tools/%.cpp=$(BUILD_DIR)/wasm/tools/%.o)

.PHONY: all lib wasm clean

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

wasm: $(WASM_LIB) $(WASM_CHECK)

$(WASM_LIB): $(WASM_LIB_OBJS)
	emar rcs $@ $^

$(WASM_CHECK): $(WASM_TOOL_OBJS) $(WASM_LIB)
	$(EMXX) $(WASM_TOOL_OBJS) $(WASM_LIB) -L$(GC_WASM)/lib -L$(PUGIXML_WASM)/lib -lgeometry-central -lpugixml \
		-o $@ $(WASM_LDFLAGS)

$(BUILD_DIR)/wasm/lib/%.o: src/%.cpp $(HEADERS)
	@mkdir -p $(dir $@)
	$(EMXX) $(WASM_FLAGS) $(WASM_INCLUDES) -c $< -o $@

$(BUILD_DIR)/wasm/tools/%.o: tools/%.cpp $(HEADERS)
	@mkdir -p $(dir $@)
	$(EMXX) $(WASM_FLAGS) $(WASM_INCLUDES) -c $< -o $@

clean:
	rm -rf $(BUILD_DIR) $(LIB) $(CHECK) $(WASM_LIB) $(WASM_CHECK) mobius-check.wasm
