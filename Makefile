# Ramanuj Engine — Pure GNU Make + Native GCC/G++ Build (Zero CMake)
CC      := gcc
CXX     := g++
AR      := ar
PYTHON  ?= python3

QT_LIBEXEC := $(shell pkg-config --variable=libexecdir Qt6Core 2>/dev/null)
MOC        := $(if $(QT_LIBEXEC),$(QT_LIBEXEC)/moc,$(shell command -v moc 2>/dev/null || command -v moc-qt6 2>/dev/null))

BUILD_TYPE ?= debug
ifeq ($(BUILD_TYPE),release)
    OPT_FLAGS := -O3 -DNDEBUG
    SAN_FLAGS :=
    OUT_SUB   := release
else ifeq ($(BUILD_TYPE),asan)
    OPT_FLAGS := -O1 -g -fno-omit-frame-pointer
    SAN_FLAGS := -fsanitize=address,undefined
    OUT_SUB   := asan
else ifeq ($(BUILD_TYPE),tsan)
    OPT_FLAGS := -O1 -g -fno-omit-frame-pointer
    SAN_FLAGS := -fsanitize=thread
    OUT_SUB   := tsan
else
    OPT_FLAGS := -O2 -g
    SAN_FLAGS :=
    OUT_SUB   :=
endif

CFLAGS   := -std=c11 $(OPT_FLAGS) $(SAN_FLAGS) -Wall -Wextra -Werror -Wshadow -D_POSIX_C_SOURCE=200809L -Iinclude
CXXFLAGS := -std=c++17 $(OPT_FLAGS) $(SAN_FLAGS) -Wall -Wextra -Werror -Iinclude -Ieditor $(shell pkg-config --cflags Qt6Widgets Qt6Gui Qt6Core)
LDFLAGS  := $(SAN_FLAGS) -lvulkan -lGL -lX11 -lm -lpthread -lz
QTLIBS   := $(shell pkg-config --libs Qt6Widgets Qt6Gui Qt6Core)

BUILD_DIR := $(if $(OUT_SUB),build/$(OUT_SUB),build)
OBJ_DIR   := $(BUILD_DIR)/obj
MOC_DIR   := $(BUILD_DIR)/moc

CORE_SRCS := \
	src/core/alloc.c \
	src/core/profiler.c \
	src/core/math.c \
	src/core/math_ext.c \
	src/core/arena.c \
	src/core/log.c \
	src/core/platform_linux.c

LANG_SRCS := \
	src/lang/lang_lex.c \
	src/lang/lang_parse_sema.c \
	src/lang/lang_vm.c \
	src/lang/lang_glsl.c

RENDER_SRCS := \
	src/render/shader_watch.c \
	src/render/culling.c \
	src/render/csm.c \
	src/render/clustered.c \
	src/render/texture.c \
	src/render/mesh.c \
	src/render/bvh.c \
	src/render/spirv_embed.c \
	src/render/vulkan/vk_alloc.c \
	src/render/vulkan/vk_device.c \
	src/render/vulkan/vk_swapchain.c \
	src/render/vulkan/vk_pipeline.c \
	src/render/vulkan/vk_descriptor.c \
	src/render/vulkan/vk_raytracing.c \
	src/render/vulkan/vk_backend.c \
	src/render/opengl_backend.c \
	src/render/rhi.c

PHYSICS_SRCS := \
	src/physics/physics.c

WORLD_SRCS := \
	src/world/map.c \
	src/world/terrain.c

NPC_SRCS := \
	src/npc/npc.c

ENGINE_SRCS := \
	$(CORE_SRCS) \
	$(LANG_SRCS) \
	$(RENDER_SRCS) \
	$(PHYSICS_SRCS) \
	$(WORLD_SRCS) \
	$(NPC_SRCS) \
	src/engine.c

EDITOR_CXX_SRCS := \
	editor/ViewportWidget.cpp \
	editor/MainWindow.cpp \
	editor/main_editor.cpp

EDITOR_MOC_HDRS := \
	editor/ViewportWidget.hpp \
	editor/MainWindow.hpp

ENGINE_OBJS     := $(patsubst %.c,$(OBJ_DIR)/%.o,$(ENGINE_SRCS))
MAIN_OBJ        := $(OBJ_DIR)/src/main.o
TEST_OBJ        := $(OBJ_DIR)/tests/test_engine.o
EDITOR_OBJS     := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(EDITOR_CXX_SRCS))
EDITOR_MOC_SRCS := $(patsubst editor/%.hpp,$(MOC_DIR)/moc_%.cpp,$(EDITOR_MOC_HDRS))
EDITOR_MOC_OBJS := $(patsubst $(MOC_DIR)/%.cpp,$(OBJ_DIR)/moc/%.o,$(EDITOR_MOC_SRCS))

LIB_TARGET      := $(BUILD_DIR)/libramanuj.a
APP_TARGET      := $(BUILD_DIR)/ramanuj_runtime
TEST_TARGET     := $(BUILD_DIR)/ramanuj_tests
DESIGNER_TARGET := $(BUILD_DIR)/ramanuj_designer

DEPS := $(ENGINE_OBJS:.o=.d) $(MAIN_OBJ:.o=.d) $(TEST_OBJ:.o=.d) $(EDITOR_OBJS:.o=.d) $(EDITOR_MOC_OBJS:.o=.d)

.PHONY: all runtime designer test test-bin smoke-designer release asan tsan run-pt shaders progress clean

all: $(LIB_TARGET) $(APP_TARGET) $(TEST_TARGET) $(DESIGNER_TARGET)

runtime: $(APP_TARGET)

designer: $(DESIGNER_TARGET)

test-bin: $(TEST_TARGET)

$(LIB_TARGET): $(ENGINE_OBJS)
	@mkdir -p $(dir $@)
	$(AR) rcs $@ $^

$(APP_TARGET): $(MAIN_OBJ) $(LIB_TARGET)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -o $@ $(MAIN_OBJ) $(LIB_TARGET) $(LDFLAGS)

$(TEST_TARGET): $(TEST_OBJ) $(LIB_TARGET)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -o $@ $(TEST_OBJ) $(LIB_TARGET) $(LDFLAGS)

$(DESIGNER_TARGET): $(EDITOR_OBJS) $(EDITOR_MOC_OBJS) $(LIB_TARGET)
	@mkdir -p $(dir $@)
	$(CXX) -o $@ $(EDITOR_OBJS) $(EDITOR_MOC_OBJS) $(LIB_TARGET) $(QTLIBS) $(LDFLAGS)

$(OBJ_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(OBJ_DIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(MOC_DIR)/moc_%.cpp: editor/%.hpp
	@if [ -z "$(MOC)" ]; then echo "ERROR: Qt6 moc not found (install qt6-base-dev / qt6-base-dev-tools)"; exit 1; fi
	@mkdir -p $(dir $@)
	$(MOC) $< -o $@

$(OBJ_DIR)/moc/%.o: $(MOC_DIR)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@

test: $(TEST_TARGET) $(DESIGNER_TARGET)
	./$(TEST_TARGET)
	QT_QPA_PLATFORM=offscreen ./$(DESIGNER_TARGET) --smoke-test

smoke-designer: $(DESIGNER_TARGET)
	QT_QPA_PLATFORM=offscreen ./$(DESIGNER_TARGET) --smoke-test

release:
	$(MAKE) BUILD_TYPE=release all

asan:
	$(MAKE) BUILD_TYPE=asan test-bin designer
	LSAN_OPTIONS=suppressions=tools/lsan.supp ./build/asan/ramanuj_tests
	LSAN_OPTIONS=suppressions=tools/lsan.supp QT_QPA_PLATFORM=offscreen ./build/asan/ramanuj_designer --smoke-test

tsan:
	$(MAKE) BUILD_TYPE=tsan test-bin
	TSAN_OPTIONS=suppressions=tools/tsan.supp ./build/tsan/ramanuj_tests

run-pt: $(APP_TARGET)
	./$(APP_TARGET) --headless --mode=pathtrace --width=320 --height=180 --frames=8 --save-ppm=$(BUILD_DIR)/pathtrace_preview.ppm

shaders:
	$(PYTHON) tools/gen_spirv.py

progress:
	$(PYTHON) tools/progress_tracker.py

clean:
	rm -rf build

-include $(DEPS)
