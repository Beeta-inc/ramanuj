# Ramanuj Engine — Pure GNU Make + Native GCC/G++ Build (Zero CMake)
CC      := gcc
CXX     := g++
AR      := ar
MOC     := /usr/lib/qt6/libexec/moc

CFLAGS   := -std=c11 -O2 -g -Wall -Wextra -Wshadow -D_POSIX_C_SOURCE=200809L -Iinclude
CXXFLAGS := -std=c++17 -O2 -g -Wall -Wextra -Iinclude -Ieditor $(shell pkg-config --cflags Qt6Widgets Qt6Gui Qt6Core)
LDFLAGS  := -lvulkan -lGL -lX11 -lm -lpthread
QTLIBS   := $(shell pkg-config --libs Qt6Widgets Qt6Gui Qt6Core)

BUILD_DIR := build
OBJ_DIR   := $(BUILD_DIR)/obj
MOC_DIR   := $(BUILD_DIR)/moc

CORE_SRCS := \
	src/core/math.c \
	src/core/arena.c \
	src/core/log.c \
	src/core/platform_linux.c

RENDER_SRCS := \
	src/render/bvh.c \
	src/render/spirv_embed.c \
	src/render/vulkan_backend.c \
	src/render/opengl_backend.c \
	src/render/rhi.c

PHYSICS_SRCS := \
	src/physics/physics.c

WORLD_SRCS := \
	src/world/map.c

NPC_SRCS := \
	src/npc/npc.c

ENGINE_SRCS := \
	$(CORE_SRCS) \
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

.PHONY: all runtime designer test smoke-designer run-pt clean shaders

all: $(LIB_TARGET) $(APP_TARGET) $(TEST_TARGET) $(DESIGNER_TARGET)

runtime: $(APP_TARGET)

designer: $(DESIGNER_TARGET)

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

run-pt: $(APP_TARGET)
	./$(APP_TARGET) --headless --mode=pathtrace --width=320 --height=180 --frames=8 --save-ppm=$(BUILD_DIR)/pathtrace_preview.ppm

shaders:
	/home/noywrit/.venv/bin/python3 tools/gen_spirv.py

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPS)
