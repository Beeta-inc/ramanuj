# Ramanuj Engine — Pure GNU Make + Native GCC Build (Zero CMake)
CC      := gcc
AR      := ar

CFLAGS  := -std=c11 -O2 -g -Wall -Wextra -Wshadow -D_POSIX_C_SOURCE=200809L -Iinclude
LDFLAGS := -lvulkan -lGL -lX11 -lm -lpthread

BUILD_DIR := build
OBJ_DIR   := $(BUILD_DIR)/obj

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

ENGINE_OBJS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(ENGINE_SRCS))
MAIN_OBJ    := $(OBJ_DIR)/src/main.o
TEST_OBJ    := $(OBJ_DIR)/tests/test_engine.o

LIB_TARGET  := $(BUILD_DIR)/libramanuj.a
APP_TARGET  := $(BUILD_DIR)/ramanuj_runtime
TEST_TARGET := $(BUILD_DIR)/ramanuj_tests

DEPS := $(ENGINE_OBJS:.o=.d) $(MAIN_OBJ:.o=.d) $(TEST_OBJ:.o=.d)

.PHONY: all test run-pt clean shaders

all: $(LIB_TARGET) $(APP_TARGET) $(TEST_TARGET)

$(LIB_TARGET): $(ENGINE_OBJS)
	@mkdir -p $(dir $@)
	$(AR) rcs $@ $^

$(APP_TARGET): $(MAIN_OBJ) $(LIB_TARGET)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -o $@ $(MAIN_OBJ) $(LIB_TARGET) $(LDFLAGS)

$(TEST_TARGET): $(TEST_OBJ) $(LIB_TARGET)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -o $@ $(TEST_OBJ) $(LIB_TARGET) $(LDFLAGS)

$(OBJ_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

test: $(TEST_TARGET)
	./$(TEST_TARGET)

run-pt: $(APP_TARGET)
	./$(APP_TARGET) --headless --mode=pathtrace --width=320 --height=180 --frames=8 --save-ppm=$(BUILD_DIR)/pathtrace_preview.ppm

shaders:
	/home/noywrit/.venv/bin/python3 tools/gen_spirv.py

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPS)
