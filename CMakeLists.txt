cmake_minimum_required(VERSION 3.22)

project(ramanuj
    VERSION 0.1.0
    DESCRIPTION "Ramanuj C11 Real-Time Game Engine & Simulation Platform"
    LANGUAGES C
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RMJ_BUILD_SHARED "Build engine modules as shared libraries" OFF)
option(RMJ_BUILD_RENDERER "Build renderer module and shaders (requires Vulkan)" ON)
option(RMJ_SANITIZE_ASAN "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(RMJ_SANITIZE_TSAN "Enable ThreadSanitizer" OFF)
option(RMJ_WERROR "Treat compiler warnings as errors (internal targets only)" ON)

if(RMJ_SANITIZE_ASAN AND RMJ_SANITIZE_TSAN)
    message(FATAL_ERROR "RMJ_SANITIZE_ASAN and RMJ_SANITIZE_TSAN are mutually exclusive")
endif()

# Internal-only warnings, POSIX definitions, and sanitizer flags.
# Linked PRIVATE via $<BUILD_INTERFACE:...> so downstream consumers never inherit -Werror or sanitizers.
add_library(rmj_internal_flags INTERFACE)
target_compile_definitions(rmj_internal_flags INTERFACE _POSIX_C_SOURCE=200809L)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(rmj_internal_flags INTERFACE
        -Wall
        -Wextra
        -Wshadow
        -Wpedantic
        -Wstrict-prototypes
        -Wmissing-prototypes
        -Wcast-align
        -Wformat=2
    )
    if(RMJ_WERROR)
        target_compile_options(rmj_internal_flags INTERFACE -Werror)
    endif()
    if(RMJ_SANITIZE_ASAN)
        target_compile_options(rmj_internal_flags INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(rmj_internal_flags INTERFACE -fsanitize=address,undefined)
    elseif(RMJ_SANITIZE_TSAN)
        target_compile_options(rmj_internal_flags INTERFACE -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(rmj_internal_flags INTERFACE -fsanitize=thread)
    endif()
endif()

# Platform library (OS headers strictly isolated inside src/platform/<os>/)
find_package(Threads REQUIRED)
if(UNIX AND NOT APPLE)
    set(RMJ_PLATFORM_SRCS src/platform/linux/platform_linux.c)
else()
    message(FATAL_ERROR "Only Linux desktop platform is supported in baseline v0.1 (ADR-002)")
endif()

if(RMJ_BUILD_SHARED)
    set(RMJ_LIB_TYPE SHARED)
else()
    set(RMJ_LIB_TYPE STATIC)
endif()

set(RMJ_EXPORT_TARGETS "")

# Foundation module: rmj_core (depends on no engine subsystem)
add_library(rmj_core ${RMJ_LIB_TYPE}
    ${RMJ_PLATFORM_SRCS}
    src/core/alloc.c
    src/core/handle.c
    src/core/log.c
    src/core/math.c
)
add_library(ramanuj::core ALIAS rmj_core)
list(APPEND RMJ_EXPORT_TARGETS rmj_core)

target_include_directories(rmj_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(rmj_core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
        Threads::Threads
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_core PRIVATE m ${CMAKE_DL_LIBS})
endif()
set_target_properties(rmj_core PROPERTIES
    EXPORT_NAME core
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Services module: rmj_jobs (worker-pool DAG scheduler & phase event bus)
add_library(rmj_jobs ${RMJ_LIB_TYPE}
    src/jobs/jobs.c
    src/jobs/events.c
)
add_library(ramanuj::jobs ALIAS rmj_jobs)
list(APPEND RMJ_EXPORT_TARGETS rmj_jobs)

target_link_libraries(rmj_jobs
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
set_target_properties(rmj_jobs PROPERTIES
    EXPORT_NAME jobs
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Runtime model: rmj_ecs (sparse-set ECS & transform hierarchy)
add_library(rmj_ecs ${RMJ_LIB_TYPE}
    src/ecs/ecs.c
    src/ecs/transform.c
)
add_library(ramanuj::ecs ALIAS rmj_ecs)
list(APPEND RMJ_EXPORT_TARGETS rmj_ecs)

target_link_libraries(rmj_ecs
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
set_target_properties(rmj_ecs PROPERTIES
    EXPORT_NAME ecs
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Headless runtime lifecycle & fixed-step frame scheduler
add_library(rmj_runtime ${RMJ_LIB_TYPE}
    src/runtime/runtime.c
)
add_library(ramanuj::runtime ALIAS rmj_runtime)
list(APPEND RMJ_EXPORT_TARGETS rmj_runtime)

target_link_libraries(rmj_runtime
    PUBLIC
        ramanuj::core
        ramanuj::jobs
        ramanuj::ecs
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
set_target_properties(rmj_runtime PROPERTIES
    EXPORT_NAME runtime
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Serialization & Reflection services
add_library(rmj_serialize ${RMJ_LIB_TYPE}
    src/serialize/reflect.c
    src/serialize/reflect_serde.c
    src/serialize/codec.c
    src/serialize/project.c
)
add_library(ramanuj::serialize ALIAS rmj_serialize)
list(APPEND RMJ_EXPORT_TARGETS rmj_serialize)

target_link_libraries(rmj_serialize
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
set_target_properties(rmj_serialize PROPERTIES
    EXPORT_NAME serialize
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Asset Manager & glTF 2.0 Importer
find_package(PNG QUIET)
if(PNG_FOUND)
    set(RMJ_HAVE_LIBPNG ON)
else()
    set(RMJ_HAVE_LIBPNG OFF)
endif()

find_path(RMJ_ZSTD_INCLUDE_DIR zstd.h)
find_library(RMJ_ZSTD_LIB NAMES zstd)
if(RMJ_ZSTD_INCLUDE_DIR AND RMJ_ZSTD_LIB)
    set(RMJ_HAVE_ZSTD ON)
else()
    set(RMJ_HAVE_ZSTD OFF)
endif()

find_package(ZLIB QUIET)
if(ZLIB_FOUND)
    set(RMJ_HAVE_ZLIB ON)
else()
    set(RMJ_HAVE_ZLIB OFF)
endif()

add_library(rmj_assets ${RMJ_LIB_TYPE}
    src/assets/assets.c
    src/assets/gltf_import.c
    src/assets/texture_ktx2.c
    src/assets/asset_db.c
)
add_library(ramanuj::assets ALIAS rmj_assets)
list(APPEND RMJ_EXPORT_TARGETS rmj_assets)

target_link_libraries(rmj_assets
    PUBLIC
        ramanuj::core
        ramanuj::jobs
        ramanuj::serialize
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_assets PRIVATE m)
endif()
if(RMJ_HAVE_LIBPNG)
    target_compile_definitions(rmj_assets PRIVATE RMJ_HAVE_LIBPNG=1)
    target_link_libraries(rmj_assets PRIVATE PNG::PNG)
endif()
if(RMJ_HAVE_ZSTD)
    target_compile_definitions(rmj_assets PRIVATE RMJ_HAVE_ZSTD=1)
    target_include_directories(rmj_assets PRIVATE "${RMJ_ZSTD_INCLUDE_DIR}")
    target_link_libraries(rmj_assets PRIVATE "${RMJ_ZSTD_LIB}")
endif()
if(RMJ_HAVE_ZLIB)
    target_compile_definitions(rmj_assets PRIVATE RMJ_HAVE_ZLIB=1)
    target_link_libraries(rmj_assets PRIVATE ZLIB::ZLIB)
endif()
set_target_properties(rmj_assets PROPERTIES
    EXPORT_NAME assets
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# World Partition, Terrain Payloads, Sector Deltas & Streaming (T2.1 / B2, zero GPU/Qt/OS headers)
add_library(rmj_world ${RMJ_LIB_TYPE}
    src/world/world_partition.c
    src/world/terrain.c
    src/world/sector_delta.c
)
add_library(ramanuj::world ALIAS rmj_world)
list(APPEND RMJ_EXPORT_TARGETS rmj_world)

target_link_libraries(rmj_world
    PUBLIC
        ramanuj::core
        ramanuj::jobs
        ramanuj::serialize
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_world PRIVATE m)
endif()
set_target_properties(rmj_world PROPERTIES
    EXPORT_NAME world
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# World <-> Assets/Physics/ECS Bridge (B2, keeps rmj_world pure)
add_library(rmj_world_bridge ${RMJ_LIB_TYPE}
    src/world/world_bridge.c
)
add_library(ramanuj::world_bridge ALIAS rmj_world_bridge)
list(APPEND RMJ_EXPORT_TARGETS rmj_world_bridge)

target_link_libraries(rmj_world_bridge
    PUBLIC
        ramanuj::world
        ramanuj::assets
        ramanuj::ecs
        ramanuj::physics
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_world_bridge PRIVATE m)
endif()
set_target_properties(rmj_world_bridge PROPERTIES
    EXPORT_NAME world_bridge
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Animation Pipeline v1 (T2.3-A+, standalone pure C11, zero GPU/Qt/OS headers)
add_library(rmj_animation ${RMJ_LIB_TYPE}
    src/animation/skeleton.c
    src/animation/animation_pose.c
    src/animation/animation_clip.c
    src/animation/animation_sampling.c
    src/animation/animation_instance.c
    src/animation/animation_state.c
    src/animation/blend_space.c
    src/animation/animation_layers.c
    src/animation/animation_ik.c
    src/animation/animation_root_motion.c
    src/animation/animation_events.c
    src/animation/animation_graph.c
)
add_library(ramanuj::animation ALIAS rmj_animation)
list(APPEND RMJ_EXPORT_TARGETS rmj_animation)

target_link_libraries(rmj_animation
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_animation PRIVATE m)
endif()
set_target_properties(rmj_animation PROPERTIES
    EXPORT_NAME animation
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Physics Service & native deterministic C11 backend (ADR-005)
add_library(rmj_physics ${RMJ_LIB_TYPE}
    src/physics/bvh.c
    src/physics/narrowphase.c
    src/physics/physics.c
)
add_library(ramanuj::physics ALIAS rmj_physics)
list(APPEND RMJ_EXPORT_TARGETS rmj_physics)

target_link_libraries(rmj_physics
    PUBLIC
        ramanuj::core
        ramanuj::ecs
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_physics PRIVATE m)
endif()
set_target_properties(rmj_physics PROPERTIES
    EXPORT_NAME physics
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Animation <-> Physics Ragdoll Bridge (T2.3-I, keeps rmj_animation pure)
add_library(rmj_anim_physics ${RMJ_LIB_TYPE}
    src/anim_physics/ragdoll.c
)
add_library(ramanuj::anim_physics ALIAS rmj_anim_physics)
list(APPEND RMJ_EXPORT_TARGETS rmj_anim_physics)

target_link_libraries(rmj_anim_physics
    PUBLIC
        ramanuj::animation
        ramanuj::physics
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_anim_physics PRIVATE m)
endif()
set_target_properties(rmj_anim_physics PROPERTIES
    EXPORT_NAME anim_physics
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# AI, Navigation & Crowd Simulation LOD (T2.4, standalone pure C11, zero GPU/Qt/OS/ECS/physics headers)
add_library(rmj_ai ${RMJ_LIB_TYPE}
    src/ai/navmesh.c
    src/ai/ai_core.c
    src/ai/crowd.c
)
add_library(ramanuj::ai ALIAS rmj_ai)
list(APPEND RMJ_EXPORT_TARGETS rmj_ai)

target_link_libraries(rmj_ai
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_ai PRIVATE m)
endif()
set_target_properties(rmj_ai PROPERTIES
    EXPORT_NAME ai
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Autonomous NPC Runtime Bridge (keeps ramanuj::ai and ramanuj::animation strictly pure)
add_library(rmj_ai_runtime ${RMJ_LIB_TYPE}
    src/ai_runtime/ai_runtime.c
)
add_library(ramanuj::ai_runtime ALIAS rmj_ai_runtime)
list(APPEND RMJ_EXPORT_TARGETS rmj_ai_runtime)

target_link_libraries(rmj_ai_runtime
    PUBLIC
        ramanuj::ai
        ramanuj::animation
        ramanuj::jobs
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_ai_runtime PRIVATE m)
endif()
set_target_properties(rmj_ai_runtime PROPERTIES
    EXPORT_NAME ai_runtime
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# GPU-Ready Compute VFX System (T2.5, standalone pure C11, zero Vulkan/Qt/OS/ECS/physics headers)
add_library(rmj_vfx ${RMJ_LIB_TYPE}
    src/vfx/vfx.c
)
add_library(ramanuj::vfx ALIAS rmj_vfx)
list(APPEND RMJ_EXPORT_TARGETS rmj_vfx)

target_link_libraries(rmj_vfx
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_vfx PRIVATE m)
endif()
set_target_properties(rmj_vfx PROPERTIES
    EXPORT_NAME vfx
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Native Gameplay Module (.so) Hot-Reload Registry (T2.6, pure C11, zero OS/Qt/Vulkan headers)
add_library(rmj_module ${RMJ_LIB_TYPE}
    src/module/module_hotreload.c
)
add_library(ramanuj::module ALIAS rmj_module)
list(APPEND RMJ_EXPORT_TARGETS rmj_module)

target_link_libraries(rmj_module
    PUBLIC
        ramanuj::core
        ramanuj::runtime
        ramanuj::serialize
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
set_target_properties(rmj_module PROPERTIES
    EXPORT_NAME module
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Spatial Audio Engine, Codecs, HRTF, Device Output & Ring Buffer (T2.7 + B4)
add_library(rmj_audio ${RMJ_LIB_TYPE}
    src/audio/audio.c
    src/audio/audio_hrtf.c
    src/audio/audio_codec.c
    src/audio/audio_device.c
)
add_library(ramanuj::audio ALIAS rmj_audio)
list(APPEND RMJ_EXPORT_TARGETS rmj_audio)

target_link_libraries(rmj_audio
    PUBLIC
        ramanuj::core
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_audio PRIVATE m)
endif()
set_target_properties(rmj_audio PROPERTIES
    EXPORT_NAME audio
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Decoupled Audio <-> Physics Occlusion Bridge (B4; keeps ramanuj::audio physics-free)
add_library(rmj_audio_bridge ${RMJ_LIB_TYPE}
    src/audio/audio_bridge.c
)
add_library(ramanuj::audio_bridge ALIAS rmj_audio_bridge)
list(APPEND RMJ_EXPORT_TARGETS rmj_audio_bridge)

target_link_libraries(rmj_audio_bridge
    PUBLIC
        ramanuj::audio
        ramanuj::physics
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_audio_bridge PRIVATE m)
endif()
set_target_properties(rmj_audio_bridge PROPERTIES
    EXPORT_NAME audio_bridge
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Sequencer / Cutscene Timeline Runtime (T3.1, pure C11, zero Vulkan/Qt/OS/ECS/physics headers)
add_library(rmj_sequencer ${RMJ_LIB_TYPE}
    src/sequencer/sequencer.c
)
add_library(ramanuj::sequencer ALIAS rmj_sequencer)
list(APPEND RMJ_EXPORT_TARGETS rmj_sequencer)

target_link_libraries(rmj_sequencer
    PUBLIC
        ramanuj::core
        ramanuj::serialize
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_sequencer PRIVATE m)
endif()
set_target_properties(rmj_sequencer PROPERTIES
    EXPORT_NAME sequencer
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Sequencer Live Runtime Binder & Mutable Authoring Model (T3.1)
add_library(rmj_seq_binder ${RMJ_LIB_TYPE}
    src/sequencer/seq_binder.c
)
add_library(ramanuj::seq_binder ALIAS rmj_seq_binder)
list(APPEND RMJ_EXPORT_TARGETS rmj_seq_binder)

target_link_libraries(rmj_seq_binder
    PUBLIC
        ramanuj::sequencer
        ramanuj::ecs
        ramanuj::jobs
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_seq_binder PRIVATE m)
endif()
set_target_properties(rmj_seq_binder PROPERTIES
    EXPORT_NAME seq_binder
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Sequencer Live Runtime Bridge (T3.1/T3.2: connects Sequencer to anim/FACS/audio/VFX)
add_library(rmj_seq_runtime ${RMJ_LIB_TYPE}
    src/sequencer/seq_runtime.c
)
add_library(ramanuj::seq_runtime ALIAS rmj_seq_runtime)
list(APPEND RMJ_EXPORT_TARGETS rmj_seq_runtime)

target_link_libraries(rmj_seq_runtime
    PUBLIC
        ramanuj::seq_binder
        ramanuj::animation
        ramanuj::human
        ramanuj::audio
        ramanuj::vfx
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_seq_runtime PRIVATE m)
endif()
set_target_properties(rmj_seq_runtime PROPERTIES
    EXPORT_NAME seq_runtime
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Digital Human Pipeline (T3.2, pure C11, zero Vulkan/Qt/OS/ECS/physics headers)
add_library(rmj_human ${RMJ_LIB_TYPE}
    src/human/digital_human.c
    src/human/human_import.c
)
add_library(ramanuj::human ALIAS rmj_human)
list(APPEND RMJ_EXPORT_TARGETS rmj_human)

target_link_libraries(rmj_human
    PUBLIC
        ramanuj::core
        ramanuj::animation
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_human PRIVATE m)
endif()
set_target_properties(rmj_human PROPERTIES
    EXPORT_NAME human
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Optional Renderer module: rmj_render (Vulkan headers strictly isolated in src/render/vulkan/)
if(RMJ_BUILD_RENDERER)
    find_package(Vulkan REQUIRED)
    add_library(rmj_render ${RMJ_LIB_TYPE}
        src/render/snapshot.c
        src/render/render_graph.c
        src/render/vulkan/vk_alloc.c
        src/render/vulkan/vk_backend.c
        src/render/vulkan/vk_pipeline.c
        src/render/vulkan/vk_render_graph.c
        src/render/vulkan/vk_swapchain.c
        src/render/vulkan/vk_vfx.c
        src/render/vulkan/vk_human.c
    )
    add_library(ramanuj::render ALIAS rmj_render)
    list(APPEND RMJ_EXPORT_TARGETS rmj_render)

    target_link_libraries(rmj_render
        PUBLIC
            ramanuj::core
            ramanuj::ecs
            ramanuj::assets
            ramanuj::vfx
            ramanuj::human
        PRIVATE
            $<BUILD_INTERFACE:rmj_internal_flags>
            Vulkan::Vulkan
    )
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_render PRIVATE m)
    endif()
    set_target_properties(rmj_render PROPERTIES
        EXPORT_NAME render
        POSITION_INDEPENDENT_CODE ON
        C_VISIBILITY_PRESET hidden
    )

    # Optional SDL3 standalone runtime window/surface adapter (never linked into core/headless)
    find_package(SDL3 QUIET)
    if(SDL3_FOUND)
        add_library(rmj_platform_sdl3 ${RMJ_LIB_TYPE}
            src/platform/sdl3/sdl3_window.c
        )
        add_library(ramanuj::platform_sdl3 ALIAS rmj_platform_sdl3)
        list(APPEND RMJ_EXPORT_TARGETS rmj_platform_sdl3)
        target_link_libraries(rmj_platform_sdl3
            PUBLIC
                ramanuj::core
                ramanuj::render
            PRIVATE
                $<BUILD_INTERFACE:rmj_internal_flags>
                SDL3::SDL3
                Vulkan::Vulkan
        )
        set_target_properties(rmj_platform_sdl3 PROPERTIES
            EXPORT_NAME platform_sdl3
            POSITION_INDEPENDENT_CODE ON
            C_VISIBILITY_PRESET hidden
        )
        message(STATUS "SDL3 found: enabling optional rmj_platform_sdl3 adapter")
    else()
        message(STATUS "SDL3 not found: skipping optional rmj_platform_sdl3 adapter (install libsdl3-dev to enable)")
    endif()

    # Optional SPIR-V shader compilation & validation
    find_program(RMJ_GLSLANG glslangValidator)
    find_program(RMJ_SPIRV_VAL spirv-val)
    if(RMJ_GLSLANG)
        set(RMJ_SHADER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shaders")
        set(RMJ_SPV_DIR "${CMAKE_CURRENT_BINARY_DIR}/shaders")
        file(MAKE_DIRECTORY "${RMJ_SPV_DIR}")
        set(RMJ_SPV_OUTPUTS "")
        foreach(SH
            pbr.vert pbr.frag shadow.vert vfx_sim.comp vfx_draw.vert vfx_draw.frag
            morph_eval.comp skinned_pbr.vert skinned_shadow.vert
            skin_sss.frag eye_refract.frag
            hair_strand.vert hair_strand.tesc hair_strand.tese hair_marschner.frag)
            set(OUT_SPV "${RMJ_SPV_DIR}/${SH}.spv")
            if(RMJ_SPIRV_VAL)
                add_custom_command(
                    OUTPUT "${OUT_SPV}"
                    COMMAND "${RMJ_GLSLANG}" -V "${RMJ_SHADER_DIR}/${SH}" -o "${OUT_SPV}"
                    COMMAND "${RMJ_SPIRV_VAL}" "${OUT_SPV}"
                    DEPENDS "${RMJ_SHADER_DIR}/${SH}"
                    COMMENT "Compiling & validating SPIR-V shader ${SH}"
                )
            else()
                add_custom_command(
                    OUTPUT "${OUT_SPV}"
                    COMMAND "${RMJ_GLSLANG}" -V "${RMJ_SHADER_DIR}/${SH}" -o "${OUT_SPV}"
                    DEPENDS "${RMJ_SHADER_DIR}/${SH}"
                    COMMENT "Compiling SPIR-V shader ${SH}"
                )
            endif()
            list(APPEND RMJ_SPV_OUTPUTS "${OUT_SPV}")
        endforeach()
        add_custom_target(rmj_shaders ALL DEPENDS ${RMJ_SPV_OUTPUTS})
    endif()
endif()

# Command-driven Editor & Authoring library (pure C11, zero Qt/Vulkan headers)
add_library(rmj_editor ${RMJ_LIB_TYPE}
    src/editor/editor.c
)
add_library(ramanuj::editor ALIAS rmj_editor)
list(APPEND RMJ_EXPORT_TARGETS rmj_editor)

target_link_libraries(rmj_editor
    PUBLIC
        ramanuj::core
        ramanuj::runtime
        ramanuj::serialize
        ramanuj::assets
        ramanuj::physics
    PRIVATE
        $<BUILD_INTERFACE:rmj_internal_flags>
)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_editor PRIVATE m)
endif()
set_target_properties(rmj_editor PROPERTIES
    EXPORT_NAME editor
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
)

# Dedicated headless simulation server (zero Qt/Vulkan)
add_executable(rmj_headless_server tools/rmj_headless_server.c)
target_link_libraries(rmj_headless_server PRIVATE ramanuj::editor rmj_internal_flags)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_headless_server PRIVATE m)
endif()

# Reproducible T2.3 animation CPU benchmark (zero Qt/Vulkan)
add_executable(rmj_anim_bench tools/rmj_anim_bench.c)
target_link_libraries(rmj_anim_bench PRIVATE ramanuj::animation ramanuj::jobs rmj_internal_flags)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_anim_bench PRIVATE m)
endif()

# Reproducible T2.4 AI/NavMesh/Crowd multi-threaded CPU benchmark (zero Qt/Vulkan)
add_executable(rmj_ai_bench tools/rmj_ai_bench.c)
target_link_libraries(rmj_ai_bench PRIVATE ramanuj::ai ramanuj::jobs rmj_internal_flags)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_ai_bench PRIVATE m)
endif()

# Reproducible B3/B3+ Physics 1k/4k/10k & multi-island CPU benchmark (zero Qt/Vulkan)
add_executable(rmj_physics_bench tools/rmj_physics_bench.c)
target_link_libraries(rmj_physics_bench PRIVATE ramanuj::physics ramanuj::jobs rmj_internal_flags)
if(UNIX AND NOT APPLE)
    target_link_libraries(rmj_physics_bench PRIVATE m)
endif()

# Optional thin Qt6 Editor shell (ADR-006; zero OpenGL/Vulkan, zero private headers)
option(RMJ_BUILD_EDITOR "Build Qt6 Editor shell (requires Qt6 Widgets)" ON)
if(RMJ_BUILD_EDITOR)
    enable_language(CXX)
    find_package(Qt6 COMPONENTS Widgets QUIET)
    if(Qt6_FOUND)
        add_executable(rmj_editor_app
            editor/main.cpp
            editor/MainWindow.hpp
            editor/MainWindow.cpp
            editor/FacialRigPanel.hpp
            editor/FacialRigPanel.cpp
            editor/SequencerPanel.hpp
            editor/SequencerPanel.cpp
            editor/ViewportWidget.hpp
            editor/ViewportWidget.cpp
        )
        set_target_properties(rmj_editor_app PROPERTIES
            AUTOMOC ON
            CXX_STANDARD 17
            CXX_STANDARD_REQUIRED ON
            CXX_EXTENSIONS OFF
        )
        target_link_libraries(rmj_editor_app PRIVATE ramanuj::editor ramanuj::seq_binder ramanuj::human Qt6::Widgets)
        if(RMJ_BUILD_RENDERER)
            target_link_libraries(rmj_editor_app PRIVATE ramanuj::render)
            target_compile_definitions(rmj_editor_app PRIVATE RMJ_EDITOR_HAS_VULKAN=1)
            if(RMJ_GLSLANG)
                target_compile_definitions(rmj_editor_app PRIVATE RMJ_SHADER_SPV_DIR="${RMJ_SPV_DIR}")
                add_dependencies(rmj_editor_app rmj_shaders)
            endif()
        endif()
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(rmj_editor_app PRIVATE -Wall -Wextra -Wshadow)
            if(RMJ_WERROR)
                target_compile_options(rmj_editor_app PRIVATE -Werror)
            endif()
            if(RMJ_SANITIZE_ASAN)
                target_compile_options(rmj_editor_app PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
                target_link_options(rmj_editor_app PRIVATE -fsanitize=address,undefined)
            elseif(RMJ_SANITIZE_TSAN)
                target_compile_options(rmj_editor_app PRIVATE -fsanitize=thread -fno-omit-frame-pointer)
                target_link_options(rmj_editor_app PRIVATE -fsanitize=thread)
            endif()
        endif()
    else()
        message(STATUS "Qt6 Widgets not found; skipping rmj_editor_app")
    endif()
endif()

# Install & CMake Package Config export (enables external C11 consumer find_package(Ramanuj))
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS ${RMJ_EXPORT_TARGETS}
    EXPORT RamanujTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/"
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
if(RMJ_BUILD_RENDERER AND RMJ_GLSLANG)
    install(FILES ${RMJ_SPV_OUTPUTS}
        DESTINATION "${CMAKE_INSTALL_DATADIR}/ramanuj/shaders"
    )
endif()
install(EXPORT RamanujTargets
    FILE RamanujTargets.cmake
    NAMESPACE ramanuj::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Ramanuj
)
configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/RamanujConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/RamanujConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Ramanuj
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/RamanujConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/RamanujConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/RamanujConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Ramanuj
)

include(CTest)
if(BUILD_TESTING)
    add_executable(rmj_test_core tests/test_core.c)
    target_link_libraries(rmj_test_core PRIVATE ramanuj::core rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_core PRIVATE m)
    endif()
    add_test(NAME core.unit COMMAND rmj_test_core)

    add_executable(rmj_test_math tests/test_math.c)
    target_link_libraries(rmj_test_math PRIVATE ramanuj::core rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_math PRIVATE m)
    endif()
    add_test(NAME math.unit COMMAND rmj_test_math)

    add_executable(rmj_test_jobs tests/test_jobs.c)
    target_link_libraries(rmj_test_jobs PRIVATE ramanuj::jobs rmj_internal_flags)
    add_test(NAME jobs.unit COMMAND rmj_test_jobs)

    add_executable(rmj_test_ecs tests/test_ecs.c)
    target_link_libraries(rmj_test_ecs PRIVATE ramanuj::ecs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_ecs PRIVATE m)
    endif()
    add_test(NAME ecs.unit COMMAND rmj_test_ecs)

    add_executable(rmj_test_runtime tests/test_runtime.c)
    target_link_libraries(rmj_test_runtime PRIVATE ramanuj::runtime rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_runtime PRIVATE m)
    endif()
    add_test(NAME runtime.unit COMMAND rmj_test_runtime)

    add_executable(rmj_test_serialize_assets tests/test_serialize_assets.c)
    target_link_libraries(rmj_test_serialize_assets PRIVATE ramanuj::assets rmj_internal_flags)
    if(RMJ_HAVE_LIBPNG)
        target_compile_definitions(rmj_test_serialize_assets PRIVATE RMJ_HAVE_LIBPNG=1)
    endif()
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_serialize_assets PRIVATE m)
    endif()
    add_test(NAME serialize_assets.unit COMMAND rmj_test_serialize_assets)

    add_executable(rmj_test_asset_pipeline_b1 tests/test_asset_pipeline_b1.c)
    target_link_libraries(rmj_test_asset_pipeline_b1 PRIVATE ramanuj::assets ramanuj::jobs rmj_internal_flags)
    if(RMJ_HAVE_ZSTD)
        target_compile_definitions(rmj_test_asset_pipeline_b1 PRIVATE RMJ_HAVE_ZSTD=1)
    endif()
    if(RMJ_HAVE_ZLIB)
        target_compile_definitions(rmj_test_asset_pipeline_b1 PRIVATE RMJ_HAVE_ZLIB=1)
    endif()
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_asset_pipeline_b1 PRIVATE m)
    endif()
    add_test(NAME asset_pipeline_b1.unit COMMAND rmj_test_asset_pipeline_b1)

    add_executable(rmj_test_world_partition tests/test_world_partition.c)
    target_link_libraries(rmj_test_world_partition PRIVATE ramanuj::world rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_world_partition PRIVATE m)
    endif()
    add_test(NAME world.unit COMMAND rmj_test_world_partition)

    add_executable(rmj_test_world_b2 tests/test_world_b2.c)
    target_link_libraries(rmj_test_world_b2 PRIVATE ramanuj::world_bridge rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_world_b2 PRIVATE m)
    endif()
    add_test(NAME world_b2.unit COMMAND rmj_test_world_b2)

    add_executable(rmj_test_skeleton tests/test_skeleton.c)
    target_link_libraries(rmj_test_skeleton PRIVATE ramanuj::animation ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_skeleton PRIVATE m)
    endif()
    add_test(NAME animation_skeleton.unit COMMAND rmj_test_skeleton)

    add_executable(rmj_test_animation tests/test_animation.c)
    target_link_libraries(rmj_test_animation PRIVATE ramanuj::animation ramanuj::assets ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation PRIVATE m)
    endif()
    add_test(NAME animation.unit COMMAND rmj_test_animation)

    add_executable(rmj_test_animation_state tests/test_animation_state.c)
    target_link_libraries(rmj_test_animation_state PRIVATE ramanuj::animation ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation_state PRIVATE m)
    endif()
    add_test(NAME animation_state.unit COMMAND rmj_test_animation_state)

    add_executable(rmj_test_blend_space tests/test_blend_space.c)
    target_link_libraries(rmj_test_blend_space PRIVATE ramanuj::animation ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_blend_space PRIVATE m)
    endif()
    add_test(NAME animation_blend_space.unit COMMAND rmj_test_blend_space)

    add_executable(rmj_test_animation_layers tests/test_animation_layers.c)
    target_link_libraries(rmj_test_animation_layers PRIVATE ramanuj::animation rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation_layers PRIVATE m)
    endif()
    add_test(NAME animation_layers.unit COMMAND rmj_test_animation_layers)

    add_executable(rmj_test_animation_ik tests/test_animation_ik.c)
    target_link_libraries(rmj_test_animation_ik PRIVATE ramanuj::animation rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation_ik PRIVATE m)
    endif()
    add_test(NAME animation_ik.unit COMMAND rmj_test_animation_ik)

    add_executable(rmj_test_animation_root_motion tests/test_animation_root_motion.c)
    target_link_libraries(rmj_test_animation_root_motion PRIVATE ramanuj::animation rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation_root_motion PRIVATE m)
    endif()
    add_test(NAME animation_root_motion.unit COMMAND rmj_test_animation_root_motion)

    add_executable(rmj_test_animation_ragdoll tests/test_animation_ragdoll.c)
    target_link_libraries(rmj_test_animation_ragdoll PRIVATE ramanuj::anim_physics rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation_ragdoll PRIVATE m)
    endif()
    add_test(NAME animation_ragdoll.unit COMMAND rmj_test_animation_ragdoll)

    add_executable(rmj_test_animation_exit_demo tests/test_animation_exit_demo.c)
    target_link_libraries(rmj_test_animation_exit_demo PRIVATE
        ramanuj::anim_physics ramanuj::assets ramanuj::serialize ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_animation_exit_demo PRIVATE m)
    endif()
    add_test(NAME animation_exit_demo.unit COMMAND rmj_test_animation_exit_demo)

    add_executable(rmj_test_ai tests/test_ai.c)
    target_link_libraries(rmj_test_ai PRIVATE ramanuj::ai ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_ai PRIVATE m)
    endif()
    add_test(NAME ai.unit COMMAND rmj_test_ai)

    add_executable(rmj_test_ai_runtime tests/test_ai_runtime.c)
    target_link_libraries(rmj_test_ai_runtime PRIVATE ramanuj::ai_runtime rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_ai_runtime PRIVATE m)
    endif()
    add_test(NAME ai_runtime.unit COMMAND rmj_test_ai_runtime)

    add_executable(rmj_test_physics tests/test_physics.c)
    target_link_libraries(rmj_test_physics PRIVATE ramanuj::physics ramanuj::runtime rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_physics PRIVATE m)
    endif()
    add_test(NAME physics.unit COMMAND rmj_test_physics)

    add_executable(rmj_test_physics_b3 tests/test_physics_b3.c)
    target_link_libraries(rmj_test_physics_b3 PRIVATE ramanuj::physics ramanuj::jobs rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_physics_b3 PRIVATE m)
    endif()
    add_test(NAME physics_b3.unit COMMAND rmj_test_physics_b3)

    add_executable(rmj_test_reflect tests/test_reflect.c)
    target_link_libraries(rmj_test_reflect PRIVATE ramanuj::serialize rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_reflect PRIVATE m)
    endif()
    add_test(NAME reflect.unit COMMAND rmj_test_reflect)

    add_executable(rmj_test_editor_exit_proof tests/test_editor_exit_proof.c)
    target_link_libraries(rmj_test_editor_exit_proof PRIVATE ramanuj::editor rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_editor_exit_proof PRIVATE m)
    endif()
    add_test(NAME editor.exit_proof COMMAND rmj_test_editor_exit_proof)

    add_executable(rmj_test_vfx tests/test_vfx.c)
    target_link_libraries(rmj_test_vfx PRIVATE ramanuj::vfx rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_vfx PRIVATE m)
    endif()
    add_test(NAME vfx.unit COMMAND rmj_test_vfx)

    add_library(rmj_test_mod_v1 MODULE tests/fixtures/gameplay_mod_v1.c)
    target_include_directories(rmj_test_mod_v1 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_link_libraries(rmj_test_mod_v1 PRIVATE rmj_internal_flags)
    set_target_properties(rmj_test_mod_v1 PROPERTIES C_VISIBILITY_PRESET hidden)

    add_library(rmj_test_mod_v2 MODULE tests/fixtures/gameplay_mod_v2.c)
    target_include_directories(rmj_test_mod_v2 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_link_libraries(rmj_test_mod_v2 PRIVATE rmj_internal_flags)
    set_target_properties(rmj_test_mod_v2 PROPERTIES C_VISIBILITY_PRESET hidden)

    add_library(rmj_test_mod_bad_abi MODULE tests/fixtures/gameplay_mod_bad.c)
    target_include_directories(rmj_test_mod_bad_abi PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_compile_definitions(rmj_test_mod_bad_abi PRIVATE RMJ_MOD_BAD_ABI=1)
    target_link_libraries(rmj_test_mod_bad_abi PRIVATE rmj_internal_flags)
    set_target_properties(rmj_test_mod_bad_abi PROPERTIES C_VISIBILITY_PRESET hidden)

    add_library(rmj_test_mod_bad_restore MODULE tests/fixtures/gameplay_mod_bad.c)
    target_include_directories(rmj_test_mod_bad_restore PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_link_libraries(rmj_test_mod_bad_restore PRIVATE rmj_internal_flags)
    set_target_properties(rmj_test_mod_bad_restore PROPERTIES C_VISIBILITY_PRESET hidden)

    add_executable(rmj_test_module_hotreload tests/test_module_hotreload.c)
    target_link_libraries(rmj_test_module_hotreload PRIVATE ramanuj::module rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_module_hotreload PRIVATE m)
    endif()
    add_dependencies(rmj_test_module_hotreload rmj_test_mod_v1 rmj_test_mod_v2 rmj_test_mod_bad_abi rmj_test_mod_bad_restore)
    target_compile_definitions(rmj_test_module_hotreload PRIVATE
        RMJ_MOD_V1_PATH="$<TARGET_FILE:rmj_test_mod_v1>"
        RMJ_MOD_V2_PATH="$<TARGET_FILE:rmj_test_mod_v2>"
        RMJ_MOD_BAD_ABI_PATH="$<TARGET_FILE:rmj_test_mod_bad_abi>"
        RMJ_MOD_BAD_RESTORE_PATH="$<TARGET_FILE:rmj_test_mod_bad_restore>"
        RMJ_MOD_STAGING_DIR="${CMAKE_CURRENT_BINARY_DIR}/mod_staging"
    )
    add_test(NAME module_hotreload.unit COMMAND rmj_test_module_hotreload)

    add_executable(rmj_test_audio tests/test_audio.c)
    target_link_libraries(rmj_test_audio PRIVATE ramanuj::audio rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_audio PRIVATE m)
    endif()
    add_test(NAME audio.unit COMMAND rmj_test_audio)

    add_executable(rmj_test_audio_b4 tests/test_audio_b4.c)
    target_link_libraries(rmj_test_audio_b4 PRIVATE ramanuj::audio_bridge rmj_internal_flags)
    target_compile_definitions(rmj_test_audio_b4 PRIVATE
        RMJ_AUDIO_FIXTURES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures"
    )
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_audio_b4 PRIVATE m)
    endif()
    add_test(NAME audio_b4.unit COMMAND rmj_test_audio_b4)

    add_executable(rmj_test_sequencer tests/test_sequencer.c)
    target_link_libraries(rmj_test_sequencer PRIVATE ramanuj::sequencer rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_sequencer PRIVATE m)
    endif()
    add_test(NAME sequencer.unit COMMAND rmj_test_sequencer)

    add_executable(rmj_test_seq_binder tests/test_seq_binder.c)
    target_link_libraries(rmj_test_seq_binder PRIVATE ramanuj::seq_binder rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_seq_binder PRIVATE m)
    endif()
    add_test(NAME seq_binder.unit COMMAND rmj_test_seq_binder)

    add_executable(rmj_test_seq_runtime tests/test_seq_runtime.c)
    target_link_libraries(rmj_test_seq_runtime PRIVATE ramanuj::seq_runtime rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_seq_runtime PRIVATE m)
    endif()
    add_test(NAME seq_runtime.unit COMMAND rmj_test_seq_runtime)

    add_executable(rmj_test_digital_human tests/test_digital_human.c)
    target_link_libraries(rmj_test_digital_human PRIVATE ramanuj::human rmj_internal_flags)
    if(UNIX AND NOT APPLE)
        target_link_libraries(rmj_test_digital_human PRIVATE m)
    endif()
    add_test(NAME digital_human.unit COMMAND rmj_test_digital_human)

    if(RMJ_BUILD_RENDERER)
        add_executable(rmj_test_render tests/test_render.c)
        target_link_libraries(rmj_test_render PRIVATE ramanuj::render rmj_internal_flags)
        if(UNIX AND NOT APPLE)
            target_link_libraries(rmj_test_render PRIVATE m)
        endif()
        add_test(NAME render.unit COMMAND rmj_test_render)
        if(RMJ_GLSLANG)
            target_compile_definitions(rmj_test_render PRIVATE RMJ_SHADER_SPV_DIR="${RMJ_SPV_DIR}")
            add_dependencies(rmj_test_render rmj_shaders)
        endif()
        if(RMJ_SANITIZE_ASAN)
            set_tests_properties(render.unit PROPERTIES
                ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1;LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tests/lsan_vk.supp"
            )
        else()
            set_tests_properties(render.unit PROPERTIES
                ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1"
            )
        endif()

        add_executable(rmj_test_render_alloc tests/test_render_alloc.c)
        target_link_libraries(rmj_test_render_alloc PRIVATE ramanuj::render Vulkan::Vulkan rmj_internal_flags)
        if(UNIX AND NOT APPLE)
            target_link_libraries(rmj_test_render_alloc PRIVATE m)
        endif()
        add_test(NAME render_alloc.unit COMMAND rmj_test_render_alloc)
        if(RMJ_SANITIZE_ASAN)
            set_tests_properties(render_alloc.unit PROPERTIES
                ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1;LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tests/lsan_vk.supp"
            )
        else()
            set_tests_properties(render_alloc.unit PROPERTIES
                ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1"
            )
        endif()

        if(RMJ_GLSLANG)
            add_executable(rmj_test_vfx_gpu tests/test_vfx_gpu.c)
            target_link_libraries(rmj_test_vfx_gpu PRIVATE ramanuj::render rmj_internal_flags)
            if(UNIX AND NOT APPLE)
                target_link_libraries(rmj_test_vfx_gpu PRIVATE m)
            endif()
            target_compile_definitions(rmj_test_vfx_gpu PRIVATE RMJ_SHADER_SPV_DIR="${RMJ_SPV_DIR}")
            add_dependencies(rmj_test_vfx_gpu rmj_shaders)
            add_test(NAME vfx_gpu.unit COMMAND rmj_test_vfx_gpu)
            if(RMJ_SANITIZE_ASAN)
                set_tests_properties(vfx_gpu.unit PROPERTIES
                    ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1;LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tests/lsan_vk.supp"
                )
            else()
                set_tests_properties(vfx_gpu.unit PROPERTIES
                    ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1"
                )
            endif()

            add_executable(rmj_test_cutscene_render tests/test_cutscene_render.c)
            target_link_libraries(rmj_test_cutscene_render PRIVATE ramanuj::render ramanuj::seq_runtime rmj_internal_flags)
            if(UNIX AND NOT APPLE)
                target_link_libraries(rmj_test_cutscene_render PRIVATE m)
            endif()
            target_compile_definitions(rmj_test_cutscene_render PRIVATE RMJ_SHADER_SPV_DIR="${RMJ_SPV_DIR}")
            add_dependencies(rmj_test_cutscene_render rmj_shaders)
            add_test(NAME cutscene_render.unit COMMAND rmj_test_cutscene_render)
            if(RMJ_SANITIZE_ASAN)
                set_tests_properties(cutscene_render.unit PROPERTIES
                    ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1;LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tests/lsan_vk.supp"
                )
            else()
                set_tests_properties(cutscene_render.unit PROPERTIES
                    ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1"
                )
            endif()

            add_executable(rmj_test_digital_human_integration tests/test_digital_human_integration.c)
            target_link_libraries(rmj_test_digital_human_integration PRIVATE
                ramanuj::render ramanuj::seq_runtime ramanuj::assets rmj_internal_flags)
            if(UNIX AND NOT APPLE)
                target_link_libraries(rmj_test_digital_human_integration PRIVATE m)
            endif()
            target_compile_definitions(rmj_test_digital_human_integration PRIVATE RMJ_SHADER_SPV_DIR="${RMJ_SPV_DIR}")
            add_dependencies(rmj_test_digital_human_integration rmj_shaders)
            add_test(NAME digital_human_integration.unit COMMAND rmj_test_digital_human_integration)
            if(RMJ_SANITIZE_ASAN)
                set_tests_properties(digital_human_integration.unit PROPERTIES
                    ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1;LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tests/lsan_vk.supp"
                )
            else()
                set_tests_properties(digital_human_integration.unit PROPERTIES
                    ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1"
                )
            endif()

            if(SDL3_FOUND)
                add_executable(rmj_test_sdl3_swapchain tests/test_sdl3_swapchain.c)
                target_link_libraries(rmj_test_sdl3_swapchain PRIVATE ramanuj::platform_sdl3 rmj_internal_flags)
                if(UNIX AND NOT APPLE)
                    target_link_libraries(rmj_test_sdl3_swapchain PRIVATE m)
                endif()
                target_compile_definitions(rmj_test_sdl3_swapchain PRIVATE RMJ_SHADER_SPV_DIR="${RMJ_SPV_DIR}")
                add_dependencies(rmj_test_sdl3_swapchain rmj_shaders)
                add_test(NAME sdl3_swapchain.unit COMMAND rmj_test_sdl3_swapchain)
                if(RMJ_SANITIZE_ASAN)
                    # On Wayland, libSDL3 loads libdecor-gtk -> GTK3/fontconfig/pango globals that
                    # trigger LSan noise; use X11 under sanitizers when DISPLAY is available.
                    set_tests_properties(sdl3_swapchain.unit PROPERTIES
                        ENVIRONMENT "SDL_VIDEO_DRIVER=x11;VK_LAYER_VALIDATE_SYNC=1;LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tests/lsan_vk.supp"
                    )
                elseif(RMJ_SANITIZE_TSAN)
                    # On Wayland, libdecor-gtk spawns uninstrumented gdbus/PulseAudio threads that
                    # trip TSan; X11 exercises SDL3 + Vulkan swapchain cleanly with zero races.
                    set_tests_properties(sdl3_swapchain.unit PROPERTIES
                        ENVIRONMENT "SDL_VIDEO_DRIVER=x11;VK_LAYER_VALIDATE_SYNC=1"
                    )
                else()
                    set_tests_properties(sdl3_swapchain.unit PROPERTIES
                        ENVIRONMENT "VK_LAYER_VALIDATE_SYNC=1"
                    )
                endif()
            endif()
        endif()
    endif()
endif()
