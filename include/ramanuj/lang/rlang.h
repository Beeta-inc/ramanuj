#ifndef RAMANUJ_LANG_RLANG_H
#define RAMANUJ_LANG_RLANG_H

#include "../core/types.h"
#include "../core/math_ext.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum rmj_lang_type {
    RMJ_LANG_VOID = 0,
    RMJ_LANG_F32,
    RMJ_LANG_I32,
    RMJ_LANG_BOOL,
    RMJ_LANG_VEC2,
    RMJ_LANG_VEC3,
    RMJ_LANG_VEC4,
    RMJ_LANG_DUAL3
} rmj_lang_type;

typedef struct rmj_lang_param_desc {
    char name[64];
    char group[64];
    rmj_lang_type type;
    f32 default_val[4];
    i32 default_i32;
    f32 min_val;
    f32 max_val;
    u32 slot;
} rmj_lang_param_desc;

typedef struct rmj_lang_diag {
    u32 line;
    u32 col;
    bool is_error;
    char message[256];
} rmj_lang_diag;

typedef struct rmj_lang_val {
    rmj_lang_type type;
    f32 f[4];
    i32 i[4];
} rmj_lang_val;

typedef struct rmj_lang_program rmj_lang_program;

/* Compile .rmjlang source -> reflected params, typed AST, and C11 Register VM bytecode */
rmj_lang_program* rmj_lang_compile(
    const char* src,
    const char* name,
    rmj_lang_diag* out_diags,
    u32 max_diags,
    u32* out_diag_count
);
void rmj_lang_program_destroy(rmj_lang_program* prog);

const char* rmj_lang_type_name(rmj_lang_type t);

/* Parameter & Kernel Reflection */
u32                        rmj_lang_program_param_count(const rmj_lang_program* prog);
const rmj_lang_param_desc* rmj_lang_program_get_param(const rmj_lang_program* prog, u32 idx);

u32           rmj_lang_program_kernel_count(const rmj_lang_program* prog);
const char*   rmj_lang_program_kernel_name(const rmj_lang_program* prog, u32 idx);
bool          rmj_lang_program_kernel_is_gpu(const rmj_lang_program* prog, u32 idx);
rmj_lang_type rmj_lang_program_kernel_ret_type(const rmj_lang_program* prog, u32 idx);
u32           rmj_lang_program_kernel_arg_count(const rmj_lang_program* prog, u32 idx);
rmj_lang_type rmj_lang_program_kernel_arg_type(const rmj_lang_program* prog, u32 idx, u32 arg_idx);

/* Register Bytecode VM Execution */
bool rmj_lang_vm_eval_kernel(
    const rmj_lang_program* prog,
    const char* kernel_name,
    const rmj_lang_val* args,
    u32 arg_count,
    const rmj_lang_val* param_overrides,
    rmj_lang_val* out_ret
);

/* Inspection & GPU Codegen */
bool rmj_lang_program_disasm(const rmj_lang_program* prog, char* out_buf, size_t buf_cap);
bool rmj_lang_emit_glsl430(
    const rmj_lang_program* prog,
    const char* kernel_name,
    char* out_buf,
    size_t buf_cap
);

/* Value Constructors */
static inline rmj_lang_val rmj_lang_f32(f32 v) {
    rmj_lang_val r = {RMJ_LANG_F32, {v, 0, 0, 0}, {0, 0, 0, 0}};
    return r;
}

static inline rmj_lang_val rmj_lang_i32(i32 v) {
    rmj_lang_val r = {RMJ_LANG_I32, {(f32)v, 0, 0, 0}, {v, 0, 0, 0}};
    return r;
}

static inline rmj_lang_val rmj_lang_vec2(f32 x, f32 y) {
    rmj_lang_val r = {RMJ_LANG_VEC2, {x, y, 0, 0}, {0, 0, 0, 0}};
    return r;
}

static inline rmj_lang_val rmj_lang_vec3(f32 x, f32 y, f32 z) {
    rmj_lang_val r = {RMJ_LANG_VEC3, {x, y, z, 0}, {0, 0, 0, 0}};
    return r;
}

static inline rmj_lang_val rmj_lang_vec4(f32 x, f32 y, f32 z, f32 w) {
    rmj_lang_val r = {RMJ_LANG_VEC4, {x, y, z, w}, {0, 0, 0, 0}};
    return r;
}

#ifdef __cplusplus
}
#endif

#endif /* RAMANUJ_LANG_RLANG_H */
