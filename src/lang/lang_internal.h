#ifndef RAMANUJ_LANG_INTERNAL_H
#define RAMANUJ_LANG_INTERNAL_H

#include "ramanuj/lang/rlang.h"
#include "ramanuj/core/arena.h"
#include "ramanuj/core/alloc.h"

#define RMJ_LANG_MAX_PARAMS  64U
#define RMJ_LANG_MAX_FUNCS   64U
#define RMJ_LANG_MAX_ARGS    8U
#define RMJ_LANG_MAX_LOCALS  128U
#define RMJ_LANG_MAX_REGS    256U

typedef enum rmj_tok_kind {
    TOK_EOF = 0,
    TOK_ERR,
    TOK_IDENT,
    TOK_INT,
    TOK_FLOAT,
    TOK_STRING,
    /* Keywords */
    TOK_KW_LET,
    TOK_KW_FN,
    TOK_KW_KERNEL,
    TOK_KW_IF,
    TOK_KW_ELSE,
    TOK_KW_WHILE,
    TOK_KW_FOR,
    TOK_KW_RETURN,
    TOK_KW_BREAK,
    TOK_KW_CONTINUE,
    TOK_KW_TRUE,
    TOK_KW_FALSE,
    /* Type keywords */
    TOK_KW_VOID,
    TOK_KW_F32,
    TOK_KW_I32,
    TOK_KW_BOOL,
    TOK_KW_VEC2,
    TOK_KW_VEC3,
    TOK_KW_VEC4,
    TOK_KW_DUAL3,
    /* Punctuation & Operators */
    TOK_AT,         /* @ */
    TOK_LPAREN,
    TOK_RPAREN,
    TOK_LBRACE,
    TOK_RBRACE,
    TOK_COMMA,
    TOK_COLON,
    TOK_SEMI,
    TOK_DOT,
    TOK_ARROW,      /* -> */
    TOK_PLUS,
    TOK_MINUS,
    TOK_STAR,
    TOK_SLASH,
    TOK_PERCENT,
    TOK_BANG,
    TOK_ASSIGN,     /* = */
    TOK_PLUS_EQ,
    TOK_MINUS_EQ,
    TOK_STAR_EQ,
    TOK_SLASH_EQ,
    TOK_EQ,         /* == */
    TOK_NEQ,        /* != */
    TOK_LT,
    TOK_LE,
    TOK_GT,
    TOK_GE,
    TOK_AND_AND,    /* && */
    TOK_OR_OR       /* || */
} rmj_tok_kind;

typedef struct rmj_token {
    rmj_tok_kind kind;
    const char* text;
    u32 len;
    u32 line;
    u32 col;
    i32 int_val;
    f32 float_val;
} rmj_token;

typedef enum rmj_builtin_id {
    BI_NONE = 0,
    BI_SIN, BI_COS, BI_TAN, BI_SQRT, BI_ABS, BI_FLOOR, BI_FRACT, BI_EXP,
    BI_MIN, BI_MAX, BI_CLAMP, BI_POW, BI_MIX, BI_SMOOTHSTEP, BI_STEP,
    BI_DOT, BI_CROSS, BI_LENGTH, BI_NORMALIZE,
    BI_FBM2, BI_RIDGE_FBM2, BI_FBM3,
    BI_DUAL_X, BI_DUAL_Y, BI_DUAL_Z,
    BI_SIN_D, BI_COS_D, BI_SQRT_D, BI_ABS_D, BI_POW_D,
    BI_MIN_D, BI_MAX_D, BI_CLAMP_D, BI_MIX_D, BI_SMOOTHSTEP_D,
    BI_FBM2_D, BI_RIDGE_FBM2_D,
    BI_SDF_SPHERE_D, BI_SDF_BOX_D, BI_SDF_SMOOTH_UNION_D,
    BI_VEC2, BI_VEC3, BI_VEC4, BI_DUAL3,
    BI_TO_F32, BI_TO_I32
} rmj_builtin_id;

typedef enum rmj_ast_kind {
    AST_LITERAL = 0,
    AST_VAR_REF,
    AST_PARAM_REF,
    AST_UNARY,
    AST_BINARY,
    AST_FIELD,
    AST_CALL,
    AST_BLOCK,
    AST_LET,
    AST_ASSIGN,
    AST_IF,
    AST_WHILE,
    AST_FOR,
    AST_RETURN,
    AST_BREAK,
    AST_CONTINUE,
    AST_EXPR_STMT
} rmj_ast_kind;

typedef struct rmj_ast_node rmj_ast_node;

struct rmj_ast_node {
    rmj_ast_kind kind;
    rmj_lang_type val_type;
    u32 line;
    u32 col;
    union {
        struct { f32 f[4]; i32 i[4]; } lit;
        struct { char name[64]; u32 slot; } var;
        struct { rmj_tok_kind op; rmj_ast_node* rhs; } unary;
        struct { rmj_tok_kind op; rmj_ast_node* lhs; rmj_ast_node* rhs; } binary;
        struct { rmj_ast_node* base; char field[16]; i32 comp_idx; } field;
        struct {
            char callee[64];
            rmj_builtin_id builtin;
            i32 user_fn_idx;
            rmj_ast_node** args;
            u32 arg_count;
        } call;
        struct { rmj_ast_node** stmts; u32 stmt_count; } block;
        struct {
            char name[64];
            rmj_lang_type decl_type;
            u32 local_slot;
            rmj_ast_node* init;
        } let_stmt;
        struct {
            char name[64];
            rmj_tok_kind op;
            u32 local_slot;
            rmj_ast_node* rhs;
        } assign;
        struct { rmj_ast_node* cond; rmj_ast_node* then_b; rmj_ast_node* else_b; } if_stmt;
        struct { rmj_ast_node* cond; rmj_ast_node* body; } while_stmt;
        struct {
            rmj_ast_node* init;
            rmj_ast_node* cond;
            rmj_ast_node* step;
            rmj_ast_node* body;
        } for_stmt;
        struct { rmj_ast_node* expr; } ret_stmt;
    } u;
};

typedef struct rmj_lang_fn {
    char name[64];
    bool is_kernel;
    bool is_gpu_pure;
    rmj_lang_type ret_type;
    char arg_names[RMJ_LANG_MAX_ARGS][64];
    rmj_lang_type arg_types[RMJ_LANG_MAX_ARGS];
    u32 arg_slots[RMJ_LANG_MAX_ARGS];
    u32 arg_count;
    u32 local_count;
    rmj_ast_node* body;
    u32 bc_start;
    u32 bc_count;
    u32 reg_count;
} rmj_lang_fn;

/* Register VM Bytecode Instructions */
typedef enum rmj_vm_op {
    VM_NOP = 0,
    VM_LOAD_CONST,
    VM_LOAD_PARAM,
    VM_MOV,
    VM_NEG,
    VM_NOT,
    VM_ADD,
    VM_SUB,
    VM_MUL,
    VM_DIV,
    VM_MOD,
    VM_CMP_LT,
    VM_CMP_LE,
    VM_CMP_GT,
    VM_CMP_GE,
    VM_CMP_EQ,
    VM_CMP_NEQ,
    VM_AND,
    VM_OR,
    VM_EXTRACT,     /* dst = src.f[imm] */
    VM_DUAL_GRAD,   /* dst = vec3(src.dx, src.dy, src.dz) */
    VM_BUILTIN,     /* dst = builtin(args) */
    VM_CALL,        /* dst = user_fn(imm_fn_idx, arg_base, arg_count) */
    VM_JMP,         /* pc = target */
    VM_JMP_FALSE,   /* if (!src) pc = target */
    VM_RET          /* return src (or void) */
} rmj_vm_op;

typedef struct rmj_vm_inst {
    rmj_vm_op op;
    rmj_lang_type type;
    u16 dst;
    u16 src_a;
    u16 src_b;
    u16 src_c;
    u16 src_d;
    i32 imm_i;
    f32 imm_f[4];
} rmj_vm_inst;

struct rmj_lang_program {
    char name[64];
    rmj_arena arena;
    rmj_lang_param_desc params[RMJ_LANG_MAX_PARAMS];
    u32 param_count;
    rmj_lang_fn funcs[RMJ_LANG_MAX_FUNCS];
    u32 func_count;
    rmj_vm_inst* code;
    u32 code_count;
    u32 code_capacity;
};

/* Internal pipeline functions */
bool rmj_lang_lex_all(
    const char* src,
    rmj_arena* arena,
    rmj_token** out_toks,
    u32* out_count,
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count
);

bool rmj_lang_parse_and_sema(
    rmj_lang_program* prog,
    const rmj_token* toks,
    u32 tok_count,
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count
);

bool rmj_lang_lower_to_vm(
    rmj_lang_program* prog,
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count
);

const char* rmj_lang_builtin_name(rmj_builtin_id id);

#endif /* RAMANUJ_LANG_INTERNAL_H */
