#include "lang_internal.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct local_sym {
    char name[64];
    rmj_lang_type type;
    u32 slot;
    u32 scope_depth;
} local_sym;

typedef struct parse_ctx {
    rmj_lang_program* prog;
    const rmj_token* toks;
    u32 tok_count;
    u32 pos;
    rmj_lang_diag* diags;
    u32 max_diags;
    u32* diag_count;
    bool had_error;
    rmj_lang_fn* cur_fn;
    local_sym locals[RMJ_LANG_MAX_LOCALS];
    u32 local_sym_count;
    u32 scope_depth;
    u32 loop_depth;
} parse_ctx;

typedef struct builtin_desc {
    const char* name;
    rmj_builtin_id id;
    u32 arg_count;
    rmj_lang_type arg_types[4];
    rmj_lang_type ret_type;
    bool polymorphic_vec; /* f32 or vec2..4 matching arg0 */
} builtin_desc;

static const builtin_desc g_builtins[] = {
    {"sin",   BI_SIN,   1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"cos",   BI_COS,   1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"tan",   BI_TAN,   1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"sqrt",  BI_SQRT,  1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"abs",   BI_ABS,   1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"floor", BI_FLOOR, 1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"fract", BI_FRACT, 1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"exp",   BI_EXP,   1, {RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"min",   BI_MIN,   2, {RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"max",   BI_MAX,   2, {RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"clamp", BI_CLAMP, 3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"pow",   BI_POW,   2, {RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"mix",   BI_MIX,   3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"smoothstep", BI_SMOOTHSTEP, 3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"step",  BI_STEP,  2, {RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_F32, true},
    {"dot",       BI_DOT,       2, {RMJ_LANG_VEC3, RMJ_LANG_VEC3}, RMJ_LANG_F32,  false},
    {"cross",     BI_CROSS,     2, {RMJ_LANG_VEC3, RMJ_LANG_VEC3}, RMJ_LANG_VEC3, false},
    {"length",    BI_LENGTH,    1, {RMJ_LANG_VEC3},                RMJ_LANG_F32,  false},
    {"normalize", BI_NORMALIZE, 1, {RMJ_LANG_VEC3},                RMJ_LANG_VEC3, false},
    {"fbm2",       BI_FBM2,       3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_I32}, RMJ_LANG_F32, false},
    {"ridge_fbm2", BI_RIDGE_FBM2, 3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_I32}, RMJ_LANG_F32, false},
    {"fbm3",       BI_FBM3,       4, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_I32}, RMJ_LANG_F32, false},
    {"dual_x", BI_DUAL_X, 1, {RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"dual_y", BI_DUAL_Y, 1, {RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"dual_z", BI_DUAL_Z, 1, {RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"sin_d",        BI_SIN_D,        1, {RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"cos_d",        BI_COS_D,        1, {RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"sqrt_d",       BI_SQRT_D,       1, {RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"abs_d",        BI_ABS_D,        1, {RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"pow_d",        BI_POW_D,        2, {RMJ_LANG_DUAL3, RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"min_d",        BI_MIN_D,        2, {RMJ_LANG_DUAL3, RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"max_d",        BI_MAX_D,        2, {RMJ_LANG_DUAL3, RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"clamp_d",      BI_CLAMP_D,      3, {RMJ_LANG_DUAL3, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"mix_d",        BI_MIX_D,        3, {RMJ_LANG_DUAL3, RMJ_LANG_DUAL3, RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"smoothstep_d", BI_SMOOTHSTEP_D, 3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_DUAL3}, RMJ_LANG_DUAL3, false},
    {"fbm2_d",       BI_FBM2_D,       3, {RMJ_LANG_DUAL3, RMJ_LANG_DUAL3, RMJ_LANG_I32}, RMJ_LANG_DUAL3, false},
    {"ridge_fbm2_d", BI_RIDGE_FBM2_D, 3, {RMJ_LANG_DUAL3, RMJ_LANG_DUAL3, RMJ_LANG_I32}, RMJ_LANG_DUAL3, false},
    {"sdf_sphere_d",       BI_SDF_SPHERE_D,       3, {RMJ_LANG_VEC3, RMJ_LANG_VEC3, RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"sdf_box_d",          BI_SDF_BOX_D,          2, {RMJ_LANG_VEC3, RMJ_LANG_VEC3}, RMJ_LANG_DUAL3, false},
    {"sdf_smooth_union_d", BI_SDF_SMOOTH_UNION_D, 3, {RMJ_LANG_DUAL3, RMJ_LANG_DUAL3, RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"vec2",  BI_VEC2,  2, {RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_VEC2, false},
    {"vec3",  BI_VEC3,  3, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_VEC3, false},
    {"vec4",  BI_VEC4,  4, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_VEC4, false},
    {"dual3", BI_DUAL3, 4, {RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32, RMJ_LANG_F32}, RMJ_LANG_DUAL3, false},
    {"f32",   BI_TO_F32, 1, {RMJ_LANG_I32}, RMJ_LANG_F32, false},
    {"i32",   BI_TO_I32, 1, {RMJ_LANG_F32}, RMJ_LANG_I32, false}
};

const char* rmj_lang_builtin_name(rmj_builtin_id id) {
    for (u32 i = 0; i < (u32)RMJ_ARRAY_COUNT(g_builtins); ++i) {
        if (g_builtins[i].id == id) return g_builtins[i].name;
    }
    return "unknown";
}

static void diag_err(parse_ctx* c, u32 line, u32 col, const char* fmt, ...) {
    c->had_error = true;
    if (!c->diags || !c->diag_count || *c->diag_count >= c->max_diags) return;
    rmj_lang_diag* d = &c->diags[(*c->diag_count)++];
    d->line = line;
    d->col = col;
    d->is_error = true;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(d->message, sizeof(d->message), fmt, ap);
    va_end(ap);
}

static const rmj_token* peek(const parse_ctx* c, u32 offset) {
    u32 idx = c->pos + offset;
    if (idx >= c->tok_count) return &c->toks[c->tok_count - 1U];
    return &c->toks[idx];
}

static const rmj_token* cur(const parse_ctx* c) { return peek(c, 0U); }

static const rmj_token* advance(parse_ctx* c) {
    const rmj_token* t = cur(c);
    if (c->pos + 1U < c->tok_count) c->pos++;
    return t;
}

static bool match(parse_ctx* c, rmj_tok_kind k) {
    if (cur(c)->kind == k) {
        advance(c);
        return true;
    }
    return false;
}

static bool expect(parse_ctx* c, rmj_tok_kind k, const char* msg) {
    if (cur(c)->kind == k) {
        advance(c);
        return true;
    }
    diag_err(c, cur(c)->line, cur(c)->col, "Expected %s", msg);
    return false;
}

static bool tok_eq(const rmj_token* t, const char* s) {
    return t && s && strlen(s) == t->len && memcmp(t->text, s, t->len) == 0;
}

static void tok_copy_str(const rmj_token* t, char* dst, size_t cap) {
    if (!t || cap == 0U) return;
    u32 n = t->len < (u32)(cap - 1U) ? t->len : (u32)(cap - 1U);
    memcpy(dst, t->text, n);
    dst[n] = '\0';
}

static rmj_ast_node* new_node(parse_ctx* c, rmj_ast_kind k, u32 line, u32 col) {
    rmj_ast_node* n = RMJ_ARENA_PUSH(&c->prog->arena, rmj_ast_node);
    if (!n) return NULL;
    memset(n, 0, sizeof(*n));
    n->kind = k;
    n->line = line;
    n->col = col;
    return n;
}

static bool is_vec_type(rmj_lang_type t) {
    return t == RMJ_LANG_VEC2 || t == RMJ_LANG_VEC3 || t == RMJ_LANG_VEC4;
}

static bool is_numeric_type(rmj_lang_type t) {
    return t == RMJ_LANG_F32 || t == RMJ_LANG_I32;
}

static bool parse_type(parse_ctx* c, rmj_lang_type* out_t) {
    const rmj_token* t = cur(c);
    switch (t->kind) {
        case TOK_KW_VOID:  *out_t = RMJ_LANG_VOID;  advance(c); return true;
        case TOK_KW_F32:   *out_t = RMJ_LANG_F32;   advance(c); return true;
        case TOK_KW_I32:   *out_t = RMJ_LANG_I32;   advance(c); return true;
        case TOK_KW_BOOL:  *out_t = RMJ_LANG_BOOL;  advance(c); return true;
        case TOK_KW_VEC2:  *out_t = RMJ_LANG_VEC2;  advance(c); return true;
        case TOK_KW_VEC3:  *out_t = RMJ_LANG_VEC3;  advance(c); return true;
        case TOK_KW_VEC4:  *out_t = RMJ_LANG_VEC4;  advance(c); return true;
        case TOK_KW_DUAL3: *out_t = RMJ_LANG_DUAL3; advance(c); return true;
        default:
            diag_err(c, t->line, t->col, "Expected type name");
            return false;
    }
}

static i32 find_local(const parse_ctx* c, const char* name) {
    for (i32 idx = (i32)c->local_sym_count - 1; idx >= 0; --idx) {
        if (strcmp(c->locals[idx].name, name) == 0) return idx;
    }
    return -1;
}

static i32 find_param(const parse_ctx* c, const char* name) {
    for (u32 idx = 0; idx < c->prog->param_count; ++idx) {
        if (strcmp(c->prog->params[idx].name, name) == 0) return (i32)idx;
    }
    return -1;
}

static i32 find_user_fn(const parse_ctx* c, const char* name) {
    for (u32 idx = 0; idx < c->prog->func_count; ++idx) {
        if (strcmp(c->prog->funcs[idx].name, name) == 0) return (i32)idx;
    }
    return -1;
}

static rmj_ast_node* parse_expr(parse_ctx* c, int min_prec);

static rmj_ast_node* parse_call(parse_ctx* c, const rmj_token* id_tok) {
    char callee[64];
    tok_copy_str(id_tok, callee, sizeof(callee));
    expect(c, TOK_LPAREN, "'('");

    rmj_ast_node* tmp_args[RMJ_LANG_MAX_ARGS];
    u32 arg_cnt = 0U;
    if (cur(c)->kind != TOK_RPAREN) {
        while (cur(c)->kind != TOK_EOF) {
            rmj_ast_node* a = parse_expr(c, 1);
            if (arg_cnt < RMJ_LANG_MAX_ARGS) tmp_args[arg_cnt++] = a;
            if (!match(c, TOK_COMMA)) break;
        }
    }
    expect(c, TOK_RPAREN, "')'");

    rmj_ast_node* n = new_node(c, AST_CALL, id_tok->line, id_tok->col);
    if (!n) return NULL;
    snprintf(n->u.call.callee, sizeof(n->u.call.callee), "%s", callee);
    n->u.call.arg_count = arg_cnt;
    n->u.call.user_fn_idx = -1;
    if (arg_cnt > 0U) {
        n->u.call.args = RMJ_ARENA_PUSH_ARRAY(&c->prog->arena, rmj_ast_node*, arg_cnt);
        if (n->u.call.args) memcpy(n->u.call.args, tmp_args, sizeof(rmj_ast_node*) * arg_cnt);
    }

    /* Check user function first, then builtin table */
    i32 ufn = find_user_fn(c, callee);
    if (ufn >= 0) {
        const rmj_lang_fn* fn = &c->prog->funcs[ufn];
        if (arg_cnt != fn->arg_count) {
            diag_err(c, id_tok->line, id_tok->col, "Function '%s' expects %u arguments, got %u",
                     callee, fn->arg_count, arg_cnt);
        } else {
            for (u32 i = 0; i < arg_cnt; ++i) {
                if (tmp_args[i] && tmp_args[i]->val_type != fn->arg_types[i]) {
                    diag_err(c, tmp_args[i]->line, tmp_args[i]->col,
                             "Argument %u of '%s' expects %s, got %s", i + 1U, callee,
                             rmj_lang_type_name(fn->arg_types[i]), rmj_lang_type_name(tmp_args[i]->val_type));
                }
            }
        }
        n->u.call.user_fn_idx = ufn;
        n->val_type = fn->ret_type;
        return n;
    }

    /* Type-overloaded vector constructors vec2(vec2), length(vec2|vec3|vec4), etc. */
    const builtin_desc* bi = NULL;
    for (u32 i = 0; i < (u32)RMJ_ARRAY_COUNT(g_builtins); ++i) {
        if (strcmp(g_builtins[i].name, callee) == 0) {
            bi = &g_builtins[i];
            break;
        }
    }
    if (!bi) {
        diag_err(c, id_tok->line, id_tok->col, "Undefined function '%s'", callee);
        n->val_type = RMJ_LANG_F32;
        return n;
    }

    n->u.call.builtin = bi->id;
    if (arg_cnt != bi->arg_count) {
        diag_err(c, id_tok->line, id_tok->col, "Builtin '%s' expects %u arguments, got %u",
                 callee, bi->arg_count, arg_cnt);
        n->val_type = bi->ret_type;
        return n;
    }

    rmj_lang_type poly_t = (arg_cnt > 0U && tmp_args[0]) ? tmp_args[0]->val_type : RMJ_LANG_F32;
    if (bi->id == BI_TO_F32 || bi->id == BI_TO_I32) {
        if (!is_numeric_type(poly_t)) {
            diag_err(c, id_tok->line, id_tok->col, "Cast '%s' requires scalar numeric argument", callee);
        }
        n->val_type = bi->ret_type;
        return n;
    }
    if (bi->id == BI_DOT || bi->id == BI_LENGTH || bi->id == BI_NORMALIZE) {
        if (!is_vec_type(poly_t)) {
            diag_err(c, id_tok->line, id_tok->col, "'%s' requires vector argument", callee);
        }
        if (arg_cnt == 2U && tmp_args[1] && tmp_args[1]->val_type != poly_t) {
            diag_err(c, id_tok->line, id_tok->col, "'%s' arguments must share vector type", callee);
        }
        n->val_type = (bi->id == BI_NORMALIZE) ? poly_t : RMJ_LANG_F32;
        return n;
    }

    if (bi->polymorphic_vec && (poly_t == RMJ_LANG_F32 || is_vec_type(poly_t))) {
        for (u32 i = 0; i < arg_cnt; ++i) {
            rmj_lang_type at = tmp_args[i] ? tmp_args[i]->val_type : RMJ_LANG_VOID;
            bool ok = (at == poly_t) || (at == RMJ_LANG_F32 && i < 2U && (bi->id == BI_CLAMP || bi->id == BI_MIX || bi->id == BI_SMOOTHSTEP));
            if (bi->id == BI_CLAMP && i > 0U && at == RMJ_LANG_F32) ok = true;
            if (bi->id == BI_MIX && i == 2U && at == RMJ_LANG_F32) ok = true;
            if (!ok) {
                diag_err(c, tmp_args[i] ? tmp_args[i]->line : id_tok->line,
                         tmp_args[i] ? tmp_args[i]->col : id_tok->col,
                         "Type mismatch in call to '%s'", callee);
            }
        }
        n->val_type = poly_t;
        return n;
    }

    for (u32 i = 0; i < arg_cnt; ++i) {
        rmj_lang_type at = tmp_args[i] ? tmp_args[i]->val_type : RMJ_LANG_VOID;
        if (at != bi->arg_types[i]) {
            diag_err(c, tmp_args[i] ? tmp_args[i]->line : id_tok->line,
                     tmp_args[i] ? tmp_args[i]->col : id_tok->col,
                     "Argument %u of '%s' expects %s, got %s", i + 1U, callee,
                     rmj_lang_type_name(bi->arg_types[i]), rmj_lang_type_name(at));
        }
    }
    n->val_type = bi->ret_type;
    return n;
}

static rmj_ast_node* parse_primary(parse_ctx* c) {
    const rmj_token* t = cur(c);
    if (t->kind == TOK_FLOAT) {
        advance(c);
        rmj_ast_node* n = new_node(c, AST_LITERAL, t->line, t->col);
        n->val_type = RMJ_LANG_F32;
        n->u.lit.f[0] = t->float_val;
        return n;
    }
    if (t->kind == TOK_INT) {
        advance(c);
        rmj_ast_node* n = new_node(c, AST_LITERAL, t->line, t->col);
        n->val_type = RMJ_LANG_I32;
        n->u.lit.i[0] = t->int_val;
        n->u.lit.f[0] = t->float_val;
        return n;
    }
    if (t->kind == TOK_KW_TRUE || t->kind == TOK_KW_FALSE) {
        advance(c);
        rmj_ast_node* n = new_node(c, AST_LITERAL, t->line, t->col);
        n->val_type = RMJ_LANG_BOOL;
        n->u.lit.i[0] = (t->kind == TOK_KW_TRUE) ? 1 : 0;
        return n;
    }
    if (t->kind == TOK_LPAREN) {
        advance(c);
        rmj_ast_node* e = parse_expr(c, 1);
        expect(c, TOK_RPAREN, "')'");
        return e;
    }
    if (t->kind == TOK_KW_VEC2 || t->kind == TOK_KW_VEC3 || t->kind == TOK_KW_VEC4 ||
        t->kind == TOK_KW_DUAL3 || t->kind == TOK_KW_F32 || t->kind == TOK_KW_I32 ||
        t->kind == TOK_IDENT) {
        advance(c);
        if (cur(c)->kind == TOK_LPAREN) {
            return parse_call(c, t);
        }
        if (t->kind != TOK_IDENT) {
            diag_err(c, t->line, t->col, "Expected expression after type keyword");
            return new_node(c, AST_LITERAL, t->line, t->col);
        }
        char ident[64];
        tok_copy_str(t, ident, sizeof(ident));
        i32 lidx = find_local(c, ident);
        if (lidx >= 0) {
            rmj_ast_node* n = new_node(c, AST_VAR_REF, t->line, t->col);
            snprintf(n->u.var.name, sizeof(n->u.var.name), "%s", ident);
            n->u.var.slot = c->locals[lidx].slot;
            n->val_type = c->locals[lidx].type;
            return n;
        }
        i32 pidx = find_param(c, ident);
        if (pidx >= 0) {
            rmj_ast_node* n = new_node(c, AST_PARAM_REF, t->line, t->col);
            snprintf(n->u.var.name, sizeof(n->u.var.name), "%s", ident);
            n->u.var.slot = (u32)pidx;
            n->val_type = c->prog->params[pidx].type;
            return n;
        }
        diag_err(c, t->line, t->col, "Undefined identifier '%s'", ident);
        rmj_ast_node* dummy = new_node(c, AST_LITERAL, t->line, t->col);
        dummy->val_type = RMJ_LANG_F32;
        return dummy;
    }
    if (t->kind == TOK_MINUS || t->kind == TOK_BANG) {
        advance(c);
        rmj_ast_node* rhs = parse_expr(c, 7);
        rmj_ast_node* n = new_node(c, AST_UNARY, t->line, t->col);
        n->u.unary.op = t->kind;
        n->u.unary.rhs = rhs;
        if (t->kind == TOK_BANG) {
            if (rhs && rhs->val_type != RMJ_LANG_BOOL) {
                diag_err(c, t->line, t->col, "Logical '!' requires bool operand");
            }
            n->val_type = RMJ_LANG_BOOL;
        } else {
            n->val_type = rhs ? rhs->val_type : RMJ_LANG_F32;
        }
        return n;
    }
    diag_err(c, t->line, t->col, "Unexpected token in expression");
    advance(c);
    rmj_ast_node* err_lit = new_node(c, AST_LITERAL, t->line, t->col);
    if (err_lit) err_lit->val_type = RMJ_LANG_F32;
    return err_lit;
}

static rmj_ast_node* parse_postfix(parse_ctx* c) {
    rmj_ast_node* e = parse_primary(c);
    while (match(c, TOK_DOT)) {
        const rmj_token* ft = cur(c);
        if (ft->kind != TOK_IDENT) {
            diag_err(c, ft->line, ft->col, "Expected field name after '.'");
            break;
        }
        advance(c);
        char fname[16];
        tok_copy_str(ft, fname, sizeof(fname));
        rmj_ast_node* fn_node = new_node(c, AST_FIELD, ft->line, ft->col);
        fn_node->u.field.base = e;
        snprintf(fn_node->u.field.field, sizeof(fn_node->u.field.field), "%s", fname);
        fn_node->u.field.comp_idx = -1;

        rmj_lang_type bt = e ? e->val_type : RMJ_LANG_VOID;
        if (bt == RMJ_LANG_DUAL3) {
            if (strcmp(fname, "val") == 0)      { fn_node->u.field.comp_idx = 0; fn_node->val_type = RMJ_LANG_F32; }
            else if (strcmp(fname, "dx") == 0)  { fn_node->u.field.comp_idx = 1; fn_node->val_type = RMJ_LANG_F32; }
            else if (strcmp(fname, "dy") == 0)  { fn_node->u.field.comp_idx = 2; fn_node->val_type = RMJ_LANG_F32; }
            else if (strcmp(fname, "dz") == 0)  { fn_node->u.field.comp_idx = 3; fn_node->val_type = RMJ_LANG_F32; }
            else if (strcmp(fname, "grad") == 0){ fn_node->u.field.comp_idx = 4; fn_node->val_type = RMJ_LANG_VEC3; }
            else {
                diag_err(c, ft->line, ft->col, "Unknown dual3 field '.%s'", fname);
                fn_node->val_type = RMJ_LANG_F32;
            }
        } else if (is_vec_type(bt)) {
            int max_c = (bt == RMJ_LANG_VEC2) ? 2 : (bt == RMJ_LANG_VEC3 ? 3 : 4);
            int idx = -1;
            if (strcmp(fname, "x") == 0) idx = 0;
            else if (strcmp(fname, "y") == 0) idx = 1;
            else if (strcmp(fname, "z") == 0) idx = 2;
            else if (strcmp(fname, "w") == 0) idx = 3;
            if (idx < 0 || idx >= max_c) {
                diag_err(c, ft->line, ft->col, "Invalid field '.%s' on %s", fname, rmj_lang_type_name(bt));
                idx = 0;
            }
            fn_node->u.field.comp_idx = idx;
            fn_node->val_type = RMJ_LANG_F32;
        } else {
            diag_err(c, ft->line, ft->col, "Cannot access field '.%s' on %s", fname, rmj_lang_type_name(bt));
            fn_node->val_type = RMJ_LANG_F32;
        }
        e = fn_node;
    }
    return e;
}

static int bin_prec(rmj_tok_kind k) {
    switch (k) {
        case TOK_STAR: case TOK_SLASH: case TOK_PERCENT: return 6;
        case TOK_PLUS: case TOK_MINUS: return 5;
        case TOK_LT: case TOK_LE: case TOK_GT: case TOK_GE: return 4;
        case TOK_EQ: case TOK_NEQ: return 3;
        case TOK_AND_AND: return 2;
        case TOK_OR_OR: return 1;
        default: return 0;
    }
}

static rmj_lang_type infer_binary_type(parse_ctx* c, const rmj_token* op, rmj_lang_type lt, rmj_lang_type rt) {
    if (op->kind == TOK_AND_AND || op->kind == TOK_OR_OR) {
        if (lt != RMJ_LANG_BOOL || rt != RMJ_LANG_BOOL) {
            diag_err(c, op->line, op->col, "Logical operator requires bool operands");
        }
        return RMJ_LANG_BOOL;
    }
    if (op->kind == TOK_EQ || op->kind == TOK_NEQ) {
        if (lt != rt) diag_err(c, op->line, op->col, "Equality operands must have matching types");
        return RMJ_LANG_BOOL;
    }
    if (op->kind == TOK_LT || op->kind == TOK_LE || op->kind == TOK_GT || op->kind == TOK_GE) {
        if (lt != rt || !is_numeric_type(lt)) {
            diag_err(c, op->line, op->col, "Comparison requires matching scalar numeric operands");
        }
        return RMJ_LANG_BOOL;
    }
    if (op->kind == TOK_PERCENT) {
        if (lt != RMJ_LANG_I32 || rt != RMJ_LANG_I32) {
            diag_err(c, op->line, op->col, "Modulo requires i32 operands");
        }
        return RMJ_LANG_I32;
    }
    if (lt == rt && (is_numeric_type(lt) || is_vec_type(lt) || lt == RMJ_LANG_DUAL3)) return lt;
    if ((lt == RMJ_LANG_DUAL3 && rt == RMJ_LANG_F32) || (lt == RMJ_LANG_F32 && rt == RMJ_LANG_DUAL3)) {
        return RMJ_LANG_DUAL3;
    }
    if ((is_vec_type(lt) && rt == RMJ_LANG_F32)) return lt;
    if ((lt == RMJ_LANG_F32 && is_vec_type(rt)) && op->kind != TOK_SLASH) return rt;

    diag_err(c, op->line, op->col, "Incompatible operand types %s and %s",
             rmj_lang_type_name(lt), rmj_lang_type_name(rt));
    return RMJ_LANG_F32;
}

static rmj_ast_node* parse_expr(parse_ctx* c, int min_prec) {
    rmj_ast_node* lhs = parse_postfix(c);
    while (true) {
        const rmj_token* op = cur(c);
        int prec = bin_prec(op->kind);
        if (prec < min_prec || prec == 0) break;
        advance(c);
        rmj_ast_node* rhs = parse_expr(c, prec + 1);
        rmj_ast_node* bn = new_node(c, AST_BINARY, op->line, op->col);
        bn->u.binary.op = op->kind;
        bn->u.binary.lhs = lhs;
        bn->u.binary.rhs = rhs;
        bn->val_type = infer_binary_type(c, op, lhs ? lhs->val_type : RMJ_LANG_F32, rhs ? rhs->val_type : RMJ_LANG_F32);
        lhs = bn;
    }
    return lhs;
}

static rmj_ast_node* parse_stmt(parse_ctx* c);

static rmj_ast_node* parse_block(parse_ctx* c) {
    const rmj_token* lb = cur(c);
    expect(c, TOK_LBRACE, "'{'");
    u32 saved_syms = c->local_sym_count;
    c->scope_depth++;

    rmj_ast_node* stmts_buf[256];
    u32 scnt = 0U;
    while (cur(c)->kind != TOK_RBRACE && cur(c)->kind != TOK_EOF) {
        rmj_ast_node* st = parse_stmt(c);
        if (st && scnt < 256U) stmts_buf[scnt++] = st;
    }
    expect(c, TOK_RBRACE, "'}'");

    c->scope_depth--;
    c->local_sym_count = saved_syms;

    rmj_ast_node* blk = new_node(c, AST_BLOCK, lb->line, lb->col);
    blk->u.block.stmt_count = scnt;
    if (scnt > 0U) {
        blk->u.block.stmts = RMJ_ARENA_PUSH_ARRAY(&c->prog->arena, rmj_ast_node*, scnt);
        if (blk->u.block.stmts) memcpy(blk->u.block.stmts, stmts_buf, sizeof(rmj_ast_node*) * scnt);
    }
    return blk;
}

static rmj_ast_node* parse_let_stmt(parse_ctx* c, bool eat_semi) {
    const rmj_token* lt_tok = cur(c);
    expect(c, TOK_KW_LET, "'let'");
    const rmj_token* name_tok = cur(c);
    if (name_tok->kind != TOK_IDENT) {
        diag_err(c, name_tok->line, name_tok->col, "Expected variable identifier");
        return NULL;
    }
    advance(c);
    rmj_lang_type decl_t = RMJ_LANG_VOID;
    if (match(c, TOK_COLON)) {
        if (!parse_type(c, &decl_t)) decl_t = RMJ_LANG_F32;
    }
    expect(c, TOK_ASSIGN, "'='");
    rmj_ast_node* init = parse_expr(c, 1);
    if (eat_semi) expect(c, TOK_SEMI, "';'");

    rmj_lang_type init_t = init ? init->val_type : RMJ_LANG_F32;
    if (decl_t == RMJ_LANG_VOID) decl_t = init_t;
    else if (decl_t != init_t) {
        diag_err(c, lt_tok->line, lt_tok->col, "Cannot assign %s to variable of type %s",
                 rmj_lang_type_name(init_t), rmj_lang_type_name(decl_t));
    }

    char vname[64];
    tok_copy_str(name_tok, vname, sizeof(vname));
    u32 slot = c->cur_fn->local_count++;
    if (c->local_sym_count < RMJ_LANG_MAX_LOCALS) {
        local_sym* ls = &c->locals[c->local_sym_count++];
        snprintf(ls->name, sizeof(ls->name), "%s", vname);
        ls->type = decl_t;
        ls->slot = slot;
        ls->scope_depth = c->scope_depth;
    }

    rmj_ast_node* n = new_node(c, AST_LET, lt_tok->line, lt_tok->col);
    snprintf(n->u.let_stmt.name, sizeof(n->u.let_stmt.name), "%s", vname);
    n->u.let_stmt.decl_type = decl_t;
    n->u.let_stmt.local_slot = slot;
    n->u.let_stmt.init = init;
    n->val_type = decl_t;
    return n;
}

static rmj_ast_node* parse_assign_or_expr_stmt(parse_ctx* c, bool eat_semi) {
    const rmj_token* t = cur(c);
    const rmj_token* next = peek(c, 1U);
    if (t->kind == TOK_IDENT && (next->kind == TOK_ASSIGN || next->kind == TOK_PLUS_EQ ||
        next->kind == TOK_MINUS_EQ || next->kind == TOK_STAR_EQ || next->kind == TOK_SLASH_EQ)) {
        advance(c);
        const rmj_token* op = advance(c);
        rmj_ast_node* rhs = parse_expr(c, 1);
        if (eat_semi) expect(c, TOK_SEMI, "';'");

        char vname[64];
        tok_copy_str(t, vname, sizeof(vname));
        i32 lidx = find_local(c, vname);
        if (lidx < 0) {
            diag_err(c, t->line, t->col, "Undefined local variable '%s'", vname);
            return NULL;
        }
        if (op->kind == TOK_ASSIGN) {
            if (rhs && rhs->val_type != c->locals[lidx].type) {
                diag_err(c, op->line, op->col, "Assignment type mismatch (%s vs %s)",
                         rmj_lang_type_name(c->locals[lidx].type), rmj_lang_type_name(rhs->val_type));
            }
        } else {
            rmj_tok_kind base_op = (op->kind == TOK_PLUS_EQ) ? TOK_PLUS :
                                   (op->kind == TOK_MINUS_EQ) ? TOK_MINUS :
                                   (op->kind == TOK_STAR_EQ) ? TOK_STAR : TOK_SLASH;
            rmj_token synth = *op;
            synth.kind = base_op;
            (void)infer_binary_type(c, &synth, c->locals[lidx].type, rhs ? rhs->val_type : RMJ_LANG_F32);
        }

        rmj_ast_node* an = new_node(c, AST_ASSIGN, t->line, t->col);
        snprintf(an->u.assign.name, sizeof(an->u.assign.name), "%s", vname);
        an->u.assign.op = op->kind;
        an->u.assign.local_slot = c->locals[lidx].slot;
        an->u.assign.rhs = rhs;
        an->val_type = c->locals[lidx].type;
        return an;
    }

    rmj_ast_node* e = parse_expr(c, 1);
    if (eat_semi) expect(c, TOK_SEMI, "';'");
    rmj_ast_node* es = new_node(c, AST_EXPR_STMT, t->line, t->col);
    es->u.ret_stmt.expr = e;
    return es;
}

static rmj_ast_node* parse_stmt(parse_ctx* c) {
    const rmj_token* t = cur(c);
    if (t->kind == TOK_LBRACE) return parse_block(c);
    if (t->kind == TOK_KW_LET) return parse_let_stmt(c, true);
    if (t->kind == TOK_KW_RETURN) {
        advance(c);
        rmj_ast_node* rv = NULL;
        if (cur(c)->kind != TOK_SEMI) rv = parse_expr(c, 1);
        expect(c, TOK_SEMI, "';'");
        rmj_lang_type actual = rv ? rv->val_type : RMJ_LANG_VOID;
        if (actual != c->cur_fn->ret_type) {
            diag_err(c, t->line, t->col, "Return type mismatch in '%s': expected %s, got %s",
                     c->cur_fn->name, rmj_lang_type_name(c->cur_fn->ret_type), rmj_lang_type_name(actual));
        }
        rmj_ast_node* rn = new_node(c, AST_RETURN, t->line, t->col);
        rn->u.ret_stmt.expr = rv;
        return rn;
    }
    if (t->kind == TOK_KW_IF) {
        advance(c);
        expect(c, TOK_LPAREN, "'('");
        rmj_ast_node* cond = parse_expr(c, 1);
        if (cond && cond->val_type != RMJ_LANG_BOOL) {
            diag_err(c, cond->line, cond->col, "'if' condition must be bool");
        }
        expect(c, TOK_RPAREN, "')'");
        rmj_ast_node* tb = parse_block(c);
        rmj_ast_node* eb = NULL;
        if (match(c, TOK_KW_ELSE)) {
            eb = (cur(c)->kind == TOK_KW_IF) ? parse_stmt(c) : parse_block(c);
        }
        rmj_ast_node* in = new_node(c, AST_IF, t->line, t->col);
        in->u.if_stmt.cond = cond;
        in->u.if_stmt.then_b = tb;
        in->u.if_stmt.else_b = eb;
        return in;
    }
    if (t->kind == TOK_KW_WHILE) {
        advance(c);
        expect(c, TOK_LPAREN, "'('");
        rmj_ast_node* cond = parse_expr(c, 1);
        if (cond && cond->val_type != RMJ_LANG_BOOL) {
            diag_err(c, cond->line, cond->col, "'while' condition must be bool");
        }
        expect(c, TOK_RPAREN, "')'");
        c->loop_depth++;
        rmj_ast_node* body = parse_block(c);
        c->loop_depth--;
        rmj_ast_node* wn = new_node(c, AST_WHILE, t->line, t->col);
        wn->u.while_stmt.cond = cond;
        wn->u.while_stmt.body = body;
        return wn;
    }
    if (t->kind == TOK_KW_FOR) {
        advance(c);
        expect(c, TOK_LPAREN, "'('");
        u32 saved_syms = c->local_sym_count;
        c->scope_depth++;
        rmj_ast_node* init = (cur(c)->kind == TOK_KW_LET) ? parse_let_stmt(c, true) : parse_assign_or_expr_stmt(c, true);
        rmj_ast_node* cond = parse_expr(c, 1);
        if (cond && cond->val_type != RMJ_LANG_BOOL) {
            diag_err(c, cond->line, cond->col, "'for' condition must be bool");
        }
        expect(c, TOK_SEMI, "';'");
        rmj_ast_node* step = parse_assign_or_expr_stmt(c, false);
        expect(c, TOK_RPAREN, "')'");
        c->loop_depth++;
        rmj_ast_node* body = parse_block(c);
        c->loop_depth--;
        c->scope_depth--;
        c->local_sym_count = saved_syms;
        rmj_ast_node* fn_node = new_node(c, AST_FOR, t->line, t->col);
        fn_node->u.for_stmt.init = init;
        fn_node->u.for_stmt.cond = cond;
        fn_node->u.for_stmt.step = step;
        fn_node->u.for_stmt.body = body;
        return fn_node;
    }
    if (t->kind == TOK_KW_BREAK || t->kind == TOK_KW_CONTINUE) {
        advance(c);
        expect(c, TOK_SEMI, "';'");
        if (c->loop_depth == 0U) {
            diag_err(c, t->line, t->col, "'%s' outside loop", t->kind == TOK_KW_BREAK ? "break" : "continue");
        }
        return new_node(c, t->kind == TOK_KW_BREAK ? AST_BREAK : AST_CONTINUE, t->line, t->col);
    }

    rmj_ast_node* res = parse_assign_or_expr_stmt(c, true);
    if (c->had_error) {
        while (cur(c)->kind != TOK_EOF && cur(c)->kind != TOK_SEMI && cur(c)->kind != TOK_RBRACE) {
            advance(c);
        }
        match(c, TOK_SEMI);
    }
    return res;
}

static f32 eval_const_scalar(parse_ctx* c, const rmj_ast_node* e) {
    if (!e) return 0.0f;
    if (e->kind == AST_LITERAL) return e->val_type == RMJ_LANG_I32 ? (f32)e->u.lit.i[0] : e->u.lit.f[0];
    if (e->kind == AST_UNARY && e->u.unary.op == TOK_MINUS) return -eval_const_scalar(c, e->u.unary.rhs);
    diag_err(c, e->line, e->col, "Parameter initializer must be constant literal");
    return 0.0f;
}

static void parse_top_param(parse_ctx* c) {
    f32 min_v = 0.0f, max_v = 100.0f;
    char group[64] = "Parameters";

    if (match(c, TOK_AT)) {
        const rmj_token* attr = cur(c);
        if (!tok_eq(attr, "param")) {
            diag_err(c, attr->line, attr->col, "Unknown attribute (expected @param)");
        }
        advance(c);
        expect(c, TOK_LPAREN, "'('");
        while (cur(c)->kind != TOK_RPAREN && cur(c)->kind != TOK_EOF) {
            const rmj_token* key = cur(c);
            advance(c);
            expect(c, TOK_ASSIGN, "'='");
            if (tok_eq(key, "min")) {
                f32 sign = match(c, TOK_MINUS) ? -1.0f : 1.0f;
                min_v = sign * cur(c)->float_val;
                advance(c);
            } else if (tok_eq(key, "max")) {
                f32 sign = match(c, TOK_MINUS) ? -1.0f : 1.0f;
                max_v = sign * cur(c)->float_val;
                advance(c);
            } else if (tok_eq(key, "group")) {
                if (cur(c)->kind == TOK_STRING) tok_copy_str(cur(c), group, sizeof(group));
                else diag_err(c, cur(c)->line, cur(c)->col, "Expected string for group");
                advance(c);
            } else {
                diag_err(c, key->line, key->col, "Unknown @param option");
                advance(c);
            }
            if (!match(c, TOK_COMMA)) break;
        }
        expect(c, TOK_RPAREN, "')'");
    }

    const rmj_token* lt = cur(c);
    expect(c, TOK_KW_LET, "'let'");
    const rmj_token* name_tok = cur(c);
    if (name_tok->kind != TOK_IDENT) {
        diag_err(c, name_tok->line, name_tok->col, "Expected parameter name");
        return;
    }
    advance(c);
    expect(c, TOK_COLON, "':'");
    rmj_lang_type pt = RMJ_LANG_F32;
    parse_type(c, &pt);
    expect(c, TOK_ASSIGN, "'='");
    rmj_ast_node* init = parse_expr(c, 1);
    expect(c, TOK_SEMI, "';'");

    if (c->prog->param_count >= RMJ_LANG_MAX_PARAMS) {
        diag_err(c, lt->line, lt->col, "Exceeded max parameter count (%u)", RMJ_LANG_MAX_PARAMS);
        return;
    }

    rmj_lang_param_desc* pd = &c->prog->params[c->prog->param_count];
    memset(pd, 0, sizeof(*pd));
    tok_copy_str(name_tok, pd->name, sizeof(pd->name));
    snprintf(pd->group, sizeof(pd->group), "%s", group);
    pd->type = pt;
    pd->min_val = min_v;
    pd->max_val = max_v;
    pd->slot = c->prog->param_count++;

    if (init && init->kind == AST_CALL && is_vec_type(pt)) {
        for (u32 k = 0; k < init->u.call.arg_count && k < 4U; ++k) {
            pd->default_val[k] = eval_const_scalar(c, init->u.call.args[k]);
        }
    } else if (pt == RMJ_LANG_I32) {
        pd->default_i32 = (i32)eval_const_scalar(c, init);
        pd->default_val[0] = (f32)pd->default_i32;
    } else if (pt == RMJ_LANG_BOOL && init && init->kind == AST_LITERAL) {
        pd->default_i32 = init->u.lit.i[0];
        pd->default_val[0] = (f32)pd->default_i32;
    } else {
        pd->default_val[0] = eval_const_scalar(c, init);
    }
}

static void parse_top_fn(parse_ctx* c) {
    bool is_kernel = (cur(c)->kind == TOK_KW_KERNEL);
    advance(c);
    const rmj_token* name_tok = cur(c);
    if (name_tok->kind != TOK_IDENT) {
        diag_err(c, name_tok->line, name_tok->col, "Expected function name");
        return;
    }
    advance(c);
    if (c->prog->func_count >= RMJ_LANG_MAX_FUNCS) {
        diag_err(c, name_tok->line, name_tok->col, "Exceeded max functions (%u)", RMJ_LANG_MAX_FUNCS);
        return;
    }

    rmj_lang_fn* fn = &c->prog->funcs[c->prog->func_count++];
    memset(fn, 0, sizeof(*fn));
    tok_copy_str(name_tok, fn->name, sizeof(fn->name));
    fn->is_kernel = is_kernel;
    fn->is_gpu_pure = is_kernel;
    fn->ret_type = RMJ_LANG_VOID;

    c->cur_fn = fn;
    c->local_sym_count = 0U;
    c->scope_depth = 0U;

    expect(c, TOK_LPAREN, "'('");
    if (cur(c)->kind != TOK_RPAREN) {
        while (cur(c)->kind != TOK_EOF) {
            const rmj_token* aname = cur(c);
            if (aname->kind != TOK_IDENT) {
                diag_err(c, aname->line, aname->col, "Expected argument identifier");
                break;
            }
            advance(c);
            expect(c, TOK_COLON, "':'");
            rmj_lang_type at = RMJ_LANG_F32;
            parse_type(c, &at);
            if (fn->arg_count < RMJ_LANG_MAX_ARGS) {
                u32 idx = fn->arg_count++;
                tok_copy_str(aname, fn->arg_names[idx], sizeof(fn->arg_names[idx]));
                fn->arg_types[idx] = at;
                fn->arg_slots[idx] = fn->local_count++;
                local_sym* ls = &c->locals[c->local_sym_count++];
                snprintf(ls->name, sizeof(ls->name), "%s", fn->arg_names[idx]);
                ls->type = at;
                ls->slot = fn->arg_slots[idx];
                ls->scope_depth = 1U;
            }
            if (!match(c, TOK_COMMA)) break;
        }
    }
    expect(c, TOK_RPAREN, "')'");
    if (match(c, TOK_ARROW)) {
        parse_type(c, &fn->ret_type);
    }

    fn->body = parse_block(c);
    c->cur_fn = NULL;
}

bool rmj_lang_parse_and_sema(
    rmj_lang_program* prog,
    const rmj_token* toks,
    u32 tok_count,
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count
) {
    if (!prog || !toks || tok_count == 0U) return false;
    parse_ctx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.prog = prog;
    ctx.toks = toks;
    ctx.tok_count = tok_count;
    ctx.diags = diags;
    ctx.max_diags = max_diags;
    ctx.diag_count = diag_count;

    while (cur(&ctx)->kind != TOK_EOF) {
        rmj_tok_kind k = cur(&ctx)->kind;
        if (k == TOK_AT || k == TOK_KW_LET) {
            parse_top_param(&ctx);
        } else if (k == TOK_KW_FN || k == TOK_KW_KERNEL) {
            parse_top_fn(&ctx);
        } else {
            diag_err(&ctx, cur(&ctx)->line, cur(&ctx)->col, "Expected '@param', 'let', 'fn', or 'kernel' at top level");
            advance(&ctx);
        }
    }
    return !ctx.had_error;
}
