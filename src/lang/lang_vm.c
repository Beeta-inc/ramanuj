#include "lang_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

const char* rmj_lang_type_name(rmj_lang_type t) {
    switch (t) {
        case RMJ_LANG_VOID:  return "void";
        case RMJ_LANG_F32:   return "f32";
        case RMJ_LANG_I32:   return "i32";
        case RMJ_LANG_BOOL:  return "bool";
        case RMJ_LANG_VEC2:  return "vec2";
        case RMJ_LANG_VEC3:  return "vec3";
        case RMJ_LANG_VEC4:  return "vec4";
        case RMJ_LANG_DUAL3: return "dual3";
        default:             return "unknown";
    }
}

typedef struct lower_ctx {
    rmj_lang_program* prog;
    rmj_lang_fn* fn;
    u16 next_reg;
    u32 break_patches[8][32];
    u32 break_counts[8];
    u32 cont_targets[8];
    u32 cont_patches[8][32];
    u32 cont_counts[8];
    u32 loop_sp;
} lower_ctx;

static u32 emit_inst(lower_ctx* l, rmj_vm_inst inst) {
    rmj_lang_program* p = l->prog;
    if (p->code_count >= p->code_capacity) {
        u32 new_cap = p->code_capacity ? p->code_capacity * 2U : 256U;
        rmj_vm_inst* grown = (rmj_vm_inst*)rmj_realloc(
            RMJ_MEM_SCRIPT, p->code, sizeof(rmj_vm_inst) * new_cap
        );
        if (!grown) return 0U;
        p->code = grown;
        p->code_capacity = new_cap;
    }
    u32 idx = p->code_count++;
    p->code[idx] = inst;
    return idx;
}

static u16 alloc_tmp(lower_ctx* l) {
    if (l->next_reg + 1U < RMJ_LANG_MAX_REGS) return l->next_reg++;
    return (u16)(RMJ_LANG_MAX_REGS - 1U);
}

static bool eval_const_ast(const rmj_ast_node* n, f32 out_f[4], i32 out_i[4]) {
    if (!n) return false;
    if (n->kind == AST_LITERAL) {
        memcpy(out_f, n->u.lit.f, sizeof(f32) * 4U);
        memcpy(out_i, n->u.lit.i, sizeof(i32) * 4U);
        return true;
    }
    if (n->kind == AST_UNARY && n->u.unary.op == TOK_MINUS) {
        if (!eval_const_ast(n->u.unary.rhs, out_f, out_i)) return false;
        for (u32 k = 0; k < 4U; ++k) {
            out_f[k] = -out_f[k];
            out_i[k] = -out_i[k];
        }
        return true;
    }
    if (n->kind == AST_BINARY && (n->val_type == RMJ_LANG_F32 || n->val_type == RMJ_LANG_I32)) {
        f32 af[4], bf[4]; i32 ai[4], bi[4];
        if (!eval_const_ast(n->u.binary.lhs, af, ai) || !eval_const_ast(n->u.binary.rhs, bf, bi)) {
            return false;
        }
        if (n->val_type == RMJ_LANG_I32) {
            i32 v = 0;
            if (n->u.binary.op == TOK_PLUS) v = ai[0] + bi[0];
            else if (n->u.binary.op == TOK_MINUS) v = ai[0] - bi[0];
            else if (n->u.binary.op == TOK_STAR) v = ai[0] * bi[0];
            else if (n->u.binary.op == TOK_SLASH && bi[0] != 0) v = ai[0] / bi[0];
            else return false;
            out_i[0] = v; out_f[0] = (f32)v;
            return true;
        }
        f32 v = 0.0f;
        if (n->u.binary.op == TOK_PLUS) v = af[0] + bf[0];
        else if (n->u.binary.op == TOK_MINUS) v = af[0] - bf[0];
        else if (n->u.binary.op == TOK_STAR) v = af[0] * bf[0];
        else if (n->u.binary.op == TOK_SLASH && fabsf(bf[0]) > 1e-12f) v = af[0] / bf[0];
        else return false;
        out_f[0] = v;
        return true;
    }
    return false;
}

static rmj_vm_op tok_to_bin_op(rmj_tok_kind k) {
    switch (k) {
        case TOK_PLUS: case TOK_PLUS_EQ:   return VM_ADD;
        case TOK_MINUS: case TOK_MINUS_EQ: return VM_SUB;
        case TOK_STAR: case TOK_STAR_EQ:   return VM_MUL;
        case TOK_SLASH: case TOK_SLASH_EQ: return VM_DIV;
        case TOK_PERCENT:                  return VM_MOD;
        case TOK_LT:                       return VM_CMP_LT;
        case TOK_LE:                       return VM_CMP_LE;
        case TOK_GT:                       return VM_CMP_GT;
        case TOK_GE:                       return VM_CMP_GE;
        case TOK_EQ:                       return VM_CMP_EQ;
        case TOK_NEQ:                      return VM_CMP_NEQ;
        case TOK_AND_AND:                  return VM_AND;
        case TOK_OR_OR:                    return VM_OR;
        default:                           return VM_NOP;
    }
}

static u16 lower_expr(lower_ctx* l, const rmj_ast_node* n) {
    if (!n) return 0U;

    f32 cf[4] = {0}; i32 ci[4] = {0};
    if (eval_const_ast(n, cf, ci)) {
        u16 r = alloc_tmp(l);
        rmj_vm_inst inst;
        memset(&inst, 0, sizeof(inst));
        inst.op = VM_LOAD_CONST;
        inst.type = n->val_type;
        inst.dst = r;
        inst.imm_i = ci[0];
        memcpy(inst.imm_f, cf, sizeof(cf));
        emit_inst(l, inst);
        return r;
    }

    switch (n->kind) {
        case AST_VAR_REF:
            return (u16)n->u.var.slot;
        case AST_PARAM_REF: {
            u16 r = alloc_tmp(l);
            rmj_vm_inst inst;
            memset(&inst, 0, sizeof(inst));
            inst.op = VM_LOAD_PARAM;
            inst.type = n->val_type;
            inst.dst = r;
            inst.imm_i = (i32)n->u.var.slot;
            emit_inst(l, inst);
            return r;
        }
        case AST_UNARY: {
            u16 rhs = lower_expr(l, n->u.unary.rhs);
            u16 r = alloc_tmp(l);
            rmj_vm_inst inst;
            memset(&inst, 0, sizeof(inst));
            inst.op = (n->u.unary.op == TOK_BANG) ? VM_NOT : VM_NEG;
            inst.type = n->val_type;
            inst.dst = r;
            inst.src_a = rhs;
            emit_inst(l, inst);
            return r;
        }
        case AST_BINARY: {
            u16 lr = lower_expr(l, n->u.binary.lhs);
            u16 rr = lower_expr(l, n->u.binary.rhs);
            u16 r = alloc_tmp(l);
            rmj_vm_inst inst;
            memset(&inst, 0, sizeof(inst));
            inst.op = tok_to_bin_op(n->u.binary.op);
            inst.type = n->val_type;
            inst.dst = r;
            inst.src_a = lr;
            inst.src_b = rr;
            emit_inst(l, inst);
            return r;
        }
        case AST_FIELD: {
            u16 br = lower_expr(l, n->u.field.base);
            u16 r = alloc_tmp(l);
            rmj_vm_inst inst;
            memset(&inst, 0, sizeof(inst));
            inst.op = (n->u.field.comp_idx == 4) ? VM_DUAL_GRAD : VM_EXTRACT;
            inst.type = n->val_type;
            inst.dst = r;
            inst.src_a = br;
            inst.imm_i = n->u.field.comp_idx;
            emit_inst(l, inst);
            return r;
        }
        case AST_CALL: {
            u16 arg_regs[RMJ_LANG_MAX_ARGS] = {0};
            for (u32 i = 0; i < n->u.call.arg_count && i < RMJ_LANG_MAX_ARGS; ++i) {
                arg_regs[i] = lower_expr(l, n->u.call.args[i]);
            }
            if (n->u.call.user_fn_idx >= 0) {
                u16 arg_base = l->next_reg;
                for (u32 i = 0; i < n->u.call.arg_count; ++i) {
                    u16 dst_arg = alloc_tmp(l);
                    rmj_vm_inst mv;
                    memset(&mv, 0, sizeof(mv));
                    mv.op = VM_MOV;
                    mv.type = l->prog->funcs[n->u.call.user_fn_idx].arg_types[i];
                    mv.dst = dst_arg;
                    mv.src_a = arg_regs[i];
                    emit_inst(l, mv);
                }
                u16 r = alloc_tmp(l);
                rmj_vm_inst ci_inst;
                memset(&ci_inst, 0, sizeof(ci_inst));
                ci_inst.op = VM_CALL;
                ci_inst.type = n->val_type;
                ci_inst.dst = r;
                ci_inst.src_a = arg_base;
                ci_inst.src_b = (u16)n->u.call.arg_count;
                ci_inst.imm_i = n->u.call.user_fn_idx;
                emit_inst(l, ci_inst);
                return r;
            }
            u16 r = alloc_tmp(l);
            rmj_vm_inst bi_inst;
            memset(&bi_inst, 0, sizeof(bi_inst));
            bi_inst.op = VM_BUILTIN;
            bi_inst.type = n->val_type;
            bi_inst.dst = r;
            bi_inst.src_a = arg_regs[0];
            bi_inst.src_b = arg_regs[1];
            bi_inst.src_c = arg_regs[2];
            bi_inst.src_d = arg_regs[3];
            bi_inst.imm_i = (i32)n->u.call.builtin;
            emit_inst(l, bi_inst);
            return r;
        }
        default:
            return 0U;
    }
}

static void lower_stmt(lower_ctx* l, const rmj_ast_node* s) {
    if (!s) return;
    switch (s->kind) {
        case AST_BLOCK:
            for (u32 i = 0; i < s->u.block.stmt_count; ++i) {
                lower_stmt(l, s->u.block.stmts[i]);
            }
            break;
        case AST_LET: {
            u16 ir = lower_expr(l, s->u.let_stmt.init);
            rmj_vm_inst mv;
            memset(&mv, 0, sizeof(mv));
            mv.op = VM_MOV;
            mv.type = s->u.let_stmt.decl_type;
            mv.dst = (u16)s->u.let_stmt.local_slot;
            mv.src_a = ir;
            emit_inst(l, mv);
            break;
        }
        case AST_ASSIGN: {
            u16 rhs_r = lower_expr(l, s->u.assign.rhs);
            rmj_vm_inst inst;
            memset(&inst, 0, sizeof(inst));
            if (s->u.assign.op == TOK_ASSIGN) {
                inst.op = VM_MOV;
                inst.dst = (u16)s->u.assign.local_slot;
                inst.src_a = rhs_r;
            } else {
                inst.op = tok_to_bin_op(s->u.assign.op);
                inst.dst = (u16)s->u.assign.local_slot;
                inst.src_a = (u16)s->u.assign.local_slot;
                inst.src_b = rhs_r;
            }
            inst.type = s->val_type;
            emit_inst(l, inst);
            break;
        }
        case AST_EXPR_STMT:
            (void)lower_expr(l, s->u.ret_stmt.expr);
            break;
        case AST_RETURN: {
            u16 rr = s->u.ret_stmt.expr ? lower_expr(l, s->u.ret_stmt.expr) : 0U;
            rmj_vm_inst inst;
            memset(&inst, 0, sizeof(inst));
            inst.op = VM_RET;
            inst.type = l->fn->ret_type;
            inst.src_a = rr;
            emit_inst(l, inst);
            break;
        }
        case AST_IF: {
            u16 cr = lower_expr(l, s->u.if_stmt.cond);
            rmj_vm_inst jf = { .op = VM_JMP_FALSE, .src_a = cr };
            u32 jf_idx = emit_inst(l, jf);
            lower_stmt(l, s->u.if_stmt.then_b);
            if (s->u.if_stmt.else_b) {
                rmj_vm_inst jend = { .op = VM_JMP };
                u32 jend_idx = emit_inst(l, jend);
                l->prog->code[jf_idx].imm_i = (i32)l->prog->code_count;
                lower_stmt(l, s->u.if_stmt.else_b);
                l->prog->code[jend_idx].imm_i = (i32)l->prog->code_count;
            } else {
                l->prog->code[jf_idx].imm_i = (i32)l->prog->code_count;
            }
            break;
        }
        case AST_WHILE: {
            u32 lsp = l->loop_sp++;
            l->break_counts[lsp] = 0U;
            l->cont_counts[lsp] = 0U;
            u32 loop_top = l->prog->code_count;
            l->cont_targets[lsp] = loop_top;
            u16 cr = lower_expr(l, s->u.while_stmt.cond);
            rmj_vm_inst jf = { .op = VM_JMP_FALSE, .src_a = cr };
            u32 jf_idx = emit_inst(l, jf);
            lower_stmt(l, s->u.while_stmt.body);
            rmj_vm_inst jb = { .op = VM_JMP, .imm_i = (i32)loop_top };
            emit_inst(l, jb);
            u32 loop_end = l->prog->code_count;
            l->prog->code[jf_idx].imm_i = (i32)loop_end;
            for (u32 b = 0; b < l->break_counts[lsp]; ++b) {
                l->prog->code[l->break_patches[lsp][b]].imm_i = (i32)loop_end;
            }
            for (u32 k = 0; k < l->cont_counts[lsp]; ++k) {
                l->prog->code[l->cont_patches[lsp][k]].imm_i = (i32)loop_top;
            }
            l->loop_sp--;
            break;
        }
        case AST_FOR: {
            lower_stmt(l, s->u.for_stmt.init);
            u32 lsp = l->loop_sp++;
            l->break_counts[lsp] = 0U;
            l->cont_counts[lsp] = 0U;
            u32 cond_top = l->prog->code_count;
            u16 cr = lower_expr(l, s->u.for_stmt.cond);
            rmj_vm_inst jf = { .op = VM_JMP_FALSE, .src_a = cr };
            u32 jf_idx = emit_inst(l, jf);
            lower_stmt(l, s->u.for_stmt.body);
            u32 step_pc = l->prog->code_count;
            lower_stmt(l, s->u.for_stmt.step);
            rmj_vm_inst jb = { .op = VM_JMP, .imm_i = (i32)cond_top };
            emit_inst(l, jb);
            u32 loop_end = l->prog->code_count;
            l->prog->code[jf_idx].imm_i = (i32)loop_end;
            for (u32 b = 0; b < l->break_counts[lsp]; ++b) {
                l->prog->code[l->break_patches[lsp][b]].imm_i = (i32)loop_end;
            }
            for (u32 k = 0; k < l->cont_counts[lsp]; ++k) {
                l->prog->code[l->cont_patches[lsp][k]].imm_i = (i32)step_pc;
            }
            l->loop_sp--;
            break;
        }
        case AST_BREAK:
            if (l->loop_sp > 0U && l->break_counts[l->loop_sp - 1U] < 32U) {
                u32 idx = emit_inst(l, (rmj_vm_inst){ .op = VM_JMP });
                l->break_patches[l->loop_sp - 1U][l->break_counts[l->loop_sp - 1U]++] = idx;
            }
            break;
        case AST_CONTINUE:
            if (l->loop_sp > 0U && l->cont_counts[l->loop_sp - 1U] < 32U) {
                u32 idx = emit_inst(l, (rmj_vm_inst){ .op = VM_JMP });
                l->cont_patches[l->loop_sp - 1U][l->cont_counts[l->loop_sp - 1U]++] = idx;
            }
            break;
        default:
            break;
    }
}

bool rmj_lang_lower_to_vm(
    rmj_lang_program* prog,
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count
) {
    (void)diags; (void)max_diags; (void)diag_count;
    for (u32 i = 0; i < prog->func_count; ++i) {
        rmj_lang_fn* fn = &prog->funcs[i];
        lower_ctx lctx;
        memset(&lctx, 0, sizeof(lctx));
        lctx.prog = prog;
        lctx.fn = fn;
        lctx.next_reg = (u16)(fn->local_count > 0U ? fn->local_count : 1U);
        fn->bc_start = prog->code_count;
        lower_stmt(&lctx, fn->body);
        emit_inst(&lctx, (rmj_vm_inst){ .op = VM_RET, .type = fn->ret_type, .src_a = 0U });
        fn->bc_count = prog->code_count - fn->bc_start;
        fn->reg_count = lctx.next_reg;
    }
    return true;
}

rmj_lang_program* rmj_lang_compile(
    const char* src,
    const char* name,
    rmj_lang_diag* out_diags,
    u32 max_diags,
    u32* out_diag_count
) {
    if (out_diag_count) *out_diag_count = 0U;
    if (!src) return NULL;

    rmj_lang_program* prog = (rmj_lang_program*)rmj_calloc(RMJ_MEM_SCRIPT, 1U, sizeof(rmj_lang_program));
    if (!prog) return NULL;
    snprintf(prog->name, sizeof(prog->name), "%s", name ? name : "unnamed.rmjlang");
    if (!rmj_arena_init(&prog->arena, 262144U)) {
        rmj_free(RMJ_MEM_SCRIPT, prog);
        return NULL;
    }

    u32 dcount = 0U;
    rmj_token* toks = NULL;
    u32 tok_count = 0U;
    bool lex_ok = rmj_lang_lex_all(src, &prog->arena, &toks, &tok_count, out_diags, max_diags, &dcount);
    bool sema_ok = false;
    if (lex_ok && toks) {
        sema_ok = rmj_lang_parse_and_sema(prog, toks, tok_count, out_diags, max_diags, &dcount);
    }
    if (!lex_ok || !sema_ok) {
        if (out_diag_count) *out_diag_count = dcount;
        rmj_lang_program_destroy(prog);
        return NULL;
    }

    if (!rmj_lang_lower_to_vm(prog, out_diags, max_diags, &dcount)) {
        if (out_diag_count) *out_diag_count = dcount;
        rmj_lang_program_destroy(prog);
        return NULL;
    }
    if (out_diag_count) *out_diag_count = dcount;
    return prog;
}

void rmj_lang_program_destroy(rmj_lang_program* prog) {
    if (!prog) return;
    rmj_free(RMJ_MEM_SCRIPT, prog->code);
    rmj_arena_destroy(&prog->arena);
    rmj_free(RMJ_MEM_SCRIPT, prog);
}

u32 rmj_lang_program_param_count(const rmj_lang_program* prog) {
    return prog ? prog->param_count : 0U;
}

const rmj_lang_param_desc* rmj_lang_program_get_param(const rmj_lang_program* prog, u32 idx) {
    if (!prog || idx >= prog->param_count) return NULL;
    return &prog->params[idx];
}

u32 rmj_lang_program_kernel_count(const rmj_lang_program* prog) {
    return prog ? prog->func_count : 0U;
}

const char* rmj_lang_program_kernel_name(const rmj_lang_program* prog, u32 idx) {
    if (!prog || idx >= prog->func_count) return NULL;
    return prog->funcs[idx].name;
}

bool rmj_lang_program_kernel_is_gpu(const rmj_lang_program* prog, u32 idx) {
    if (!prog || idx >= prog->func_count) return false;
    return prog->funcs[idx].is_kernel;
}

rmj_lang_type rmj_lang_program_kernel_ret_type(const rmj_lang_program* prog, u32 idx) {
    if (!prog || idx >= prog->func_count) return RMJ_LANG_VOID;
    return prog->funcs[idx].ret_type;
}

u32 rmj_lang_program_kernel_arg_count(const rmj_lang_program* prog, u32 idx) {
    if (!prog || idx >= prog->func_count) return 0U;
    return prog->funcs[idx].arg_count;
}

rmj_lang_type rmj_lang_program_kernel_arg_type(const rmj_lang_program* prog, u32 idx, u32 arg_idx) {
    if (!prog || idx >= prog->func_count || arg_idx >= prog->funcs[idx].arg_count) return RMJ_LANG_VOID;
    return prog->funcs[idx].arg_types[arg_idx];
}

/* ============================================================================
 * Register Bytecode VM Execution
 * ============================================================================ */

static rmj_dual3 val_to_dual3(rmj_lang_val v) {
    if (v.type == RMJ_LANG_DUAL3) return (rmj_dual3){v.f[0], v.f[1], v.f[2], v.f[3]};
    return rmj_d3_const(v.f[0]);
}

static rmj_lang_val dual3_to_val(rmj_dual3 d) {
    rmj_lang_val v;
    memset(&v, 0, sizeof(v));
    v.type = RMJ_LANG_DUAL3;
    v.f[0] = d.val; v.f[1] = d.dx; v.f[2] = d.dy; v.f[3] = d.dz;
    return v;
}

static u32 vec_lanes(rmj_lang_type t) {
    if (t == RMJ_LANG_VEC2) return 2U;
    if (t == RMJ_LANG_VEC3) return 3U;
    if (t == RMJ_LANG_VEC4 || t == RMJ_LANG_DUAL3) return 4U;
    return 1U;
}

static rmj_lang_val vm_exec_arith(rmj_vm_op op, rmj_lang_type res_t, rmj_lang_val a, rmj_lang_val b) {
    rmj_lang_val out;
    memset(&out, 0, sizeof(out));
    out.type = res_t;

    if (res_t == RMJ_LANG_DUAL3) {
        rmj_dual3 da = val_to_dual3(a);
        rmj_dual3 db = val_to_dual3(b);
        rmj_dual3 dr = da;
        if (op == VM_ADD) dr = rmj_d3_add(da, db);
        else if (op == VM_SUB) dr = rmj_d3_sub(da, db);
        else if (op == VM_MUL) dr = rmj_d3_mul(da, db);
        else if (op == VM_DIV) dr = rmj_d3_div(da, db);
        return dual3_to_val(dr);
    }

    if (res_t == RMJ_LANG_I32) {
        i32 av = a.i[0], bv = b.i[0], rv = 0;
        if (op == VM_ADD) rv = av + bv;
        else if (op == VM_SUB) rv = av - bv;
        else if (op == VM_MUL) rv = av * bv;
        else if (op == VM_DIV) rv = (bv != 0) ? (av / bv) : 0;
        else if (op == VM_MOD) rv = (bv != 0) ? (av % bv) : 0;
        out.i[0] = rv; out.f[0] = (f32)rv;
        return out;
    }

    u32 lanes = vec_lanes(res_t);
    for (u32 k = 0; k < lanes; ++k) {
        f32 av = (a.type == RMJ_LANG_F32) ? a.f[0] : a.f[k];
        f32 bv = (b.type == RMJ_LANG_F32) ? b.f[0] : b.f[k];
        if (op == VM_ADD) out.f[k] = av + bv;
        else if (op == VM_SUB) out.f[k] = av - bv;
        else if (op == VM_MUL) out.f[k] = av * bv;
        else if (op == VM_DIV) out.f[k] = fabsf(bv) > 1e-8f ? (av / bv) : 0.0f;
    }
    return out;
}

static rmj_lang_val vm_exec_builtin(rmj_builtin_id id, rmj_lang_type ret_t, rmj_lang_val a, rmj_lang_val b, rmj_lang_val c, rmj_lang_val d) {
    rmj_lang_val out;
    memset(&out, 0, sizeof(out));
    out.type = ret_t;
    u32 lanes = vec_lanes(ret_t);

    switch (id) {
        case BI_SIN:   for (u32 k = 0; k < lanes; ++k) out.f[k] = sinf(a.f[k]); return out;
        case BI_COS:   for (u32 k = 0; k < lanes; ++k) out.f[k] = cosf(a.f[k]); return out;
        case BI_TAN:   for (u32 k = 0; k < lanes; ++k) out.f[k] = tanf(a.f[k]); return out;
        case BI_SQRT:  for (u32 k = 0; k < lanes; ++k) out.f[k] = sqrtf(RMJ_MAX(a.f[k], 0.0f)); return out;
        case BI_ABS:   for (u32 k = 0; k < lanes; ++k) out.f[k] = fabsf(a.f[k]); return out;
        case BI_FLOOR: for (u32 k = 0; k < lanes; ++k) out.f[k] = floorf(a.f[k]); return out;
        case BI_FRACT: for (u32 k = 0; k < lanes; ++k) out.f[k] = a.f[k] - floorf(a.f[k]); return out;
        case BI_EXP:   for (u32 k = 0; k < lanes; ++k) out.f[k] = expf(a.f[k]); return out;
        case BI_MIN:   for (u32 k = 0; k < lanes; ++k) out.f[k] = RMJ_MIN(a.f[k], b.f[k]); return out;
        case BI_MAX:   for (u32 k = 0; k < lanes; ++k) out.f[k] = RMJ_MAX(a.f[k], b.f[k]); return out;
        case BI_POW:   for (u32 k = 0; k < lanes; ++k) out.f[k] = powf(RMJ_MAX(a.f[k], 1e-6f), b.f[k]); return out;
        case BI_STEP:  for (u32 k = 0; k < lanes; ++k) out.f[k] = (b.f[k] >= a.f[k]) ? 1.0f : 0.0f; return out;
        case BI_CLAMP:
            for (u32 k = 0; k < lanes; ++k) {
                f32 lo = (b.type == RMJ_LANG_F32) ? b.f[0] : b.f[k];
                f32 hi = (c.type == RMJ_LANG_F32) ? c.f[0] : c.f[k];
                out.f[k] = RMJ_CLAMP(a.f[k], lo, hi);
            }
            return out;
        case BI_MIX:
            for (u32 k = 0; k < lanes; ++k) {
                f32 t = (c.type == RMJ_LANG_F32) ? c.f[0] : c.f[k];
                out.f[k] = a.f[k] + (b.f[k] - a.f[k]) * t;
            }
            return out;
        case BI_SMOOTHSTEP:
            for (u32 k = 0; k < lanes; ++k) {
                f32 e0 = (a.type == RMJ_LANG_F32) ? a.f[0] : a.f[k];
                f32 e1 = (b.type == RMJ_LANG_F32) ? b.f[0] : b.f[k];
                f32 t = RMJ_CLAMP((c.f[k] - e0) / RMJ_MAX(e1 - e0, 1e-6f), 0.0f, 1.0f);
                out.f[k] = t * t * (3.0f - 2.0f * t);
            }
            return out;
        case BI_DOT: {
            u32 n = vec_lanes(a.type);
            f32 s = 0.0f;
            for (u32 k = 0; k < n; ++k) s += a.f[k] * b.f[k];
            out.f[0] = s;
            return out;
        }
        case BI_CROSS:
            out.f[0] = a.f[1] * b.f[2] - a.f[2] * b.f[1];
            out.f[1] = a.f[2] * b.f[0] - a.f[0] * b.f[2];
            out.f[2] = a.f[0] * b.f[1] - a.f[1] * b.f[0];
            return out;
        case BI_LENGTH: {
            u32 n = vec_lanes(a.type);
            f32 s = 0.0f;
            for (u32 k = 0; k < n; ++k) s += a.f[k] * a.f[k];
            out.f[0] = sqrtf(s);
            return out;
        }
        case BI_NORMALIZE: {
            u32 n = vec_lanes(a.type);
            f32 s = 0.0f;
            for (u32 k = 0; k < n; ++k) s += a.f[k] * a.f[k];
            f32 inv = s > 1e-12f ? (1.0f / sqrtf(s)) : 0.0f;
            for (u32 k = 0; k < n; ++k) out.f[k] = a.f[k] * inv;
            return out;
        }
        case BI_FBM2:       out.f[0] = rmj_noise_fbm2(a.f[0], b.f[0], (u32)RMJ_MAX(c.i[0], 1)); return out;
        case BI_RIDGE_FBM2: out.f[0] = rmj_noise_ridge2(a.f[0], b.f[0], (u32)RMJ_MAX(c.i[0], 1)); return out;
        case BI_FBM3:       out.f[0] = rmj_noise_fbm3(a.f[0], b.f[0], c.f[0], (u32)RMJ_MAX(d.i[0], 1)); return out;
        case BI_DUAL_X:     return dual3_to_val(rmj_d3_var_x(a.f[0]));
        case BI_DUAL_Y:     return dual3_to_val(rmj_d3_var_y(a.f[0]));
        case BI_DUAL_Z:     return dual3_to_val(rmj_d3_var_z(a.f[0]));
        case BI_SIN_D:      return dual3_to_val(rmj_d3_sin(val_to_dual3(a)));
        case BI_COS_D:      return dual3_to_val(rmj_d3_cos(val_to_dual3(a)));
        case BI_SQRT_D:     return dual3_to_val(rmj_d3_sqrt(val_to_dual3(a)));
        case BI_ABS_D:      return dual3_to_val(rmj_d3_abs(val_to_dual3(a)));
        case BI_POW_D:      return dual3_to_val(rmj_d3_pow(val_to_dual3(a), b.f[0]));
        case BI_MIN_D:      return dual3_to_val(rmj_d3_min(val_to_dual3(a), val_to_dual3(b)));
        case BI_MAX_D:      return dual3_to_val(rmj_d3_max(val_to_dual3(a), val_to_dual3(b)));
        case BI_CLAMP_D:    return dual3_to_val(rmj_d3_clamp(val_to_dual3(a), b.f[0], c.f[0]));
        case BI_MIX_D:      return dual3_to_val(rmj_d3_mix(val_to_dual3(a), val_to_dual3(b), val_to_dual3(c)));
        case BI_SMOOTHSTEP_D: return dual3_to_val(rmj_d3_smoothstep(a.f[0], b.f[0], val_to_dual3(c)));
        case BI_FBM2_D:     return dual3_to_val(rmj_noise_fbm2_d(val_to_dual3(a), val_to_dual3(b), (u32)RMJ_MAX(c.i[0], 1)));
        case BI_RIDGE_FBM2_D: return dual3_to_val(rmj_noise_ridge2_d(val_to_dual3(a), val_to_dual3(b), (u32)RMJ_MAX(c.i[0], 1)));
        case BI_SDF_SPHERE_D:
            return dual3_to_val(rmj_sdf_sphere_d(rmj_d3_var_x(a.f[0]), rmj_d3_var_y(a.f[1]), rmj_d3_var_z(a.f[2]),
                                                 rmj_v3(b.f[0], b.f[1], b.f[2]), c.f[0]));
        case BI_SDF_BOX_D:
            return dual3_to_val(rmj_sdf_box_d(rmj_d3_var_x(a.f[0]), rmj_d3_var_y(a.f[1]), rmj_d3_var_z(a.f[2]),
                                              rmj_v3(b.f[0], b.f[1], b.f[2])));
        case BI_SDF_SMOOTH_UNION_D:
            return dual3_to_val(rmj_sdf_smooth_union_d(val_to_dual3(a), val_to_dual3(b), c.f[0]));
        case BI_VEC2: out.f[0] = a.f[0]; out.f[1] = b.f[0]; return out;
        case BI_VEC3: out.f[0] = a.f[0]; out.f[1] = b.f[0]; out.f[2] = c.f[0]; return out;
        case BI_VEC4:
        case BI_DUAL3:
            out.f[0] = a.f[0]; out.f[1] = b.f[0]; out.f[2] = c.f[0]; out.f[3] = d.f[0]; return out;
        case BI_TO_F32: out.f[0] = (f32)a.i[0]; return out;
        case BI_TO_I32: out.i[0] = (i32)a.f[0]; out.f[0] = (f32)out.i[0]; return out;
        default: return out;
    }
}

static bool vm_eval_fn_idx(
    const rmj_lang_program* prog,
    u32 fn_idx,
    const rmj_lang_val* args,
    u32 arg_count,
    const rmj_lang_val* param_overrides,
    u32 call_depth,
    rmj_lang_val* out_ret
) {
    if (call_depth > 16U || fn_idx >= prog->func_count) return false;
    const rmj_lang_fn* fn = &prog->funcs[fn_idx];
    if (arg_count != fn->arg_count) return false;

    rmj_lang_val regs[RMJ_LANG_MAX_REGS];
    memset(regs, 0, sizeof(regs));
    for (u32 i = 0; i < arg_count && i < RMJ_LANG_MAX_ARGS; ++i) {
        regs[fn->arg_slots[i]] = args[i];
    }

    u32 pc = fn->bc_start;
    u32 end_pc = fn->bc_start + fn->bc_count;
    u32 steps = 0U;

    while (pc < end_pc && steps++ < 1000000U) {
        const rmj_vm_inst* in = &prog->code[pc];
        switch (in->op) {
            case VM_NOP: pc++; break;
            case VM_LOAD_CONST: {
                rmj_lang_val v;
                memset(&v, 0, sizeof(v));
                v.type = in->type;
                v.i[0] = in->imm_i;
                memcpy(v.f, in->imm_f, sizeof(v.f));
                regs[in->dst] = v;
                pc++;
                break;
            }
            case VM_LOAD_PARAM: {
                u32 pi = (u32)in->imm_i;
                rmj_lang_val pv;
                memset(&pv, 0, sizeof(pv));
                if (pi < prog->param_count) {
                    if (param_overrides) {
                        pv = param_overrides[pi];
                    } else {
                        pv.type = prog->params[pi].type;
                        memcpy(pv.f, prog->params[pi].default_val, sizeof(pv.f));
                        pv.i[0] = prog->params[pi].default_i32;
                    }
                }
                regs[in->dst] = pv;
                pc++;
                break;
            }
            case VM_MOV:
                regs[in->dst] = regs[in->src_a];
                pc++;
                break;
            case VM_NEG: {
                rmj_lang_val v = regs[in->src_a];
                for (u32 k = 0; k < 4U; ++k) { v.f[k] = -v.f[k]; v.i[k] = -v.i[k]; }
                regs[in->dst] = v;
                pc++;
                break;
            }
            case VM_NOT: {
                rmj_lang_val v = regs[in->src_a];
                v.i[0] = v.i[0] ? 0 : 1;
                regs[in->dst] = v;
                pc++;
                break;
            }
            case VM_ADD: case VM_SUB: case VM_MUL: case VM_DIV: case VM_MOD:
                regs[in->dst] = vm_exec_arith(in->op, in->type, regs[in->src_a], regs[in->src_b]);
                pc++;
                break;
            case VM_CMP_LT: case VM_CMP_LE: case VM_CMP_GT: case VM_CMP_GE: case VM_CMP_EQ: case VM_CMP_NEQ: {
                rmj_lang_val a = regs[in->src_a], b = regs[in->src_b];
                bool res = false;
                if (a.type == RMJ_LANG_I32 || a.type == RMJ_LANG_BOOL) {
                    if (in->op == VM_CMP_LT) res = a.i[0] < b.i[0];
                    else if (in->op == VM_CMP_LE) res = a.i[0] <= b.i[0];
                    else if (in->op == VM_CMP_GT) res = a.i[0] > b.i[0];
                    else if (in->op == VM_CMP_GE) res = a.i[0] >= b.i[0];
                    else if (in->op == VM_CMP_EQ) res = a.i[0] == b.i[0];
                    else res = a.i[0] != b.i[0];
                } else {
                    if (in->op == VM_CMP_LT) res = a.f[0] < b.f[0];
                    else if (in->op == VM_CMP_LE) res = a.f[0] <= b.f[0];
                    else if (in->op == VM_CMP_GT) res = a.f[0] > b.f[0];
                    else if (in->op == VM_CMP_GE) res = a.f[0] >= b.f[0];
                    else if (in->op == VM_CMP_EQ) res = a.f[0] == b.f[0];
                    else res = a.f[0] != b.f[0];
                }
                regs[in->dst] = (rmj_lang_val){RMJ_LANG_BOOL, {res ? 1.0f : 0.0f, 0, 0, 0}, {res ? 1 : 0, 0, 0, 0}};
                pc++;
                break;
            }
            case VM_AND: {
                i32 r = (regs[in->src_a].i[0] && regs[in->src_b].i[0]) ? 1 : 0;
                regs[in->dst] = (rmj_lang_val){RMJ_LANG_BOOL, {(f32)r, 0, 0, 0}, {r, 0, 0, 0}};
                pc++;
                break;
            }
            case VM_OR: {
                i32 r = (regs[in->src_a].i[0] || regs[in->src_b].i[0]) ? 1 : 0;
                regs[in->dst] = (rmj_lang_val){RMJ_LANG_BOOL, {(f32)r, 0, 0, 0}, {r, 0, 0, 0}};
                pc++;
                break;
            }
            case VM_EXTRACT: {
                u32 idx = (u32)RMJ_CLAMP(in->imm_i, 0, 3);
                regs[in->dst] = rmj_lang_f32(regs[in->src_a].f[idx]);
                pc++;
                break;
            }
            case VM_DUAL_GRAD: {
                const rmj_lang_val v = regs[in->src_a];
                regs[in->dst] = rmj_lang_vec3(v.f[1], v.f[2], v.f[3]);
                pc++;
                break;
            }
            case VM_BUILTIN:
                regs[in->dst] = vm_exec_builtin(
                    (rmj_builtin_id)in->imm_i, in->type,
                    regs[in->src_a], regs[in->src_b], regs[in->src_c], regs[in->src_d]
                );
                pc++;
                break;
            case VM_CALL: {
                rmj_lang_val sub_ret;
                memset(&sub_ret, 0, sizeof(sub_ret));
                if (!vm_eval_fn_idx(prog, (u32)in->imm_i, &regs[in->src_a], in->src_b, param_overrides, call_depth + 1U, &sub_ret)) {
                    return false;
                }
                regs[in->dst] = sub_ret;
                pc++;
                break;
            }
            case VM_JMP:
                pc = (u32)in->imm_i;
                break;
            case VM_JMP_FALSE:
                pc = (regs[in->src_a].i[0] == 0) ? (u32)in->imm_i : (pc + 1U);
                break;
            case VM_RET:
                if (out_ret) *out_ret = (fn->ret_type == RMJ_LANG_VOID) ? (rmj_lang_val){0} : regs[in->src_a];
                return true;
            default:
                return false;
        }
    }
    return false;
}

bool rmj_lang_vm_eval_kernel(
    const rmj_lang_program* prog,
    const char* kernel_name,
    const rmj_lang_val* args,
    u32 arg_count,
    const rmj_lang_val* param_overrides,
    rmj_lang_val* out_ret
) {
    if (!prog || !kernel_name) return false;
    for (u32 i = 0; i < prog->func_count; ++i) {
        if (strcmp(prog->funcs[i].name, kernel_name) == 0) {
            return vm_eval_fn_idx(prog, i, args, arg_count, param_overrides, 0U, out_ret);
        }
    }
    return false;
}

static const char* vm_op_name(rmj_vm_op op) {
    static const char* names[] = {
        "NOP", "LOAD_CONST", "LOAD_PARAM", "MOV", "NEG", "NOT",
        "ADD", "SUB", "MUL", "DIV", "MOD",
        "CMP_LT", "CMP_LE", "CMP_GT", "CMP_GE", "CMP_EQ", "CMP_NEQ",
        "AND", "OR", "EXTRACT", "DUAL_GRAD", "BUILTIN", "CALL", "JMP", "JMP_FALSE", "RET"
    };
    return ((u32)op < (u32)RMJ_ARRAY_COUNT(names)) ? names[op] : "?";
}

bool rmj_lang_program_disasm(const rmj_lang_program* prog, char* out_buf, size_t buf_cap) {
    if (!prog || !out_buf || buf_cap == 0U) return false;
    size_t w = 0U;
    w += (size_t)snprintf(out_buf + w, buf_cap - w,
                          "; RamanujDSL Module '%s' (%u params, %u funcs, %u vm insts)\n",
                          prog->name, prog->param_count, prog->func_count, prog->code_count);
    for (u32 i = 0; i < prog->param_count && w + 80 < buf_cap; ++i) {
        const rmj_lang_param_desc* pd = &prog->params[i];
        w += (size_t)snprintf(out_buf + w, buf_cap - w,
                              ".param [%u] %-16s : %-5s = %.4f  (range %.3f..%.3f group=\"%s\")\n",
                              pd->slot, pd->name, rmj_lang_type_name(pd->type),
                              pd->type == RMJ_LANG_I32 ? (f32)pd->default_i32 : pd->default_val[0],
                              pd->min_val, pd->max_val, pd->group);
    }
    for (u32 f = 0; f < prog->func_count && w + 80 < buf_cap; ++f) {
        const rmj_lang_fn* fn = &prog->funcs[f];
        w += (size_t)snprintf(out_buf + w, buf_cap - w,
                              "\n%s %s -> %s (regs=%u, insts=%u):\n",
                              fn->is_kernel ? "kernel" : "fn", fn->name,
                              rmj_lang_type_name(fn->ret_type), fn->reg_count, fn->bc_count);
        for (u32 k = 0; k < fn->bc_count && w + 80 < buf_cap; ++k) {
            u32 pc = fn->bc_start + k;
            const rmj_vm_inst* in = &prog->code[pc];
            w += (size_t)snprintf(out_buf + w, buf_cap - w,
                                  "  %04u: %-10s r%-3u r%-3u r%-3u  ; imm=%d f=%.4f\n",
                                  pc, vm_op_name(in->op), in->dst, in->src_a, in->src_b,
                                  in->imm_i, in->imm_f[0]);
        }
    }
    return true;
}
