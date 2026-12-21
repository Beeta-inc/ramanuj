#include "lang_internal.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct str_buf {
    char* data;
    size_t len;
    size_t cap;
    bool overflow;
} str_buf;

static void sb_printf(str_buf* b, const char* fmt, ...) {
    if (!b || b->overflow || b->len >= b->cap) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b->data + b->len, b->cap - b->len, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= (b->cap - b->len)) {
        b->overflow = true;
        if (b->cap > 0U) b->data[b->cap - 1U] = '\0';
        b->len = b->cap;
    } else {
        b->len += (size_t)n;
    }
}

static const char* glsl_type_name(rmj_lang_type t) {
    switch (t) {
        case RMJ_LANG_VOID:  return "void";
        case RMJ_LANG_F32:   return "float";
        case RMJ_LANG_I32:   return "int";
        case RMJ_LANG_BOOL:  return "bool";
        case RMJ_LANG_VEC2:  return "vec2";
        case RMJ_LANG_VEC3:  return "vec3";
        case RMJ_LANG_VEC4:  return "vec4";
        case RMJ_LANG_DUAL3: return "vec4";
        default:             return "float";
    }
}

static const char* tok_op_glsl(rmj_tok_kind k) {
    switch (k) {
        case TOK_PLUS:    return "+";
        case TOK_MINUS:   return "-";
        case TOK_STAR:    return "*";
        case TOK_SLASH:   return "/";
        case TOK_PERCENT: return "%";
        case TOK_EQ:      return "==";
        case TOK_NEQ:     return "!=";
        case TOK_LT:      return "<";
        case TOK_LE:      return "<=";
        case TOK_GT:      return ">";
        case TOK_GE:      return ">=";
        case TOK_AND_AND: return "&&";
        case TOK_OR_OR:   return "||";
        case TOK_ASSIGN:  return "=";
        case TOK_PLUS_EQ:  return "+=";
        case TOK_MINUS_EQ: return "-=";
        case TOK_STAR_EQ:  return "*=";
        case TOK_SLASH_EQ: return "/=";
        default:           return "+";
    }
}

static void emit_expr_glsl(str_buf* b, const rmj_ast_node* e) {
    if (!e) { sb_printf(b, "0.0"); return; }
    switch (e->kind) {
        case AST_LITERAL:
            if (e->val_type == RMJ_LANG_I32) sb_printf(b, "%d", e->u.lit.i[0]);
            else if (e->val_type == RMJ_LANG_BOOL) sb_printf(b, "%s", e->u.lit.i[0] ? "true" : "false");
            else sb_printf(b, "%.6ff", e->u.lit.f[0]);
            break;
        case AST_VAR_REF:
            sb_printf(b, "l_%s", e->u.var.name);
            break;
        case AST_PARAM_REF:
            sb_printf(b, "u_%s", e->u.var.name);
            break;
        case AST_UNARY:
            sb_printf(b, "(%s", e->u.unary.op == TOK_BANG ? "!" : "-");
            emit_expr_glsl(b, e->u.unary.rhs);
            sb_printf(b, ")");
            break;
        case AST_BINARY: {
            rmj_lang_type lt = e->u.binary.lhs ? e->u.binary.lhs->val_type : RMJ_LANG_F32;
            rmj_lang_type rt = e->u.binary.rhs ? e->u.binary.rhs->val_type : RMJ_LANG_F32;
            if (e->val_type == RMJ_LANG_DUAL3 &&
                (e->u.binary.op == TOK_STAR || e->u.binary.op == TOK_SLASH) &&
                lt == RMJ_LANG_DUAL3 && rt == RMJ_LANG_DUAL3) {
                sb_printf(b, "%s(", e->u.binary.op == TOK_STAR ? "rmj_d3_mul" : "rmj_d3_div");
                emit_expr_glsl(b, e->u.binary.lhs);
                sb_printf(b, ", ");
                emit_expr_glsl(b, e->u.binary.rhs);
                sb_printf(b, ")");
            } else if (e->val_type == RMJ_LANG_DUAL3 &&
                       (e->u.binary.op == TOK_PLUS || e->u.binary.op == TOK_MINUS) &&
                       (lt != RMJ_LANG_DUAL3 || rt != RMJ_LANG_DUAL3)) {
                sb_printf(b, "(");
                if (lt == RMJ_LANG_F32) sb_printf(b, "vec4("), emit_expr_glsl(b, e->u.binary.lhs), sb_printf(b, ", 0.0, 0.0, 0.0)");
                else emit_expr_glsl(b, e->u.binary.lhs);
                sb_printf(b, " %s ", tok_op_glsl(e->u.binary.op));
                if (rt == RMJ_LANG_F32) sb_printf(b, "vec4("), emit_expr_glsl(b, e->u.binary.rhs), sb_printf(b, ", 0.0, 0.0, 0.0)");
                else emit_expr_glsl(b, e->u.binary.rhs);
                sb_printf(b, ")");
            } else if (e->val_type == RMJ_LANG_DUAL3 && e->u.binary.op == TOK_SLASH && lt == RMJ_LANG_F32) {
                sb_printf(b, "rmj_d3_div(vec4(");
                emit_expr_glsl(b, e->u.binary.lhs);
                sb_printf(b, ", 0.0, 0.0, 0.0), ");
                emit_expr_glsl(b, e->u.binary.rhs);
                sb_printf(b, ")");
            } else {
                sb_printf(b, "(");
                emit_expr_glsl(b, e->u.binary.lhs);
                sb_printf(b, " %s ", tok_op_glsl(e->u.binary.op));
                emit_expr_glsl(b, e->u.binary.rhs);
                sb_printf(b, ")");
            }
            break;
        }
        case AST_FIELD:
            emit_expr_glsl(b, e->u.field.base);
            if (e->u.field.base && e->u.field.base->val_type == RMJ_LANG_DUAL3) {
                if (e->u.field.comp_idx == 4) sb_printf(b, ".yzw");
                else if (e->u.field.comp_idx == 0) sb_printf(b, ".x");
                else if (e->u.field.comp_idx == 1) sb_printf(b, ".y");
                else if (e->u.field.comp_idx == 2) sb_printf(b, ".z");
                else sb_printf(b, ".w");
            } else {
                sb_printf(b, ".%s", e->u.field.field);
            }
            break;
        case AST_CALL: {
            if (e->u.call.user_fn_idx >= 0) {
                sb_printf(b, "fn_%s(", e->u.call.callee);
            } else {
                const char* fn = e->u.call.callee;
                switch (e->u.call.builtin) {
                    case BI_FBM2:            fn = "rmj_fbm2"; break;
                    case BI_RIDGE_FBM2:      fn = "rmj_ridge_fbm2"; break;
                    case BI_FBM3:            fn = "rmj_fbm3"; break;
                    case BI_DUAL_X:          fn = "rmj_d3_var_x"; break;
                    case BI_DUAL_Y:          fn = "rmj_d3_var_y"; break;
                    case BI_DUAL_Z:          fn = "rmj_d3_var_z"; break;
                    case BI_SIN_D:           fn = "rmj_d3_sin"; break;
                    case BI_COS_D:           fn = "rmj_d3_cos"; break;
                    case BI_SQRT_D:          fn = "rmj_d3_sqrt"; break;
                    case BI_ABS_D:           fn = "rmj_d3_abs"; break;
                    case BI_POW_D:           fn = "rmj_d3_pow"; break;
                    case BI_MIN_D:           fn = "rmj_d3_min"; break;
                    case BI_MAX_D:           fn = "rmj_d3_max"; break;
                    case BI_CLAMP_D:         fn = "rmj_d3_clamp"; break;
                    case BI_MIX_D:           fn = "rmj_d3_mix"; break;
                    case BI_SMOOTHSTEP_D:    fn = "rmj_d3_smoothstep"; break;
                    case BI_FBM2_D:          fn = "rmj_noise_fbm2_d"; break;
                    case BI_RIDGE_FBM2_D:    fn = "rmj_noise_ridge2_d"; break;
                    case BI_SDF_SPHERE_D:    fn = "rmj_sdf_sphere_d"; break;
                    case BI_SDF_BOX_D:       fn = "rmj_sdf_box_d"; break;
                    case BI_SDF_SMOOTH_UNION_D: fn = "rmj_sdf_smooth_union_d"; break;
                    case BI_DUAL3:           fn = "vec4"; break;
                    case BI_TO_F32:          fn = "float"; break;
                    case BI_TO_I32:          fn = "int"; break;
                    default: break;
                }
                sb_printf(b, "%s(", fn);
            }
            for (u32 i = 0; i < e->u.call.arg_count; ++i) {
                if (i > 0U) sb_printf(b, ", ");
                emit_expr_glsl(b, e->u.call.args[i]);
            }
            sb_printf(b, ")");
            break;
        }
        default:
            sb_printf(b, "0.0");
            break;
    }
}

static void emit_indent(str_buf* b, u32 depth) {
    for (u32 i = 0; i < depth; ++i) sb_printf(b, "  ");
}

static void emit_stmt_glsl(str_buf* b, const rmj_ast_node* s, u32 depth) {
    if (!s) return;
    switch (s->kind) {
        case AST_BLOCK:
            for (u32 i = 0; i < s->u.block.stmt_count; ++i) {
                emit_stmt_glsl(b, s->u.block.stmts[i], depth);
            }
            break;
        case AST_LET:
            emit_indent(b, depth);
            sb_printf(b, "%s l_%s = ", glsl_type_name(s->u.let_stmt.decl_type), s->u.let_stmt.name);
            emit_expr_glsl(b, s->u.let_stmt.init);
            sb_printf(b, ";\n");
            break;
        case AST_ASSIGN:
            emit_indent(b, depth);
            sb_printf(b, "l_%s %s ", s->u.assign.name, tok_op_glsl(s->u.assign.op));
            emit_expr_glsl(b, s->u.assign.rhs);
            sb_printf(b, ";\n");
            break;
        case AST_EXPR_STMT:
            emit_indent(b, depth);
            emit_expr_glsl(b, s->u.ret_stmt.expr);
            sb_printf(b, ";\n");
            break;
        case AST_RETURN:
            emit_indent(b, depth);
            if (s->u.ret_stmt.expr) {
                sb_printf(b, "return ");
                emit_expr_glsl(b, s->u.ret_stmt.expr);
                sb_printf(b, ";\n");
            } else {
                sb_printf(b, "return;\n");
            }
            break;
        case AST_IF:
            emit_indent(b, depth);
            sb_printf(b, "if (");
            emit_expr_glsl(b, s->u.if_stmt.cond);
            sb_printf(b, ") {\n");
            emit_stmt_glsl(b, s->u.if_stmt.then_b, depth + 1U);
            emit_indent(b, depth);
            sb_printf(b, "}");
            if (s->u.if_stmt.else_b) {
                sb_printf(b, " else {\n");
                emit_stmt_glsl(b, s->u.if_stmt.else_b, depth + 1U);
                emit_indent(b, depth);
                sb_printf(b, "}\n");
            } else {
                sb_printf(b, "\n");
            }
            break;
        case AST_WHILE:
            emit_indent(b, depth);
            sb_printf(b, "while (");
            emit_expr_glsl(b, s->u.while_stmt.cond);
            sb_printf(b, ") {\n");
            emit_stmt_glsl(b, s->u.while_stmt.body, depth + 1U);
            emit_indent(b, depth);
            sb_printf(b, "}\n");
            break;
        case AST_FOR:
            emit_indent(b, depth);
            sb_printf(b, "{\n");
            emit_stmt_glsl(b, s->u.for_stmt.init, depth + 1U);
            emit_indent(b, depth + 1U);
            sb_printf(b, "while (");
            emit_expr_glsl(b, s->u.for_stmt.cond);
            sb_printf(b, ") {\n");
            emit_stmt_glsl(b, s->u.for_stmt.body, depth + 2U);
            emit_stmt_glsl(b, s->u.for_stmt.step, depth + 2U);
            emit_indent(b, depth + 1U);
            sb_printf(b, "}\n");
            emit_indent(b, depth);
            sb_printf(b, "}\n");
            break;
        case AST_BREAK:
            emit_indent(b, depth); sb_printf(b, "break;\n"); break;
        case AST_CONTINUE:
            emit_indent(b, depth); sb_printf(b, "continue;\n"); break;
        default:
            break;
    }
}

static const char* g_glsl_math_prelude =
    "#version 430 core\n"
    "layout(local_size_x = 16, local_size_y = 16, local_size_z = 1) in;\n"
    "layout(std430, binding = 0) writeonly buffer OutField { vec4 out_vals[]; };\n"
    "uniform uvec2 uGridDim;\n"
    "uniform vec2  uOrigin;\n"
    "uniform float uCellSize;\n"
    "vec4 rmj_d3_var_x(float x) { return vec4(x, 1.0, 0.0, 0.0); }\n"
    "vec4 rmj_d3_var_y(float y) { return vec4(y, 0.0, 1.0, 0.0); }\n"
    "vec4 rmj_d3_var_z(float z) { return vec4(z, 0.0, 0.0, 1.0); }\n"
    "vec4 rmj_d3_mul(vec4 a, vec4 b) { return vec4(a.x * b.x, a.yzw * b.x + a.x * b.yzw); }\n"
    "vec4 rmj_d3_div(vec4 a, vec4 b) { float d = abs(b.x) > 1e-8 ? b.x : 1e-8; return vec4(a.x / d, (a.yzw * b.x - a.x * b.yzw) / (d * d)); }\n"
    "vec4 rmj_d3_sin(vec4 a) { return vec4(sin(a.x), cos(a.x) * a.yzw); }\n"
    "vec4 rmj_d3_cos(vec4 a) { return vec4(cos(a.x), -sin(a.x) * a.yzw); }\n"
    "vec4 rmj_d3_sqrt(vec4 a) { float s = sqrt(max(a.x, 1e-8)); return vec4(sqrt(max(a.x, 0.0)), (0.5 / s) * a.yzw); }\n"
    "vec4 rmj_d3_abs(vec4 a) { float s = a.x > 0.0 ? 1.0 : (a.x < 0.0 ? -1.0 : 0.0); return vec4(abs(a.x), s * a.yzw); }\n"
    "vec4 rmj_d3_pow(vec4 a, float e) { float b = max(a.x, 1e-6); return vec4(pow(b, e), e * pow(b, e - 1.0) * a.yzw); }\n"
    "vec4 rmj_d3_min(vec4 a, vec4 b) { return a.x <= b.x ? a : b; }\n"
    "vec4 rmj_d3_max(vec4 a, vec4 b) { return a.x >= b.x ? a : b; }\n"
    "vec4 rmj_d3_clamp(vec4 x, float lo, float hi) { if (x.x <= lo) return vec4(lo, 0.0, 0.0, 0.0); if (x.x >= hi) return vec4(hi, 0.0, 0.0, 0.0); return x; }\n"
    "vec4 rmj_d3_mix(vec4 a, vec4 b, vec4 t) { return a + rmj_d3_mul(b - a, t); }\n"
    "vec4 rmj_d3_smoothstep(float e0, float e1, vec4 x) {\n"
    "  vec4 t = rmj_d3_clamp((x - vec4(e0, 0, 0, 0)) * (1.0 / max(e1 - e0, 1e-6)), 0.0, 1.0);\n"
    "  return rmj_d3_mul(rmj_d3_mul(t, t), vec4(3.0, 0, 0, 0) - 2.0 * t);\n"
    "}\n"
    "float rmj_hash2i(int ix, int iy) {\n"
    "  uint h = uint(ix) * 374761393u + uint(iy) * 668265263u;\n"
    "  h = (h ^ (h >> 13u)) * 1274126177u;\n"
    "  h ^= (h >> 16u);\n"
    "  return float(h & 0x00FFFFFFu) / 16777215.0;\n"
    "}\n"
    "float rmj_hash3i(int ix, int iy, int iz) {\n"
    "  uint h = uint(ix) * 374761393u + uint(iy) * 668265263u + uint(iz) * 2147483647u;\n"
    "  h = (h ^ (h >> 13u)) * 1274126177u;\n"
    "  h ^= (h >> 16u);\n"
    "  return float(h & 0x00FFFFFFu) / 16777215.0;\n"
    "}\n"
    "vec4 rmj_vnoise2_d(vec4 px, vec4 py) {\n"
    "  float fx0 = floor(px.x), fy0 = floor(py.x);\n"
    "  int ix = int(fx0), iy = int(fy0);\n"
    "  vec4 fx = px - vec4(fx0, 0, 0, 0), fy = py - vec4(fy0, 0, 0, 0);\n"
    "  vec4 fx3 = rmj_d3_mul(fx, rmj_d3_mul(fx, fx));\n"
    "  vec4 ux = rmj_d3_mul(fx3, vec4(10,0,0,0) + rmj_d3_mul(fx, vec4(-15,0,0,0) + 6.0 * fx));\n"
    "  vec4 fy3 = rmj_d3_mul(fy, rmj_d3_mul(fy, fy));\n"
    "  vec4 uy = rmj_d3_mul(fy3, vec4(10,0,0,0) + rmj_d3_mul(fy, vec4(-15,0,0,0) + 6.0 * fy));\n"
    "  vec4 r0 = rmj_d3_mix(vec4(rmj_hash2i(ix, iy), 0,0,0), vec4(rmj_hash2i(ix + 1, iy), 0,0,0), ux);\n"
    "  vec4 r1 = rmj_d3_mix(vec4(rmj_hash2i(ix, iy + 1), 0,0,0), vec4(rmj_hash2i(ix + 1, iy + 1), 0,0,0), ux);\n"
    "  return rmj_d3_mix(r0, r1, uy);\n"
    "}\n"
    "vec4 rmj_noise_fbm2_d(vec4 px, vec4 py, int oct) {\n"
    "  int n = clamp(oct, 1, 10); vec4 sum = vec4(0.0); float amp = 0.5; float norm = 0.0;\n"
    "  vec4 qx = px, qy = py;\n"
    "  for (int i = 0; i < n; ++i) {\n"
    "    sum += rmj_vnoise2_d(qx, qy) * amp; norm += amp; amp *= 0.5;\n"
    "    vec4 nx = qx * 1.616 - qy * 1.212; vec4 ny = qx * 1.212 + qy * 1.616;\n"
    "    qx = nx + vec4(13.7, 0, 0, 0); qy = ny - vec4(7.3, 0, 0, 0);\n"
    "  }\n"
    "  return sum / max(norm, 1.0);\n"
    "}\n"
    "vec4 rmj_noise_ridge2_d(vec4 px, vec4 py, int oct) {\n"
    "  int n = clamp(oct, 1, 10); vec4 sum = vec4(0.0); float amp = 0.5; float norm = 0.0;\n"
    "  vec4 qx = px, qy = py;\n"
    "  for (int i = 0; i < n; ++i) {\n"
    "    vec4 sn = rmj_vnoise2_d(qx, qy) * 2.0 - vec4(1.0, 0, 0, 0);\n"
    "    vec4 r = vec4(1.0, 0, 0, 0) - rmj_d3_abs(sn); r = rmj_d3_mul(r, r);\n"
    "    sum += r * amp; norm += amp; amp *= 0.5;\n"
    "    vec4 nx = qx * 1.616 - qy * 1.212; vec4 ny = qx * 1.212 + qy * 1.616;\n"
    "    qx = nx + vec4(11.3, 0, 0, 0); qy = ny - vec4(5.9, 0, 0, 0);\n"
    "  }\n"
    "  return sum / max(norm, 1.0);\n"
    "}\n"
    "float rmj_fbm2(float x, float y, int oct) { return rmj_noise_fbm2_d(vec4(x,0,0,0), vec4(y,0,0,0), oct).x; }\n"
    "float rmj_ridge_fbm2(float x, float y, int oct) { return rmj_noise_ridge2_d(vec4(x,0,0,0), vec4(y,0,0,0), oct).x; }\n"
    "float rmj_fbm3(float x, float y, float z, int oct) {\n"
    "  int n = clamp(oct, 1, 10); float sum = 0.0, amp = 0.5, norm = 0.0; vec3 q = vec3(x, y, z);\n"
    "  for (int i = 0; i < n; ++i) {\n"
    "    vec3 fl = floor(q); ivec3 ip = ivec3(fl); vec3 f = q - fl;\n"
    "    vec3 u = f*f*f*(10.0 + f*(-15.0 + 6.0*f));\n"
    "    float v00 = mix(rmj_hash3i(ip.x, ip.y, ip.z), rmj_hash3i(ip.x+1, ip.y, ip.z), u.x);\n"
    "    float v10 = mix(rmj_hash3i(ip.x, ip.y+1, ip.z), rmj_hash3i(ip.x+1, ip.y+1, ip.z), u.x);\n"
    "    float v01 = mix(rmj_hash3i(ip.x, ip.y, ip.z+1), rmj_hash3i(ip.x+1, ip.y, ip.z+1), u.x);\n"
    "    float v11 = mix(rmj_hash3i(ip.x, ip.y+1, ip.z+1), rmj_hash3i(ip.x+1, ip.y+1, ip.z+1), u.x);\n"
    "    sum += mix(mix(v00, v10, u.y), mix(v01, v11, u.y), u.z) * amp; norm += amp; amp *= 0.5;\n"
    "    q = q * 2.02 + vec3(13.7, -7.3, 5.1);\n"
    "  }\n"
    "  return sum / max(norm, 1.0);\n"
    "}\n"
    "vec4 rmj_sdf_sphere_d(vec3 p, vec3 c, float r) {\n"
    "  vec4 dx = rmj_d3_var_x(p.x) - vec4(c.x,0,0,0); vec4 dy = rmj_d3_var_y(p.y) - vec4(c.y,0,0,0); vec4 dz = rmj_d3_var_z(p.z) - vec4(c.z,0,0,0);\n"
    "  return rmj_d3_sqrt(rmj_d3_mul(dx,dx) + rmj_d3_mul(dy,dy) + rmj_d3_mul(dz,dz)) - vec4(r,0,0,0);\n"
    "}\n"
    "vec4 rmj_sdf_box_d(vec3 p, vec3 b) {\n"
    "  vec4 qx = rmj_d3_abs(rmj_d3_var_x(p.x)) - vec4(b.x,0,0,0);\n"
    "  vec4 qy = rmj_d3_abs(rmj_d3_var_y(p.y)) - vec4(b.y,0,0,0);\n"
    "  vec4 qz = rmj_d3_abs(rmj_d3_var_z(p.z)) - vec4(b.z,0,0,0);\n"
    "  vec4 ox = rmj_d3_max(qx, vec4(0.0)), oy = rmj_d3_max(qy, vec4(0.0)), oz = rmj_d3_max(qz, vec4(0.0));\n"
    "  vec4 od = rmj_d3_sqrt(rmj_d3_mul(ox,ox) + rmj_d3_mul(oy,oy) + rmj_d3_mul(oz,oz));\n"
    "  vec4 id = rmj_d3_min(rmj_d3_max(qx, rmj_d3_max(qy, qz)), vec4(0.0));\n"
    "  return od + id;\n"
    "}\n"
    "vec4 rmj_sdf_smooth_union_d(vec4 a, vec4 b, float k) {\n"
    "  if (k <= 1e-5) return rmj_d3_min(a, b);\n"
    "  vec4 h = rmj_d3_clamp(vec4(0.5,0,0,0) + (b - a) * (0.5 / k), 0.0, 1.0);\n"
    "  return rmj_d3_mix(b, a, h) - k * rmj_d3_mul(h, vec4(1.0,0,0,0) - h);\n"
    "}\n";

bool rmj_lang_emit_glsl430(
    const rmj_lang_program* prog,
    const char* kernel_name,
    char* out_buf,
    size_t buf_cap
) {
    if (!prog || !out_buf || buf_cap == 0U) return false;
    const rmj_lang_fn* target_k = NULL;
    for (u32 i = 0; i < prog->func_count; ++i) {
        if (kernel_name && strcmp(prog->funcs[i].name, kernel_name) == 0) {
            target_k = &prog->funcs[i];
            break;
        }
        if (!kernel_name && prog->funcs[i].is_kernel) {
            target_k = &prog->funcs[i];
            break;
        }
    }
    if (!target_k && prog->func_count > 0U) target_k = &prog->funcs[prog->func_count - 1U];
    if (!target_k) return false;

    str_buf sb = { out_buf, 0U, buf_cap, false };
    sb_printf(&sb, "%s", g_glsl_math_prelude);

    for (u32 i = 0; i < prog->param_count; ++i) {
        const rmj_lang_param_desc* pd = &prog->params[i];
        sb_printf(&sb, "uniform %s u_%s;\n", glsl_type_name(pd->type), pd->name);
    }
    sb_printf(&sb, "\n");

    for (u32 f = 0; f < prog->func_count; ++f) {
        const rmj_lang_fn* fn = &prog->funcs[f];
        sb_printf(&sb, "%s fn_%s(", glsl_type_name(fn->ret_type), fn->name);
        for (u32 a = 0; a < fn->arg_count; ++a) {
            if (a > 0U) sb_printf(&sb, ", ");
            sb_printf(&sb, "%s l_%s", glsl_type_name(fn->arg_types[a]), fn->arg_names[a]);
        }
        sb_printf(&sb, ") {\n");
        emit_stmt_glsl(&sb, fn->body, 1U);
        sb_printf(&sb, "}\n\n");
    }

    sb_printf(&sb, "void main() {\n");
    sb_printf(&sb, "  uvec2 gid = gl_GlobalInvocationID.xy;\n");
    sb_printf(&sb, "  if (gid.x >= uGridDim.x || gid.y >= uGridDim.y) return;\n");
    sb_printf(&sb, "  vec2 wp = uOrigin + vec2(gid) * uCellSize;\n");
    sb_printf(&sb, "  uint idx = gid.y * uGridDim.x + gid.x;\n");
    if (target_k->arg_count == 1U && target_k->arg_types[0] == RMJ_LANG_VEC2) {
        if (target_k->ret_type == RMJ_LANG_DUAL3 || target_k->ret_type == RMJ_LANG_VEC4) {
            sb_printf(&sb, "  out_vals[idx] = fn_%s(wp);\n", target_k->name);
        } else if (target_k->ret_type == RMJ_LANG_VEC3) {
            sb_printf(&sb, "  out_vals[idx] = vec4(fn_%s(wp), 1.0);\n", target_k->name);
        } else if (target_k->ret_type == RMJ_LANG_VEC2) {
            sb_printf(&sb, "  out_vals[idx] = vec4(fn_%s(wp), 0.0, 1.0);\n", target_k->name);
        } else {
            sb_printf(&sb, "  out_vals[idx] = vec4(float(fn_%s(wp)), 0.0, 0.0, 1.0);\n", target_k->name);
        }
    } else if (target_k->arg_count == 0U && target_k->ret_type != RMJ_LANG_VOID) {
        sb_printf(&sb, "  out_vals[idx] = vec4(float(fn_%s()), 0.0, 0.0, 1.0);\n", target_k->name);
    } else {
        sb_printf(&sb, "  out_vals[idx] = vec4(wp, 0.0, 1.0);\n");
    }
    sb_printf(&sb, "}\n");
    return !sb.overflow;
}
