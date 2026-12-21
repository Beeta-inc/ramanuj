#include "lang_internal.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct kw_entry {
    const char* name;
    rmj_tok_kind kind;
} kw_entry;

static const kw_entry g_keywords[] = {
    {"let",      TOK_KW_LET},
    {"fn",       TOK_KW_FN},
    {"kernel",   TOK_KW_KERNEL},
    {"if",       TOK_KW_IF},
    {"else",     TOK_KW_ELSE},
    {"while",    TOK_KW_WHILE},
    {"for",      TOK_KW_FOR},
    {"return",   TOK_KW_RETURN},
    {"break",    TOK_KW_BREAK},
    {"continue", TOK_KW_CONTINUE},
    {"true",     TOK_KW_TRUE},
    {"false",    TOK_KW_FALSE},
    {"void",     TOK_KW_VOID},
    {"f32",      TOK_KW_F32},
    {"i32",      TOK_KW_I32},
    {"bool",     TOK_KW_BOOL},
    {"vec2",     TOK_KW_VEC2},
    {"vec3",     TOK_KW_VEC3},
    {"vec4",     TOK_KW_VEC4},
    {"dual3",    TOK_KW_DUAL3}
};

static void emit_lex_err(
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count,
    u32 line,
    u32 col,
    const char* msg
) {
    if (!diags || !diag_count || *diag_count >= max_diags) return;
    rmj_lang_diag* d = &diags[(*diag_count)++];
    d->line = line;
    d->col = col;
    d->is_error = true;
    snprintf(d->message, sizeof(d->message), "%s", msg);
}

static rmj_tok_kind lookup_keyword(const char* s, u32 len) {
    for (u32 i = 0; i < (u32)RMJ_ARRAY_COUNT(g_keywords); ++i) {
        if (strlen(g_keywords[i].name) == len && memcmp(s, g_keywords[i].name, len) == 0) {
            return g_keywords[i].kind;
        }
    }
    return TOK_IDENT;
}

bool rmj_lang_lex_all(
    const char* src,
    rmj_arena* arena,
    rmj_token** out_toks,
    u32* out_count,
    rmj_lang_diag* diags,
    u32 max_diags,
    u32* diag_count
) {
    if (!src || !arena || !out_toks || !out_count) return false;

    size_t src_len = strlen(src);
    u32 cap = (u32)(src_len / 2U + 64U);
    rmj_token* toks = RMJ_ARENA_PUSH_ARRAY(arena, rmj_token, cap);
    if (!toks) return false;

    u32 count = 0U;
    u32 line = 1U;
    u32 col = 1U;
    const char* p = src;
    bool ok = true;

    while (*p != '\0') {
        char c = *p;
        if (c == ' ' || c == '\t' || c == '\r') {
            p++; col++;
            continue;
        }
        if (c == '\n') {
            p++; line++; col = 1U;
            continue;
        }
        if (c == '/' && p[1] == '/') {
            while (*p != '\0' && *p != '\n') { p++; col++; }
            continue;
        }
        if (c == '/' && p[1] == '*') {
            u32 start_l = line, start_c = col;
            p += 2; col += 2;
            while (*p != '\0' && !(p[0] == '*' && p[1] == '/')) {
                if (*p == '\n') { line++; col = 1U; p++; }
                else { p++; col++; }
            }
            if (*p == '\0') {
                emit_lex_err(diags, max_diags, diag_count, start_l, start_c, "Unterminated block comment");
                ok = false;
                break;
            }
            p += 2; col += 2;
            continue;
        }

        if (count + 2U >= cap) {
            u32 new_cap = cap * 2U;
            rmj_token* grown = RMJ_ARENA_PUSH_ARRAY(arena, rmj_token, new_cap);
            if (!grown) return false;
            memcpy(grown, toks, sizeof(rmj_token) * count);
            toks = grown;
            cap = new_cap;
        }

        rmj_token tok;
        memset(&tok, 0, sizeof(tok));
        tok.text = p;
        tok.line = line;
        tok.col = col;

        if (isalpha((unsigned char)c) || c == '_') {
            const char* start = p;
            while (isalnum((unsigned char)*p) || *p == '_') { p++; col++; }
            tok.len = (u32)(p - start);
            tok.kind = lookup_keyword(start, tok.len);
            toks[count++] = tok;
            continue;
        }

        if (isdigit((unsigned char)c) || (c == '.' && isdigit((unsigned char)p[1]))) {
            const char* start = p;
            bool is_float = (c == '.');
            while (isdigit((unsigned char)*p)) { p++; col++; }
            if (*p == '.') {
                is_float = true;
                p++; col++;
                while (isdigit((unsigned char)*p)) { p++; col++; }
            }
            if (*p == 'e' || *p == 'E') {
                is_float = true;
                p++; col++;
                if (*p == '+' || *p == '-') { p++; col++; }
                while (isdigit((unsigned char)*p)) { p++; col++; }
            }
            if (*p == 'f' || *p == 'F') {
                is_float = true;
                p++; col++;
            }
            tok.len = (u32)(p - start);
            char num_buf[64];
            u32 copy_n = tok.len < sizeof(num_buf) - 1U ? tok.len : (u32)(sizeof(num_buf) - 1U);
            memcpy(num_buf, start, copy_n);
            num_buf[copy_n] = '\0';
            if (is_float) {
                tok.kind = TOK_FLOAT;
                tok.float_val = strtof(num_buf, NULL);
            } else {
                tok.kind = TOK_INT;
                tok.int_val = (i32)strtol(num_buf, NULL, 10);
                tok.float_val = (f32)tok.int_val;
            }
            toks[count++] = tok;
            continue;
        }

        if (c == '"') {
            p++; col++;
            const char* start = p;
            while (*p != '\0' && *p != '"' && *p != '\n') { p++; col++; }
            if (*p != '"') {
                emit_lex_err(diags, max_diags, diag_count, tok.line, tok.col, "Unterminated string literal");
                ok = false;
                break;
            }
            tok.kind = TOK_STRING;
            tok.text = start;
            tok.len = (u32)(p - start);
            p++; col++;
            toks[count++] = tok;
            continue;
        }

        /* Two-character operators */
        if (c == '-' && p[1] == '>') { tok.kind = TOK_ARROW;    tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '=' && p[1] == '=') { tok.kind = TOK_EQ;       tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '!' && p[1] == '=') { tok.kind = TOK_NEQ;      tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '<' && p[1] == '=') { tok.kind = TOK_LE;       tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '>' && p[1] == '=') { tok.kind = TOK_GE;       tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '&' && p[1] == '&') { tok.kind = TOK_AND_AND;  tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '|' && p[1] == '|') { tok.kind = TOK_OR_OR;    tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '+' && p[1] == '=') { tok.kind = TOK_PLUS_EQ;  tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '-' && p[1] == '=') { tok.kind = TOK_MINUS_EQ; tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '*' && p[1] == '=') { tok.kind = TOK_STAR_EQ;  tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }
        if (c == '/' && p[1] == '=') { tok.kind = TOK_SLASH_EQ; tok.len = 2; p += 2; col += 2; toks[count++] = tok; continue; }

        /* Single-character punctuation */
        tok.len = 1;
        switch (c) {
            case '@': tok.kind = TOK_AT;      break;
            case '(': tok.kind = TOK_LPAREN;  break;
            case ')': tok.kind = TOK_RPAREN;  break;
            case '{': tok.kind = TOK_LBRACE;  break;
            case '}': tok.kind = TOK_RBRACE;  break;
            case ',': tok.kind = TOK_COMMA;   break;
            case ':': tok.kind = TOK_COLON;   break;
            case ';': tok.kind = TOK_SEMI;    break;
            case '.': tok.kind = TOK_DOT;     break;
            case '+': tok.kind = TOK_PLUS;    break;
            case '-': tok.kind = TOK_MINUS;   break;
            case '*': tok.kind = TOK_STAR;    break;
            case '/': tok.kind = TOK_SLASH;   break;
            case '%': tok.kind = TOK_PERCENT; break;
            case '!': tok.kind = TOK_BANG;    break;
            case '=': tok.kind = TOK_ASSIGN;  break;
            case '<': tok.kind = TOK_LT;      break;
            case '>': tok.kind = TOK_GT;      break;
            default: {
                char msg[64];
                snprintf(msg, sizeof(msg), "Unexpected character '%c'", c);
                emit_lex_err(diags, max_diags, diag_count, line, col, msg);
                ok = false;
                tok.kind = TOK_ERR;
                break;
            }
        }
        p++; col++;
        toks[count++] = tok;
    }

    rmj_token eof_tok;
    memset(&eof_tok, 0, sizeof(eof_tok));
    eof_tok.kind = TOK_EOF;
    eof_tok.line = line;
    eof_tok.col = col;
    toks[count++] = eof_tok;

    *out_toks = toks;
    *out_count = count;
    return ok;
}
