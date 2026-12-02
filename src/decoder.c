/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * decoder.c -- fuse map decompiler for Altera MAX 5000 (EPM5016 to EPM5192) and, with
 * max9000.h, MAX 9000 (EPM9320, EPM9320A).
 * Copyright (C) DARKSOFT
 *
 * Reads a JEDEC file or a POF. Writes the equations of every logic cell and the pin
 * use, a design and assignment file for MAX+PLUS II with every pin and logic cell in
 * place, or the same fuses in the other file format.
 *
 * The parts (tables in tables.h):
 *   - A logic cell has ten product terms. A term is a row of fuses, one per array
 *     line. Fuse 0 = connected. All fuses 0: constant 0. All fuses 1: constant 1.
 *   - Terms 1-3 are OR-ed, the sum is XOR-ed with term 0. Term 4 is the preset and
 *     term 5 the clear of the register, both active low. Term 6 is the clock.
 *     Terms 4 and 5 both constant 0: no register; the cell is then a latch open
 *     while term 6 is 1 (combinational when term 6 is constant 1).
 *     With the device on the global clock and term 6 constant 0 the latch is open
 *     while the global clock pin is high.
 *   - Terms 7 and 8 are the two expanders of the cell: the NAND of each row comes
 *     back into the array on the cell's lines +2 and +3.
 *   - Term 9 is the output enable of the pin of an odd cell. On an even cell, term
 *     9 constant 0 puts the pin of the odd cell before it on the lines +2 and +3
 *     in place of the two expanders.
 *   - The four device fuses: 1111 = every register is clocked by its term 6;
 *     0000 = every register is clocked by the global clock pin (the third
 *     dedicated input) and its term 6 is constant 0.
 *   - Array lines: four per logic cell (feedback true, complement, then +2, +3),
 *     then the eight dedicated inputs, true and complement.
 *   - The parts with several LABs keep the same ten terms. Every LAB has its own
 *     lines: the feedbacks of its sixteen cells, the dedicated inputs, its 32
 *     expanders, and 24 PIA lines that each select one logic cell or I/O pin of
 *     the whole device. The clock mode is set LAB by LAB. No JEDEC file exists.
 *
 * Exit codes: 0 done, 3 refused by name (nothing is written), 2 usage, 1 error.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <setjmp.h>
#include "tables.h"

#define VERSION "0.90"
#define TOOL "max5k9kdump"          /* program name: the only place it is written (build.sh reads it) */
#define MAXFUSE 46724
#define MAXW 152
#define MAXCELL 192
#define MAXIMG 110000
#define MAXFILE 400000

/* ---------------------------------------------------------------- refusals, text */

static jmp_buf refuse_jmp;
static char refuse_name[64], refuse_detail[256];

static void refuse(const char *name, const char *fmt, ...)
{
    va_list ap;
    strncpy(refuse_name, name, sizeof refuse_name - 1);
    refuse_detail[0] = 0;
    if (fmt) { va_start(ap, fmt); vsnprintf(refuse_detail, sizeof refuse_detail, fmt, ap); va_end(ap); }
    longjmp(refuse_jmp, 1);
}

static void die(const char *what) { fprintf(stderr, TOOL ": %s\n", what); exit(1); }

typedef struct { char *s; size_t n, cap; } Text;

static void text_put(Text *t, const char *s)
{
    size_t l = strlen(s);
    if (t->n + l + 1 > t->cap) {
        size_t c = t->cap ? t->cap * 2 : 4096;
        while (c < t->n + l + 1) c *= 2;
        t->s = (char *)realloc(t->s, c);
        if (!t->s) die("out of memory");
        t->cap = c;
    }
    memcpy(t->s + t->n, s, l + 1);
    t->n += l;
}

static void text_printf(Text *t, const char *fmt, ...)
{
    char buf[2048];
    va_list ap;
    va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    text_put(t, buf);
}

/* ---------------------------------------------------------------- fuse files */

typedef struct {
    int is_pof;
    char device[40];            /* empty when the file names none */
    char title[128];            /* JEDEC header text; POF title without its line end */
    int has_title;
    char tool[128];             /* JEDEC NV text; POF tool name without the word "Compiler" */
    int has_tool;
    int security;
    int nfuse;                  /* 0 for a multi-LAB part: its bits stay in the image */
    int large;                  /* POF of multi-LAB device number large - 1, else 0 */
    unsigned extra;             /* the POF byte that is not a fuse; 0xFF when the file has none */
    unsigned char fuse[MAXFUSE];
} FuseFile;

static const Part *find_part(const char *name)
{
    int i;
    for (i = 0; i < NPART; i++)
        if (strcmp(PART[i].name, name) == 0) return &PART[i];
    return NULL;
}

static int is_ws(int c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }
static int is_hex(int c) { return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'); }
static int hexval(int c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; }

static void copy_field(char *dst, size_t cap, const unsigned char *a, const unsigned char *b, const char *what)
{
    while (a < b && is_ws(*a)) a++;
    while (b > a && is_ws(b[-1])) b--;
    if ((size_t)(b - a) >= cap) refuse("JED_TEXT_TOO_LONG", "%s", what);
    memcpy(dst, a, (size_t)(b - a));
    dst[b - a] = 0;
}

/* JEDEC: STX, header text, fields ending with '*', ETX, four hex digits (sum of all
   bytes from STX to ETX; 0000 = not given). */
static void read_jed(const unsigned char *d, size_t len, FuseFile *out)
{
    size_t i, nstx = 0, netx = 0, stx = 0, etx = 0;
    const unsigned char *p, *end, *f, *fe;
    static unsigned char given[MAXFUSE];
    long qf = -1, k, missing = 0;
    int deflt = -1, first = 1;
    unsigned sum = 0, want = 0;

    for (i = 0; i < len; i++) {
        if (d[i] == 2) { if (!nstx) stx = i; nstx++; }
        if (d[i] == 3) { if (!netx) etx = i; netx++; }
    }
    if (nstx != 1) refuse(nstx ? "JED_STX_COUNT" : "JED_NO_STX", NULL);
    if (netx != 1 || etx < stx) refuse(netx > 1 ? "JED_ETX_COUNT" : "JED_NO_ETX", NULL);
    if (len - (etx + 1) < 4) refuse("JED_BAD_TRAILER", NULL);
    for (i = 0; i < 4; i++) {
        if (!is_hex(d[etx + 1 + i])) refuse("JED_BAD_TRAILER", NULL);
        want = want * 16 + (unsigned)hexval(d[etx + 1 + i]);
    }
    for (i = etx + 5; i < len; i++)
        if (!is_ws(d[i]) && d[i] != 0) refuse("JED_BAD_TRAILER", NULL);
    for (i = stx; i <= etx; i++) sum += d[i];
    sum &= 0xFFFF;
    if (want != 0 && want != sum) refuse("JED_CHECKSUM", "file %04X computed %04X", want, sum);
    p = d + stx + 1;
    end = d + etx;
    while (end > p && end[-1] != '*') { if (!is_ws(end[-1])) refuse("JED_UNTERMINATED_FIELD", NULL); end--; }
    memset(out, 0, sizeof *out);
    out->extra = 0xFF;
    while (p < end) {
        f = p;
        while (p < end && *p != '*') p++;
        fe = p++;
        if (first) { first = 0; copy_field(out->title, sizeof out->title, f, fe, "header"); out->has_title = 1; continue; }
        while (f < fe && is_ws(*f)) f++;
        if (f == fe) continue;
        if (f[0] == 'Q' && f + 1 < fe && f[1] == 'F') {
            long v = 0;
            const unsigned char *a = f + 2;
            while (a < fe && is_ws(*a)) a++;
            if (a == fe) refuse("JED_QF_VALUE", NULL);
            for (; a < fe && !is_ws(*a); a++) {
                if (*a < '0' || *a > '9' || v > MAXFUSE) refuse("JED_QF_VALUE", NULL);
                v = v * 10 + (*a - '0');
            }
            if (qf >= 0) refuse("JED_QF_REPEATED", NULL);
            if (v < 1 || v > MAXFUSE) refuse("JED_QF_VALUE", NULL);
            qf = v;
            memset(given, 0, (size_t)qf);
        } else if (f[0] == 'Q') {
            /* pin and vector counts: not used */
        } else if (f[0] == 'N' && f + 2 < fe && f[1] == 'D' && is_ws(f[2])) {
            copy_field(out->device, sizeof out->device, f + 3, fe, "ND");
        } else if (f[0] == 'N' && f + 2 < fe && f[1] == 'V' && is_ws(f[2])) {
            copy_field(out->tool, sizeof out->tool, f + 3, fe, "NV");
            out->has_tool = 1;
        } else if (f[0] == 'N') {
            /* other notes */
        } else if (f[0] == 'G' || f[0] == 'F') {
            const unsigned char *a = f + 1;
            while (a < fe && is_ws(*a)) a++;
            if (fe - a != 1 || (*a != '0' && *a != '1')) refuse(f[0] == 'G' ? "JED_G_VALUE" : "JED_F_VALUE", NULL);
            if (f[0] == 'G') out->security = *a - '0'; else deflt = *a - '0';
        } else if (f[0] == 'L') {
            const unsigned char *a = f + 1;
            long addr = 0;
            int nd = 0;
            if (qf < 0) refuse("JED_QF_MISSING", NULL);
            while (a < fe && *a >= '0' && *a <= '9' && nd < 8) { addr = addr * 10 + (*a - '0'); a++; nd++; }
            if (nd == 0 || nd > 7) refuse("JED_L_ADDRESS", NULL);
            for (; a < fe; a++) {
                if (is_ws(*a)) continue;
                if (*a != '0' && *a != '1') refuse("JED_FUSE_CHAR", NULL);
                if (addr >= qf) refuse("JED_FUSE_RANGE", NULL);
                out->fuse[addr] = (unsigned char)(*a - '0');
                given[addr++] = 1;
            }
        } else if (f[0] == 'C') {
            /* fuse checksum: MAX+PLUS II writes none for these parts; checked below when present */
            unsigned s = 0, c = 0;
            const unsigned char *a = f + 1;
            int n = 0;
            if (qf < 0) refuse("JED_QF_MISSING", NULL);
            for (; a < fe; a++) {
                if (is_ws(*a)) continue;
                if (!is_hex(*a) || n == 4) refuse("JED_C_VALUE", NULL);
                c = c * 16 + (unsigned)hexval(*a);
                n++;
            }
            if (n != 4) refuse("JED_C_VALUE", NULL);
            for (k = 0; k < qf; k++) if (out->fuse[k]) s += 1u << (k & 7);
            if ((s & 0xFFFF) != c) refuse("JED_FUSE_CHECKSUM", "file %04X computed %04X", c, s & 0xFFFF);
        } else {
            refuse("JED_FIELD_UNKNOWN", "%c", (*f >= 33 && *f <= 126) ? *f : '?');
        }
    }
    if (qf < 0) refuse("JED_QF_MISSING", NULL);
    for (k = 0; k < qf; k++) if (!given[k]) missing++;
    if (missing) {
        if (deflt < 0) refuse("JED_FUSES_UNDEFINED", "%ld of %ld", missing, qf);
        for (k = 0; k < qf; k++) if (!given[k]) out->fuse[k] = (unsigned char)deflt;
    }
    out->nfuse = (int)qf;
}

static unsigned crc16(const unsigned char *d, size_t n)
{
    unsigned c = 0xFFFF;
    size_t i;
    int k;
    for (i = 0; i < n; i++) {
        c ^= d[i];
        for (k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0x8408 : c >> 1;
    }
    return c ^ 0xFFFF;
}

static unsigned le16(const unsigned char *p) { return p[0] | (p[1] << 8); }
static unsigned long le32(const unsigned char *p) { return p[0] | (p[1] << 8) | ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24); }
static void put16(unsigned char *p, unsigned v) { p[0] = (unsigned char)(v & 255); p[1] = (unsigned char)(v >> 8); }
static void put32(unsigned char *p, unsigned long v) { put16(p, (unsigned)(v & 0xFFFF)); put16(p + 2, (unsigned)(v >> 16)); }

static unsigned char image[MAXIMG];

/* fuse list <-> bit image of the POF */
static void image_to_fuses(const Device *D, unsigned char *fuse)
{
    int g, s, i;
    for (g = 0; g < D->ngroups; g++) {
        const int *e = D->groups + 8 * g;
        for (s = 0; s < e[7]; s++)
            for (i = 0; i < e[4]; i++) {
                long b = e[0] + (long)s * e[5] + (long)i * e[2];
                fuse[e[1] + s * e[6] + i * e[3]] = (unsigned char)((image[b >> 3] >> (b & 7)) & 1);
            }
    }
}

static void fuses_to_image(const Device *D, const unsigned char *fuse, unsigned extra)
{
    int g, s, i;
    memset(image, 0xFF, sizeof image);
    for (g = 0; g < D->ngroups; g++) {
        const int *e = D->groups + 8 * g;
        for (s = 0; s < e[7]; s++)
            for (i = 0; i < e[4]; i++) {
                long b = e[0] + (long)s * e[5] + (long)i * e[2];
                if (!fuse[e[1] + s * e[6] + i * e[3]]) image[b >> 3] &= (unsigned char)~(1u << (b & 7));
            }
    }
    for (i = 0; i < D->nentries; i++)
        if (D->entries[8 * i] == 255) image[D->entries[8 * i + 5]] = (unsigned char)extra;
}

/* strip the word "Compiler " that the POF tool name has and the JEDEC NV note has not */
static void tool_from_pof(char *dst, size_t cap, const char *src)
{
    const char *w = strstr(src, "Compiler ");
    size_t n = w ? (size_t)(w - src) : strlen(src);
    if (strlen(src) >= cap) refuse("POF_TEXT", "tag 1");
    memcpy(dst, src, n);
    strcpy(dst + n, w ? w + 9 : "");
}

/*
 * POF: "POF\0", version, packet count, then packets (tag, length, body): 1 tool name,
 * 2 device name, 3 title, 5 security, 7 one matrix of cells (column, row, columns,
 * rows, mask, 0, then the cells column by column), 8 CRC-16 of all before it.
 */
static void read_pof(const unsigned char *d, size_t len, FuseFile *out)
{
    unsigned long n, k;
    size_t o = 12, crc_off = 0;
    const unsigned char *b1 = NULL, *b2 = NULL, *b3 = NULL, *b5 = NULL;
    size_t l1 = 0, l2 = 0, l3 = 0, l5 = 0;
    const Part *part = NULL;
    const Device *D = NULL;
    const int *ents = NULL;
    int ne = 0, nents = 0, seen8 = 0, pass, csz = 1;       /* csz: bytes of one cell (two on EPM5192) */

    if (len < 12 || memcmp(d, "POF\0", 4) != 0) refuse("POF_MAGIC", NULL);
    if (le32(d + 4) != 0x00010000UL) refuse("POF_VERSION", NULL);
    n = le32(d + 8);
    memset(out, 0, sizeof *out);
    out->extra = 0xFF;
    memset(image, 0xFF, sizeof image);
    for (pass = 0; pass < 2; pass++) {
        o = 12; ne = 0;
        for (k = 0; k < n; k++) {
            unsigned long ln;
            unsigned tag;
            const unsigned char *b;
            if (o + 6 > len) refuse("POF_TRUNCATED", NULL);
            tag = le16(d + o);
            ln = le32(d + o + 2);
            if (ln > len - o - 6) refuse("POF_TRUNCATED", NULL);
            b = d + o + 6;
            if (pass == 0) {
                if (seen8) refuse("POF_TAG_ORDER", NULL);
                if (tag == 1) { if (b1) refuse("POF_TAG_COUNT", "tag 1"); b1 = b; l1 = ln; }
                else if (tag == 2) { if (b2) refuse("POF_TAG_COUNT", "tag 2"); b2 = b; l2 = ln; }
                else if (tag == 3) { if (b3) refuse("POF_TAG_COUNT", "tag 3"); b3 = b; l3 = ln; }
                else if (tag == 5) { if (b5) refuse("POF_TAG_COUNT", "tag 5"); b5 = b; l5 = ln; }
                else if (tag == 8) { if (ln != 2) refuse("POF_CRC_LENGTH", NULL); seen8 = 1; crc_off = o; }
                else if (tag != 7) refuse("POF_TAG_UNKNOWN", "%u", tag);
            } else if (tag == 7) {
                const int *e;
                size_t cells, c;
                if (ne >= nents) refuse("POF_MATRIX_COUNT", NULL);
                e = ents + 8 * ne++;
                if (ln < 12) refuse("POF_MATRIX_HEADER", NULL);
                if ((int)le16(b) != e[0] || (int)le16(b + 2) != e[1] || (int)le16(b + 4) != e[2] || (int)le16(b + 6) != e[3] ||
                    (int)le16(b + 8) != e[4] || (int)le16(b + 10) != csz - 1) refuse("POF_MATRIX_HEADER", "packet %d", ne);
                cells = (size_t)e[2] * (size_t)e[3];
                if (ln - 12 != cells * (size_t)csz) refuse("POF_MATRIX_SIZE", "packet %d", ne);
                for (c = 0; c < cells; c++) {
                    size_t a = (size_t)e[5] + ((c / (size_t)e[3]) * (size_t)e[7] + c % (size_t)e[3]) * (size_t)csz;
                    unsigned v = csz == 2 ? le16(b + 12 + 2 * c) : b[12 + c];
                    if (a + (size_t)csz > MAXIMG) refuse("POF_MATRIX_SIZE", "packet %d", ne);
                    if ((int)(v & ~(unsigned)e[4] & (csz == 2 ? 0xFFFFu : 0xFFu)) != e[6]) refuse("POF_MATRIX_BITS", "packet %d", ne);
                    image[a] = (unsigned char)v;
                    if (csz == 2) image[a + 1] = (unsigned char)(v >> 8);
                }
            }
            o += 6 + (size_t)ln;
        }
        if (pass == 0) {
            size_t j, z = 0;
            if (o != len) refuse("POF_TRAILING_BYTES", NULL);
            if (!seen8) refuse("POF_NO_CRC", NULL);
            if (!b1 || !b2 || !b5) refuse("POF_TAG_COUNT", "tags 1, 2 and 5 are needed");
            if (l1 == 0 || b1[l1 - 1] != 0 || l2 == 0 || b2[l2 - 1] != 0 || (b3 && (l3 == 0 || b3[l3 - 1] != 0))) refuse("POF_TEXT", NULL);
            for (j = 0; j < l2; j++) if (b2[j] == 0) z++;
            if (z != 1 || l2 > sizeof out->device) refuse("POF_TEXT", "tag 2");
            if (strlen((const char *)b1) + 1 != l1 || (b3 && strlen((const char *)b3) + 1 != l3)) refuse("POF_TEXT", NULL);
            if (l5 != 2 || b5[0] > 1 || b5[1] != 0) refuse("POF_SECURITY_VALUE", NULL);
            if (le16(d + crc_off + 6) != crc16(d, crc_off + 6)) refuse("POF_CRC", "file %04X computed %04X", le16(d + crc_off + 6), crc16(d, crc_off + 6));
            part = find_part((const char *)b2);
            if (!part) refuse("POF_DEVICE_UNKNOWN", "%s", (const char *)b2);
            if (part->device >= 100) { ents = LDEVICE[part->device - 100].entries; nents = LDEVICE[part->device - 100].nentries; csz = LDEVICE[part->device - 100].cell_bytes; }
            else { D = &DEVICE[part->device]; ents = D->entries; nents = D->nentries; }
        }
    }
    if (ne != nents) refuse("POF_MATRIX_COUNT", NULL);
    if (D) {
        int i;
        image_to_fuses(D, out->fuse);
        for (i = 0; i < D->nentries; i++)
            if (D->entries[8 * i] == 255) out->extra = image[D->entries[8 * i + 5]];
        out->nfuse = D->nfuse;
    } else out->large = part->device - 100 + 1;
    out->is_pof = 1;
    strcpy(out->device, (const char *)b2);
    tool_from_pof(out->tool, sizeof out->tool, (const char *)b1);
    out->has_tool = 1;
    if (b3) {
        size_t l = strlen((const char *)b3);
        if (l >= sizeof out->title) refuse("POF_TEXT", "tag 3");
        strcpy(out->title, (const char *)b3);
        if (l && out->title[l - 1] == '\n') out->title[l - 1] = 0;
        out->has_title = 1;
    }
    out->security = b5[0];
}

static void read_any(const unsigned char *d, size_t len, FuseFile *out)
{
    if (len >= 4 && memcmp(d, "POF\0", 4) == 0) read_pof(d, len, out);
    else read_jed(d, len, out);
}

/* a JEDEC file as MAX+PLUS II writes it for these parts: one L field, no fuse checksum */
static size_t write_jed(const FuseFile *ff, const Device *D, const char *device, unsigned char *out)
{
    size_t n = 0, i;
    unsigned sum = 0;
    int k;
    n += (size_t)sprintf((char *)out + n, "\x02%s\r\n*\r\nQF %d *\r\nND %s *\r\n", ff->has_title ? ff->title : "", D->nfuse, device);
    n += (size_t)sprintf((char *)out + n, "NV %s *\r\nG%d*\r\nL0 \r\n", ff->has_tool ? ff->tool : TOOL, ff->security);
    for (k = 0; k < D->nfuse; k++) {
        out[n++] = (unsigned char)('0' + ff->fuse[k]);
        if (k % D->width == D->width - 1 || k == D->nfuse - 1) { out[n++] = '\r'; out[n++] = '\n'; }
    }
    out[n++] = '*';
    out[n++] = 3;
    for (i = 0; i < n; i++) sum += out[i];
    n += (size_t)sprintf((char *)out + n, "%04X\r\n", sum & 0xFFFF);
    return n;
}

static size_t write_pof(const FuseFile *ff, const Device *D, const char *device, unsigned char *out)
{
    char tool[160], title[130];
    size_t n = 12, l;
    int i;
    unsigned crc;
    if (ff->has_tool) {
        const char *v = strstr(ff->tool, "Version ");
        if (v) sprintf(tool, "%.*sCompiler %s", (int)(v - ff->tool), ff->tool, v);
        else strcpy(tool, ff->tool);
    } else strcpy(tool, TOOL);
    fuses_to_image(D, ff->fuse, ff->extra);
    memcpy(out, "POF\0", 4);
    put32(out + 4, 0x00010000UL);
    put32(out + 8, (unsigned long)(4 + (ff->has_title ? 1 : 0) + D->nentries));
    l = strlen(tool) + 1; put16(out + n, 1); put32(out + n + 2, (unsigned long)l); memcpy(out + n + 6, tool, l); n += 6 + l;
    l = strlen(device) + 1; put16(out + n, 2); put32(out + n + 2, (unsigned long)l); memcpy(out + n + 6, device, l); n += 6 + l;
    if (ff->has_title) {
        sprintf(title, "%s\n", ff->title);
        l = strlen(title) + 1; put16(out + n, 3); put32(out + n + 2, (unsigned long)l); memcpy(out + n + 6, title, l); n += 6 + l;
    }
    put16(out + n, 5); put32(out + n + 2, 2); put16(out + n + 6, (unsigned)ff->security); n += 8;
    for (i = 0; i < D->nentries; i++) {
        const int *e = D->entries + 8 * i;
        size_t cells = (size_t)e[2] * (size_t)e[3], c;
        put16(out + n, 7); put32(out + n + 2, (unsigned long)(12 + cells));
        put16(out + n + 6, (unsigned)e[0]); put16(out + n + 8, (unsigned)e[1]); put16(out + n + 10, (unsigned)e[2]);
        put16(out + n + 12, (unsigned)e[3]); put16(out + n + 14, (unsigned)e[4]); put16(out + n + 16, 0);
        for (c = 0; c < cells; c++)
            out[n + 18 + c] = (unsigned char)((image[(size_t)e[5] + (c / (size_t)e[3]) * (size_t)e[7] + c % (size_t)e[3]] & e[4]) | e[6]);
        n += 18 + cells;
    }
    put16(out + n, 8); put32(out + n + 2, 2);
    n += 6;
    crc = crc16(out, n);
    put16(out + n, crc);
    return n + 2;
}

/* ---------------------------------------------------------------- the decoded design */

enum { ROW_ZERO, ROW_ONE, ROW_LIST };
typedef struct { int kind, n; unsigned char line[MAXW]; } Row;

static FuseFile file_a, file_b;
static const Device *dev;                       /* single-LAB device, or NULL */
static const Package *pkg;
static const LDevice *ldev;                     /* multi-LAB device, or NULL */
static const LPackage *lpkg;
static const char *devname;
static int ncells, width;
/* rows of every cell in one order for all parts: 0 XOR operand, 1-3 OR terms, 4 preset, 5 clear,
   6 clock, 7 and 8 expanders, 9 output enable (constant 1 where the cell has no such row) */
static Row row[MAXCELL + 1][10];
static int lc_of_group[MAXCELL];                /* single-LAB: line / 4 -> logic cell */
static int cell_used[MAXCELL + 1];              /* rows 0-6 hold logic */
static int exp_used[MAXCELL + 1][2];            /* expander (term 7, term 8) is read by a term */
static int pin_read[MAXCELL + 1];               /* the pin of this cell is read by a term */
static int ded_read[24];
static int exp_state[MAXCELL + 1][2];           /* 0 new, 1 being followed, 2 done */
static int global_clock;                        /* single-LAB: device fuses 0000 */
static int lab_global[16];                      /* multi-LAB: the clock mode row of the LAB is constant 0 */

/* The name of a pin: its number, or the grid name of a PGA package (kept in the tables as
   1000 + 100 * letter index + number). */
static const char *pn(int pin)
{
    static char buf[8][12];
    static int k;
    char *b = buf[k = (k + 1) & 7];
    if (pin < 1000) sprintf(b, "%d", pin);
    else if ((pin - 1000) / 100 < 26) sprintf(b, "%c%d", 'A' + (pin - 1000) / 100, (pin - 1000) % 100);
    else sprintf(b, "A%c%d", 'A' + (pin - 1000) / 100 - 26, (pin - 1000) % 100);       /* ball-grid rows AA, AB, .. */
    return b;
}
static int cell_pin(int lc) { return ldev ? lpkg->io[lc] : ((lc & 1) ? pkg->io[lc] : 0); }
static int ded_count(void) { return ldev ? ldev->nded : 8; }
static int ded_pin(int n) { return ldev ? lpkg->ded[n] : pkg->ded[n]; }
static int on_global_clock(int lc) { return ldev ? lab_global[ldev->lab[lc]] : global_clock; }
static int clock_pin(void) { return ldev ? lpkg->gclk : pkg->ded[2]; }

static void set_row(Row *r, const unsigned char *bit, int stride, int shift, int n)
{
    int i;
    r->n = 0;
    for (i = 0; i < n; i++) if (!((bit[i * stride + (shift >> 3)] >> (shift & 7)) & 1)) r->line[r->n++] = (unsigned char)i;
    r->kind = r->n == n ? ROW_ZERO : (r->n == 0 ? ROW_ONE : ROW_LIST);
}

/* read a file and name its device; with semantics: also check the fuses outside the array and
   split the array into rows */
static void load(const unsigned char *d, size_t len, const char *dopt, int semantics)
{
    const Part *part;
    const char *name;
    int lc, t, i, k;
    read_any(d, len, &file_a);
    if (dopt && (strlen(dopt) > 32 || !dopt[0])) refuse("DEVICE_UNKNOWN", "bad name");
    name = dopt ? dopt : (file_a.device[0] ? file_a.device : NULL);
    if (!name) refuse("DEVICE_NOT_NAMED", "the file names no device, give one with -d");
    part = find_part(name);
    if (!part) refuse("DEVICE_UNKNOWN", "%s", name);
    if (dopt && file_a.device[0]) {
        const Part *fp = find_part(file_a.device);
        if (fp && fp->device != part->device) refuse("DEVICE_MISMATCH", "the file is for %s", file_a.device);
    }
    devname = part->name;
    dev = NULL; pkg = NULL; ldev = NULL; lpkg = NULL;
    if (part->device >= 100) {
        /* multi-LAB part: only a POF exists; the rows are read from its bit image */
        static const int column[10] = {0, 1, 2, 3, 5, 6, 4, 7, 8, 9};
        if (file_a.large != part->device - 100 + 1) refuse("FILE_NOT_FOR_DEVICE", "%s needs a POF written for it", name);
        ldev = &LDEVICE[part->device - 100];
        lpkg = &LPACKAGE[part->package];
        ncells = ldev->cells; width = ldev->rows;
        if (!semantics) return;
        for (lc = 1; lc <= ncells; lc++)
            for (t = 0; t < 10; t++) {
                if (t == 9 && !lpkg->io[lc] ) {
                    /* no pin: the column exists only for cells with a pin; whatever is there is not this cell's */
                    row[lc][9].kind = ROW_ONE; row[lc][9].n = 0;
                    continue;
                }
                set_row(&row[lc][t], image + (size_t)(ldev->block[lc] * 10 + column[t]) * (size_t)ldev->rows * (size_t)ldev->cell_bytes, ldev->cell_bytes, ldev->strand[lc], ldev->rows);
            }
        for (i = 1; i <= ldev->labs; i++) lab_global[i] = -1;
        for (lc = 1; lc <= ncells; lc++) {
            Row r;
            if (lab_global[ldev->lab[lc]] >= 0) continue;
            set_row(&r, image + (size_t)(16 * 10) * (size_t)ldev->rows * (size_t)ldev->cell_bytes, ldev->cell_bytes, ldev->strand[lc], ldev->rows);
            if (r.kind == ROW_LIST) refuse("CLOCK_MODE_ROW_UNSEEN", "LAB %c", 'A' + ldev->lab[lc] - 1);
            lab_global[ldev->lab[lc]] = r.kind == ROW_ZERO;
        }
        return;
    }
    if (file_a.large) refuse("FILE_NOT_FOR_DEVICE", "the file is for %s", file_a.device);
    dev = &DEVICE[part->device];
    pkg = &PACKAGE[part->package];
    ncells = dev->cells; width = dev->width;
    if (file_a.nfuse != dev->nfuse) refuse("FUSE_COUNT", "%d fuses in the file, %s has %d", file_a.nfuse, name, dev->nfuse);
    if (!semantics) return;
    /* fuses outside the array: one pattern only was ever written by the compiler */
    k = dev->cells * 10 * dev->width;
    {
        /* Constant in every file the compiler wrote; meaning unknown. A file that differs is not
         * decoded: every differing fuse is listed (the first twelve by number and value). */
        char list[200]; int nbad = 0; size_t ln = 0;
        list[0] = 0;
        for (i = 0; i < 20 * dev->cells; i++)
            if (file_a.fuse[k + i] != ((i % 20) / 2 == 5 ? 0 : 1)) {
                if (nbad < 12) ln += (size_t)sprintf(list + ln, " %d=%d", k + i, file_a.fuse[k + i]);
                nbad++;
            }
        if (nbad) refuse("CONSTANT_CELL_FUSE", "%d fuse%s from the constant pattern:%s%s", nbad, nbad == 1 ? " differs" : "s differ", list, nbad > 12 ? " ..." : "");
    }
    /* the clock mode is written four times; the copies must agree */
    i = k + 20 * dev->cells;
    if (file_a.fuse[i] != file_a.fuse[i + 1] || file_a.fuse[i] != file_a.fuse[i + 2] || file_a.fuse[i] != file_a.fuse[i + 3])
        refuse("CLOCK_MODE_FUSES_DISAGREE", "%d=%d %d=%d %d=%d %d=%d", i, file_a.fuse[i], i + 1, file_a.fuse[i + 1], i + 2, file_a.fuse[i + 2], i + 3, file_a.fuse[i + 3]);
    global_clock = file_a.fuse[i] == 0;
    if (file_a.extra != 0xFF) refuse("CONSTANT_EXTRA_BYTE", "the byte after the fuses is 0x%02X, always 0xFF", file_a.extra);
    for (lc = 1; lc <= dev->cells; lc++) {
        lc_of_group[dev->base[lc] / 4] = lc;
        for (t = 0; t < 10; t++) set_row(&row[lc][t], file_a.fuse + (dev->cell_of_lc[lc] * 10 + t) * dev->width, 1, 0, dev->width);
    }
}

/* the source selected on a PIA line of a LAB: +n feedback of cell n, -n pin of cell n;
   *inv: the device table marks the source as inverted on its way into the PIA (EPM5130) */
static int pia_source(int lab, int p, int *inv)
{
    int j, found = 0, src = 0, s = ldev->pia_strand[lab];
    for (j = 0; j < ldev->nsrc; j++)
        if (!((image[(ldev->pia_base[p] >> 3) + j * ldev->cell_bytes + (s >> 3)] >> (s & 7)) & 1)) { found++; src = ldev->src[j]; *inv = ldev->src_inv[j]; }
    if (found != 1 || src == 0) refuse("PIA_SELECT_UNSEEN", "LAB %c line %d: %d sources", 'A' + lab - 1, p, found);
    return src;
}

/* what an array line carries for the cell that reads it: 'D' dedicated input n, 'F' feedback of
   cell n, 'X' expander (term 7 + k) of cell n, 'P' pin of cell n; *pol 1 = complement */
static int line_kind(int reader, int line, int *n, int *pol, int *k)
{
    int lc, i;
    if (ldev) {
        int lab = ldev->lab[reader], t = line | 1;
        *pol = (line & 1) ? 0 : 1;
        if (line >= ldev->exp_first && line < ldev->exp_first + ldev->nexp) {
            int b = ldev->exp_block[line - ldev->exp_first];
            for (lc = 1; lc <= ncells; lc++) if (ldev->lab[lc] == lab && ldev->block[lc] == b) break;
            *n = lc; *k = ldev->exp_col[line - ldev->exp_first] - 7; *pol = 0;
            return 'X';
        }
        if (t >= ldev->pia_first) {
            int inv = 0, src = pia_source(lab, (t - ldev->pia_first) / 2, &inv);
            *pol ^= inv;
            *n = src > 0 ? src : -src;
            return src > 0 ? 'F' : 'P';
        }
        for (i = 0; i < ldev->nded; i++) if (ldev->dedline[i] == t) { *n = i; return 'D'; }
        for (lc = 1; lc <= ncells; lc++) if (ldev->lab[lc] == lab && ldev->fbline[lc] == t) { *n = lc; return 'F'; }
        refuse("LINE_UNKNOWN", "line %d", line);
    }
    if (line >= width - 16) { *n = (line - (width - 16)) / 2; *pol = line & 1; return 'D'; }
    lc = lc_of_group[line / 4];
    if ((line & 3) < 2) { *n = lc; *pol = line & 1; return 'F'; }
    if ((lc & 1) == 0 && row[lc][9].kind == ROW_ZERO) { *n = lc - 1; *pol = line & 1; return 'P'; }
    *n = lc; *k = (line & 3) - 2; *pol = 0;
    return 'X';
}

static void scan_row(int lc, int t);

static void follow_expander(int n, int k)
{
    if (exp_state[n][k] == 1) refuse("EXPANDER_LOOP", "LC%d", n);
    if (exp_state[n][k] == 2) return;
    exp_state[n][k] = 1;
    exp_used[n][k] = 1;
    scan_row(n, 7 + k);
    exp_state[n][k] = 2;
}

static void scan_row(int lc, int t)
{
    const Row *r = &row[lc][t];
    int i, n = 0, pol = 0, k = 0, c;
    if (r->kind != ROW_LIST) return;
    for (i = 0; i < r->n; i++) {
        c = line_kind(lc, r->line[i], &n, &pol, &k);
        if (c != 'X' && i + 1 < r->n && r->line[i + 1] == r->line[i] + 1 && (r->line[i] & 1) == 0)
            refuse("TERM_SIGNAL_AND_COMPLEMENT", "LC%d term %d", lc, t);
        if (c == 'D') ded_read[n] = 1;
        else if (c == 'P') pin_read[n] = 1;
        else if (c == 'F') { if (!cell_used[n]) refuse("SIGNAL_FROM_UNUSED_CELL", "LC%d reads LC%d", lc, n); }
        else follow_expander(n, k);
    }
}

static void find_races(void);
static void find_both(void);

static void analyse(void)
{
    int lc, t, i;
    memset(cell_used, 0, sizeof cell_used); memset(exp_used, 0, sizeof exp_used); memset(exp_state, 0, sizeof exp_state);
    memset(pin_read, 0, sizeof pin_read); memset(ded_read, 0, sizeof ded_read);
    for (lc = 1; lc <= ncells; lc++) {
        for (t = 0; t < 7; t++) if (row[lc][t].kind != ROW_ONE) cell_used[lc] = 1;
        if (cell_used[lc] && (row[lc][4].kind == ROW_ZERO) != (row[lc][5].kind == ROW_ZERO)) refuse("REGISTER_PATTERN_UNSEEN", "LC%d", lc);
        if (!ldev && (lc & 1) == 0 && row[lc][9].kind == ROW_LIST) refuse("EVEN_CELL_TERM9_UNSEEN", "LC%d", lc);
        if (cell_used[lc] && row[lc][4].kind == ROW_ZERO && row[lc][6].kind == ROW_ZERO) {
            /* a latch whose term 6 is constant 0: on the global clock it is open while the clock pin is high */
            if (!on_global_clock(lc)) refuse("LATCH_ENABLE_CONSTANT_UNSEEN", "LC%d", lc);
            for (i = 0; i < ded_count(); i++) if (ded_pin(i) == clock_pin()) ded_read[i] = 1;
        }
        if (cell_used[lc] && row[lc][4].kind != ROW_ZERO) {             /* a register */
            if (on_global_clock(lc) && row[lc][6].kind != ROW_ZERO) refuse("CLOCK_TERM_BESIDE_GLOBAL_CLOCK_UNSEEN", "LC%d", lc);
            if (!on_global_clock(lc) && row[lc][6].kind == ROW_ZERO) refuse("CLOCK_CONSTANT_UNSEEN", "LC%d", lc);
            if (on_global_clock(lc))
                for (i = 0; i < ded_count(); i++) if (ded_pin(i) == clock_pin()) ded_read[i] = 1;
        }
        if (!cell_used[lc] && cell_pin(lc) && row[lc][9].kind == ROW_LIST) refuse("ENABLE_WITHOUT_LOGIC_UNSEEN", "LC%d", lc);
    }
    for (lc = 1; lc <= ncells; lc++) {
        if (cell_used[lc]) for (t = 0; t < 7; t++) scan_row(lc, t);
        if (cell_pin(lc) && row[lc][9].kind == ROW_LIST) scan_row(lc, 9);
    }
    for (lc = 1; lc <= ncells; lc++)
        for (t = 0; t < 2; t++)
            if (row[lc][7 + t].kind != ROW_ONE && !exp_used[lc][t]) {
                if (!ldev && (lc & 1) == 0 && row[lc][9].kind == ROW_ZERO) refuse("EXPANDER_BEHIND_PIN_UNSEEN", "LC%d term %d", lc, 7 + t);
                refuse("EXPANDER_NOT_READ_UNSEEN", "LC%d term %d", lc, 7 + t);
            }
    find_races();
    find_both();
}

/*
 * Timing races. A model without delays cannot say what a register does when one input pin can
 * make its clock edge and, in the same instant, change its data, clear or preset; the same for a
 * latch whose enable and data can change together. Such cells are found here and named in the
 * report and in the Verilog model.
 * cause(signal) = the input pins whose single change can change the signal at once: a pin is
 * its own cause; a combinational cell has the causes of what it reads; a register those of its
 * clock, clear and preset; a latch those of its enable and data. For a register R, data that
 * comes from registers on the very same clock as R is taken before the edge (ordinary
 * synchronous logic), so the clock of those registers is not a cause for R's data.
 */
#define CW ((24 + MAXCELL + 31) / 32)
typedef struct { unsigned w[CW]; } Cause;                    /* bit n: dedicated input n; bit 24 + lc - 1: the pin of cell lc */
typedef struct { unsigned w[(MAXCELL + 32) / 32]; } CellSet;
static Cause role_pins[MAXCELL + 1][4], cz[MAXCELL + 1];     /* roles: 0 data, 1 clock or latch enable, 2 clear, 3 preset */
static CellSet role_cells[MAXCELL + 1][4];
static int racing[MAXCELL + 1], nracing;

static void role_add(int role_of, int role, int reader, int t)
{
    const Row *r = &row[reader][t];
    int i, n = 0, pol = 0, k = 0, c;
    if (r->kind != ROW_LIST) return;
    for (i = 0; i < r->n; i++) {
        c = line_kind(reader, r->line[i], &n, &pol, &k);
        if (c == 'D') role_pins[role_of][role].w[n >> 5] |= 1u << (n & 31);
        else if (c == 'P') {
            role_pins[role_of][role].w[(24 + n - 1) >> 5] |= 1u << ((24 + n - 1) & 31);
            if (cell_used[n]) role_cells[role_of][role].w[n >> 5] |= 1u << (n & 31);      /* the pin may be driven by its cell */
        }
        else if (c == 'F') role_cells[role_of][role].w[n >> 5] |= 1u << (n & 31);
        else role_add(role_of, role, n, 7 + k);                                             /* an expander: what its term reads */
    }
}

static int cell_kind(int lc) { return row[lc][4].kind != ROW_ZERO ? 'D' : (row[lc][6].kind == ROW_ONE ? 'C' : 'L'); }

static int same_clock(int a, int b)
{
    if (on_global_clock(a) || on_global_clock(b)) return on_global_clock(a) && on_global_clock(b);
    if (ldev && ldev->lab[a] != ldev->lab[b]) return 0;
    return row[a][6].n == row[b][6].n && memcmp(row[a][6].line, row[b][6].line, (size_t)row[a][6].n) == 0;
}

static void cause_of(Cause *out, int lc, int role)
{
    int n, i;
    *out = role_pins[lc][role];
    for (n = 1; n <= ncells; n++)
        if (role_cells[lc][role].w[n >> 5] & (1u << (n & 31)))
            for (i = 0; i < CW; i++) out->w[i] |= cz[n].w[i];
}

/* the causes of every cell, by repetition until nothing changes; same != 0: registers on the
   clock of register `same` pass no clock cause */
static void all_causes(int same)
{
    int lc, i, role, changed = 1;
    memset(cz, 0, sizeof cz);
    while (changed) {
        changed = 0;
        for (lc = 1; lc <= ncells; lc++) {
            Cause nw, part;
            int kind;
            if (!cell_used[lc]) continue;
            kind = cell_kind(lc);
            memset(&nw, 0, sizeof nw);
            for (role = 0; role < 4; role++) {
                if (kind == 'C' && role != 0) continue;
                if (kind == 'L' && role > 1) continue;
                if (kind == 'D' && (role == 0 || (role == 1 && same && same_clock(lc, same)))) continue;
                cause_of(&part, lc, role);
                for (i = 0; i < CW; i++) nw.w[i] |= part.w[i];
            }
            if (memcmp(&nw, &cz[lc], sizeof nw) != 0) { cz[lc] = nw; changed = 1; }
        }
    }
}

static void find_races(void)
{
    static Cause clk[MAXCELL + 1], other[MAXCELL + 1];
    int lc, t, i, gded = -1;
    memset(role_pins, 0, sizeof role_pins); memset(role_cells, 0, sizeof role_cells); memset(racing, 0, sizeof racing); nracing = 0;
    for (i = 0; i < ded_count(); i++) if (ded_pin(i) == clock_pin()) gded = i;
    for (lc = 1; lc <= ncells; lc++) {
        if (!cell_used[lc]) continue;
        for (t = 0; t <= 3; t++) role_add(lc, 0, lc, t);
        if (cell_kind(lc) != 'C') {
            if ((on_global_clock(lc) && row[lc][6].kind == ROW_ZERO) && gded >= 0) role_pins[lc][1].w[gded >> 5] |= 1u << (gded & 31);
            else role_add(lc, 1, lc, 6);
        }
        if (cell_kind(lc) == 'D') { role_add(lc, 2, lc, 5); role_add(lc, 3, lc, 4); }
    }
    all_causes(0);
    for (lc = 1; lc <= ncells; lc++) {
        Cause a;
        if (!cell_used[lc] || cell_kind(lc) == 'C') continue;
        cause_of(&clk[lc], lc, 1);
        memset(&other[lc], 0, sizeof other[lc]);
        if (cell_kind(lc) == 'L') cause_of(&other[lc], lc, 0);
        else for (t = 2; t <= 3; t++) { cause_of(&a, lc, t); for (i = 0; i < CW; i++) other[lc].w[i] |= a.w[i]; }
    }
    for (lc = 1; lc <= ncells; lc++) {
        Cause d;
        if (!cell_used[lc] || cell_kind(lc) == 'C') continue;
        if (cell_kind(lc) == 'D') {
            all_causes(lc);
            cause_of(&d, lc, 0);
            for (i = 0; i < CW; i++) other[lc].w[i] |= d.w[i];
        }
        for (i = 0; i < CW; i++) if (clk[lc].w[i] & other[lc].w[i]) { racing[lc] = 1; break; }
        nracing += racing[lc];
    }
}

/*
 * Clear and preset of one register active at the same time. The design does not say what the
 * register then holds (the device decides), so every register that has both functions is
 * examined: is there any level of the pins and any state of the storage cells that makes the
 * clear and the preset active together? The answer comes from a complete search, not from a
 * pattern: both functions are evaluated with three values (0, 1, not yet set) down through the
 * combinational cells and expanders they read, and while the outcome is open one more pin or
 * storage cell is set to 0, then to 1. Storage cells and pins are free (a state the design never
 * reaches still counts); a combinational cell met again inside its own function is left free.
 * Result per register: 0 cannot happen, 1 can happen, 2 the search was given up (reported as
 * "could not be excluded").
 */
#define CP_KEYS 12000                       /* a pin: its number; a cell: 6000 + its number */
#define CP_LIMIT 20000000L
static signed char cp_env[CP_KEYS];
static unsigned char cp_busy[CP_KEYS];
static int cp_unk;
static long cp_work;
static int both[MAXCELL + 1], nboth;

static int cp_var(int key)
{
    if (key < 0 || key >= CP_KEYS) die("clear/preset search: key out of range");
    if (cp_env[key] == 2 && cp_unk < 0) cp_unk = key;
    return cp_env[key];
}

/* f(id, 0) = the clear function (active at 0), f(id, 1) = the preset function, each 0, 1 or 2 */
static int cp_search(int (*f)(int, int), int id)
{
    int a, b, k, v, r;
    if (cp_work > CP_LIMIT) return 2;
    cp_unk = -1;
    a = f(id, 0);
    b = a == 1 ? 1 : f(id, 1);
    if (a == 1 || b == 1) return 0;
    if (a == 0 && b == 0) return 1;
    k = cp_unk;
    if (k < 0) return 2;
    for (v = 0; v < 2; v++) {
        cp_env[k] = (signed char)v;
        r = cp_search(f, id);
        if (r) { cp_env[k] = 2; return r; }
    }
    cp_env[k] = 2;
    return 0;
}

static int cp_can(int (*f)(int, int), int id)
{
    memset(cp_env, 2, sizeof cp_env); memset(cp_busy, 0, sizeof cp_busy);
    cp_work = 0;
    return cp_search(f, id);
}

static int cp_cell(int lc);

static int cp_row(int lc, int t)
{
    const Row *r = &row[lc][t];
    int i, n = 0, pol = 0, k = 0, c, v, unk = 0;
    cp_work++;
    if (r->kind == ROW_ZERO) return 0;
    if (r->kind == ROW_ONE) return 1;
    for (i = 0; i < r->n; i++) {
        c = line_kind(lc, r->line[i], &n, &pol, &k);
        if (c == 'D') v = cp_var(ded_pin(n));
        else if (c == 'P') v = cp_var(cell_pin(n));
        else if (c == 'F') v = cp_cell(n);
        else { v = cp_row(n, 7 + k); if (v != 2) v = 1 - v; }
        if (v != 2 && pol) v = 1 - v;
        if (v == 0) return 0;
        if (v == 2) unk = 1;
    }
    return unk ? 2 : 1;
}

/* the value of a cell where it is read: a storage cell is free, a combinational cell is its data function */
static int cp_cell(int lc)
{
    int t, v = 0, unk = 0, x;
    if (row[lc][4].kind != ROW_ZERO || row[lc][6].kind != ROW_ONE || cp_busy[6000 + lc]) return cp_var(6000 + lc);
    cp_busy[6000 + lc] = 1;
    for (t = 1; t <= 3 && v != 1; t++) { x = cp_row(lc, t); if (x == 1) v = 1; else if (x == 2) unk = 1; }
    if (v != 1 && unk) v = 2;
    if (row[lc][0].kind == ROW_ONE) { if (v != 2) v = 1 - v; }
    else if (row[lc][0].kind == ROW_LIST) { x = cp_row(lc, 0); v = (v == 2 || x == 2) ? 2 : (v ^ x); }
    cp_busy[6000 + lc] = 0;
    return v;
}

static int cp_f5(int lc, int which) { return cp_row(lc, which ? 4 : 5); }

static void find_both(void)
{
    int lc;
    memset(both, 0, sizeof both); nboth = 0;
    for (lc = 1; lc <= ncells; lc++) {
        if (!cell_used[lc] || row[lc][4].kind == ROW_ZERO) continue;             /* not a register */
        if (row[lc][4].kind == ROW_ONE || row[lc][5].kind == ROW_ONE) continue;   /* no preset, or no clear */
        both[lc] = cp_can(cp_f5, lc);
        nboth += both[lc] != 0;
    }
}

static const char CP_NOTE[] = "clear and preset can be active together; the register's value is then not defined by the design (the device decides)";
static const char SC_NOTE[] = "the register clears itself (its clear is active whenever its own output is 1): it shows 1 only for the length of a delay, a timing-dependent pulse";
static const char CP_NOTE2[] = "clear and preset active together could not be excluded (search given up); if they are, the register's value is not defined by the design";

static int vlog;                                /* 1: expressions in Verilog syntax, 0: AHDL */

static void put_term(Text *o, int lc, int t)
{
    const Row *r = &row[lc][t];
    int i, n = 0, pol = 0, k = 0, c;
    if (r->kind == ROW_ZERO) { text_put(o, vlog ? "1'b0" : "GND"); return; }
    if (r->kind == ROW_ONE) { text_put(o, vlog ? "1'b1" : "VCC"); return; }
    for (i = 0; i < r->n; i++) {
        c = line_kind(lc, r->line[i], &n, &pol, &k);
        if (i) text_put(o, " & ");
        if (pol) text_put(o, vlog ? "~" : "!");
        if (c == 'D') text_printf(o, "p%s", pn(ded_pin(n)));
        else if (c == 'P') text_printf(o, "p%s", pn(cell_pin(n)));
        else if (c == 'F') text_printf(o, "lc%d", n);
        else text_printf(o, "x%d_%d", n, 7 + k);
    }
}

/* the data function of a cell: (term 3 # term 2 # term 1) $ term 0 */
static void put_data(Text *o, int lc)
{
    int t, n = 0, inv = row[lc][0].kind == ROW_ONE, x = row[lc][0].kind == ROW_LIST;
    int one = 0;
    for (t = 1; t <= 3; t++) { if (row[lc][t].kind == ROW_ONE) one = 1; if (row[lc][t].kind == ROW_LIST) n++; }
    if (inv) text_put(o, vlog ? "~(" : "!(");
    else if (x) text_put(o, "(");
    if (one) text_put(o, vlog ? "1'b1" : "VCC");
    else if (!n) text_put(o, vlog ? "1'b0" : "GND");
    else {
        int first = 1;
        for (t = 3; t >= 1; t--) {         /* the compiler fills the OR terms from the last product to the first */
            if (row[lc][t].kind != ROW_LIST) continue;
            if (!first) text_put(o, vlog ? " | " : " # ");
            put_term(o, lc, t);
            first = 0;
        }
    }
    if (inv) text_put(o, ")");
    else if (x) { text_put(o, vlog ? ") ^ (" : ") $ ("); put_term(o, lc, 0); text_put(o, ")"); }
}

static const char *cell_mode(int lc)
{
    if (row[lc][4].kind == ROW_ZERO) return row[lc][6].kind == ROW_ONE ? "LCELL" : "LATCH";
    return "DFF";
}

/* use of the pin of a cell: 0 none, 'I' input, 'O' output, 'B' bidirectional, 'Z' output that is
   never enabled. A pin whose output-enable row is constant 0 is not an unused pin (an unused pin is
   driven by its unused cell): with nothing reading it, it is the never-enabled output of its cell
   when the cell holds logic, and an input that nothing reads when the cell holds none (the
   compiler keeps such an input three-stated when it has a pin assignment). */
static int pin_use(int lc)
{
    int k = row[lc][9].kind;
    if (!cell_pin(lc)) return 0;
    if (k == ROW_ZERO) return pin_read[lc] ? 'I' : (cell_used[lc] ? 'Z' : 'I');
    if (!cell_used[lc]) return pin_read[lc] ? 'I' : 0;
    if (k == ROW_LIST) return pin_read[lc] ? 'B' : 'O';
    return 'O';
}

/* the design as AHDL; the same statements make the text report */
static void put_design(Text *o, const char *name, int report)
{
    int lc, k, n, first;
    const char *sep = report ? "" : "\t";
    if (!report) {
        static const char *const kind[3] = {"INPUT", "OUTPUT", "BIDIR"};
        static const int code[3] = {'I', 'O', 'B'};
        text_printf(o, "SUBDESIGN %s\n(\n", name);
        for (k = 0; k < 3; k++) {
            first = 1;
            if (k == 0) for (n = 0; n < ded_count(); n++) if (ded_read[n]) { text_printf(o, "%sp%s", first ? "\t" : ", ", pn(ded_pin(n))); first = 0; }
            for (lc = 1; lc <= ncells; lc++)
                if (pin_use(lc) == code[k] || (k == 1 && pin_use(lc) == 'Z')) { text_printf(o, "%sp%s", first ? "\t" : ", ", pn(cell_pin(lc))); first = 0; }
            if (!first) text_printf(o, " : %s;\n", kind[k]);
        }
        text_put(o, ")\nVARIABLE\n");
        for (lc = 1; lc <= ncells; lc++) {
            if (cell_used[lc]) text_printf(o, "\tlc%d : %s;\n", lc, cell_mode(lc));
            for (k = 0; k < 2; k++) if (exp_used[lc][k]) text_printf(o, "\tx%d_%d : NODE;\n", lc, 7 + k);
        }
        text_put(o, "BEGIN\n");
    }
    for (lc = 1; lc <= ncells; lc++)
        for (k = 0; k < 2; k++)
            if (exp_used[lc][k]) { text_printf(o, "%sx%d_%d = EXP(", sep, lc, 7 + k); put_term(o, lc, 7 + k); text_put(o, ");\n"); }
    for (lc = 1; lc <= ncells; lc++) {
        const char *m;
        if (!cell_used[lc]) continue;
        m = cell_mode(lc);
        if (m[0] == 'L' && m[1] == 'C') { text_printf(o, "%slc%d = ", sep, lc); put_data(o, lc); text_put(o, ";\n"); continue; }
        text_printf(o, "%slc%d.d = ", sep, lc); put_data(o, lc); text_put(o, ";\n");
        if (m[0] == 'D' && on_global_clock(lc)) text_printf(o, "%slc%d.clk = GLOBAL(p%s);\n", sep, lc, pn(clock_pin()));
        else if (m[0] == 'L' && row[lc][6].kind == ROW_ZERO) text_printf(o, "%slc%d.ena = GLOBAL(p%s);\n", sep, lc, pn(clock_pin()));
        else { text_printf(o, "%slc%d.%s = ", sep, lc, m[0] == 'D' ? "clk" : "ena"); put_term(o, lc, 6); text_put(o, ";\n"); }
        if (m[0] == 'D') {
            if (both[lc]) text_printf(o, "%s-- WARNING lc%d: %s\n", sep, lc, both[lc] == 1 ? CP_NOTE : CP_NOTE2);
            if (row[lc][5].kind != ROW_ONE) { text_printf(o, "%slc%d.clrn = ", sep, lc); put_term(o, lc, 5); text_put(o, ";\n"); }
            if (row[lc][4].kind != ROW_ONE) { text_printf(o, "%slc%d.prn = ", sep, lc); put_term(o, lc, 4); text_put(o, ";\n"); }
        }
    }
    for (lc = 1; lc <= ncells; lc++) {
        int u = pin_use(lc);
        if (u == 'Z') { text_printf(o, "%sp%s = TRI(lc%d, GND);\n", sep, pn(cell_pin(lc)), lc); continue; }
        if (u != 'O' && u != 'B') continue;
        if (row[lc][9].kind == ROW_LIST) { text_printf(o, "%sp%s = TRI(lc%d, ", sep, pn(cell_pin(lc)), lc); put_term(o, lc, 9); text_put(o, ");\n"); }
        else text_printf(o, "%sp%s = lc%d;\n", sep, pn(cell_pin(lc)), lc);
    }
    if (!report) text_put(o, "END;\n");
}

static void put_acf(Text *o, const char *name)
{
    int lc, n, u;
    text_printf(o, "CHIP %s\nBEGIN\n\tDEVICE = %s;\n", name, devname);
    for (n = 0; n < ded_count(); n++) if (ded_read[n]) text_printf(o, "\t|p%s : INPUT_PIN = %s;\n", pn(ded_pin(n)), pn(ded_pin(n)));
    for (lc = 1; lc <= ncells; lc++)
        if ((u = pin_use(lc)) != 0)
            text_printf(o, "\t|p%s : %s_PIN = %s;\n", pn(cell_pin(lc)), u == 'I' ? "INPUT" : (u == 'O' || u == 'Z' ? "OUTPUT" : "BIDIR"), pn(cell_pin(lc)));
    for (lc = 1; lc <= ncells; lc++)
        if (cell_used[lc] && !(pin_use(lc) && pin_use(lc) != 'I')) text_printf(o, "\t|lc%d : LOCATION = LC%d;\n", lc, lc);
    text_put(o, "END;\n\nGLOBAL_PROJECT_SYNTHESIS_ASSIGNMENT_OPTIONS\nBEGIN\n\tDEVICE_FAMILY = MAX5000;\n\tAUTO_GLOBAL_CLOCK = OFF;\n\tSTYLE = KEEP;\nEND;\n\n");
    if (file_a.security) text_put(o, "GLOBAL_PROJECT_DEVICE_OPTIONS\nBEGIN\n\tSECURITY_BIT = ON;\nEND;\n\n");
    text_put(o, "DEFINE_LOGIC_SYNTHESIS_STYLE KEEP.MAX5000\nBEGIN\n\tMINIMIZATION = NONE;\nEND;\n");
}

/* Clear and preset of a register in the Verilog model, as the vendor Simulator shows them (probe runs r6_*, r6b_*,
   r6c_*; notes in the README). c = clear, p = preset, both active at 0, read after the instant has settled (#0), so
   that the order in which the simulator updates the two signals cannot decide:
     c active,   p active      x      (no priority; a clock edge changes nothing)
     c active,   p inactive    0
     c active,   p unknown     0      (an active clear beats an unknown preset)
     c inactive, p active      1
     c unknown,  p active      x
     c inactive, p unknown     x, unless the register already holds 1
     c unknown,  p inactive    x, unless the register already holds 0
     c unknown,  p unknown     x
     c inactive, p inactive    holds; on MAX 9000 (mode 1, 2), coming straight from both active: 0, or 1 when the
                               clear is on the global clear line (mode 2), which is released sooner
   A register whose clear or preset reads its own output can keep changing within one instant; after 50 rounds in
   one instant it is x until a later time, so that the simulator always moves on. */
/* The clock block of a register model: q takes the data present just before a rising edge (the data and the
 * enable are read through 1 ns wires). A pulse of no width is not an edge: a clock function that falls and rises,
 * or rises and falls, within one instant before any register has moved (two of its inputs changing together) leaves
 * the register as it was. An edge while clear or preset is active does nothing. With an unknown enable the register
 * keeps a value its data agrees with, else x. With an unknown clear (preset) the vendor Simulator keeps 0 (1) only
 * when the register holds it and takes it again, and shows unknown otherwise (seen on registers whose clear came
 * from an unknown cell); the model copies it. A register clocked more than 50 times within one instant (its clock
 * made from its own output) goes unknown, as the cells on a logic loop do. */
static void put_vedge(Text *o, const char *q, int ena)
{
    text_printf(o, "  reg %s_fl = 1'b0;\n  reg %s_up = 1'b0;\n  reg %s_pv;\n  always @(%s_clk) begin\n"
                   "    if (%s_ck === 1'b0 && %s_clk === 1'b1 && !%s_fl && %s_clrn !== 1'b0 && %s_prn !== 1'b0) begin\n"
                   "      %s_pv = %s; %s_up = 1'b1; %s_up <= 1'b0;\n"
                   "      if ($time != %s_at) begin %s_at = $time; %s_an = 0; end\n      %s_an = %s_an + 1;\n", q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q);
    if (ena) text_printf(o, "      %s_nx = (%s_ep === 1'b1) ? %s_dp : (%s_ep === 1'b0 || %s_dp === %s) ? %s : 1'bx;\n", q, q, q, q, q, q, q);
    else text_printf(o, "      %s_nx = %s_dp;\n", q, q);
    text_printf(o, "      if (%s_an > 50) %s <= 1'bx;\n      else ", q, q);
    text_printf(o, "if (%s_clrn === 1'b1 && %s_prn === 1'b1) %s <= %s_nx;\n"
                   "      else if (%s_clrn !== 1'b1 && %s_prn !== 1'b1) %s <= 1'bx;\n"
                   "      else if (%s_clrn !== 1'b1) %s <= (%s_nx === 1'b0 && %s === 1'b0) ? 1'b0 : 1'bx;\n"
                   "      else %s <= (%s_nx === 1'b1 && %s === 1'b1) ? 1'b1 : 1'bx;\n    end\n", q, q, q, q, q, q, q, q, q, q, q, q, q, q);
    text_printf(o, "    if (%s_ck === 1'b1 && %s_clk === 1'b0) begin\n      if (%s_up) begin %s <= %s_pv; %s_up = 1'b0; end\n      %s_fl = 1'b1; %s_fl <= 1'b0;\n    end\n"
                   "    %s_ck = %s_clk;\n  end\n", q, q, q, q, q, q, q, q, q, q);
}
static void put_vasync(Text *o, const char *q, int mode)
{
    text_printf(o, "  initial #1 %s_go = 1'b1;\n  always @(%s_clrn or %s_prn or %s_go) begin\n    #0;\n"
                   "    if ($time != %s_at) begin %s_at = $time; %s_an = 0; end\n    %s_an = %s_an + 1;\n"
                   "    if (!%s_go) ;\n"
                   "    else if (%s_an > 50) %s <= 1'bx;\n"
                   "    else if (%s_clrn === 1'b0 && %s_prn === 1'b0) begin %s <= 1'bx; %s_cp = 1'b1; end\n"
                   "    else if (%s_clrn === 1'b0) begin %s <= 1'b0; %s_cp = 1'b0; end\n"
                   "    else if (%s_prn === 1'b0) begin %s <= (%s_clrn === 1'b1) ? 1'b1 : 1'bx; %s_cp = 1'b0; end\n"
                   "    else if (%s_clrn === 1'b1 && %s_prn === 1'b1) begin ",
                q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q, q);
    if (mode) text_printf(o, "if (%s_cp) %s <= 1'b%d; ", q, q, mode == 2);
    text_printf(o, "%s_cp = 1'b0; end\n"
                   "    else begin\n"
                   "      if (%s_clrn !== 1'b1 && %s_prn !== 1'b1) %s <= 1'bx;\n"
                   "      else if (%s_clrn !== 1'b1) begin if (%s !== 1'b0) %s <= 1'bx; end\n"
                   "      else if (%s !== 1'b1) %s <= 1'bx;\n"
                   "      %s_cp = 1'b0;\n    end\n  end\n",
                q, q, q, q, q, q, q, q, q, q);
}
/* _go: the block does nothing before 1 ns (at the very start the signals have no level yet), then looks once: an
   unknown clear or preset is there from the start without any change. */
#define VASYNC_DECL "  reg %s_go = 1'b0;\n  reg %s_cp = 1'b0;\n  reg %s_nx;\n  integer %s_an = 0;\n  time %s_at = 0;\n"

/* A Verilog model of the decoded design: one module, the pins as ports. Registers start low
   (the parts clear every register at power-up); a register with clear and preset both active is
   given the cleared value here, the data sheet does not define it. */
static void put_verilog(Text *o, const char *name)
{
    int lc, k, n, u, first = 1;
    vlog = 1;
    text_put(o, "// Behavioural model without timing. A register takes the data present just before its\n"
                "// clock edge (a change from 0 to 1; the level at the start is not an edge) and starts at 0;\n"
                "// preset and clear active together give x; a latch starts at x.\n"
                "`timescale 1ns/1ns\n");
    text_printf(o, "module %s(", name);
    for (n = 0; n < ded_count(); n++) if (ded_read[n]) { text_printf(o, "%sp%s", first ? "" : ", ", pn(ded_pin(n))); first = 0; }
    for (lc = 1; lc <= ncells; lc++) if (pin_use(lc)) { text_printf(o, "%sp%s", first ? "" : ", ", pn(cell_pin(lc))); first = 0; }
    text_put(o, ");\n");
    for (n = 0; n < ded_count(); n++) if (ded_read[n]) text_printf(o, "  input p%s;\n", pn(ded_pin(n)));
    for (lc = 1; lc <= ncells; lc++)
        if ((u = pin_use(lc)) != 0) text_printf(o, "  %s p%s;\n", u == 'I' ? "input" : (u == 'O' || u == 'Z' ? "output" : "inout"), pn(cell_pin(lc)));
    for (lc = 1; lc <= ncells; lc++) {
        const char *m = cell_mode(lc);
        for (k = 0; k < 2; k++) if (exp_used[lc][k]) text_printf(o, "  wire x%d_%d;\n", lc, 7 + k);
        if (!cell_used[lc]) continue;
        if (m[0] == 'L' && m[1] == 'C') text_printf(o, "  wire lc%d;\n", lc);
        else if (m[0] == 'D') {
            char q[16];
            sprintf(q, "lc%d", lc);
            text_printf(o, VASYNC_DECL, q, q, q, q, q);
            text_printf(o, "  reg lc%d = 1'b0;\n  reg lc%d_ck;\n  wire lc%d_d, lc%d_clk, lc%d_clrn, lc%d_prn;\n  wire #1 lc%d_dp = lc%d_d;\n", lc, lc, lc, lc, lc, lc, lc, lc);
        }
        else text_printf(o, "  reg lc%d;\n  wire lc%d_d, lc%d_ena;\n", lc, lc, lc);
    }
    for (lc = 1; lc <= ncells; lc++)
        for (k = 0; k < 2; k++)
            if (exp_used[lc][k]) { text_printf(o, "  assign x%d_%d = ~(", lc, 7 + k); put_term(o, lc, 7 + k); text_put(o, ");\n"); }
    for (lc = 1; lc <= ncells; lc++) {
        const char *m;
        if (!cell_used[lc]) continue;
        m = cell_mode(lc);
        if (m[0] == 'L' && m[1] == 'C') { text_printf(o, "  assign lc%d = ", lc); put_data(o, lc); text_put(o, ";\n"); continue; }
        text_printf(o, "  assign lc%d_d = ", lc); put_data(o, lc); text_put(o, ";\n");
        if (m[0] == 'D') {
            if (on_global_clock(lc)) text_printf(o, "  assign lc%d_clk = p%s;\n", lc, pn(clock_pin()));
            else { text_printf(o, "  assign lc%d_clk = ", lc); put_term(o, lc, 6); text_put(o, ";\n"); }
            text_printf(o, "  assign lc%d_clrn = ", lc); put_term(o, lc, 5); text_put(o, ";\n");
            text_printf(o, "  assign lc%d_prn = ", lc); put_term(o, lc, 4); text_put(o, ";\n");
            if (both[lc]) text_printf(o, "  // WARNING lc%d: %s\n", lc, both[lc] == 1 ? CP_NOTE : CP_NOTE2);
            if (racing[lc]) text_printf(o, "  // lc%d: timing race. One input can make the clock edge and change the data, clear or preset at\n"
                                            "  // the same instant; the device decides by its delays, this model takes the data before the edge.\n", lc);
            {
                char q[16];
                sprintf(q, "lc%d", lc);
                put_vedge(o, q, 0);
                put_vasync(o, q, 0);
            }
        } else {
            if (row[lc][6].kind == ROW_ZERO) text_printf(o, "  assign lc%d_ena = p%s;\n", lc, pn(clock_pin()));
            else { text_printf(o, "  assign lc%d_ena = ", lc); put_term(o, lc, 6); text_put(o, ";\n"); }
            if (racing[lc]) text_printf(o, "  // lc%d: timing race. One input can change the enable and the data of this latch at the same instant.\n", lc);
            text_printf(o, "  always @* if (lc%d_ena) lc%d = lc%d_d;\n", lc, lc, lc);
        }
    }
    for (lc = 1; lc <= ncells; lc++) {
        u = pin_use(lc);
        if (u == 'Z') { text_printf(o, "  assign p%s = 1'bz;\n", pn(cell_pin(lc))); continue; }
        if (u != 'O' && u != 'B') continue;
        if (row[lc][9].kind == ROW_LIST) { text_printf(o, "  assign p%s = (", pn(cell_pin(lc))); put_term(o, lc, 9); text_printf(o, ") ? lc%d : 1'bz;\n", lc); }
        else text_printf(o, "  assign p%s = lc%d;\n", pn(cell_pin(lc)), lc);
    }
    text_put(o, "endmodule\n");
    vlog = 0;
}

#include "max9000.h"

static void put_report(Text *o);

static void do_decode(const unsigned char *d, size_t len, const char *dopt, Text *o)
{
    load(d, len, dopt, 1);
    analyse();
    put_report(o);
}

/* the text report of the loaded and analysed file */
static void put_report(Text *o)
{
    int lc, n, u, used = 0, ex = 0, g = 0;
    for (lc = 1; lc <= ncells; lc++) { used += cell_used[lc]; ex += exp_used[lc][0] + exp_used[lc][1]; if (cell_used[lc] && (row[lc][4].kind != ROW_ZERO || row[lc][6].kind == ROW_ZERO) && on_global_clock(lc)) g = 1; }
    text_printf(o, "Device   : %s\nPackage  : %s, %d pins\n", devname, ldev ? lpkg->package : pkg->package, ldev ? lpkg->npins : pkg->npins);
    if (ldev) text_put(o, "Fuses    : POF\n"); else text_printf(o, "Fuses    : %d (%s)\n", dev->nfuse, file_a.is_pof ? "POF" : "JEDEC");
    text_printf(o, "Security : %s\nLogic cells used : %d of %d\nExpanders used   : %d of %d\n", file_a.security ? "on" : "off", used, ncells, ex, 2 * ncells);
    if (g) text_printf(o, "Clock            : global, pin %s%s\n\nPins\n", pn(clock_pin()), ldev ? " (LAB by LAB)" : "");
    else text_put(o, "Clock            : product terms\n\nPins\n");
    for (n = 0; n < ded_count(); n++) text_printf(o, "p%-3s dedicated input%s\n", pn(ded_pin(n)), ded_read[n] ? "" : ", not read");
    for (lc = 1; lc <= ncells; lc++) {
        if (!cell_pin(lc)) continue;
        u = pin_use(lc);
        text_printf(o, "p%-3s LC%-3d %s\n", pn(cell_pin(lc)), lc, u == 'I' ? (pin_read[lc] ? "input" : "input, read by nothing (three-state)") : u == 'Z' ? "output, never enabled (three-state)" : u == 'O' ? (cell_used[lc] ? "output" : "output of an unused cell") : u == 'B' ? "bidirectional" :
                    (row[lc][9].kind == ROW_ONE ? "driven by an unused cell: leave unconnected" : "not used"));
    }
    text_put(o, "An output may be a pin the original design did not use: the compiler leaves the pin of a\n"
                "buried logic cell driven by that cell, and the fuses are those of an output.\n");
    if (nracing) {
        int col = 0;
        text_printf(o, "\nWARNING: timing races in %d logic cell%s. In each of them one input pin can make the clock\n"
                       "edge (or change the latch enable) and change the data, clear or preset at the same instant.\n"
                       "What the device does then depends on its delays. The design files are not affected; the\n"
                       "Verilog model has no delays and may differ from the device on these cells:\n", nracing, nracing == 1 ? "" : "s");
        for (lc = 1; lc <= ncells; lc++) if (racing[lc]) { text_printf(o, "%slc%d", col ? (col % 12 ? ", " : ",\n") : "", lc); col++; }
        text_put(o, "\n");
    } else text_put(o, "\nTiming races: none found.\n");
    if (nboth) {
        int col = 0;
        text_printf(o, "\nWARNING: clear and preset can be active together in %d register%s. While both are active the\n"
                       "value of the register is not defined by the design: the device decides. The design files\n"
                       "carry a comment at each of these registers (a * marks one where the search was given up and\n"
                       "the case could not be excluded):\n", nboth, nboth == 1 ? "" : "s");
        for (lc = 1; lc <= ncells; lc++) if (both[lc]) { text_printf(o, "%slc%d%s", col ? (col % 12 ? ", " : ",\n") : "", lc, both[lc] == 2 ? "*" : ""); col++; }
        text_put(o, "\n");
    } else text_put(o, "\nClear and preset active together: not possible in any register.\n");
    text_put(o, "\nEquations (pN = pin N, lcN = logic cell N, xN_T = expander term T of cell N)\n");
    put_design(o, "design", 1);
}

static void do_dump(const unsigned char *d, size_t len, const char *dopt, Text *o)
{
    int lc, t, i, k;
    load(d, len, dopt, ldev ? 1 : 0);
    if (!dev) {
        load(d, len, dopt, 1);
        text_printf(o, "Device   : %s\nFuses    : POF\nSecurity : %s\n\n", devname, file_a.security ? "on" : "off");
        for (lc = 1; lc <= ncells; lc++) {
            text_printf(o, "LC%d", lc);
            if (cell_pin(lc)) text_printf(o, " pin %s", pn(cell_pin(lc)));
            text_put(o, "\n");
            for (t = 0; t < 10; t++) {
                char buf[MAXW + 1];
                memset(buf, row[lc][t].kind == ROW_ZERO ? '0' : '1', (size_t)width);
                for (i = 0; i < row[lc][t].n && row[lc][t].kind == ROW_LIST; i++) buf[row[lc][t].line[i]] = '0';
                buf[width] = 0;
                text_printf(o, " %d %s\n", t, buf);
            }
        }
        return;
    }
    text_printf(o, "Device   : %s\nFuses    : %d (%s)\nSecurity : %s\n\n", devname, dev->nfuse, file_a.is_pof ? "POF" : "JEDEC", file_a.security ? "on" : "off");
    for (lc = 1; lc <= dev->cells; lc++) {
        text_printf(o, "LC%d", lc);
        if ((lc & 1) && pkg->io[lc]) text_printf(o, " pin %s", pn(pkg->io[lc]));
        text_put(o, "\n");
        for (t = 0; t < 10; t++) {
            const unsigned char *fz = file_a.fuse + (dev->cell_of_lc[lc] * 10 + t) * dev->width;
            char buf[MAXW + 1];
            for (i = 0; i < dev->width; i++) buf[i] = (char)('0' + fz[i]);
            buf[dev->width] = 0;
            text_printf(o, " %d %s\n", t, buf);
        }
    }
    k = dev->cells * 10 * dev->width;
    text_printf(o, "fuses %d-%d: ", k, dev->nfuse - 1);
    for (i = k; i < dev->nfuse; i++) text_printf(o, "%d", file_a.fuse[i]);
    text_put(o, "\n");
}

static void do_diff(const unsigned char *da, size_t la, const unsigned char *db, size_t lb, Text *o)
{
    int i, n = 0;
    read_any(da, la, &file_b);
    read_any(db, lb, &file_a);
    if (file_a.large || file_b.large) refuse("DIFF_NOT_DEFINED_FOR_DEVICE", "no fuse numbering for the multi-LAB parts");
    if (file_a.nfuse != file_b.nfuse) refuse("DIFF_FUSE_COUNT", "%d and %d fuses", file_b.nfuse, file_a.nfuse);
    for (i = 0; i < file_a.nfuse; i++)
        if (file_a.fuse[i] != file_b.fuse[i]) { n++; text_printf(o, "fuse %d: %d -> %d\n", i, file_b.fuse[i], file_a.fuse[i]); }
    if (file_a.security != file_b.security) text_printf(o, "security: %d -> %d\n", file_b.security, file_a.security);
    text_printf(o, "differing fuses: %d of %d\n", n, file_a.nfuse);
}

/* convert: the fuses and the security bit written again as JEDEC or POF */
static size_t do_convert(const unsigned char *d, size_t len, const char *dopt, int to_pof, unsigned char *out)
{
    load(d, len, dopt, 0);
    if (!dev) refuse("CONVERT_NOT_DEFINED_FOR_DEVICE", "MAX+PLUS II writes no JEDEC file for %s", devname);
    return to_pof ? write_pof(&file_a, dev, devname, out) : write_jed(&file_a, dev, devname, out);
}

static void do_devices(Text *o)
{
    int i;
    for (i = 0; i < NPART; i++) {
        if (PART[i].device >= 100) text_printf(o, "%-18s %-8s package %s, %d pins, POF only\n", PART[i].name, LDEVICE[PART[i].device - 100].name, LPACKAGE[PART[i].package].package, LPACKAGE[PART[i].package].npins);
        else text_printf(o, "%-18s %-8s package %s, %d pins\n", PART[i].name, DEVICE[PART[i].device].name, PACKAGE[PART[i].package].package, PACKAGE[PART[i].package].npins);
    }
}

/* ---------------------------------------------------------------- selftest */

#include "selftest.h"

static unsigned long fnv(const char *p, size_t n)
{
    unsigned long h = 2166136261UL;
    size_t i;
    for (i = 0; i < n; i++) { h ^= (unsigned char)p[i]; h = (h * 16777619UL) & 0xFFFFFFFFUL; }
    return h;
}

static unsigned char st_jed[MAXFILE], st_pof[MAXFILE], st_jed2[MAXFILE];
static FuseFile st_ff;
static unsigned long st_hash[4];
static volatile int st_stage;

/* One embedded design: its fuses are written as a JEDEC file, read back, decoded, emitted, written
   as a POF, read back and written as a JEDEC file again. flip >= 0 inverts that fuse first.
   Returns 0 done (hashes in st_hash), 3 refused (name in refuse_name), 1 a round trip differs. */
static int st_run(const SelfCase *c, long flip)
{
    const Part *part = find_part(c->part);
    const Device *D;
    Text t[4];
    size_t n, n2, n3;
    int i;
    if (!part || part->device >= 100) return 1;
    D = &DEVICE[part->device];
    memset(&st_ff, 0, sizeof st_ff);
    memset(st_ff.fuse, 1, (size_t)D->nfuse);
    for (i = 0; i < c->nzero; i++) st_ff.fuse[c->zero[i]] = 0;
    if (flip >= 0) st_ff.fuse[flip] ^= 1;
    st_ff.nfuse = D->nfuse; st_ff.extra = 0xFF;
    n = write_jed(&st_ff, D, c->part, st_jed);
    if (setjmp(refuse_jmp)) return 3;
    load(st_jed, n, c->part, 1);
    analyse();
    memset(t, 0, sizeof t);
    put_report(&t[0]); put_design(&t[1], "design", 0); put_acf(&t[2], "design"); put_verilog(&t[3], "design");
    for (i = 0; i < 4; i++) { st_hash[i] = fnv(t[i].s ? t[i].s : "", t[i].n); free(t[i].s); }
    n2 = write_pof(&file_a, D, c->part, st_pof);
    read_any(st_pof, n2, &file_b);
    if (file_b.nfuse != D->nfuse || memcmp(file_b.fuse, st_ff.fuse, (size_t)D->nfuse) != 0 || file_b.extra != 0xFF) return 1;
    file_b.has_tool = 0; file_b.has_title = 0;
    n3 = write_jed(&file_b, D, c->part, st_jed2);
    if (n3 != n || memcmp(st_jed, st_jed2, n) != 0) return 1;
    return 0;
}

/* mode 0: check; 1: check with one logic fuse of the first design inverted (must end in FAIL);
   2: print the hashes of the embedded designs (used when the embedded set is made) */
static int do_selftest(int mode)
{
    static const char *const what[4] = {"report", "design file", "assignment file", "Verilog model"};
    int c, i, checks = 0, failed = 0;
    for (c = 0; c < NSELF; c++) {
        const SelfCase *sc = &SELF[c];
        const Device *D = &DEVICE[find_part(sc->part)->device];
        long k = (long)D->cells * 10 * D->width;
        int rc = st_run(sc, (mode == 1 && c == 0) ? (long)sc->zero[0] : -1);
        if (mode == 2) { printf("%s %d %08lx %08lx %08lx %08lx\n", sc->name, rc, st_hash[0], st_hash[1], st_hash[2], st_hash[3]); continue; }
        checks++;
        if (rc != 0) { failed++; printf("FAIL %s: %s\n", sc->name, rc == 3 ? refuse_name : "file round trip"); }
        else {
            checks++;       /* the round trip passed */
            for (i = 0; i < 4; i++) { checks++; if (st_hash[i] != sc->hash[i]) { failed++; printf("FAIL %s: %s differs\n", sc->name, what[i]); } }
        }
        st_run(sc, -1);     /* twice: the second pass must give the same texts */
        for (i = 0; i < 4; i++) { checks++; if (st_hash[i] != sc->hash[i] && mode == 0) { failed++; printf("FAIL %s: %s differs on the second pass\n", sc->name, what[i]); } }
        checks++;
        if (st_run(sc, k + 3) != 3 || strcmp(refuse_name, "CONSTANT_CELL_FUSE") != 0) { failed++; printf("FAIL %s: a changed constant fuse was not refused\n", sc->name); }
        checks++;
        if (st_run(sc, k + 20 * D->cells + 1) != 3 || strcmp(refuse_name, "CLOCK_MODE_FUSES_DISAGREE") != 0) { failed++; printf("FAIL %s: disagreeing clock-mode fuses were not refused\n", sc->name); }
    }
    if (mode == 2) return 0;
    printf("selftest: %d designs, %d checks, %d failed\n%s\n", NSELF, checks, failed, failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}

/* ---------------------------------------------------------------- main */

static const char USAGE[] =
    "usage: " TOOL " decode <file> [-d DEVICE] [-o FILE]\n"
    "       " TOOL " emit <file> [-d DEVICE] [-n NAME] -o DIR\n"
    "       " TOOL " dump <file> [-d DEVICE] [-o FILE]\n"
    "       " TOOL " diff <file A> <file B> [-o FILE]\n"
    "       " TOOL " convert <file> -o OUT.{jed|pof} [-d DEVICE]\n"
    "       " TOOL " devices\n"
    "       " TOOL " selftest [--fail]\n"
    "       " TOOL " --version\n";

static unsigned char *slurp(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    unsigned char *buf;
    size_t n;
    if (!f) { fprintf(stderr, TOOL ": cannot read %s\n", path); return NULL; }
    buf = (unsigned char *)malloc(MAXFILE + 1);
    if (!buf) die("out of memory");
    n = fread(buf, 1, MAXFILE + 1, f);
    fclose(f);
    if (n > MAXFILE) { fprintf(stderr, TOOL ": %s is too large\n", path); free(buf); return NULL; }
    *len = n;
    return buf;
}

static int spill(const char *path, const char *s, size_t n)
{
    FILE *f = fopen(path, "wb");
    if (!f) return 0;
    if (n && fwrite(s, 1, n, f) != n) { fclose(f); return 0; }
    return fclose(f) == 0;
}

static int fuse_ext(const char *s)
{
    size_t l = strlen(s);
    char e[5];
    int i;
    if (l < 4) return 0;
    for (i = 0; i < 4; i++) { char c = s[l - 4 + i]; e[i] = (char)((c >= 'A' && c <= 'Z') ? c + 32 : c); }
    e[4] = 0;
    return strcmp(e, ".jed") == 0 ? 1 : (strcmp(e, ".pof") == 0 ? 2 : 0);
}

static int name_ok(const char *s)
{
    size_t i, l = strlen(s);
    if (l < 1 || l > 32 || !((s[0] | 32) >= 'a' && (s[0] | 32) <= 'z')) return 0;
    for (i = 0; i < l; i++)
        if (!(((s[i] | 32) >= 'a' && (s[i] | 32) <= 'z') || (s[i] >= '0' && s[i] <= '9') || s[i] == '_')) return 0;
    return 1;
}

int main(int argc, char **argv)
{
    const char *cmd, *pos[4], *od = NULL, *oo = NULL, *on = NULL;
    int npos = 0, i, nopt = 0;
    unsigned char *da = NULL, *db = NULL;
    size_t la = 0, lb = 0;
    Text out = {0, 0, 0}, t2 = {0, 0, 0}, t3 = {0, 0, 0}, t4 = {0, 0, 0}, t5 = {0, 0, 0};

    fprintf(stderr, TOOL " v" VERSION " by Darksoft. Use at your own risk.\n");
    if (argc == 2 && strcmp(argv[1], "--version") == 0) { printf(TOOL " v" VERSION "\n"); return 0; }
    if (argc < 2) { fputs(USAGE, stderr); return 2; }
    cmd = argv[1];
    if (strcmp(cmd, "selftest") == 0) {
        if (argc == 2) return do_selftest(0);
        if (argc == 3 && strcmp(argv[2], "--fail") == 0) return do_selftest(1);
        if (argc == 3 && strcmp(argv[2], "--print") == 0) return do_selftest(2);
        fputs(USAGE, stderr); return 2;
    }
    for (i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (strcmp(a, "-d") == 0 || strcmp(a, "-o") == 0 || strcmp(a, "-n") == 0) {
            const char **slot = a[1] == 'd' ? &od : (a[1] == 'o' ? &oo : &on);
            if (i + 1 >= argc || *slot) { fputs(USAGE, stderr); return 2; }
            *slot = argv[++i];
            nopt++;
        } else if (a[0] == '-') { fputs(USAGE, stderr); return 2; }
        else if (npos < 4) pos[npos++] = a;
        else npos++;
    }
    if (strcmp(cmd, "devices") == 0 && npos == 0 && nopt == 0) {
        do_devices(&out);
    } else if ((strcmp(cmd, "decode") == 0 || strcmp(cmd, "dump") == 0) && npos == 1 && !on) {
        da = slurp(pos[0], &la);
        if (!da) return 1;
        if (setjmp(refuse_jmp)) goto refused;
        if (m9_is_pof(da, la)) { m9_read_pof(da, la); if (cmd[1] == 'e') m9_put_report(&out); else m9_put_dump(&out); }
        else if (cmd[1] == 'e') do_decode(da, la, od, &out); else do_dump(da, la, od, &out);
    } else if (strcmp(cmd, "diff") == 0 && npos == 2 && !od && !on) {
        da = slurp(pos[0], &la);
        db = slurp(pos[1], &lb);
        if (!da || !db) return 1;
        if (setjmp(refuse_jmp)) goto refused;
        if (m9_is_pof(da, la)) m9_do_diff(da, la, db, lb, &out); else do_diff(da, la, db, lb, &out);
    } else if (strcmp(cmd, "convert") == 0 && npos == 1 && oo && !on && fuse_ext(oo)) {
        static unsigned char conv[MAXFILE];
        size_t n;
        da = slurp(pos[0], &la);
        if (!da) return 1;
        if (setjmp(refuse_jmp)) goto refused;
        if (m9_is_pof(da, la)) refuse("CONVERT_NOT_FOR_THIS_FAMILY", NULL);
        n = do_convert(da, la, od, fuse_ext(oo) == 2, conv);
        if (!spill(oo, (const char *)conv, n)) { fprintf(stderr, TOOL ": cannot write %s\n", oo); return 1; }
        return 0;
    } else if (strcmp(cmd, "emit") == 0 && npos == 1 && oo) {
        const char *volatile name = on ? on : "design";
        char path[1200];
        if (!name_ok(name)) { fputs(TOOL ": the name must be a letter followed by letters, digits or _ (at most 32)\n", stderr); return 2; }
        da = slurp(pos[0], &la);
        if (!da) return 1;
        if (setjmp(refuse_jmp)) goto refused;
        if (m9_is_pof(da, la)) {
            m9_read_pof(da, la);
            m9_put_design(&out, name); m9_put_acf(&t2, name, 0); m9_put_acf(&t5, name, 1); m9_put_verilog(&t3, name); m9_put_report(&t4);
        } else {
            load(da, la, od, 1);
            analyse();
            put_design(&out, name, 0);
            put_acf(&t2, name);
            put_verilog(&t3, name);
            put_report(&t4);
        }
        if (strlen(oo) > 1000) { fprintf(stderr, TOOL ": cannot write into %s\n", oo); return 1; }
        sprintf(path, "%s/%s.tdf", oo, name);
        if (!spill(path, out.s ? out.s : "", out.n)) { fprintf(stderr, TOOL ": cannot write into %s\n", oo); return 1; }
        sprintf(path, "%s/%s.acf", oo, name);
        if (!spill(path, t2.s ? t2.s : "", t2.n)) { fprintf(stderr, TOOL ": cannot write into %s\n", oo); return 1; }
        if (t5.s) {
            sprintf(path, "%s/%s_pins.acf", oo, name);
            if (!spill(path, t5.s, t5.n)) { fprintf(stderr, TOOL ": cannot write into %s\n", oo); return 1; }
        }
        sprintf(path, "%s/%s.v", oo, name);
        if (!spill(path, t3.s ? t3.s : "", t3.n)) { fprintf(stderr, TOOL ": cannot write into %s\n", oo); return 1; }
        sprintf(path, "%s/REPORT.txt", oo);
        if (!spill(path, t4.s ? t4.s : "", t4.n)) { fprintf(stderr, TOOL ": cannot write into %s\n", oo); return 1; }
        return 0;
    } else {
        fputs(USAGE, stderr);
        return 2;
    }
    if (oo) {
        if (!spill(oo, out.s ? out.s : "", out.n)) { fprintf(stderr, TOOL ": cannot write %s\n", oo); return 1; }
    } else if (out.n) {
        fwrite(out.s, 1, out.n, stdout);
    }
    return 0;
refused:
    if (refuse_detail[0]) fprintf(stderr, TOOL ": refused: %s (%s)\n", refuse_name, refuse_detail);
    else fprintf(stderr, TOOL ": refused: %s\n", refuse_name);
    return 3;
}
