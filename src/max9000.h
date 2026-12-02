/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * MAX 9000: EPM9320 and EPM9320A.
 * Copyright (C) DARKSOFT
 *
 * Fuses, in the order of the POF (one block, tag 17):
 *   0 .. 182399        product-term arrays: 20 LABs (row * 5 + column) x 16 logic cells x 5 terms
 *                      x 114 lines. Bit 0 = the line is in the product. Lines 0..65: the 33 local
 *                      lines of the LAB, true and complement; 66..97: the 16 cells of the LAB,
 *                      true and complement; 98..113: the 16 shared expanders (the complement of
 *                      term 0 of a cell).
 *   182400 .. 190079   24 bits per logic cell: 14 of the cell, 10 routing switches
 *   190080 .. 201550   routing switches, 29 bits per I/O cell, three fields for the dedicated
 *                      clock, clear and output-enable pins, 140 bits that are always 1
 *   EPM9320A only: 16 more bits, the JTAG user code
 * The routing switches are those of the vendor's routing file (tables9.h): a switch at 0
 * connects its two nodes. Nodes: logic cells 0..319, row lines 320.., column lines 704..,
 * local lines 944 + LAB * 33 + n, I/O cells 1604..1767, dedicated inputs 1768..1771, global
 * lines 1772..1782.
 *
 * Whatever MAX+PLUS II was never seen to write, or whose meaning is not established, is
 * refused by name.
 */
#include "tables9.h"

#define M9_BITS 201551L
#define M9_CFG 182400L
#define M9_XMAX 200000
#define M9_IMAX 400000

enum { M9_C0, M9_C1, M9_PIN, M9_LC, M9_EXP, M9_NOT, M9_AND, M9_OR, M9_XOR, M9_GLOB };
/* PIN, LC, EXP: a = number (LC 1000 + pin = the register of that pin's I/O cell); NOT, GLOB: a = operand;
   XOR: a, b; AND, OR: a = first entry in m9_item, b = count */
typedef struct { int k, a, b; } M9Expr;
typedef struct { int used, reg, val, tff, ena, clk, clrn, prn, turbo, par, soft; } M9Cell;      /* ena, clrn, prn: -1 = none */
enum { M9_UNUSED, M9_INPUT, M9_OUTPUT, M9_OUTREG, M9_OUTREG_READ, M9_INREG, M9_NOPIN, M9_GNDOUT };

static M9Expr m9_x[M9_XMAX];
static int m9_nx, m9_item[M9_IMAX], m9_nitem;
static unsigned char m9_fz[M9_BITS + 16];
static const M9Package *m9_pk;
static char m9_device[40];
static int m9_is_a, m9_security, m9_code;
static M9Cell m9_cell[321], m9_ioc[168];
static int m9_exp[321], m9_exp_read[321], m9_exp_slow[321], m9_lend[321], m9_lend_n[321], m9_borrow[321], m9_lend_turbo[321];
static int m9_read[168], m9_out[168], m9_out_v[168], m9_out_oe[168], m9_slow[168];
static int m9_iok[164], m9_iodrv[164];
static long m9_iobase[164];
static char m9_iof[164][8][12];
static int m9_use_ck[2], m9_use_clr, m9_use_clr_io, m9_use_oe, m9_use_line[11];
static char m9_r88[8], m9_r95[8], m9_r96[8];
static int m9_self[321 + 164], m9_nself;                     /* registers that clear themselves (ruling R13) */
static int m9_both[321 + 164], m9_nboth, m9_both_done;      /* clear and preset can be active together: 1 yes, 2 search given up */
static const long M9_R88[6] = {201541, 201542, 201543, 201544, 201545, 201546};
static const long M9_R95[5] = {201525, 201537, 201538, 201539, 201540};
static const long M9_R96[5] = {201531, 201547, 201548, 201549, 201550};

static int m9_new(int k, int a, int b)
{
    if (m9_nx >= M9_XMAX) refuse("DESIGN_TOO_LARGE", NULL);
    m9_x[m9_nx].k = k; m9_x[m9_nx].a = a; m9_x[m9_nx].b = b;
    return m9_nx++;
}
static void m9_push(int e)
{
    if (m9_nitem >= M9_IMAX) refuse("DESIGN_TOO_LARGE", NULL);
    m9_item[m9_nitem++] = e;
}
static int m9_eq(int p, int q)
{
    int i;
    if (m9_x[p].k != m9_x[q].k) return 0;
    switch (m9_x[p].k) {
    case M9_C0: case M9_C1: return 1;
    case M9_PIN: case M9_LC: case M9_EXP: return m9_x[p].a == m9_x[q].a;
    case M9_NOT: case M9_GLOB: return m9_eq(m9_x[p].a, m9_x[q].a);
    case M9_XOR: return m9_eq(m9_x[p].a, m9_x[q].a) && m9_eq(m9_x[p].b, m9_x[q].b);
    default:
        if (m9_x[p].b != m9_x[q].b) return 0;
        for (i = 0; i < m9_x[p].b; i++) if (!m9_eq(m9_item[m9_x[p].a + i], m9_item[m9_x[q].a + i])) return 0;
        return 1;
    }
}
static int m9_pin(int node) { return m9_pk->pin[node - 1604]; }
static void m9_find_soft(void);

/* the source of a routing node: the logic cell, I/O cell or dedicated input found by following
   the one closed switch into each line; -1 when no switch drives the node */
static int m9_one_driver(int node, const char *what)
{
    int i, d = -1;
    for (i = m9_first[node]; i < m9_first[node + 1]; i++)
        if (m9_fz[m9_sw[i].addr] == 0) {
            if (d >= 0) refuse(what, "node %d", node);
            d = m9_sw[i].from;
        }
    return d;
}
static int m9_trace(int node)
{
    int depth, d;
    for (depth = 0; ; depth++) {
        d = m9_one_driver(node, "ROUTING_LINE_TWO_DRIVERS");
        if (d < 0) return -1;
        if (d < 320 || d >= 1604) return d;
        if (depth >= 6) refuse("ROUTING_LINE_TWO_DRIVERS", "routing loop at node %d", node);
        node = d;
    }
}
static int m9_src(int n)
{
    if (n < 0) refuse("LINE_WITHOUT_DRIVER", NULL);
    if (n < 320) return m9_new(M9_LC, n + 1, 0);
    if (!m9_pin(n)) refuse("PIN_NOT_IN_PACKAGE", "node %d", n);
    if (n < 1768) {
        int kind = m9_iok[n - 1604];
        if (kind == M9_INREG || kind == M9_OUTREG) return m9_new(M9_LC, 1000 + m9_pin(n), 0);     /* field 59 at 0: the lines get the register */
        if (kind != M9_INPUT && kind != M9_OUTPUT && kind != M9_OUTREG_READ && kind != M9_GNDOUT)     /* TRI(GND, enable) on a pin that is read: seen as a BIDIR pin */
            refuse("IO_CELL_READ", "pin %s is %s", pn(m9_pin(n)), kind == M9_UNUSED ? "unused" : "gnd_out");
    }
    m9_read[n - 1604] = 1;
    return m9_new(M9_PIN, m9_pin(n), 0);
}
static int m9_follow(int n) { return m9_src(n < 320 ? n : m9_trace(n)); }

/* product term t of cell k (1..16) of a LAB */
static int m9_row(int lab, int k, int t)
{
    long o = (long)lab * 9120 + (long)(k - 1) * 570 + (long)t * 114;
    int z = 0, i, first, n = 0, lits[114], j;
    for (i = 0; i < 114; i++) if (m9_fz[o + i] == 0) z++;
    if (z == 0) return M9_C1;
    if (z == 114) return M9_C0;
    for (i = 0; i < 114; i++) {
        int e;
        if (m9_fz[o + i]) continue;
        if (i < 66) e = m9_follow(944 + lab * 33 + i / 2);
        else if (i < 98) e = m9_new(M9_LC, lab * 16 + (i - 66) / 2 + 1, 0);
        else { e = m9_new(M9_EXP, lab * 16 + i - 98 + 1, 0); m9_exp_read[lab * 16 + i - 98 + 1] = 1; }
        if (i < 98 && (i & 1)) e = m9_new(M9_NOT, e, 0);
        lits[n++] = e;
    }
    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
            if (m9_x[lits[j]].k == M9_NOT && m9_eq(m9_x[lits[j]].a, lits[i]))
                refuse("PRODUCT_WITH_A_LINE_AND_ITS_COMPLEMENT", "LAB %d cell %d term %d", lab, k, t);
    first = m9_nitem;
    for (i = 0; i < n; i++) m9_push(lits[i]);
    return m9_new(M9_AND, first, n);
}

static int m9_od(int k) { return m9_src(1768 + k); }
static int m9_row_driver(int nd)
{
    int d = m9_one_driver(nd, "GLOBAL_LINE_TWO_DRIVERS");
    return d < 0 ? -1 : m9_follow(d);
}
/* dedicated clock line 0 or 1 */
static int m9_clock_line(int i)
{
    m9_use_ck[i] = 1;
    if (i == 0 && m9_r88[0] == '0') return m9_new(M9_GLOB, m9_od(1), 0);
    if (i == 0 && m9_r88[1] == '0') return m9_new(M9_GLOB, m9_new(M9_NOT, m9_od(1), 0), 0);
    if (i == 1 && m9_r88[3] == '0') return m9_new(M9_GLOB, m9_od(2), 0);
    if (i == 1 && m9_r88[4] == '0') return m9_new(M9_GLOB, m9_new(M9_NOT, m9_od(2), 0), 0);
    if (i == 1 && m9_r88[5] == '0') return m9_new(M9_GLOB, m9_new(M9_NOT, m9_od(1), 0), 0);
    refuse("GLOBAL_CLOCK_LINE_NOT_DRIVEN", "%d field %s", i, m9_r88);
    return 0;
}
/* the dedicated clear pin, true or inverted */
static int m9_clear_line(int io)
{
    if (io) m9_use_clr_io = 1; else m9_use_clr = 1;
    if (strcmp(m9_r95 + 1, "0111") == 0) return m9_new(M9_GLOB, m9_od(0), 0);
    if (strcmp(m9_r95 + 1, "1011") == 0) return m9_new(M9_GLOB, m9_new(M9_NOT, m9_od(0), 0), 0);
    refuse("GLOBAL_CLEAR_SELECTION", "field %s", m9_r95);
    return 0;
}
static int m9_row_line(int nd)
{
    int g;
    m9_use_line[nd - 1772] = 1;
    g = m9_row_driver(nd);
    if (g < 0) refuse("GLOBAL_LINE_NOT_DRIVEN", "%d", nd);
    return g;
}
static void m9_bits(char *dst, const long *addr, int n)
{
    int i;
    for (i = 0; i < n; i++) dst[i] = (char)('0' + m9_fz[addr[i]]);
    dst[n] = 0;
}
static int m9_count0(const char *s, int from, int to)
{
    int n = 0, i;
    for (i = from; i < to; i++) n += s[i] == '0';
    return n;
}
static int m9_index0(const char *s, int from) { int i = from; while (s[i] && s[i] != '0') i++; return i; }

/* is bit a one of the 140 that no design changes? (not a switch, not a cell or I/O field) */
static unsigned char m9_cover[M9_BITS];

static void m9_load(const unsigned char *fz, long n, const char *device, int security)
{
    static const char UNUSED[] = "11010100000110";
    int lab, k, i, t, nd, node;
    const M9Package *p;
    char letter = 0;
    int pins = 0;

    if (strncmp(device, "EPM9320", 7) != 0) refuse("DEVICE_NOT_SUPPORTED", "%s", device);
    m9_is_a = device[7] == 'A';
    {   /* package letter and pin count from the name: EPM9320[A]<package><grade><pins>... */
        const char *q = device + 7 + m9_is_a;
        letter = q[0];
        if (!q[0] || !q[1]) refuse("DEVICE_NOT_SUPPORTED", "%s", device);
        pins = atoi(q + 2);
    }
    m9_pk = NULL;
    for (p = m9_pkg; p->device; p++)
        if ((strlen(p->device) == 8) == m9_is_a && p->package == letter && p->pins == pins) m9_pk = p;
    if (!m9_pk) refuse("PACKAGE_NOT_SUPPORTED", "%s%c%d", m9_is_a ? "EPM9320A" : "EPM9320", letter, pins);
    if (n != M9_BITS + (m9_is_a ? 16 : 0)) refuse("FUSE_COUNT", "%ld", n);
    memcpy(m9_fz, fz, (size_t)n);
    strcpy(m9_device, device);
    m9_security = security;
    m9_nx = 0; m9_nitem = 0; m9_both_done = 0;
    m9_new(M9_C0, 0, 0); m9_new(M9_C1, 0, 0);
    memset(m9_cell, 0, sizeof m9_cell); memset(m9_ioc, 0, sizeof m9_ioc);
    memset(m9_exp_read, 0, sizeof m9_exp_read); memset(m9_exp_slow, 0, sizeof m9_exp_slow);
    memset(m9_borrow, 0, sizeof m9_borrow); memset(m9_lend_n, 0, sizeof m9_lend_n);
    memset(m9_read, 0, sizeof m9_read); memset(m9_out, 0, sizeof m9_out); memset(m9_slow, 0, sizeof m9_slow);
    memset(m9_use_ck, 0, sizeof m9_use_ck); memset(m9_use_line, 0, sizeof m9_use_line);
    m9_use_clr = m9_use_clr_io = m9_use_oe = 0;
    for (i = 0; i <= 320; i++) m9_exp[i] = -1;

    /* coverage: switches, the 14 bits of every cell, the 29 bits of every I/O cell, the three fields */
    memset(m9_cover, 0, sizeof m9_cover);
    for (i = 0; i < 164; i++) m9_iobase[i] = -1;
    for (i = 0; i < M9_NSW; i++) {
        m9_cover[m9_sw[i].addr] = 1;
        if (m9_sw[i].from >= 1604 && m9_sw[i].from < 1768) {
            long *b = &m9_iobase[m9_sw[i].from - 1604];
            if (*b < 0 || (long)m9_sw[i].addr < *b) *b = (long)m9_sw[i].addr;
        }
    }
    for (i = 0; i < 164; i++) { m9_iobase[i] -= 29; for (t = 0; t < 29; t++) m9_cover[m9_iobase[i] + t] = 1; }
    for (i = 0; i < 6; i++) m9_cover[M9_R88[i]] = 1;
    for (i = 0; i < 5; i++) { m9_cover[M9_R95[i]] = 1; m9_cover[M9_R96[i]] = 1; }
    for (i = 0; i < 320; i++) for (t = 0; t < 14; t++) m9_cover[M9_CFG + 24L * i + t] = 1;
    {
        char bad[120]; int nb = 0; long a; size_t l = 0;
        bad[0] = 0;
        for (a = M9_CFG; a < M9_BITS; a++)
            if (!m9_cover[a] && m9_fz[a] != 1 && nb < 8) { l += (size_t)sprintf(bad + l, nb ? " %ld" : "%ld", a); nb++; }
        if (nb) refuse("CONSTANT_BITS", "%s", bad);
    }

    /* the I/O cells first: what each one is decides what a line driven by it carries */
    for (node = 1604; node < 1768; node++) {
        long b = m9_iobase[node - 1604];
        long a93[3];
        char (*f)[12] = m9_iof[node - 1604];
        int on = m9_one_driver(node, "IO_CELL_TWO_DRIVERS"), kind;
        for (i = 0; i < 10; i++) f[0][i] = (char)('0' + m9_fz[b + i]);
        f[0][10] = 0;
        f[1][0] = (char)('0' + m9_fz[b + 10]); f[1][1] = 0;
        f[2][0] = (char)('0' + m9_fz[b + 11]); f[2][1] = 0;
        for (i = 0; i < 7; i++) f[3][i] = (char)('0' + m9_fz[b + 12 + i]);
        f[3][7] = 0;
        for (i = 0; i < 5; i++) f[4][i] = (char)('0' + m9_fz[b + 19 + i]);
        f[4][5] = 0;
        a93[0] = b + 25; a93[1] = b + 24; a93[2] = b + 26;
        m9_bits(f[5], a93, 3);
        f[6][0] = (char)('0' + m9_fz[b + 27]); f[6][1] = 0;
        f[7][0] = (char)('0' + m9_fz[b + 28]); f[7][1] = 0;
        m9_iodrv[node - 1604] = on;
        if (!m9_pin(node)) {
            /* an I/O cell without a pin in this package: fields 57 and 54 at 1, the rest as an unused pin */
            if (on >= 0 || strcmp(f[0], "0011111111") || strcmp(f[1], "1") || strcmp(f[2], "1") || strcmp(f[3], "1111111") ||
                strcmp(f[4], "11111") || strcmp(f[5], "111") || strcmp(f[6], "1") || strcmp(f[7], "1")) refuse("IO_CELL_NOT_IN_PACKAGE", "node %d", node);
            m9_iok[node - 1604] = M9_NOPIN;
            continue;
        }
        kind = -1;
        if (f[1][0] == '1' && f[2][0] == '1' && f[6][0] == '0' && on < 0) kind = M9_UNUSED;
        else if (f[1][0] == '1' && f[2][0] == '1' && f[6][0] == '1' && on < 0) kind = M9_INPUT;
        else if (f[1][0] == '1' && f[2][0] == '1' && f[6][0] == '1' && on >= 0) kind = M9_OUTPUT;
        else if (f[1][0] == '0' && f[2][0] == '0' && f[6][0] == '0' && on >= 0) kind = M9_OUTREG;
        else if (f[1][0] == '0' && f[2][0] == '1' && f[6][0] == '0' && on >= 0) kind = M9_OUTREG_READ;
        else if (f[1][0] == '1' && f[2][0] == '0' && f[6][0] == '1' && on < 0) kind = M9_INREG;
        if (kind < 0) refuse("IO_CELL_FIELDS", "pin %s: %s %s %s %s %s %s %s %s", pn(m9_pin(node)), f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
        /* an enabled output with no line driving it: the pin gives 0 while enabled (enabled through a line, or always:
           an output of the constant 0, shown by compiling 'y = GND' and simulating) */
        if (kind == M9_INPUT && ((f[0][0] == '1' && f[0][1] == '0') || !strcmp(f[0], "0011111111"))) kind = M9_GNDOUT;
        m9_iok[node - 1604] = kind;
    }
    m9_bits(m9_r88, M9_R88, 6); m9_bits(m9_r95, M9_R95, 5); m9_bits(m9_r96, M9_R96, 5);
    /* each bit of the clock field was seen alone and in pairs; accepted: at most one source per line, bit 2 never */
    if (m9_r88[2] != '1' || (m9_r88[0] == '0' && m9_r88[1] == '0') || m9_count0(m9_r88, 3, 6) > 1) refuse("GLOBAL_CLOCK_FIELD", "%s", m9_r88);

    for (lab = 0; lab < 20; lab++)
        for (k = 1; k <= 16; k++) {
            int ci = lab * 16 + k - 1, lc = ci + 1, b[24], T[5], have[5] = {0, 0, 0, 0, 0}, nsum = 0, sum[5], S, val, reg, first, rest1 = 1, one = 0;
            long o = (long)lab * 9120 + (long)(k - 1) * 570;
            char cfg[15];
            M9Cell *c = &m9_cell[lc];
#define M9_TERM(t_) (have[t_] ? T[t_] : (have[t_] = 1, T[t_] = m9_row(lab, k, (t_))))
            for (i = 0; i < 24; i++) b[i] = m9_fz[M9_CFG + 24L * ci + i];
            for (i = 0; i < 14; i++) cfg[i] = (char)('0' + b[i]);
            cfg[14] = 0;
            for (i = 114; i < 570; i++) if (m9_fz[o + i] != 1) rest1 = 0;
            if (strncmp(cfg, UNUSED, 11) == 0 && strncmp(cfg + 12, UNUSED + 12, 2) == 0 && rest1) {
                /* no logic in the cell; its term 0 may still make a shared expander */
                int host = 0;
                for (i = 0; i < 114; i++) if (m9_fz[o + i] == 0) host = 1;
                if (!host && b[11] == 0) refuse("UNUSED_CELL_TURBO_BIT", "LC%d", lc);
                if (host) { m9_exp[lc] = M9_TERM(0); if (b[11] == 1) m9_exp_slow[lc] = 1; }
                continue;
            }
            if (b[0] == 1 && M9_TERM(0) != M9_C1) m9_exp[lc] = M9_TERM(0);
            reg = b[10] == 0 && b[13] == 0;
            if (b[10] != b[13]) refuse("CELL_REGISTER_BITS", "LC%d %s", lc, cfg);
            /* terms at 0 join the sum. A term with no line connected is the constant 1; it is not lent to the next cell */
            for (t = 0; t < 5; t++) if (b[t] == 0 && M9_TERM(t) == M9_C1) one = 1;
            for (t = 0; t < 5; t++) if (b[t] == 0 && M9_TERM(t) != M9_C1) sum[nsum++] = M9_TERM(t);
            /* a product with every line connected is the constant 0. In a sum it was seen in one place only: alone, as
               term 1 of a T register (the compiler's form of a register that keeps its value: T = 0) */
            if (nsum == 1 && sum[0] == M9_C0 && b[1] == 0 && reg && b[8] == 1 && b[7] == 0 && b[9] == 0 && !one && !(k > 1 && m9_lend_n[lc - 1])) nsum = 0;
            /* decision 195: also alone as term 1 of a combinational cell that takes its sum inverted: the constant 1 in a
               logic cell (the compiler's report prints 'LCELL( GND $ VCC)') */
            if (nsum == 1 && sum[0] == M9_C0 && b[1] == 0 && !reg && b[7] == 0 && b[9] == 1 && !one && !(k > 1 && m9_lend_n[lc - 1])) nsum = 0;
            /* beside other terms of a sum the cell takes, the constant 0 adds nothing (the compiler leaves it where a
               product of the design is always 0: its report prints the sum as "GND # ...") */
            if (b[7] == 0 && !one) {
                int other = 0, j = 0;
                for (i = 0; i < nsum; i++) if (sum[i] != M9_C0) other = 1;
                if (other) { for (i = 0; i < nsum; i++) if (sum[i] != M9_C0) sum[j++] = sum[i]; nsum = j; }
            }
            for (i = 0; i < nsum; i++) if (sum[i] == M9_C0) refuse("CELL_SUM_OF_A_CONSTANT", "LC%d", lc);
            first = m9_nitem;
            if (k > 1 && m9_lend_n[lc - 1]) {       /* parallel expanders: the sum of the cell before joins this sum */
                for (i = 0; i < m9_lend_n[lc - 1]; i++) m9_push(m9_item[m9_lend[lc - 1] + i]);
                m9_borrow[lc] = 1;
            }
            for (i = 0; i < nsum; i++) m9_push(sum[i]);
            nsum = m9_nitem - first;
            if (m9_borrow[lc] && m9_lend_turbo[lc - 1] != b[11]) refuse("CELL_PARALLEL_EXPANDER_TURBO", "LC%d", lc);     /* the lending cell carries the Turbo bit of the cell it lends to */
            S = one ? M9_C1 : (nsum ? m9_new(M9_OR, first, nsum) : M9_C0);
            if (b[7] == 1) {
                /* the cell does not take the sum: a sum with terms in it goes to the next cell of the LAB (parallel expander) */
                int read = b[14] == 0 || b[18] == 0 || b[19] == 0 || b[20] == 0, q, j;
                if (nsum) {
                    if (k == 16) refuse("CELL_PARALLEL_EXPANDER", "LC%d %s", lc, cfg);
                    m9_lend[lc] = first; m9_lend_n[lc] = nsum; m9_lend_turbo[lc] = b[11];
                }
                /* is the cell read? an output switch closed, or its line in a product of the LAB (a row with
                   every line connected is the constant 0, not a reader) */
                for (q = 0; q < 80 && !read; q++) {
                    long ro = (long)lab * 9120 + (long)q * 114;
                    if (m9_fz[ro + 66 + 2 * (k - 1)] == 0 || m9_fz[ro + 67 + 2 * (k - 1)] == 0)
                        for (j = 0; j < 114; j++) if (m9_fz[ro + j]) { read = 1; break; }
                }
                if (!read) {
                    /* a cell nothing reads: it only lends its sum */
                    int other = 0;
                    if (!nsum || b[10] != 1 || b[13] != 1 || b[8] != 0 || b[6] != 0 || b[5] != 1 || b[12] != 1 || b[9] != 1) other = 1;
                    for (t = 1; t < 5 && !other; t++) if (b[t] == 1 && M9_TERM(t) != M9_C1) other = 1;
                    if (other) refuse("CELL_PARALLEL_EXPANDER", "LC%d %s", lc, cfg);
                    continue;
                }
                if (b[1] != 1) refuse("CELL_DIRECT_TERM_IN_SUM", "LC%d %s", lc, cfg);
                if (b[9] == 0) val = M9_TERM(1);
                else {
                    /* term 1 XOR term 0 (term 0 is then no shared expander) */
                    if (b[0] == 0 && nsum && m9_x[M9_TERM(1)].k == M9_AND) val = m9_new(M9_NOT, M9_TERM(1), 0);     /* term 0 is in the sum the cell lends: the direct term inverted */
                    else {
                        if (b[0] != 1 || m9_x[M9_TERM(0)].k != M9_AND || m9_x[M9_TERM(1)].k != M9_AND) refuse("CELL_VALUE_SELECTION", "LC%d %s", lc, cfg);
                        val = m9_new(M9_XOR, M9_TERM(1), M9_TERM(0)); m9_exp[lc] = -1;
                    }
                }
            } else if (b[9] == 1) val = b[1] == 1 ? (one ? m9_new(M9_NOT, M9_TERM(1), 0) : m9_new(M9_XOR, S, M9_TERM(1))) : m9_new(M9_NOT, S, 0);
            else val = S;
            /* a sum with an empty term is the constant 1: seen as the inverted direct term, and alone as the input of a T
               register (T = 1: it changes at every clock edge) */
            if (b[7] == 0 && one && (m9_borrow[lc] || m9_x[val].k != M9_NOT || b[1] != 1) &&
                !(reg && b[8] == 1 && b[9] == 0 && !m9_borrow[lc] && nsum == 0 && b[1] == 0 && M9_TERM(1) == M9_C1)) refuse("CELL_SUM_WITH_EMPTY_TERM", "LC%d %s", lc, cfg);
            c->used = 1; c->reg = 0; c->val = val; c->tff = 0; c->ena = -1; c->clk = -1; c->clrn = -1; c->prn = -1; c->turbo = b[11] == 0; c->par = m9_borrow[lc];
            if (!reg) {
                if (b[8] != 0 || b[6] != 0 || b[5] != 1 || b[12] != 1) refuse("CELL_REGISTER_FIELDS_WITHOUT_REGISTER", "LC%d %s", lc, cfg);
                for (t = 2; t < 5; t++) if (b[t] == 1 && M9_TERM(t) != M9_C1) refuse("CELL_TERM_NOT_USED", "LC%d term %d", lc, t);
            } else {
                int clk, clr = -1, pre = -1;
                if (b[5] == 0) {
                    int en;
                    clk = m9_clock_line(b[12]);
                    en = b[3] == 1 ? M9_TERM(3) : M9_C1;
                    /* an enable term that is the constant 0: the register never takes its data and changes through its
                       clear and preset only (the compiler writes this when the enable can be active only while the clear
                       holds the register). Written as ena = GND; without a clear or a preset it is still refused. */
                    if (en == M9_C0 && !(b[2] == 1 || b[4] == 1 || b[6] == 1)) refuse("CELL_ENABLE_CONSTANT_0", "LC%d", lc);
                    if (en != M9_C1) c->ena = en;
                } else {
                    if (b[12] != 1 || b[3] != 1) refuse("CELL_CLOCK_SELECTION", "LC%d %s", lc, cfg);
                    clk = M9_TERM(3);
                    /* a clock term that is the constant 0: the register has no clock and changes through its clear and
                       preset only (the compiler writes this when the clock can rise only while the clear holds the
                       register; seen with both a clear and a preset term). Written as clk = GND. */
                    if (clk == M9_C1 || (clk == M9_C0 && !(b[2] == 1 || b[4] == 1 || b[6] == 1))) refuse("CELL_CLOCK_CONSTANT", "LC%d", lc);
                }
                if (b[2] == 1) { if (M9_TERM(2) == M9_C1) refuse("CELL_CLEAR_TERM_EMPTY", "LC%d", lc); clr = M9_TERM(2); }
                if (b[4] == 1) {
                    /* an empty preset term: the preset is always active. Seen only beside a clear term of the cell (the
                       compiler's form of "clear = s, preset = !s"); the register is then 1 while the clear is inactive */
                    if (M9_TERM(4) == M9_C1 && !(b[2] == 1 && b[6] == 0 && m9_x[M9_TERM(2)].k == M9_AND)) refuse("CELL_PRESET_TERM_EMPTY", "LC%d", lc);
                    pre = M9_TERM(4);
                }
                if (b[6] == 1) {
                    if (clr != -1 && clr != M9_C0) refuse("CELL_GLOBAL_CLEAR_AND_CLEAR_TERM", "LC%d", lc);
                    c->clrn = m9_clear_line(0);
                } else if (clr != -1 && clr != M9_C0) c->clrn = m9_new(M9_NOT, clr, 0);
                if (pre == M9_C1) c->prn = M9_C0;
                else if (pre != -1 && pre != M9_C0) c->prn = m9_new(M9_NOT, pre, 0);
                c->reg = 1; c->tff = b[8] == 1; c->clk = clk;
                /* T = 0: written as the D register that keeps its value (d = own output), the form the compiler makes
                   this cell from; from 't = GND' it removes a register that can never leave 0 */
                if (c->tff && c->val == M9_C0) { c->tff = 0; c->val = m9_new(M9_LC, lc, 0); }
            }
#undef M9_TERM
        }
    for (i = 1; i <= 320; i++) if (m9_exp_read[i] && m9_exp[i] < 0) refuse("EXPANDER_READ_BUT_EMPTY", "LC%d", i);
    for (i = 1; i <= 320; i++)
        if (m9_exp[i] >= 0) {
            if (!m9_exp_read[i]) refuse("EXPANDER_NOT_READ", "LC%d", i);
            if (m9_x[m9_exp[i]].k != M9_AND) refuse("EXPANDER_CONSTANT", "LC%d", i);
        }
    for (i = 1; i <= 320; i++) if (m9_lend_n[i] && !m9_borrow[i + 1]) refuse("PARALLEL_EXPANDER_NOT_TAKEN", "LC%d", i);

    for (node = 1604; node < 1768; node++) {
        int kind = m9_iok[node - 1604], on = m9_iodrv[node - 1604], pin = m9_pin(node);
        char (*f)[12] = m9_iof[node - 1604];
        const char *oe = f[0], *r94 = f[3], *r92 = f[4], *r93 = f[5];
        if (kind == M9_NOPIN) continue;
#define M9_FIELDS refuse("IO_CELL_FIELDS", "pin %s: %s %s %s %s %s %s %s %s", pn(pin), f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7])
        if (kind == M9_UNUSED || kind == M9_INPUT || kind == M9_INREG)
            if (strcmp(oe, kind == M9_UNUSED ? "0011111111" : "1111111111") || f[7][0] != '0') M9_FIELDS;
        if (kind == M9_UNUSED || kind == M9_INPUT || kind == M9_OUTPUT || kind == M9_GNDOUT)
            if (strcmp(r94, "1111111") || strcmp(r92, "11111") || strcmp(r93, "111")) M9_FIELDS;
#undef M9_FIELDS
        if (kind == M9_INREG || kind == M9_OUTREG || kind == M9_OUTREG_READ) {
            M9Cell *c = &m9_ioc[node - 1604];
            int clk, clrn = -1, ena = -1, d;
            if (!strcmp(r92, "01110")) clk = m9_clock_line(0);
            else if (!strcmp(r92, "10110")) clk = m9_clock_line(1);
            else if (!strcmp(r92, "11100")) clk = m9_row_line(1773);
            else { refuse("IO_CELL_CLOCK", "pin %s: %s", pn(pin), r92); clk = 0; }
            if (!strcmp(r93, "111")) clrn = -1;
            else if (!strcmp(r93, "010")) clrn = m9_row_driver(1774) >= 0 ? m9_row_line(1774) : m9_clear_line(1);
            else if (!strcmp(r93, "100")) clrn = m9_row_line(1775);
            else refuse("IO_CELL_CLEAR", "pin %s: %s", pn(pin), r93);
            if (!strcmp(r94, "1111111")) ena = -1;
            else if (!strcmp(r94, "1111100")) ena = m9_row_driver(1774) >= 0 ? m9_row_line(1774) : m9_clear_line(1);
            else if (r94[6] == '0' && m9_count0(r94, 0, 5) == 1 && r94[5] == '1') ena = m9_row_line(1776 + m9_index0(r94, 0));
            else refuse("IO_CELL_ENABLE", "pin %s: %s", pn(pin), r94);
            if (kind == M9_INREG) { d = m9_new(M9_PIN, pin, 0); m9_read[node - 1604] = 1; }
            else d = m9_follow(on);
            c->used = 1; c->reg = 1; c->val = d; c->tff = 0; c->ena = ena; c->clk = clk; c->clrn = clrn; c->prn = -1; c->turbo = 1; c->par = 0;
        }
        if (kind == M9_OUTPUT || kind == M9_OUTREG || kind == M9_OUTREG_READ || kind == M9_GNDOUT) {
            int en = -1;
            if (!strcmp(oe, "0011111111")) en = M9_C1;
            else if (!strcmp(oe, "1111111111")) en = M9_C0;         /* no enable source: the pin is never driven (TRI(x, GND)) */
            else if (oe[0] == '1' && oe[1] == '0' && m9_count0(oe, 2, 10) == 1) {
                nd = 1773 + m9_index0(oe, 2);
                if (nd == 1775 && m9_row_driver(nd) < 0) {
                    m9_use_oe = 1;
                    if (!strcmp(m9_r96, "01011")) en = m9_new(M9_GLOB, m9_od(3), 0);
                    else if (!strcmp(m9_r96, "00111")) en = m9_new(M9_GLOB, m9_new(M9_NOT, m9_od(3), 0), 0);
                    else refuse("GLOBAL_OUTPUT_ENABLE_FIELD", "%s", m9_r96);
                } else en = m9_new(M9_NOT, m9_row_line(nd), 0);
            } else refuse("IO_CELL_OUTPUT_ENABLE", "pin %s: %s", pn(pin), oe);
            m9_out[node - 1604] = 1;
            m9_out_v[node - 1604] = kind == M9_OUTPUT ? m9_follow(on) : (kind == M9_GNDOUT ? M9_C0 : m9_new(M9_LC, 1000 + pin, 0));
            m9_out_oe[node - 1604] = en;
            if (f[7][0] == '1') m9_slow[node - 1604] = 1;
        }
    }
    /* global lines and fields that nothing uses must be idle, and the other way round */
    for (nd = 1772; nd < 1783; nd++)
        if (!m9_use_line[nd - 1772])
            for (i = m9_first[nd]; i < m9_first[nd + 1]; i++)
                if (m9_fz[m9_sw[i].addr] == 0) refuse("GLOBAL_LINE_DRIVEN_BUT_NOT_USED", "%d", nd);
    if (m9_use_ck[0] != (m9_r88[0] == '0' || m9_r88[1] == '0') || m9_use_ck[1] != (m9_count0(m9_r88, 3, 6) > 0))
        refuse("GLOBAL_CLOCK_FIELD", "%s not as used", m9_r88);
    if (!m9_use_clr && !m9_use_clr_io) { if (strcmp(m9_r95, "11111")) refuse("GLOBAL_CLEAR_FIELD", "%s not as used", m9_r95); }
    else if (m9_r95[0] != (m9_use_clr_io ? '0' : '1')) refuse("GLOBAL_CLEAR_FIELD", "%s not as used", m9_r95);
    if (m9_use_oe && m9_use_line[1775 - 1772]) refuse("OUTPUT_ENABLE_LINE_TWO_SOURCES", NULL);
    if (!m9_use_oe && strcmp(m9_r96, "11111")) refuse("GLOBAL_OUTPUT_ENABLE_FIELD", "%s", m9_r96);
    /* EPM9320A: 16 more bits, the JTAG user code, lowest bit first */
    m9_code = -1;
    if (m9_is_a) { m9_code = 0; for (i = 0; i < 16; i++) m9_code |= m9_fz[M9_BITS + i] << i; }
    /* an I/O cell set as an input that nothing reads: the pin is never driven, which an unused pin is not (the device
       drives an unused pin). The compiler removes an input pin that feeds nothing, so the text keeps the pin as
       TRI(GND, GND), which compiles to these very fields */
    for (node = 1604; node < 1768; node++)
        if (m9_iok[node - 1604] == M9_INPUT && !m9_read[node - 1604]) {
            m9_iok[node - 1604] = M9_GNDOUT; m9_out[node - 1604] = 1; m9_out_v[node - 1604] = M9_C0; m9_out_oe[node - 1604] = M9_C0;
        }
    m9_find_soft();
}

/* ---- clear and preset of one register active together (the search of decoder.c, on the expressions) ---- */
static int m9_cp_ev(int e)
{
    const M9Expr *x = &m9_x[e];
    int i, v, w, unk = 0;
    cp_work++;
    switch (x->k) {
    case M9_C0: return 0;
    case M9_C1: return 1;
    case M9_PIN: return cp_var(x->a);
    case M9_LC:
        /* a register (of a logic cell or of an I/O cell) is free; a combinational cell is its function,
           left free where it is met again inside itself (a latch of this family) */
        if (x->a >= 1000 || m9_cell[x->a].reg || !m9_cell[x->a].used || cp_busy[6000 + x->a]) return cp_var(6000 + x->a);
        cp_busy[6000 + x->a] = 1; v = m9_cp_ev(m9_cell[x->a].val); cp_busy[6000 + x->a] = 0;
        return v;
    case M9_EXP:
        if (m9_exp[x->a] < 0) return cp_var(6000 + 5200 + x->a);
        v = m9_cp_ev(m9_exp[x->a]); return v == 2 ? 2 : 1 - v;
    case M9_GLOB: return m9_cp_ev(x->a);
    case M9_NOT: v = m9_cp_ev(x->a); return v == 2 ? 2 : 1 - v;
    case M9_XOR: v = m9_cp_ev(x->a); w = m9_cp_ev(x->b); return (v == 2 || w == 2) ? 2 : (v ^ w);
    default:
        for (i = 0; i < x->b; i++) {
            v = m9_cp_ev(m9_item[x->a + i]);
            if (v == 2) unk = 1;
            else if (v == (x->k == M9_OR)) return v;          /* a 0 decides an AND, a 1 decides an OR */
        }
        return unk ? 2 : (x->k == M9_AND);
    }
}
static const M9Cell *m9_cp_cell(int id) { return id <= 320 ? &m9_cell[id] : &m9_ioc[id - 321]; }
static int m9_cp_f(int id, int which) { const M9Cell *c = m9_cp_cell(id); return m9_cp_ev(which ? c->prn : c->clrn); }
/* Ruling R13: a register that clears itself. Its clear can be inactive, but never while the register's own
   output is 1 (for every value of everything else the clear reads): it shows 1 only for the length of a
   delay. Same exact search as for clear and preset: "clear inactive and own output 1" must have no solution. */
static int m9_sc_own;
static int m9_sc_f(int id, int which)
{
    const M9Cell *c = m9_cp_cell(id);
    int v;
    if (which == 0) { v = m9_cp_ev(c->clrn); return v == 2 ? 2 : 1 - v; }
    if (!m9_sc_own) return 0;
    v = cp_var(6000 + (id <= 320 ? id : 1000 + m9_pk->pin[id - 321]));
    return v == 2 ? 2 : 1 - v;
}
static void m9_find_both(void)
{
    int id;
    if (m9_both_done) return;
    memset(m9_both, 0, sizeof m9_both); m9_nboth = 0; m9_both_done = 1;
    memset(m9_self, 0, sizeof m9_self); m9_nself = 0;
    for (id = 1; id < 321 + 164; id++) {
        const M9Cell *c = m9_cp_cell(id);
        if (!c->used || !c->reg || c->clrn < 0) continue;
        m9_sc_own = 0; if (cp_can(m9_sc_f, id) != 1) continue;          /* the clear can be inactive at all */
        m9_sc_own = 1; if (cp_can(m9_sc_f, id) != 0) continue;          /* ... but not with the own output at 1 */
        m9_self[id] = 1; m9_nself++;
    }
    for (id = 1; id < 321 + 164; id++) {
        const M9Cell *c = m9_cp_cell(id);
        if (!c->used || !c->reg || c->clrn < 0 || c->prn < 0) continue;
        m9_both[id] = cp_can(m9_cp_f, id);
        m9_nboth += m9_both[id] != 0;
    }
}

/* does expression e read logic cell lc? */
static int m9_reads(int e, int lc)
{
    int i;
    if (e < 0) return 0;
    switch (m9_x[e].k) {
    case M9_C0: case M9_C1: case M9_PIN: case M9_EXP: return 0;
    case M9_LC: return m9_x[e].a == lc;
    case M9_NOT: case M9_GLOB: return m9_reads(m9_x[e].a, lc);
    case M9_XOR: return m9_reads(m9_x[e].a, lc) || m9_reads(m9_x[e].b, lc);
    default:
        for (i = 0; i < m9_x[e].b; i++) if (m9_reads(m9_item[m9_x[e].a + i], lc)) return 1;
        return 0;
    }
}
/* A combinational cell that only output enables read, and whose function another combinational cell also has, is
   declared SOFT: the compiler makes such a cell itself for a pin's output enable, and from two LCELLs of equal
   function it would keep only one, which may have no path to the output enable (shown by compiling). */
static void m9_find_soft(void)
{
    int lc, q, i;
    for (lc = 1; lc <= 320; lc++) {
        const M9Cell *c = &m9_cell[lc];
        int oe = 0, other = 0, twin = 0;
        if (!c->used || c->reg) continue;
        for (q = 1; q <= 320 && !twin; q++) if (q != lc && m9_cell[q].used && !m9_cell[q].reg && m9_eq(m9_cell[q].val, c->val)) twin = 1;
        if (!twin) continue;
        for (i = 0; i < 164; i++) if (m9_out[i]) { if (m9_reads(m9_out_oe[i], lc)) oe = 1; if (m9_reads(m9_out_v[i], lc)) other = 1; }
        if (!oe || other) continue;
        for (q = 1; q <= 320 && !other; q++) {
            const M9Cell *d = &m9_cell[q];
            if (m9_exp[q] >= 0 && m9_reads(m9_exp[q], lc)) other = 1;
            if (d->used && (m9_reads(d->val, lc) || m9_reads(d->clk, lc) || m9_reads(d->clrn, lc) || m9_reads(d->prn, lc) || m9_reads(d->ena, lc))) other = 1;
        }
        for (i = 0; i < 164 && !other; i++) {
            const M9Cell *d = &m9_ioc[i];
            if (d->used && (m9_reads(d->val, lc) || m9_reads(d->clk, lc) || m9_reads(d->clrn, lc) || m9_reads(d->prn, lc) || m9_reads(d->ena, lc))) other = 1;
        }
        if (!other) m9_cell[lc].soft = 1;
    }
}
/* ---- text ---- */
static const char *m9_cname(int lc)
{
    static char buf[4][16];
    static int k;
    char *b = buf[k = (k + 1) & 3];
    if (lc < 1000) sprintf(b, "lc%d", lc); else sprintf(b, "io%s", pn(lc - 1000));
    return b;
}
static int m9_vlog;         /* 1: Verilog syntax */
static void m9_text(Text *o, int e, int top)
{
    const M9Expr *x = &m9_x[e];
    int i;
    switch (x->k) {
    case M9_C0: text_put(o, m9_vlog ? "1'b0" : "GND"); return;
    case M9_C1: text_put(o, m9_vlog ? "1'b1" : "VCC"); return;
    case M9_PIN: text_printf(o, "p%s", pn(x->a)); return;
    case M9_LC: text_put(o, m9_cname(x->a)); return;
    case M9_EXP: text_printf(o, "x%d", x->a); return;
    case M9_GLOB:
        if (m9_vlog) { m9_text(o, x->a, top); return; }
        text_put(o, "GLOBAL("); m9_text(o, x->a, 1); text_put(o, ")"); return;
    case M9_NOT:
        if (m9_vlog && m9_x[x->a].k != M9_PIN && m9_x[x->a].k != M9_LC && m9_x[x->a].k != M9_EXP) { text_put(o, "~("); m9_text(o, x->a, 1); text_put(o, ")"); return; }   /* "~~" is not Verilog */
        text_put(o, m9_vlog ? "~" : "!"); m9_text(o, x->a, 0); return;
    case M9_XOR:
        if (!top) text_put(o, "(");
        m9_text(o, x->a, 0); text_put(o, m9_vlog ? " ^ " : " $ "); m9_text(o, x->b, 0);
        if (!top) text_put(o, ")");
        return;
    default:
        if (x->b == 1) { m9_text(o, m9_item[x->a], top); return; }
        if (!top) text_put(o, "(");
        for (i = 0; i < x->b; i++) {
            int it = m9_item[x->a + i];
            if (i) text_put(o, x->k == M9_AND ? " & " : (m9_vlog ? " | " : " # "));
            if (x->k == M9_AND) m9_text(o, it, 0);
            else m9_text(o, it, m9_x[it].k == M9_AND ? 1 : 0);
        }
        if (!top) text_put(o, ")");
        return;
    }
}
static const char *m9_lcname(int lc)
{
    static char b[16];
    sprintf(b, "LC%d_%c%d", (lc - 1) % 16 + 1, "ABCD"[(lc - 1) / 80], (lc - 1) / 16 % 5 + 1);
    return b;
}
/* the pins in ascending order: I/O cells and dedicated inputs; -> count, node numbers in ord[] */
static int m9_pin_order(int *ord)
{
    int n = 0, i, j;
    for (i = 1604; i < 1772; i++) if (m9_pin(i)) ord[n++] = i;
    for (i = 1; i < n; i++) {
        int v = ord[i];
        for (j = i; j > 0 && m9_pin(ord[j - 1]) > m9_pin(v); j--) ord[j] = ord[j - 1];
        ord[j] = v;
    }
    return n;
}
static const char *m9_kind_name(const M9Cell *c) { return !c->reg ? (c->soft ? "SOFT" : "LCELL") : (c->tff ? (c->ena >= 0 ? "TFFE" : "TFF") : (c->ena >= 0 ? "DFFE" : "DFF")); }
static void m9_put_cell(Text *o, const char *name, const M9Cell *c, int warn)
{
    char n[16];
    strcpy(n, name);         /* the name buffer is reused while the expressions are written */
    if (warn & 3) text_printf(o, "\t-- WARNING %s: %s\n", n, (warn & 3) == 1 ? CP_NOTE : CP_NOTE2);
    if (warn & 4) text_printf(o, "\t-- WARNING %s: %s\n", n, SC_NOTE);
    if (!c->reg) { text_printf(o, "\t%s = ", n); m9_text(o, c->val, 1); text_put(o, ";\n"); return; }
    text_printf(o, "\t%s.%s = ", n, c->tff ? "t" : "d"); m9_text(o, c->val, 1);
    text_printf(o, ";\n\t%s.clk = ", n); m9_text(o, c->clk, 1); text_put(o, ";\n");
    if (c->clrn >= 0) { text_printf(o, "\t%s.clrn = ", n); m9_text(o, c->clrn, 1); text_put(o, ";\n"); }
    if (c->prn >= 0) { text_printf(o, "\t%s.prn = ", n); m9_text(o, c->prn, 1); text_put(o, ";\n"); }
    if (c->ena >= 0) { text_printf(o, "\t%s.ena = ", n); m9_text(o, c->ena, 1); text_put(o, ";\n"); }
}
static void m9_put_design(Text *o, const char *name)
{
    int ord[168], n = m9_pin_order(ord), i, pass, lc;
    static const char *KIND[3] = {"INPUT", "OUTPUT", "BIDIR"};
    m9_vlog = 0;
    m9_find_both();
    text_printf(o, "SUBDESIGN %s\n(\n", name);
    for (pass = 0; pass < 3; pass++) {
        int cnt = 0;
        for (i = 0; i < n; i++) {
            int nd = ord[i] - 1604, rd = m9_read[nd], out = nd < 164 && m9_out[nd];
            if ((pass == 0 && rd && !out) || (pass == 1 && out && !rd) || (pass == 2 && out && rd)) { text_printf(o, "%sp%s", cnt ? ", " : "\t", pn(m9_pin(ord[i]))); cnt++; }
        }
        if (cnt) text_printf(o, " : %s;\n", KIND[pass]);
    }
    text_put(o, ")\nVARIABLE\n");
    for (lc = 1; lc <= 320; lc++) if (m9_exp[lc] >= 0) text_printf(o, "\tx%d : NODE;\n", lc);
    for (lc = 1; lc <= 320; lc++) if (m9_cell[lc].used) text_printf(o, "\tlc%d : %s;\n", lc, m9_kind_name(&m9_cell[lc]));
    for (i = 0; i < n; i++) if (ord[i] < 1768 && m9_ioc[ord[i] - 1604].used) text_printf(o, "\tio%s : %s;\n", pn(m9_pin(ord[i])), m9_kind_name(&m9_ioc[ord[i] - 1604]));
    text_put(o, "BEGIN\n");
    for (lc = 1; lc <= 320; lc++) if (m9_exp[lc] >= 0) { text_printf(o, "\tx%d = EXP(", lc); m9_text(o, m9_exp[lc], 1); text_put(o, ");\n"); }
    for (lc = 1; lc <= 320; lc++) if (m9_cell[lc].used) m9_put_cell(o, m9_cname(lc), &m9_cell[lc], m9_both[lc] | 4 * m9_self[lc]);
    for (i = 0; i < n; i++) if (ord[i] < 1768 && m9_ioc[ord[i] - 1604].used) m9_put_cell(o, m9_cname(1000 + m9_pin(ord[i])), &m9_ioc[ord[i] - 1604], m9_both[321 + ord[i] - 1604] | 4 * m9_self[321 + ord[i] - 1604]);
    for (i = 0; i < n; i++) {
        int nd = ord[i] - 1604;
        if (nd >= 164 || !m9_out[nd]) continue;
        text_printf(o, "\tp%s = ", pn(m9_pin(ord[i])));
        if (m9_out_oe[nd] == M9_C1) m9_text(o, m9_out_v[nd], 1);
        else { text_put(o, "TRI("); m9_text(o, m9_out_v[nd], 1); text_put(o, ", "); m9_text(o, m9_out_oe[nd], 1); text_put(o, ")"); }
        text_put(o, ";\n");
    }
    text_put(o, "END;\n");
}
/* pins: 1 = the fallback file, pin assignments only (the compiler places the cells) */
static void m9_put_acf(Text *o, const char *name, int pins)
{
    int ord[168], n = m9_pin_order(ord), i, lc, any = 0;
    Text t = {0, 0, 0};
    text_printf(o, "CHIP %s\nBEGIN\n\tDEVICE = %s;\n", name, m9_device);
    for (i = 0; i < n; i++) {
        int nd = ord[i] - 1604, rd = m9_read[nd], out = nd < 164 && m9_out[nd];
        if (rd || out) text_printf(o, "\t|p%s : %s_PIN = %s;\n", pn(m9_pin(ord[i])), rd && out ? "BIDIR" : (out ? "OUTPUT" : "INPUT"), pn(m9_pin(ord[i])));
    }
    for (lc = 1; lc <= 320 && !pins; lc++) if (m9_cell[lc].used) text_printf(o, "\t|lc%d : LOCATION = %s;\n", lc, m9_lcname(lc));
    for (i = 0; i < n && !pins; i++) if (ord[i] < 1768 && m9_ioc[ord[i] - 1604].used) text_printf(o, "\t|io%s : LOCATION = IOC_%s;\n", pn(m9_pin(ord[i])), pn(m9_pin(ord[i])));
    text_put(o, "END;\n\nGLOBAL_PROJECT_SYNTHESIS_ASSIGNMENT_OPTIONS\nBEGIN\n\tDEVICE_FAMILY = MAX9000;\n\tAUTO_GLOBAL_CLOCK = OFF;\n\tAUTO_GLOBAL_CLEAR = OFF;\n"
                "\tAUTO_GLOBAL_PRESET = OFF;\n\tAUTO_GLOBAL_OE = OFF;\n\tSTYLE = KEEP;\nEND;\n\n"
                "DEFINE_LOGIC_SYNTHESIS_STYLE KEEP.MAX9000\nBEGIN\n\tMINIMIZATION = NONE;\n\tRESYNTHESIZE_NETWORK = OFF;\n\tMULTI_LEVEL_FACTORING = OFF;\n"
                "\tSUBFACTOR_EXTRACTION = OFF;\n\tREFACTORIZATION = OFF;\n\tNOT_GATE_PUSH_BACK = OFF;\n\tDUPLICATE_LOGIC_EXTRACTION = OFF;\n\tREDUCE_LOGIC = OFF;\n"
                "\tDECOMPOSE_GATES = OFF;\n\tXOR_SYNTHESIS = OFF;\n\tREGISTER_OPTIMIZATION = OFF;\nEND;\n");
    for (lc = 1; lc <= 320; lc++) if (m9_cell[lc].used && !m9_cell[lc].turbo) { text_printf(&t, "\t|lc%d : TURBO_BIT = OFF;\n", lc); any = 1; }
    for (lc = 1; lc <= 320; lc++) if (m9_exp[lc] >= 0 && m9_exp_slow[lc]) { text_printf(&t, "\t|x%d : TURBO_BIT = OFF;\n", lc); any = 1; }
    for (lc = 1; lc <= 320; lc++) if (m9_cell[lc].used && m9_cell[lc].par) { text_printf(&t, "\t|lc%d : PARALLEL_EXPANDERS = ON;\n", lc); any = 1; }
    for (i = 0; i < n; i++) if (ord[i] < 1768 && m9_ioc[ord[i] - 1604].used) { text_printf(&t, "\t|io%s : FAST_IO = ON;\n", pn(m9_pin(ord[i]))); any = 1; }
    for (i = 0; i < n; i++) if (ord[i] < 1768 && m9_slow[ord[i] - 1604]) { text_printf(&t, "\t|p%s : SLOW_SLEW_RATE = ON;\n", pn(m9_pin(ord[i]))); any = 1; }
    if (any) { text_put(o, "\nLOGIC_OPTIONS\nBEGIN\n"); text_put(o, t.s); text_put(o, "END;\n"); }
    if (m9_security || (m9_code >= 0 && m9_code != 0xFFFF)) {
        text_put(o, "\nGLOBAL_PROJECT_DEVICE_OPTIONS\nBEGIN\n");
        if (m9_security) text_put(o, "\tSECURITY_BIT = ON;\n");
        if (m9_code >= 0 && m9_code != 0xFFFF) text_printf(o, "\tMAX7000S_USER_CODE = %04X;\n", (unsigned)m9_code);
        text_put(o, "END;\n");
    }
    free(t.s);
}

/*
 * Timing races, as for MAX 5000: a register is named when one input pin can make its clock edge
 * and, in the same instant, change its data, enable, clear or preset.
 * cause(signal) = the input pins whose single change can change the signal at once: a pin is its
 * own cause; a combinational cell (a latch of this family is one) has the causes of what it
 * reads; a register those of its clock, clear and preset. Data that comes from registers on the
 * very same clock is taken before the edge, so their clock is not a cause for the data.
 */
typedef struct { unsigned w[6]; } M9Cause;
static M9Cause m9_cz[321 + 164];
static int m9_racing[321 + 164], m9_nracing;
static M9Cause m9_race_pins;                                 /* the input pins that make those races */
static const M9Cell *m9_cellp(int id) { return id <= 320 ? &m9_cell[id] : &m9_ioc[id - 321]; }
static int m9_cell_id(int lc)
{
    int i;
    if (lc < 1000) return lc;
    for (i = 0; i < 164; i++) if (m9_pk->pin[i] == lc - 1000) return 321 + i;
    return 0;
}
static int m9_pin_bit(int pin)
{
    int i;
    for (i = 0; i < 168; i++) if (m9_pk->pin[i] == pin) return i;
    return 0;
}
/* causes of an expression; same_clk >= 0: registers whose clock equals that expression are skipped */
static void m9_cause(M9Cause *out, int e, int same_clk)
{
    const M9Expr *x = &m9_x[e];
    int i;
    switch (x->k) {
    case M9_C0: case M9_C1: return;
    case M9_PIN: i = m9_pin_bit(x->a); out->w[i >> 5] |= 1u << (i & 31); return;
    case M9_LC: {
        int id = m9_cell_id(x->a);
        const M9Cell *c = m9_cellp(id);
        if (same_clk >= 0 && c->used && c->reg && m9_eq(c->clk, same_clk)) return;
        for (i = 0; i < 6; i++) out->w[i] |= m9_cz[id].w[i];
        return; }
    case M9_EXP: m9_cause(out, m9_exp[x->a], same_clk); return;
    case M9_NOT: case M9_GLOB: m9_cause(out, x->a, same_clk); return;
    case M9_XOR: m9_cause(out, x->a, same_clk); m9_cause(out, x->b, same_clk); return;
    default: for (i = 0; i < x->b; i++) m9_cause(out, m9_item[x->a + i], same_clk); return;
    }
}
static void m9_find_races(void)
{
    int id, i, changed = 1, guard = 0;
    memset(m9_cz, 0, sizeof m9_cz); memset(m9_racing, 0, sizeof m9_racing); m9_nracing = 0; memset(&m9_race_pins, 0, sizeof m9_race_pins);
    while (changed && guard++ < 1000) {
        changed = 0;
        for (id = 1; id < 321 + 164; id++) {
            const M9Cell *c = m9_cellp(id);
            M9Cause n;
            if (!c->used) continue;
            memset(&n, 0, sizeof n);
            if (!c->reg) m9_cause(&n, c->val, -1);
            else { m9_cause(&n, c->clk, -1); if (c->clrn >= 0) m9_cause(&n, c->clrn, -1); if (c->prn >= 0) m9_cause(&n, c->prn, -1); }
            for (i = 0; i < 6; i++) if ((n.w[i] | m9_cz[id].w[i]) != m9_cz[id].w[i]) { m9_cz[id].w[i] |= n.w[i]; changed = 1; }
        }
    }
    for (id = 1; id < 321 + 164; id++) {
        const M9Cell *c = m9_cellp(id);
        M9Cause ck, d;
        if (!c->used || !c->reg) continue;
        memset(&ck, 0, sizeof ck); memset(&d, 0, sizeof d);
        m9_cause(&ck, c->clk, -1);
        m9_cause(&d, c->val, c->clk);
        if (c->ena >= 0) m9_cause(&d, c->ena, c->clk);
        if (c->clrn >= 0) m9_cause(&d, c->clrn, -1);
        if (c->prn >= 0) m9_cause(&d, c->prn, -1);
        for (i = 0; i < 6; i++) if (ck.w[i] & d.w[i]) { m9_racing[id] = 1; m9_race_pins.w[i] |= ck.w[i] & d.w[i]; }
        m9_nracing += m9_racing[id];
    }
}

/* A Verilog model: one module, the pins as ports, no delays. Same conventions as for MAX 5000:
   a register takes the data present just before its clock edge and starts at 0. */
static void m9_put_vreg(Text *o, const char *name, const M9Cell *c, int warn)
{
    char n[16];
    strcpy(n, name);
    if (warn & 3) text_printf(o, "  // WARNING %s: %s\n", n, (warn & 3) == 1 ? CP_NOTE : CP_NOTE2);
    if (warn & 4) text_printf(o, "  // WARNING %s: %s\n", n, SC_NOTE);
    text_printf(o, "  assign %s_d = ", n);
    if (c->tff) { text_printf(o, "%s ^ (", n); m9_text(o, c->val, 1); text_put(o, ")"); } else m9_text(o, c->val, 1);
    text_printf(o, ";\n  assign %s_clk = ", n); m9_text(o, c->clk, 1);
    text_printf(o, ";\n  assign %s_clrn = ", n); if (c->clrn >= 0) m9_text(o, c->clrn, 1); else text_put(o, "1'b1");
    text_printf(o, ";\n  assign %s_prn = ", n); if (c->prn >= 0) m9_text(o, c->prn, 1); else text_put(o, "1'b1");
    text_printf(o, ";\n  assign %s_ena = ", n); if (c->ena >= 0) m9_text(o, c->ena, 1); else text_put(o, "1'b1");
    text_put(o, ";\n"); put_vedge(o, n, 1);
    put_vasync(o, n, 1 + (c->clrn >= 0 && (m9_x[c->clrn].k == M9_GLOB || (m9_x[c->clrn].k == M9_NOT && m9_x[m9_x[c->clrn].a].k == M9_GLOB))));
}
/* is the combinational cell lc on a feedback loop (does its function read lc again, through combinational
   cells, expanders and pins the design drives and reads back)? A latch of this family is such a cell. */
static unsigned char m9_lp_seen[321], m9_lp_pseen[164];
static int m9_lp_reach(int e, int target)
{
    const M9Expr *x = &m9_x[e];
    int i;
    switch (x->k) {
    case M9_PIN:                                    /* a pin the design drives itself: through its output and its enable */
        for (i = 0; i < 164; i++)
            if (m9_out[i] && !m9_lp_pseen[i] && m9_pin(1604 + i) == x->a) {
                m9_lp_pseen[i] = 1;
                return m9_lp_reach(m9_out_v[i], target) || m9_lp_reach(m9_out_oe[i], target);
            }
        return 0;
    case M9_LC:
        if (x->a == target) return 1;
        if (x->a >= 1000 || m9_cell[x->a].reg || !m9_cell[x->a].used || m9_lp_seen[x->a]) return 0;
        m9_lp_seen[x->a] = 1;
        return m9_lp_reach(m9_cell[x->a].val, target);
    case M9_EXP: return m9_exp[x->a] >= 0 ? m9_lp_reach(m9_exp[x->a], target) : 0;
    case M9_GLOB: case M9_NOT: return m9_lp_reach(x->a, target);
    case M9_XOR: return m9_lp_reach(x->a, target) || m9_lp_reach(x->b, target);
    case M9_AND: case M9_OR:
        for (i = 0; i < x->b; i++) if (m9_lp_reach(m9_item[x->a + i], target)) return 1;
        return 0;
    default: return 0;
    }
}
static int m9_on_loop(int lc)
{
    memset(m9_lp_seen, 0, sizeof m9_lp_seen); memset(m9_lp_pseen, 0, sizeof m9_lp_pseen);
    return m9_cell[lc].used && !m9_cell[lc].reg && m9_lp_reach(m9_cell[lc].val, lc);
}
static void m9_put_verilog(Text *o, const char *name)
{
    int ord[168], n = m9_pin_order(ord), i, lc, first = 1;
    m9_vlog = 1;
    m9_find_both();
    text_put(o, "// Behavioural model without timing. A register takes the data present just before its\n"
                "// clock edge (a change from 0 to 1; the level at the start is not an edge) and starts at 0;\n"
                "// preset and clear active together give x. A latch of this family is a logic cell that\n"
                "// reads its own output.\n`timescale 1ns/1ns\n");
    text_printf(o, "module %s(", name);
    for (i = 0; i < n; i++) {
        int nd = ord[i] - 1604;
        if (m9_read[nd] || (nd < 164 && m9_out[nd])) { text_printf(o, "%sp%s", first ? "" : ", ", pn(m9_pin(ord[i]))); first = 0; }
    }
    text_put(o, ");\n");
    for (i = 0; i < n; i++) {
        int nd = ord[i] - 1604, rd = m9_read[nd], out = nd < 164 && m9_out[nd];
        if (rd || out) text_printf(o, "  %s p%s;\n", rd && out ? "inout" : (out ? "output" : "input"), pn(m9_pin(ord[i])));
    }
    for (lc = 1; lc <= 320; lc++) if (m9_exp[lc] >= 0) text_printf(o, "  wire x%d;\n", lc);
    for (lc = 1; lc <= 320 + n; lc++) {
        const M9Cell *c; const char *nm;
        if (lc <= 320) { c = &m9_cell[lc]; nm = m9_cname(lc); }
        else { if (ord[lc - 321] >= 1768) continue; c = &m9_ioc[ord[lc - 321] - 1604]; nm = m9_cname(1000 + m9_pin(ord[lc - 321])); }
        if (!c->used) continue;
        if (!c->reg) {
            text_printf(o, "  wire %s;\n", nm);
            if (lc <= 320 && m9_on_loop(lc)) text_printf(o, "  wire %s_f;\n  reg %s_o = 1'b0;\n  integer %s_n = 0;\n  time %s_t = 0;\n", nm, nm, nm, nm);
        }
        else { text_printf(o, VASYNC_DECL, nm, nm, nm, nm, nm); text_printf(o, "  reg %s = 1'b0;\n  reg %s_ck;\n  wire %s_d, %s_clk, %s_clrn, %s_prn, %s_ena;\n  wire #1 %s_dp = %s_d;\n  wire #1 %s_ep = %s_ena;\n", nm, nm, nm, nm, nm, nm, nm, nm, nm, nm, nm); }
    }
    for (lc = 1; lc <= 320; lc++) if (m9_exp[lc] >= 0) { text_printf(o, "  assign x%d = ~(", lc); m9_text(o, m9_exp[lc], 1); text_put(o, ");\n"); }
    for (lc = 1; lc <= 320 + n; lc++) {
        const M9Cell *c; const char *nm;
        if (lc <= 320) { c = &m9_cell[lc]; nm = m9_cname(lc); }
        else { if (ord[lc - 321] >= 1768) continue; c = &m9_ioc[ord[lc - 321] - 1604]; nm = m9_cname(1000 + m9_pin(ord[lc - 321])); }
        if (!c->used) continue;
        if (!c->reg && lc <= 320 && m9_on_loop(lc)) {
            /* a cell on a feedback loop (a latch built from logic). In a state where the loop is not stable it would
               change again and again within one instant and the simulator would never leave that instant: after 50
               changes in one instant the cell is unknown (x), until its function changes at a later time. */
            char n[16];
            strcpy(n, nm);
            text_printf(o, "  assign %s_f = ", n); m9_text(o, c->val, 1);
            text_printf(o, ";\n  assign %s = %s_o ? 1'bx : %s_f;\n"
                           "  always @(%s_f) begin\n    if ($time != %s_t) begin %s_t = $time; %s_n = 0; %s_o = 1'b0; end\n"
                           "    %s_n = %s_n + 1; if (%s_n > 50) %s_o = 1'b1;\n  end\n", n, n, n, n, n, n, n, n, n, n, n, n);
        }
        else if (!c->reg) { text_printf(o, "  assign %s = ", nm); m9_text(o, c->val, 1); text_put(o, ";\n"); }
        else { int wi = lc <= 320 ? lc : 321 + ord[lc - 321] - 1604; m9_put_vreg(o, nm, c, m9_both[wi] | 4 * m9_self[wi]); }
    }
    for (i = 0; i < n; i++) {
        int nd = ord[i] - 1604;
        if (nd >= 164 || !m9_out[nd]) continue;
        text_printf(o, "  assign p%s = ", pn(m9_pin(ord[i])));
        if (m9_out_oe[nd] == M9_C1) m9_text(o, m9_out_v[nd], 1);
        else { text_put(o, "("); m9_text(o, m9_out_oe[nd], 1); text_put(o, ") ? "); m9_text(o, m9_out_v[nd], 0); text_put(o, " : 1'bz"); }
        text_put(o, ";\n");
    }
    text_put(o, "endmodule\n");
    m9_vlog = 0;
}

/*
 * Pulses (ruling R14). One input pin can reach the clock, the clear or the preset of a register, or the
 * function of a latch (a combinational cell on a feedback loop), by more than one path: the function reads
 * two or more signals that the one pin can change at once, or a combinational cell of which that is true.
 * The paths differ in delay, so the cell can see a pulse as long as a delay, and what it does then is
 * decided by the device. The search is on the structure only (cause sets of m9_find_races): it names every
 * pin that can do this in some state, never fewer.
 */
static M9Cause m9_hzc[321], m9_hz_pins;
static int m9_hazard[321 + 164], m9_nhazard;
static int m9_lf[1200], m9_nlf;                 /* distinct leaves: a pin as -(pin) - 1, a cell as its id */
static void m9_leaves(int e, int depth)
{
    const M9Expr *x = &m9_x[e];
    int i, v;
    if (depth > 64) return;
    switch (x->k) {
    case M9_C0: case M9_C1: return;
    case M9_PIN: case M9_LC:
        v = x->k == M9_PIN ? -x->a - 1 : m9_cell_id(x->a);
        for (i = 0; i < m9_nlf; i++) if (m9_lf[i] == v) return;
        if (m9_nlf < 1200) m9_lf[m9_nlf++] = v;
        return;
    case M9_EXP: if (m9_exp[x->a] >= 0) m9_leaves(m9_exp[x->a], depth + 1); return;
    case M9_NOT: case M9_GLOB: m9_leaves(x->a, depth + 1); return;
    case M9_XOR: m9_leaves(x->a, depth + 1); m9_leaves(x->b, depth + 1); return;
    default: for (i = 0; i < x->b; i++) m9_leaves(m9_item[x->a + i], depth + 1); return;
    }
}
/* out |= the pins that can change two leaves of e at once (self: a cell not counted, the latch itself) */
static void m9_hz_of(M9Cause *out, int e, int self)
{
    M9Cause once, twice;
    int i, k;
    memset(&once, 0, sizeof once); memset(&twice, 0, sizeof twice);
    m9_nlf = 0; m9_leaves(e, 0);
    for (k = 0; k < m9_nlf; k++) {
        M9Cause c;
        int v = m9_lf[k];
        memset(&c, 0, sizeof c);
        if (v == self) continue;
        if (v < 0) { i = m9_pin_bit(-v - 1); c.w[i >> 5] |= 1u << (i & 31); }
        else {
            c = m9_cz[v];
            if (v <= 320 && m9_cell[v].used && !m9_cell[v].reg) for (i = 0; i < 6; i++) twice.w[i] |= m9_hzc[v].w[i];
        }
        for (i = 0; i < 6; i++) { twice.w[i] |= once.w[i] & c.w[i]; once.w[i] |= c.w[i]; }
    }
    for (i = 0; i < 6; i++) out->w[i] |= twice.w[i];
}
static void m9_find_hazards(void)
{
    int id, i, changed = 1, guard = 0;
    memset(m9_hzc, 0, sizeof m9_hzc); memset(&m9_hz_pins, 0, sizeof m9_hz_pins); memset(m9_hazard, 0, sizeof m9_hazard); m9_nhazard = 0;
    while (changed && guard++ < 1000) {
        changed = 0;
        for (id = 1; id <= 320; id++) {
            M9Cause n;
            if (!m9_cell[id].used || m9_cell[id].reg) continue;
            memset(&n, 0, sizeof n); m9_hz_of(&n, m9_cell[id].val, id);
            for (i = 0; i < 6; i++) if ((n.w[i] | m9_hzc[id].w[i]) != m9_hzc[id].w[i]) { m9_hzc[id].w[i] |= n.w[i]; changed = 1; }
        }
    }
    for (id = 1; id < 321 + 164; id++) {
        const M9Cell *c = m9_cellp(id);
        M9Cause n;
        int any = 0;
        if (!c->used) continue;
        memset(&n, 0, sizeof n);
        if (c->reg) { m9_hz_of(&n, c->clk, -100000); if (c->clrn >= 0) m9_hz_of(&n, c->clrn, -100000); if (c->prn >= 0) m9_hz_of(&n, c->prn, -100000); }
        else if (id <= 320 && m9_on_loop(id)) n = m9_hzc[id];
        for (i = 0; i < 6; i++) { any |= n.w[i] != 0; m9_hz_pins.w[i] |= n.w[i]; }
        if (any) { m9_hazard[id] = 1; m9_nhazard++; }
    }
}

static void m9_put_report(Text *o)
{
    int ord[168], n = m9_pin_order(ord), i, lc, used = 0, ex = 0, ior = 0;
    static const char *IOK[] = {"unused", "input", "output", "output from the register of its I/O cell", "output from the register of its I/O cell, read back", "input through the register of its I/O cell", "", "output of the constant 0"};
    for (lc = 1; lc <= 320; lc++) { used += m9_cell[lc].used || m9_lend_n[lc]; ex += m9_exp[lc] >= 0; }
    for (i = 0; i < 164; i++) ior += m9_ioc[i].used;
    text_printf(o, "Device   : %s\nPackage  : %c, %d pins\nFuses    : POF\nSecurity : %s\n", m9_device, m9_pk->package, m9_pk->pins, m9_security ? "on" : "off");
    if (m9_code >= 0) text_printf(o, "JTAG user code : %04X\n", (unsigned)m9_code);
    text_printf(o, "Logic cells used : %d of 320\nShared expanders used : %d\nI/O-cell registers : %d\n", used, ex, ior);
    text_printf(o, "Dedicated clock field : %s\nDedicated clear field : %s\nDedicated output-enable field : %s\n", m9_r88, m9_r95, m9_r96);
    m9_find_races();
    if (m9_nracing) {
        int col = 0, id;
        text_printf(o, "\nWARNING: timing races in %d logic cell%s. In each of them one input pin can make the clock\n"
                       "edge and change the data, enable, clear or preset at the same instant. What the device does\n"
                       "then depends on its delays. The design files are not affected; the Verilog model has no\n"
                       "delays and may differ from the device on these cells:\n", m9_nracing, m9_nracing == 1 ? "" : "s");
        for (id = 1; id < 321 + 164; id++)
            if (m9_racing[id]) { text_printf(o, "%s%s", col ? (col % 12 ? ", " : ",\n") : "", id <= 320 ? m9_cname(id) : m9_cname(1000 + m9_pk->pin[id - 321])); col++; }
        text_put(o, "\nInput pins that can do this:\n"); col = 0;
        for (id = 0; id < 168; id++)
            if (m9_race_pins.w[id >> 5] >> (id & 31) & 1) { text_printf(o, "%sp%s", col ? (col % 12 ? ", " : ",\n") : "", pn(m9_pk->pin[id])); col++; }
        text_put(o, "\n");
    } else text_put(o, "\nTiming races: none found (latches, which are logic cells reading their own output, are not searched).\n");
    m9_find_hazards();
    if (m9_nhazard) {
        int col = 0, id;
        text_printf(o, "\nWARNING: pulses possible in %d logic cell%s. One input pin can reach the clock, the clear or the\n"
                       "preset of a register, or a latch, by more than one path. The paths differ in delay, so the cell\n"
                       "can see a pulse as long as a delay; what it does then depends on the device. Named by the\n"
                       "structure of the design alone (in some designs no state lets it happen):\n", m9_nhazard, m9_nhazard == 1 ? "" : "s");
        for (id = 1; id < 321 + 164; id++)
            if (m9_hazard[id]) { text_printf(o, "%s%s", col ? (col % 12 ? ", " : ",\n") : "", id <= 320 ? m9_cname(id) : m9_cname(1000 + m9_pk->pin[id - 321])); col++; }
        text_put(o, "\nInput pins that can do this:\n"); col = 0;
        for (id = 0; id < 168; id++)
            if (m9_hz_pins.w[id >> 5] >> (id & 31) & 1) { text_printf(o, "%sp%s", col ? (col % 12 ? ", " : ",\n") : "", pn(m9_pk->pin[id])); col++; }
        text_put(o, "\n");
    }
    m9_find_both();
    if (m9_nboth) {
        int col = 0, id;
        text_printf(o, "\nWARNING: clear and preset can be active together in %d register%s. While both are active the\n"
                       "value of the register is not defined by the design: the device decides. The design files\n"
                       "carry a comment at each of these registers (a * marks one where the search was given up and\n"
                       "the case could not be excluded):\n", m9_nboth, m9_nboth == 1 ? "" : "s");
        for (id = 1; id < 321 + 164; id++)
            if (m9_both[id]) { text_printf(o, "%s%s%s", col ? (col % 12 ? ", " : ",\n") : "", id <= 320 ? m9_cname(id) : m9_cname(1000 + m9_pk->pin[id - 321]), m9_both[id] == 2 ? "*" : ""); col++; }
        text_put(o, "\n");
    } else text_put(o, "\nClear and preset active together: not possible in any register.\n");
    if (m9_nself) {
        int col = 0, id;
        text_printf(o, "\nWARNING: %d register%s itself: the clear is active whenever the register's own output is 1.\n"
                       "Such a register shows 1 only for the length of a delay (a timing-dependent pulse); what the\n"
                       "logic that reads it does with that pulse depends on the delays of the device. The design files\n"
                       "carry a comment at each of these registers:\n", m9_nself, m9_nself == 1 ? " clears" : "s clear");
        for (id = 1; id < 321 + 164; id++)
            if (m9_self[id]) { text_printf(o, "%s%s", col ? (col % 12 ? ", " : ",\n") : "", id <= 320 ? m9_cname(id) : m9_cname(1000 + m9_pk->pin[id - 321])); col++; }
        text_put(o, "\n");
    }
    {
        int col = 0, id, k = 0;
        for (id = 1; id < 321 + 164; id++) { const M9Cell *c = m9_cp_cell(id); k += c->used && c->reg && c->clrn >= 0 && c->prn >= 0 && m9_x[c->prn].k == M9_C0; }
        if (k) {
            text_printf(o, "\nWARNING: the preset of %d register%s is always active (prn = GND) beside a clear. What the\n"
                           "device does while that clear is active as well is not known (the vendor's Simulator shows an\n"
                           "unknown, and so does the Verilog model):\n", k, k == 1 ? "" : "s");
            for (id = 1; id < 321 + 164; id++) {
                const M9Cell *c = m9_cp_cell(id);
                if (c->used && c->reg && c->clrn >= 0 && c->prn >= 0 && m9_x[c->prn].k == M9_C0) { text_printf(o, "%s%s", col ? (col % 12 ? ", " : ",\n") : "", id <= 320 ? m9_cname(id) : m9_cname(1000 + m9_pk->pin[id - 321])); col++; }
            }
            text_put(o, "\n");
        }
    }
    text_put(o, "\nPins\n");
    for (i = 0; i < n; i++) {
        int nd = ord[i] - 1604;
        if (nd >= 164) { if (m9_read[nd]) text_printf(o, "p%-5s dedicated input\n", pn(m9_pin(ord[i]))); continue; }
        if (m9_iok[nd] == M9_UNUSED) continue;
        text_printf(o, "p%-5s %s%s%s%s\n", pn(m9_pin(ord[i])), IOK[m9_iok[nd]], m9_iok[nd] == M9_OUTPUT && m9_read[nd] ? ", read back" : "",
                    m9_out[nd] && m9_out_oe[nd] != M9_C1 ? ", three-state" : "", m9_slow[nd] ? ", slow slew rate" : "");
    }
    text_put(o, "Every other I/O pin is unused: the device drives an unused I/O pin, leave it unconnected.\n");
    text_put(o, "\nAssignment files: <name>.acf places every cell where the fuses have it (the compiler can then\n"
                "give the same fuses back). <name>_pins.acf is the fallback with the pin assignments only: the\n"
                "compiler places the cells itself (same logic and pins, other fuses). Use the fallback, under\n"
                "the name <name>.acf, when the compiler does not fit the design with the first file.\n"
                "Full assignment file known not to fit: no such case is recognised in this file.\n\nDesign\n");
    m9_put_design(o, "design");
}

/* what a fuse is, for dump and diff */
static void m9_label(long a, char *b)
{
    int i;
    if (a < M9_CFG) { int lab = (int)(a / 9120), r = (int)(a % 9120); sprintf(b, "LAB %c%d cell %d term %d line %d", "ABCD"[lab / 5], lab % 5 + 1, r / 570 + 1, r % 570 / 114, r % 114); return; }
    if (a >= M9_BITS) { sprintf(b, "user code bit %ld", a - M9_BITS); return; }
    for (i = 0; i < M9_NSW; i++) if ((long)m9_sw[i].addr == a) { sprintf(b, "switch node %d to node %d", m9_sw[i].from, m9_sw[i].to); return; }
    if (a < M9_CFG + 7680) { int ci = (int)((a - M9_CFG) / 24); sprintf(b, "%s position %d", m9_lcname(ci + 1), (int)((a - M9_CFG) % 24)); return; }
    for (i = 0; i < 164; i++) if (a >= m9_iobase[i] && a < m9_iobase[i] + 29) { sprintf(b, "I/O cell node %d (pin %s) bit %d", 1604 + i, m9_pk->pin[i] ? pn(m9_pk->pin[i]) : "none", (int)(a - m9_iobase[i])); return; }
    for (i = 0; i < 6; i++) if (a == M9_R88[i]) { sprintf(b, "dedicated clock field bit %d", i); return; }
    for (i = 0; i < 5; i++) if (a == M9_R95[i]) { sprintf(b, "dedicated clear field bit %d", i); return; }
    for (i = 0; i < 5; i++) if (a == M9_R96[i]) { sprintf(b, "dedicated output-enable field bit %d", i); return; }
    strcpy(b, "always 1");
}
static void m9_put_dump(Text *o)
{
    int lc, t, i, node;
    text_printf(o, "Device   : %s\nFuses    : POF\nSecurity : %s\n\n", m9_device, m9_security ? "on" : "off");
    for (lc = 1; lc <= 320; lc++) {
        long o0 = (long)(lc - 1) * 570; int any = 0; char cfg[25];
        for (i = 0; i < 570; i++) if (m9_fz[o0 + i] == 0) any = 1;
        for (i = 0; i < 24; i++) cfg[i] = (char)('0' + m9_fz[M9_CFG + 24L * (lc - 1) + i]);
        cfg[24] = 0;
        if (!any && strncmp(cfg, "11010100000110", 14) == 0) continue;
        text_printf(o, "%s  cell bits %.14s  switches %s\n", m9_lcname(lc), cfg, cfg + 14);
        for (t = 0; t < 5; t++) {
            int z = 0;
            for (i = 0; i < 114; i++) z += m9_fz[o0 + t * 114 + i] == 0;
            if (!z) continue;
            text_printf(o, "  term %d:", t);
            if (z == 114) text_put(o, " all lines");
            else for (i = 0; i < 114; i++) if (m9_fz[o0 + t * 114 + i] == 0) text_printf(o, " %d", i);
            text_put(o, "\n");
        }
    }
    text_put(o, "\nI/O cells (output enable, 90, 59, clock enable, clock, clear, 57, slew)\n");
    for (node = 1604; node < 1768; node++) {
        char (*f)[12] = m9_iof[node - 1604];
        if (!m9_pin(node) || m9_iok[node - 1604] == M9_UNUSED) continue;
        text_printf(o, "p%-5s %s %s %s %s %s %s %s %s\n", pn(m9_pin(node)), f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
    }
    text_printf(o, "\nDedicated clock field %s, clear field %s, output-enable field %s\n", m9_r88, m9_r95, m9_r96);
    if (m9_code >= 0) text_printf(o, "JTAG user code %04X\n", (unsigned)m9_code);
    text_put(o, "\nClosed routing switches\n");
    for (i = 0; i < M9_NSW; i++) if (m9_fz[m9_sw[i].addr] == 0) text_printf(o, "%lu: node %d to node %d\n", m9_sw[i].addr, m9_sw[i].from, m9_sw[i].to);
}

/* POF of a MAX 9000 part: tags 1, 2, 3, 5 as for MAX 5000; tag 17: 0, 0, 3 (16 bits each), the
   number of fuses (32 bits), 1 (16 bits), then the fuses, lowest bit of each byte first; tag 8 CRC. */
static int m9_is_pof(const unsigned char *d, size_t len)
{
    unsigned long n, k;
    size_t o = 12;
    if (len < 12 || memcmp(d, "POF\0", 4) != 0) return 0;
    n = le32(d + 8);
    for (k = 0; k < n && o + 6 <= len; k++) {
        unsigned long ln = le32(d + o + 2);
        if (ln > len - o - 6) return 0;
        if (le16(d + o) == 2) return ln >= 7 && memcmp(d + o + 6, "EPM9", 4) == 0;
        o += 6 + (size_t)ln;
    }
    return 0;
}
static unsigned char m9_tmp[M9_BITS + 16];
static void m9_read_pof(const unsigned char *d, size_t len)
{
    unsigned long n, k, cnt = 0;
    size_t o = 12, crc_off = 0;
    const unsigned char *b2 = NULL, *b5 = NULL, *b17 = NULL;
    size_t l2 = 0, l5 = 0, l17 = 0;
    int seen8 = 0, n1 = 0;
    char device[40];
    if (le32(d + 4) != 0x00010000UL) refuse("POF_VERSION", NULL);
    n = le32(d + 8);
    for (k = 0; k < n; k++) {
        unsigned long ln; unsigned tag; const unsigned char *b;
        if (o + 6 > len) refuse("POF_TRUNCATED", NULL);
        tag = le16(d + o); ln = le32(d + o + 2);
        if (ln > len - o - 6) refuse("POF_TRUNCATED", NULL);
        b = d + o + 6;
        if (seen8) refuse("POF_TAG_ORDER", NULL);
        if (tag == 1) { if (n1++) refuse("POF_TAG_COUNT", "tag 1"); }
        else if (tag == 2) { if (b2) refuse("POF_TAG_COUNT", "tag 2"); b2 = b; l2 = ln; }
        else if (tag == 3) ;
        else if (tag == 5) { if (b5) refuse("POF_TAG_COUNT", "tag 5"); b5 = b; l5 = ln; }
        else if (tag == 17) { if (b17) refuse("POF_TAG_COUNT", "tag 17"); b17 = b; l17 = ln; }
        else if (tag == 8) { if (ln != 2) refuse("POF_CRC_LENGTH", NULL); seen8 = 1; crc_off = o; }
        else refuse("POF_TAG_UNKNOWN", "%u", tag);
        o += 6 + (size_t)ln;
    }
    if (o != len) refuse("POF_TRAILING_BYTES", NULL);
    if (!seen8) refuse("POF_NO_CRC", NULL);
    if (!b2 || !b5 || !b17) refuse("POF_TAG_COUNT", "tags 2, 5 and 17 are needed");
    if (l2 == 0 || l2 > sizeof device || b2[l2 - 1] != 0 || strlen((const char *)b2) + 1 != l2) refuse("POF_TEXT", "tag 2");
    if (l5 != 2 || b5[0] > 1 || b5[1] != 0) refuse("POF_SECURITY_VALUE", NULL);
    if (le16(d + crc_off + 6) != crc16(d, crc_off + 6)) refuse("POF_CRC", "file %04X computed %04X", le16(d + crc_off + 6), crc16(d, crc_off + 6));
    strcpy(device, (const char *)b2);
    if (l17 < 12 || le16(b17) != 0 || le16(b17 + 2) != 0 || le16(b17 + 4) != 3 || le16(b17 + 10) != 1) refuse("POF_FUSE_HEADER", NULL);
    cnt = le32(b17 + 6);
    if (cnt > (unsigned long)(M9_BITS + 16) || l17 - 12 != (cnt + 7) / 8) refuse("POF_FUSE_COUNT", "%lu", cnt);
    for (k = 0; k < cnt; k++) m9_tmp[k] = (unsigned char)((b17[12 + (k >> 3)] >> (k & 7)) & 1);
    m9_load(m9_tmp, (long)cnt, device, b5[0]);
}
static void m9_do_diff(const unsigned char *da, size_t la, const unsigned char *db, size_t lb, Text *o)
{
    static unsigned char fa[M9_BITS + 16];
    char dev_a[40], lab[80];
    long a, n;
    int sa, is_a, cnt = 0;
    m9_read_pof(da, la); memcpy(fa, m9_fz, sizeof fa); strcpy(dev_a, m9_device); sa = m9_security; is_a = m9_is_a;
    if (!m9_is_pof(db, lb)) refuse("DIFF_DIFFERENT_DEVICES", NULL);
    m9_read_pof(db, lb);
    if (is_a != m9_is_a) refuse("DIFF_DIFFERENT_DEVICES", "%s / %s", dev_a, m9_device);
    n = M9_BITS + (is_a ? 16 : 0);
    if (strcmp(dev_a, m9_device)) text_printf(o, "device: %s -> %s\n", dev_a, m9_device);
    if (sa != m9_security) text_printf(o, "security: %d -> %d\n", sa, m9_security);
    for (a = 0; a < n; a++)
        if (fa[a] != m9_fz[a]) { m9_label(a, lab); text_printf(o, "%ld: %d -> %d  %s\n", a, fa[a], m9_fz[a], lab); cnt++; }
    text_printf(o, "%d fuses differ\n", cnt);
}
