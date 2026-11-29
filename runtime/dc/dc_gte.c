/* dc_gte.c - PS1 GTE (COP2) for the Dreamcast runtime.
 *
 * Self-contained implementation of the documented GTE (PSX-SPX "Geometry
 * Transformation Engine"). The state lives in cpu->gte_data / cpu->gte_ctrl
 * in hardware layout, because generated code reads and writes most registers
 * there directly and calls the accessors below only for the special ones.
 */
#include "dc_runtime.h"
#include "psx_gte_divide.h"
#include <string.h>

#define D(i) cpu->gte_data[i]
#define C(i) cpu->gte_ctrl[i]

/* FLAG bits */
#define F_MAC1P (1u << 30)
#define F_MAC2P (1u << 29)
#define F_MAC3P (1u << 28)
#define F_MAC1N (1u << 27)
#define F_MAC2N (1u << 26)
#define F_MAC3N (1u << 25)
#define F_IR1   (1u << 24)
#define F_IR2   (1u << 23)
#define F_IR3   (1u << 22)
#define F_R     (1u << 21)
#define F_G     (1u << 20)
#define F_B     (1u << 19)
#define F_SZ3   (1u << 18)
#define F_DIV   (1u << 17)
#define F_MAC0P (1u << 16)
#define F_MAC0N (1u << 15)
#define F_SX2   (1u << 14)
#define F_SY2   (1u << 13)
#define F_IR0   (1u << 12)

typedef struct {
    uint32_t flag;
    int sf, lm;
} Op;

static inline int16_t lo16(uint32_t v) { return (int16_t)(v & 0xFFFFu); }
static inline int16_t hi16(uint32_t v) { return (int16_t)(v >> 16); }

/* ---- matrices / vectors from the register file ---- */
static void mat(CPUState* cpu, int base, int16_t m[3][3])
{
    m[0][0] = lo16(C(base + 0)); m[0][1] = hi16(C(base + 0));
    m[0][2] = lo16(C(base + 1)); m[1][0] = hi16(C(base + 1));
    m[1][1] = lo16(C(base + 2)); m[1][2] = hi16(C(base + 2));
    m[2][0] = lo16(C(base + 3)); m[2][1] = hi16(C(base + 3));
    m[2][2] = lo16(C(base + 4));
}
static void vec(CPUState* cpu, int n, int16_t v[3])
{
    v[0] = lo16(D(n * 2)); v[1] = hi16(D(n * 2)); v[2] = lo16(D(n * 2 + 1));
}
static inline int32_t ir(CPUState* cpu, int i) { return (int16_t)D(8 + i); }  /* i = 1..3, 0 = IR0 */

/* ---- saturation / flags ---- */
static int64_t mac_chk(Op* o, int i, int64_t v)
{
    if (v > 0x7FFFFFFFFFFLL) o->flag |= (i == 1 ? F_MAC1P : i == 2 ? F_MAC2P : F_MAC3P);
    else if (v < -0x80000000000LL) o->flag |= (i == 1 ? F_MAC1N : i == 2 ? F_MAC2N : F_MAC3N);
    /* the accumulator wraps at 44 bits */
    return (int64_t)((uint64_t)v << 20) >> 20;
}
static void set_mac(CPUState* cpu, Op* o, int i, int64_t v)
{
    v = mac_chk(o, i, v);
    D(24 + i) = (uint32_t)(int32_t)(v >> o->sf);
}
static int32_t sat_ir(Op* o, int i, int32_t v, int lm)
{
    int32_t lo = lm ? 0 : -0x8000;
    uint32_t f = i == 1 ? F_IR1 : i == 2 ? F_IR2 : F_IR3;
    if (v < lo) { o->flag |= f; return lo; }
    if (v > 0x7FFF) { o->flag |= f; return 0x7FFF; }
    return v;
}
static void set_ir(CPUState* cpu, Op* o, int i, int32_t v, int lm)
{
    D(8 + i) = (uint32_t)(int32_t)sat_ir(o, i, v, lm);
}
static void macs_to_ir(CPUState* cpu, Op* o)
{
    for (int i = 1; i <= 3; i++) set_ir(cpu, o, i, (int32_t)D(24 + i), o->lm);
}
static void set_mac0(CPUState* cpu, Op* o, int64_t v)
{
    if (v > 0x7FFFFFFFLL) o->flag |= F_MAC0P;
    else if (v < -0x80000000LL) o->flag |= F_MAC0N;
    D(24) = (uint32_t)(int32_t)v;
}
static void set_ir0(CPUState* cpu, Op* o, int64_t v)
{
    if (v < 0) { o->flag |= F_IR0; v = 0; }
    else if (v > 0x1000) { o->flag |= F_IR0; v = 0x1000; }
    D(8) = (uint32_t)(int32_t)v;
}
static uint16_t sat_z(Op* o, int64_t v)
{
    if (v < 0) { o->flag |= F_SZ3; return 0; }
    if (v > 0xFFFF) { o->flag |= F_SZ3; return 0xFFFF; }
    return (uint16_t)v;
}
static void push_sz(CPUState* cpu, uint16_t z)
{
    D(16) = D(17); D(17) = D(18); D(18) = D(19); D(19) = z;
}
static void push_sxy(CPUState* cpu, Op* o, int32_t x, int32_t y)
{
    if (x < -0x400) { o->flag |= F_SX2; x = -0x400; } else if (x > 0x3FF) { o->flag |= F_SX2; x = 0x3FF; }
    if (y < -0x400) { o->flag |= F_SY2; y = -0x400; } else if (y > 0x3FF) { o->flag |= F_SY2; y = 0x3FF; }
    D(12) = D(13); D(13) = D(14);
    D(14) = ((uint32_t)(uint16_t)(int16_t)x) | ((uint32_t)(uint16_t)(int16_t)y << 16);
}
static uint8_t sat_col(Op* o, int i, int32_t v)
{
    uint32_t f = i == 0 ? F_R : i == 1 ? F_G : F_B;
    if (v < 0) { o->flag |= f; return 0; }
    if (v > 0xFF) { o->flag |= f; return 0xFF; }
    return (uint8_t)v;
}
/* Colour FIFO push from MAC1..3 (>> 4), code byte from RGBC. */
static void push_rgb(CPUState* cpu, Op* o)
{
    uint8_t r = sat_col(o, 0, (int32_t)D(25) >> 4);
    uint8_t g = sat_col(o, 1, (int32_t)D(26) >> 4);
    uint8_t b = sat_col(o, 2, (int32_t)D(27) >> 4);
    D(20) = D(21); D(21) = D(22);
    D(22) = r | ((uint32_t)g << 8) | ((uint32_t)b << 16) | (D(6) & 0xFF000000u);
}

/* MAC = T*0x1000 + M*V ; then IR from MAC. */
static void mul_mv(CPUState* cpu, Op* o, int16_t m[3][3], const int32_t v[3], const int64_t t[3])
{
    /* |M| <= 2^13, |V| <= 2^15 (16-bit), |T| < 2^17: the sum stays under
       2^31, so 32-bit arithmetic is exact and no MAC overflow is possible.
       Light and colour matrices (1.0 = 0x1000) usually qualify. */
    int small = (uint32_t)(v[0] + 0x8000) <= 0xFFFF && (uint32_t)(v[1] + 0x8000) <= 0xFFFF &&
                (uint32_t)(v[2] + 0x8000) <= 0xFFFF;
    for (int i = 0; i < 3 && small; i++) {
        if ((uint64_t)(t[i] + 0x20000) >= 0x40000) small = 0;
        for (int j = 0; j < 3; j++) if ((uint32_t)(m[i][j] + 0x2000) > 0x4000) small = 0;
    }
    if (small) {
        for (int i = 0; i < 3; i++) {
            int32_t a = ((int32_t)t[i] << 12) + m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2];
            D(25 + i) = (uint32_t)(a >> o->sf);
        }
        macs_to_ir(cpu, o);
        return;
    }
    for (int i = 0; i < 3; i++) {
        int64_t a = mac_chk(o, i + 1, t[i] * 0x1000 + (int64_t)m[i][0] * v[0]);
        a = mac_chk(o, i + 1, a + (int64_t)m[i][1] * v[1]);
        a = mac_chk(o, i + 1, a + (int64_t)m[i][2] * v[2]);
        D(25 + i) = (uint32_t)(int32_t)(a >> o->sf);
    }
    macs_to_ir(cpu, o);
}

/* ---- perspective transform of one vertex ----
   The rotation matrix and translation are unpacked once per command (RTPT
   does three vertices). The 44-bit accumulator is checked once, after the
   last addition: the 16x16-bit products cannot overflow on their own. */
static inline int64_t mac_fast(Op* o, int i, int64_t v)
{
    if ((uint64_t)(v + 0x80000000000LL) >> 44) return mac_chk(o, i, v);
    return v;
}
/* Perspective divide results, cached per projection distance H. Games
   switch H between a few values in a frame (field, characters, effects), so
   two tables are kept, each tagged with its H. An entry holds the table's
   generation in bits 18-31, the overflow flag in bit 17 and the quotient
   (at most 0x1FFFF) below: retagging a table only bumps its generation,
   instead of clearing 256 KB. */
static uint32_t s_div[2][0x10000];
static uint16_t s_div_h[2];
static uint32_t s_div_gen[2] = { 1, 1 };
static int s_div_last;
static inline uint32_t gte_div(uint16_t h, uint16_t z, int* overflow)
{
    int t = s_div_last;
    if (__builtin_expect(s_div_h[t] != h, 0)) {
        t ^= 1;
        if (s_div_h[t] != h) {
            /* retag the table used less recently */
            s_div_h[t] = h;
            if (++s_div_gen[t] == 0x4000u) { memset(s_div[t], 0, sizeof s_div[t]); s_div_gen[t] = 1; }
        }
        s_div_last = t;
    }
    const uint32_t g = s_div_gen[t] << 18;
    uint32_t e = s_div[t][z];
    if (__builtin_expect((e & 0xFFFC0000u) != g, 0)) {
        int ov = 0;
        uint32_t q = (uint32_t)psx_gte_divide(h, z, &ov);
        e = g | (ov ? 0x20000u : 0) | (q & 0x1FFFFu);
        s_div[t][z] = e;
    }
    *overflow = (e >> 17) & 1;
    return e & 0x1FFFFu;
}

static void rtp_m(CPUState* cpu, Op* o, const int16_t m[3][3], const int64_t t12[3], int small_t, int n, int last)
{
    const int32_t v0 = lo16(D(n * 2)), v1 = hi16(D(n * 2)), v2 = lo16(D(n * 2 + 1));
    int32_t z12, ir1, ir2;
    const int32_t lo = o->lm ? 0 : -0x8000;
    uint32_t fl = 0;
    const int32_t tx = (int32_t)(t12[0] >> 12), ty = (int32_t)(t12[1] >> 12), tz = (int32_t)(t12[2] >> 12);
    if (__builtin_expect((uint32_t)(v0 + 0x4000) < 0x8000 && (uint32_t)(v1 + 0x4000) < 0x8000 &&
                         (uint32_t)(v2 + 0x4000) < 0x8000 && ((uint32_t)tx + 0x40000000u) < 0x80000000u &&
                         ((uint32_t)ty + 0x40000000u) < 0x80000000u && ((uint32_t)tz + 0x40000000u) < 0x80000000u, 1)) {
        /* |V| < 2^14: each matrix row product fits in 32 bits. The MAC is
           T*0x1000 + P; since T*0x1000 has no low bits, (MAC >> 12) is
           T + (P >> 12) and the low 32 bits of the MAC are (T << 12) + P, so
           everything stays in 32-bit arithmetic. |T| < 2^30 keeps the 44-bit
           accumulator from overflowing. */
        const int32_t p0 = m[0][0] * v0 + m[0][1] * v1 + m[0][2] * v2;
        const int32_t p1 = m[1][0] * v0 + m[1][1] * v1 + m[1][2] * v2;
        const int32_t p2 = m[2][0] * v0 + m[2][1] * v1 + m[2][2] * v2;
        int32_t m1, m2, m3;
        if (o->sf) { m1 = tx + (p0 >> 12); m2 = ty + (p1 >> 12); m3 = tz + (p2 >> 12); z12 = m3; }
        else {
            m1 = (int32_t)(((uint32_t)tx << 12) + (uint32_t)p0);
            m2 = (int32_t)(((uint32_t)ty << 12) + (uint32_t)p1);
            m3 = (int32_t)(((uint32_t)tz << 12) + (uint32_t)p2);
            z12 = tz + (p2 >> 12);
        }
        D(25) = (uint32_t)m1; D(26) = (uint32_t)m2; D(27) = (uint32_t)m3;
        ir1 = m1 < lo ? (fl |= F_IR1, lo) : m1 > 0x7FFF ? (fl |= F_IR1, 0x7FFF) : m1;
        ir2 = m2 < lo ? (fl |= F_IR2, lo) : m2 > 0x7FFF ? (fl |= F_IR2, 0x7FFF) : m2;
        D(11) = (uint32_t)(m3 < lo ? lo : m3 > 0x7FFF ? 0x7FFF : m3);
    } else if (small_t && (uint32_t)(v0 + 0x2000) < 0x4000 && (uint32_t)(v1 + 0x2000) < 0x4000 && (uint32_t)(v2 + 0x2000) < 0x4000) {
        /* |T| < 2^17 and |V| < 2^13: the sums stay under 2^31, so 32-bit
           arithmetic is exact and no MAC overflow is possible */
        const int32_t a0 = (int32_t)t12[0] + m[0][0] * v0 + m[0][1] * v1 + m[0][2] * v2;
        const int32_t a1 = (int32_t)t12[1] + m[1][0] * v0 + m[1][1] * v1 + m[1][2] * v2;
        const int32_t a2 = (int32_t)t12[2] + m[2][0] * v0 + m[2][1] * v1 + m[2][2] * v2;
        const int sf = o->sf;
        const int32_t m1 = a0 >> sf, m2 = a1 >> sf, m3 = a2 >> sf;
        D(25) = (uint32_t)m1; D(26) = (uint32_t)m2; D(27) = (uint32_t)m3;
        ir1 = m1 < lo ? (fl |= F_IR1, lo) : m1 > 0x7FFF ? (fl |= F_IR1, 0x7FFF) : m1;
        ir2 = m2 < lo ? (fl |= F_IR2, lo) : m2 > 0x7FFF ? (fl |= F_IR2, 0x7FFF) : m2;
        z12 = a2 >> 12;
        D(11) = (uint32_t)(m3 < lo ? lo : m3 > 0x7FFF ? 0x7FFF : m3);
    } else {
        int64_t mac[3];
        for (int i = 0; i < 3; i++) {
            int64_t a = t12[i] + (int64_t)(m[i][0] * v0) + (int64_t)(m[i][1] * v1) + (int64_t)(m[i][2] * v2);
            a = mac_fast(o, i + 1, a);
            mac[i] = a;
            D(25 + i) = (uint32_t)(int32_t)(a >> o->sf);
        }
        const int32_t m1 = (int32_t)D(25), m2 = (int32_t)D(26), m3 = (int32_t)D(27);
        ir1 = m1 < lo ? (fl |= F_IR1, lo) : m1 > 0x7FFF ? (fl |= F_IR1, 0x7FFF) : m1;
        ir2 = m2 < lo ? (fl |= F_IR2, lo) : m2 > 0x7FFF ? (fl |= F_IR2, 0x7FFF) : m2;
        z12 = (int32_t)(mac[2] >> 12);      /* a 44-bit MAC fits */
        D(11) = (uint32_t)(m3 < lo ? lo : m3 > 0x7FFF ? 0x7FFF : m3);
    }
    D(9) = (uint32_t)ir1; D(10) = (uint32_t)ir2;
    /* IR3 flag is computed from MAC3 >> 12 regardless of sf (hardware quirk) */
    if (z12 < -0x8000 || z12 > 0x7FFF) fl |= F_IR3;
    uint16_t z = z12 < 0 ? (fl |= F_SZ3, 0) : z12 > 0xFFFF ? (fl |= F_SZ3, 0xFFFF) : (uint16_t)z12;
    D(16) = D(17); D(17) = D(18); D(18) = D(19); D(19) = z;
    int overflow = 0;
    uint32_t q = gte_div((uint16_t)C(26), z, &overflow);
    if (overflow) fl |= F_DIV;
    o->flag |= fl;
    int64_t sx = (int64_t)(int32_t)q * ir1 + (int32_t)C(24);
    int64_t sy = (int64_t)(int32_t)q * ir2 + (int32_t)C(25);
    push_sxy(cpu, o, (int32_t)(sx >> 16), (int32_t)(sy >> 16));
    if (last) {
        int64_t dq = (int64_t)(int16_t)C(27) * q + (int32_t)C(28);
        set_mac0(cpu, o, dq);
        set_ir0(cpu, o, dq >> 12);
    }
}
static void rtp(CPUState* cpu, Op* o, int first, int count)
{
    int16_t m[3][3];
    mat(cpu, 0, m);
    const int32_t tx = (int32_t)C(5), ty = (int32_t)C(6), tz = (int32_t)C(7);
    const int64_t t12[3] = { (int64_t)tx << 12, (int64_t)ty << 12, (int64_t)tz << 12 };
    const int small_t = (uint32_t)(tx + 0x20000) < 0x40000 && (uint32_t)(ty + 0x20000) < 0x40000 &&
                        (uint32_t)(tz + 0x20000) < 0x40000;
    for (int k = 0; k < count; k++) rtp_m(cpu, o, m, t12, small_t, first + k, k == count - 1);
}

/* ---- lighting pipeline pieces ---- */
static void light(CPUState* cpu, Op* o, int n)          /* IR = LLM * V */
{
    int16_t m[3][3], v16[3]; mat(cpu, 8, m); vec(cpu, n, v16);
    int32_t v[3] = { v16[0], v16[1], v16[2] };
    int64_t t[3] = { 0, 0, 0 };
    mul_mv(cpu, o, m, v, t);
}
static void color(CPUState* cpu, Op* o)                  /* IR = BK + LCM * IR */
{
    int16_t m[3][3]; mat(cpu, 16, m);
    int32_t v[3] = { ir(cpu, 1), ir(cpu, 2), ir(cpu, 3) };
    int64_t t[3] = { (int32_t)C(13), (int32_t)C(14), (int32_t)C(15) };
    mul_mv(cpu, o, m, v, t);
}
static void rgb_ir(CPUState* cpu, int32_t out[3])        /* RGBC << 4 */
{
    out[0] = (int32_t)(D(6) & 0xFF) << 4;
    out[1] = (int32_t)((D(6) >> 8) & 0xFF) << 4;
    out[2] = (int32_t)((D(6) >> 16) & 0xFF) << 4;
}
/* MAC = base + (FC - base) * IR0, base in MAC units (already << 12 by caller's sf). */
static void depth_cue(CPUState* cpu, Op* o, const int64_t base[3])
{
    int64_t fc[3] = { (int64_t)(int32_t)C(21) << 12, (int64_t)(int32_t)C(22) << 12, (int64_t)(int32_t)C(23) << 12 };
    int32_t tmp[3];
    for (int i = 0; i < 3; i++) {
        int64_t d = mac_chk(o, i + 1, fc[i] - base[i]) >> o->sf;
        tmp[i] = sat_ir(o, i + 1, (int32_t)d, 0);
    }
    for (int i = 0; i < 3; i++) {
        int64_t a = mac_chk(o, i + 1, base[i] + (int64_t)ir(cpu, 0) * tmp[i]);
        D(25 + i) = (uint32_t)(int32_t)(a >> o->sf);
    }
    macs_to_ir(cpu, o);
}
static void finish_color(CPUState* cpu, Op* o, int mode)  /* mode 0: NCS, 1: NCC, 2: NCD */
{
    if (mode == 0) { macs_to_ir(cpu, o); push_rgb(cpu, o); return; }
    int32_t c[3]; rgb_ir(cpu, c);
    int64_t prod[3];
    for (int i = 0; i < 3; i++) prod[i] = (int64_t)c[i] * ir(cpu, i + 1);
    if (mode == 1) {
        for (int i = 0; i < 3; i++) set_mac(cpu, o, i + 1, prod[i]);
        macs_to_ir(cpu, o);
    } else {
        depth_cue(cpu, o, prod);
    }
    push_rgb(cpu, o);
}
static void nc(CPUState* cpu, Op* o, int n, int mode)
{
    light(cpu, o, n);
    color(cpu, o);
    finish_color(cpu, o, mode);
}

/* RTPS/RTPT for the usual ranges, |V| < 2^14 and |T| < 2^30: every MAC is
   T*0x1000 + P with P a 32-bit row product, so (MAC >> 12) = T + (P >> 12)
   and the low 32 bits are (T << 12) + P (see rtp_m). Results, flags and
   FIFOs are the same as rtp(); returns 0 (nothing written) when an input
   falls outside, and rtp() takes the command. Kept separate and small so
   the compiler holds the matrix in registers. */
static int rtp_fast(CPUState* cpu, Op* o, int count)
{
    const int32_t tx = (int32_t)C(5), ty = (int32_t)C(6), tz = (int32_t)C(7);
    if (((uint32_t)tx + 0x40000000u) >= 0x80000000u || ((uint32_t)ty + 0x40000000u) >= 0x80000000u ||
        ((uint32_t)tz + 0x40000000u) >= 0x80000000u) return 0;
    for (int k = 0; k < count; k++) {
        const uint32_t xy = D(2 * k), z = D(2 * k + 1);
        if ((uint32_t)((int32_t)(int16_t)xy + 0x4000) >= 0x8000u || (uint32_t)(((int32_t)xy >> 16) + 0x4000) >= 0x8000u ||
            (uint32_t)((int32_t)(int16_t)z + 0x4000) >= 0x8000u) return 0;
    }
    const uint32_t c0 = C(0), c1 = C(1), c2 = C(2), c3 = C(3), c4 = C(4);
    const int32_t m00 = (int16_t)c0, m01 = (int32_t)c0 >> 16, m02 = (int16_t)c1;
    const int32_t m10 = (int32_t)c1 >> 16, m11 = (int16_t)c2, m12 = (int32_t)c2 >> 16;
    const int32_t m20 = (int16_t)c3, m21 = (int32_t)c3 >> 16, m22 = (int16_t)c4;
    const int sf = o->sf;
    const int32_t lo = o->lm ? 0 : -0x8000;
    const uint16_t h = (uint16_t)C(26);
    uint32_t fl = 0, q = 0;
    for (int k = 0; k < count; k++) {
        const uint32_t xy = D(2 * k);
        const int32_t v0 = (int16_t)xy, v1 = (int32_t)xy >> 16, v2 = (int16_t)D(2 * k + 1);
        const int32_t p0 = m00 * v0 + m01 * v1 + m02 * v2;
        const int32_t p1 = m10 * v0 + m11 * v1 + m12 * v2;
        const int32_t p2 = m20 * v0 + m21 * v1 + m22 * v2;
        const int32_t z12 = tz + (p2 >> 12);
        int32_t a0, a1, a2;
        if (sf) { a0 = tx + (p0 >> 12); a1 = ty + (p1 >> 12); a2 = z12; }
        else {
            a0 = (int32_t)(((uint32_t)tx << 12) + (uint32_t)p0);
            a1 = (int32_t)(((uint32_t)ty << 12) + (uint32_t)p1);
            a2 = (int32_t)(((uint32_t)tz << 12) + (uint32_t)p2);
        }
        D(25) = (uint32_t)a0; D(26) = (uint32_t)a1; D(27) = (uint32_t)a2;
        const int32_t ir1 = a0 < lo ? (fl |= F_IR1, lo) : a0 > 0x7FFF ? (fl |= F_IR1, 0x7FFF) : a0;
        const int32_t ir2 = a1 < lo ? (fl |= F_IR2, lo) : a1 > 0x7FFF ? (fl |= F_IR2, 0x7FFF) : a1;
        D(9) = (uint32_t)ir1; D(10) = (uint32_t)ir2;
        D(11) = (uint32_t)(a2 < lo ? lo : a2 > 0x7FFF ? 0x7FFF : a2);
        if (z12 < -0x8000 || z12 > 0x7FFF) fl |= F_IR3;
        const uint16_t sz = z12 < 0 ? (fl |= F_SZ3, 0) : z12 > 0xFFFF ? (fl |= F_SZ3, 0xFFFF) : (uint16_t)z12;
        D(16) = D(17); D(17) = D(18); D(18) = D(19); D(19) = sz;
        int ov;
        q = gte_div(h, sz, &ov);
        if (ov) fl |= F_DIV;
        int32_t sx = (int32_t)(((int64_t)(int32_t)q * ir1 + (int32_t)C(24)) >> 16);
        int32_t sy = (int32_t)(((int64_t)(int32_t)q * ir2 + (int32_t)C(25)) >> 16);
        if (sx < -0x400) { fl |= F_SX2; sx = -0x400; } else if (sx > 0x3FF) { fl |= F_SX2; sx = 0x3FF; }
        if (sy < -0x400) { fl |= F_SY2; sy = -0x400; } else if (sy > 0x3FF) { fl |= F_SY2; sy = 0x3FF; }
        D(12) = D(13); D(13) = D(14);
        D(14) = ((uint32_t)(uint16_t)sx) | ((uint32_t)(uint16_t)sy << 16);
    }
    o->flag |= fl;
    const int64_t dq = (int64_t)(int16_t)C(27) * (int32_t)q + (int32_t)C(28);
    set_mac0(cpu, o, dq);
    set_ir0(cpu, o, dq >> 12);
    return 1;
}

#ifdef DC_LOG
unsigned g_dc_gte_cmd[64];
#endif
/* RTPS/RTPT with sf=1, lm=0 (the form games use), called straight from
   generated code (dc_target.h). Same results as rtp_fast, but only what the
   command leaves behind is stored: the screen and depth FIFOs and the last
   vertex's MAC/IR. The divide table of H is looked up once. */
static uint32_t div_fill(int t, uint16_t h, uint16_t z)
{
    int ov = 0;
    uint32_t q = (uint32_t)psx_gte_divide(h, z, &ov);
    uint32_t e = (s_div_gen[t] << 18) | (ov ? 0x20000u : 0) | (q & 0x1FFFFu);
    s_div[t][z] = e;
    return e;
}
/* Row of a matrix times a vector, three int16 pairs read from memory: the
   registers hold them packed in hardware order (m00 m01 m02 m10 ..., and
   VX VY VZ for a vertex), which is what SH-4's mac.w walks through. The sum
   of three 16x16 products here stays within 32 bits (|V| < 2^14). */
static inline __attribute__((always_inline)) int32_t dot3(const int16_t* m, const int16_t* v)
{
#if defined(__SH4__) || defined(__SH4_SINGLE__) || defined(__SH4_SINGLE_ONLY__) || defined(__sh__)
    int32_t r;
    __asm__ ("clrmac\n\tmac.w @%1+,@%2+\n\tmac.w @%1+,@%2+\n\tmac.w @%1+,@%2+\n\tsts macl,%0"
             : "=r"(r), "+r"(m), "+r"(v)
             : "m"(*(const int16_t(*)[3])m), "m"(*(const int16_t(*)[3])v)
             : "mach", "macl");
    return r;
#else
    return m[0] * v[0] + m[1] * v[1] + m[2] * v[2];
#endif
}
static inline __attribute__((always_inline)) int rtp_sf(CPUState* cpu, const int count)
{
    {
        /* every input in range, one test per group (the bounds are powers of two) */
        if ((((uint32_t)C(5) + 0x40000000u) | ((uint32_t)C(6) + 0x40000000u) | ((uint32_t)C(7) + 0x40000000u)) >= 0x80000000u) return 0;
        uint32_t r = 0;
        for (int k = 0; k < count; k++) {
            const uint32_t xy = D(2 * k), z = D(2 * k + 1);
            r |= (uint32_t)((int32_t)(int16_t)xy + 0x4000) | (uint32_t)(((int32_t)xy >> 16) + 0x4000) |
                 (uint32_t)((int32_t)(int16_t)z + 0x4000);
        }
        if (r >= 0x8000u) return 0;
    }
    /* divide table of this H */
    const uint16_t h = (uint16_t)C(26);
    int t = s_div_last;
    if (__builtin_expect(s_div_h[t] != h, 0)) {
        t ^= 1;
        if (s_div_h[t] != h) {
            s_div_h[t] = h;
            if (++s_div_gen[t] == 0x4000u) { memset(s_div[t], 0, sizeof s_div[t]); s_div_gen[t] = 1; }
        }
        s_div_last = t;
    }
    const uint32_t* const tab = s_div[t];
    const uint32_t g = s_div_gen[t] << 18;
    uint32_t fl = 0, e = 0;
    int32_t a0 = 0, a1 = 0, z12 = 0;
    const int32_t ofx = (int32_t)C(24), ofy = (int32_t)C(25);
    const int ofs_small = ((uint32_t)ofx + 0x40000000u) < 0x80000000u && ((uint32_t)ofy + 0x40000000u) < 0x80000000u;
    if (count == 3) D(16) = D(19);
    else { D(16) = D(17); D(17) = D(18); D(18) = D(19); D(12) = D(13); D(13) = D(14); }
    for (int k = 0; k < count; k++) {
        const int16_t* const vk = (const int16_t*)&D(2 * k);
        const int16_t* const mt = (const int16_t*)&C(0);
        a0 = (int32_t)C(5) + (dot3(mt, vk) >> 12);
        a1 = (int32_t)C(6) + (dot3(mt + 3, vk) >> 12);
        z12 = (int32_t)C(7) + (dot3(mt + 6, vk) >> 12);
        uint32_t zz = (uint32_t)z12;
        if (__builtin_expect(((((uint32_t)(a0 + 0x8000) | (uint32_t)(a1 + 0x8000)) < 0x10000u) & (zz < 0x8000u) & ofs_small) != 0, 1)) {
            /* the common case: no saturation anywhere, no divide overflow,
               32-bit screen projection; one test for each group */
            D(count == 3 ? 17 + k : 19) = zz;
            e = tab[zz];
            const int32_t q = (int32_t)(e & 0x1FFFFu);
            if (__builtin_expect((e & 0xFFFE0000u) == g && q < 0x8000, 1)) {
                const int32_t sx = (q * a0 + ofx) >> 16, sy = (q * a1 + ofy) >> 16;
                if (__builtin_expect(((uint32_t)(sx + 0x400) | (uint32_t)(sy + 0x400)) < 0x800u, 1)) {
                    D(count == 3 ? 12 + k : 14) = ((uint32_t)(uint16_t)sx) | ((uint32_t)sy << 16);
                    continue;
                }
            }
        }
        if (__builtin_expect(zz >= 0x8000u, 0)) {
            if (z12 < -0x8000 || z12 > 0x7FFF) fl |= F_IR3;
            if (z12 < 0) { fl |= F_SZ3; zz = 0; } else if (z12 > 0xFFFF) { fl |= F_SZ3; zz = 0xFFFF; }
        }
        D(count == 3 ? 17 + k : 19) = zz;
        e = tab[zz];
        if (__builtin_expect((e & 0xFFFC0000u) != g, 0)) e = div_fill(t, h, (uint16_t)zz);
        int32_t ir1 = a0, ir2 = a1;
        if (__builtin_expect((uint32_t)(a0 + 0x8000) >= 0x10000u, 0)) { fl |= F_IR1; ir1 = a0 < 0 ? -0x8000 : 0x7FFF; }
        if (__builtin_expect((uint32_t)(a1 + 0x8000) >= 0x10000u, 0)) { fl |= F_IR2; ir2 = a1 < 0 ? -0x8000 : 0x7FFF; }
        const int32_t q = (int32_t)(e & 0x1FFFFu);
        int32_t sx, sy;
        if (__builtin_expect(q < 0x8000 && ofs_small, 1)) {
            /* |q * IR| < 2^30 and |OF| < 2^30: the sum fits in 32 bits */
            sx = (q * ir1 + (int32_t)C(24)) >> 16;
            sy = (q * ir2 + (int32_t)C(25)) >> 16;
        } else {
            sx = (int32_t)(((int64_t)q * ir1 + (int32_t)C(24)) >> 16);
            sy = (int32_t)(((int64_t)q * ir2 + (int32_t)C(25)) >> 16);
        }
        if (__builtin_expect((uint32_t)(sx + 0x400) >= 0x800u, 0)) { fl |= F_SX2; sx = sx < 0 ? -0x400 : 0x3FF; }
        if (__builtin_expect((uint32_t)(sy + 0x400) >= 0x800u, 0)) { fl |= F_SY2; sy = sy < 0 ? -0x400 : 0x3FF; }
        D(count == 3 ? 12 + k : 14) = ((uint32_t)(uint16_t)sx) | ((uint32_t)sy << 16);
        fl |= (e & 0x20000u);               /* F_DIV is bit 17 too */
    }
    /* last vertex: MAC and IR */
    D(25) = (uint32_t)a0; D(26) = (uint32_t)a1; D(27) = (uint32_t)z12;
    D(9) = (uint32_t)(a0 < -0x8000 ? -0x8000 : a0 > 0x7FFF ? 0x7FFF : a0);
    D(10) = (uint32_t)(a1 < -0x8000 ? -0x8000 : a1 > 0x7FFF ? 0x7FFF : a1);
    D(11) = (uint32_t)(z12 < -0x8000 ? -0x8000 : z12 > 0x7FFF ? 0x7FFF : z12);
    const int64_t dq = (int64_t)(int16_t)C(27) * (int32_t)(e & 0x1FFFFu) + (int32_t)C(28);
    if (dq > 0x7FFFFFFFLL) fl |= F_MAC0P; else if (dq < -0x80000000LL) fl |= F_MAC0N;
    D(24) = (uint32_t)(int32_t)dq;
    int64_t i0 = dq >> 12;
    if (i0 < 0) { fl |= F_IR0; i0 = 0; } else if (i0 > 0x1000) { fl |= F_IR0; i0 = 0x1000; }
    D(8) = (uint32_t)(int32_t)i0;
    if (fl & 0x7F87E000u) fl |= 0x80000000u;
    C(31) = fl;
    return 1;
}
void dc_gte_rtpt(CPUState* cpu) { if (!rtp_sf(cpu, 3)) gte_execute_at(cpu, 0x0280030u, 0); }
void dc_gte_rtps(CPUState* cpu) { if (!rtp_sf(cpu, 1)) gte_execute_at(cpu, 0x0180001u, 0); }
/* MVMVA with sf=1, a real matrix (mx 0-2) and translation TR, BK or none:
   |V| < 2^14 and |T| < 2^30 keep it in 32 bits as in rtp_sf. */
void dc_gte_mvmva(CPUState* cpu, uint32_t cmd)
{
    const int mx = (cmd >> 17) & 3, vx = (cmd >> 15) & 3, cv = (cmd >> 13) & 3;
    if (mx == 3 || cv == 2 || !(cmd & (1u << 19))) { gte_execute_at(cpu, cmd, 0); return; }
    int32_t v0, v1, v2;
    if (vx < 3) { const uint32_t xy = D(2 * vx); v0 = (int16_t)xy; v1 = (int32_t)xy >> 16; v2 = (int16_t)D(2 * vx + 1); }
    else { v0 = (int16_t)D(9); v1 = (int16_t)D(10); v2 = (int16_t)D(11); }
    int32_t t0 = 0, t1 = 0, t2 = 0;
    if (cv != 3) { const int b = cv ? 13 : 5; t0 = (int32_t)C(b); t1 = (int32_t)C(b + 1); t2 = (int32_t)C(b + 2); }
    if ((uint32_t)(v0 + 0x4000) >= 0x8000u || (uint32_t)(v1 + 0x4000) >= 0x8000u || (uint32_t)(v2 + 0x4000) >= 0x8000u ||
        ((uint32_t)t0 + 0x40000000u) >= 0x80000000u || ((uint32_t)t1 + 0x40000000u) >= 0x80000000u ||
        ((uint32_t)t2 + 0x40000000u) >= 0x80000000u) { gte_execute_at(cpu, cmd, 0); return; }
    const uint32_t* m = &C(8 * mx);
    const uint32_t c0 = m[0], c1 = m[1], c2 = m[2], c3 = m[3], c4 = m[4];
    const int32_t a0 = t0 + (((int16_t)c0 * v0 + ((int32_t)c0 >> 16) * v1 + (int16_t)c1 * v2) >> 12);
    const int32_t a1 = t1 + ((((int32_t)c1 >> 16) * v0 + (int16_t)c2 * v1 + ((int32_t)c2 >> 16) * v2) >> 12);
    const int32_t a2 = t2 + (((int16_t)c3 * v0 + ((int32_t)c3 >> 16) * v1 + (int16_t)c4 * v2) >> 12);
    D(25) = (uint32_t)a0; D(26) = (uint32_t)a1; D(27) = (uint32_t)a2;
    const int32_t lo = (cmd & (1u << 10)) ? 0 : -0x8000;
    uint32_t fl = 0;
    D(9) = (uint32_t)(a0 < lo ? (fl |= F_IR1, lo) : a0 > 0x7FFF ? (fl |= F_IR1, 0x7FFF) : a0);
    D(10) = (uint32_t)(a1 < lo ? (fl |= F_IR2, lo) : a1 > 0x7FFF ? (fl |= F_IR2, 0x7FFF) : a1);
    D(11) = (uint32_t)(a2 < lo ? (fl |= F_IR3, lo) : a2 > 0x7FFF ? (fl |= F_IR3, 0x7FFF) : a2);
    if (fl & 0x7F87E000u) fl |= 0x80000000u;
    C(31) = fl;
}
void dc_gte_nclip(CPUState* cpu)
{
    const int32_t x0 = (int16_t)D(12), y0 = (int32_t)D(12) >> 16, x1 = (int16_t)D(13), y1 = (int32_t)D(13) >> 16;
    const int32_t x2 = (int16_t)D(14), y2 = (int32_t)D(14) >> 16;
    /* |coordinate| <= 0x400 after the projection clamp keeps it in 32 bits */
    if (((uint32_t)(x0 + 0x400) | (uint32_t)(y0 + 0x400) | (uint32_t)(x1 + 0x400) | (uint32_t)(y1 + 0x400) |
         (uint32_t)(x2 + 0x400) | (uint32_t)(y2 + 0x400)) >= 0x800u) { gte_execute_at(cpu, 0x1400006u, 0); return; }
    D(24) = (uint32_t)(x0 * (y1 - y2) + x1 * (y2 - y0) + x2 * (y0 - y1));
    C(31) = 0;
}

/* ---- command entry ---- */
void gte_execute_at(CPUState* cpu, uint32_t cmd, uint32_t pc)
{
    (void)pc;
    g_dc_stats.gte_ops++;
#ifdef DC_LOG
    { extern unsigned g_dc_gte_cmd[64]; g_dc_gte_cmd[cmd & 0x3F]++; }
#endif
    Op o = { 0, (cmd & (1u << 19)) ? 12 : 0, (cmd & (1u << 10)) ? 1 : 0 };
    Op* op = &o;
    switch (cmd & 0x3F) {
    case 0x01: if (!rtp_fast(cpu, op, 1)) rtp(cpu, op, 0, 1); break;                                   /* RTPS */
    case 0x30: if (!rtp_fast(cpu, op, 3)) rtp(cpu, op, 0, 3); break;                                   /* RTPT */
    case 0x06: {                                                            /* NCLIP */
        int64_t x0 = lo16(D(12)), y0 = hi16(D(12)), x1 = lo16(D(13)), y1 = hi16(D(13));
        int64_t x2 = lo16(D(14)), y2 = hi16(D(14));
        set_mac0(cpu, op, x0 * y1 + x1 * y2 + x2 * y0 - x0 * y2 - x1 * y0 - x2 * y1);
        break;
    }
    case 0x0C: {                                                            /* OP */
        int32_t d1 = (int16_t)C(0), d2 = (int16_t)C(2), d3 = (int16_t)C(4);
        set_mac(cpu, op, 1, (int64_t)ir(cpu, 3) * d2 - (int64_t)ir(cpu, 2) * d3);
        set_mac(cpu, op, 2, (int64_t)ir(cpu, 1) * d3 - (int64_t)ir(cpu, 3) * d1);
        set_mac(cpu, op, 3, (int64_t)ir(cpu, 2) * d1 - (int64_t)ir(cpu, 1) * d2);
        macs_to_ir(cpu, op);
        break;
    }
    case 0x10: {                                                            /* DPCS */
        int32_t c[3]; rgb_ir(cpu, c);
        int64_t b[3] = { (int64_t)c[0] << 12, (int64_t)c[1] << 12, (int64_t)c[2] << 12 };
        depth_cue(cpu, op, b); push_rgb(cpu, op);
        break;
    }
    case 0x2A:                                                              /* DPCT */
        for (int k = 0; k < 3; k++) {
            uint32_t c0 = D(20);
            int64_t b[3] = { (int64_t)(c0 & 0xFF) << 16, (int64_t)((c0 >> 8) & 0xFF) << 16,
                             (int64_t)((c0 >> 16) & 0xFF) << 16 };
            depth_cue(cpu, op, b); push_rgb(cpu, op);
        }
        break;
    case 0x11: {                                                            /* INTPL */
        int64_t b[3] = { (int64_t)ir(cpu, 1) << 12, (int64_t)ir(cpu, 2) << 12, (int64_t)ir(cpu, 3) << 12 };
        depth_cue(cpu, op, b); push_rgb(cpu, op);
        break;
    }
    case 0x29: {                                                            /* DCPL */
        int32_t c[3]; rgb_ir(cpu, c);
        int64_t b[3];
        for (int i = 0; i < 3; i++) b[i] = (int64_t)c[i] * ir(cpu, i + 1);
        depth_cue(cpu, op, b); push_rgb(cpu, op);
        break;
    }
    case 0x12: {                                                            /* MVMVA */
        int mx = (cmd >> 17) & 3, vx = (cmd >> 15) & 3, tx = (cmd >> 13) & 3;
        int16_t m[3][3];
        if (mx == 0) mat(cpu, 0, m);
        else if (mx == 1) mat(cpu, 8, m);
        else if (mx == 2) mat(cpu, 16, m);
        else {  /* mx = 3: garbage matrix (hardware bug) */
            int16_t r = (int16_t)((D(6) & 0xFF) << 4), t13 = lo16(C(1)), t22 = lo16(C(2));
            m[0][0] = (int16_t)-r; m[0][1] = r; m[0][2] = (int16_t)ir(cpu, 0);
            m[1][0] = m[1][1] = m[1][2] = t13;
            m[2][0] = m[2][1] = m[2][2] = t22;
        }
        int32_t v[3];
        if (vx < 3) { int16_t v16[3]; vec(cpu, vx, v16); v[0] = v16[0]; v[1] = v16[1]; v[2] = v16[2]; }
        else { v[0] = ir(cpu, 1); v[1] = ir(cpu, 2); v[2] = ir(cpu, 3); }
        int64_t t[3] = { 0, 0, 0 };
        if (tx == 0) { t[0] = (int32_t)C(5); t[1] = (int32_t)C(6); t[2] = (int32_t)C(7); }
        else if (tx == 1) { t[0] = (int32_t)C(13); t[1] = (int32_t)C(14); t[2] = (int32_t)C(15); }
        else if (tx == 2) {
            /* far colour translation: only the last product is kept (hardware bug) */
            int64_t fc[3] = { (int32_t)C(21), (int32_t)C(22), (int32_t)C(23) };
            for (int i = 0; i < 3; i++) {
                int64_t a = mac_chk(op, i + 1, fc[i] * 0x1000 + (int64_t)m[i][0] * v[0]);
                sat_ir(op, i + 1, (int32_t)(a >> op->sf), 0);
                a = mac_chk(op, i + 1, (int64_t)m[i][1] * v[1]);
                a = mac_chk(op, i + 1, a + (int64_t)m[i][2] * v[2]);
                D(25 + i) = (uint32_t)(int32_t)(a >> op->sf);
            }
            macs_to_ir(cpu, op);
            break;
        }
        mul_mv(cpu, op, m, v, t);
        break;
    }
    case 0x13: nc(cpu, op, 0, 2); break;                                    /* NCDS */
    case 0x16: nc(cpu, op, 0, 2); nc(cpu, op, 1, 2); nc(cpu, op, 2, 2); break; /* NCDT */
    case 0x1B: nc(cpu, op, 0, 1); break;                                    /* NCCS */
    case 0x3F: nc(cpu, op, 0, 1); nc(cpu, op, 1, 1); nc(cpu, op, 2, 1); break; /* NCCT */
    case 0x1E: nc(cpu, op, 0, 0); break;                                    /* NCS */
    case 0x20: nc(cpu, op, 0, 0); nc(cpu, op, 1, 0); nc(cpu, op, 2, 0); break; /* NCT */
    case 0x14: color(cpu, op); finish_color(cpu, op, 2); break;             /* CDP */
    case 0x1C: color(cpu, op); finish_color(cpu, op, 1); break;             /* CC */
    case 0x28:                                                              /* SQR */
        for (int i = 1; i <= 3; i++) set_mac(cpu, op, i, (int64_t)ir(cpu, i) * ir(cpu, i));
        macs_to_ir(cpu, op);
        break;
    case 0x2D: {                                                            /* AVSZ3 */
        int64_t s = (int64_t)(int16_t)C(29) * ((D(17) & 0xFFFF) + (D(18) & 0xFFFF) + (D(19) & 0xFFFF));
        set_mac0(cpu, op, s); D(7) = sat_z(op, s >> 12);
        break;
    }
    case 0x2E: {                                                            /* AVSZ4 */
        int64_t s = (int64_t)(int16_t)C(30) *
                    ((D(16) & 0xFFFF) + (D(17) & 0xFFFF) + (D(18) & 0xFFFF) + (D(19) & 0xFFFF));
        set_mac0(cpu, op, s); D(7) = sat_z(op, s >> 12);
        break;
    }
    case 0x3D:                                                              /* GPF */
        for (int i = 1; i <= 3; i++) set_mac(cpu, op, i, (int64_t)ir(cpu, 0) * ir(cpu, i));
        macs_to_ir(cpu, op); push_rgb(cpu, op);
        break;
    case 0x3E:                                                              /* GPL */
        for (int i = 1; i <= 3; i++)
            set_mac(cpu, op, i, ((int64_t)(int32_t)D(24 + i) << op->sf) + (int64_t)ir(cpu, 0) * ir(cpu, i));
        macs_to_ir(cpu, op); push_rgb(cpu, op);
        break;
    default:
        break;
    }
    if (o.flag & 0x7F87E000u) o.flag |= 0x80000000u;
    C(31) = o.flag;
}

/* ---- special register accessors ---- */
static uint32_t orgb(CPUState* cpu)
{
    uint32_t c[3];
    for (int i = 0; i < 3; i++) {
        int32_t v = ir(cpu, i + 1) >> 7;
        c[i] = v < 0 ? 0 : v > 0x1F ? 0x1F : (uint32_t)v;
    }
    return c[0] | (c[1] << 5) | (c[2] << 10);
}

uint32_t gte_read_data(CPUState* cpu, uint8_t r)
{
    r &= 31;
    switch (r) {
    case 1: case 3: case 5: case 8: case 9: case 10: case 11: return (uint32_t)(int32_t)(int16_t)D(r);
    case 7: case 16: case 17: case 18: case 19: return D(r) & 0xFFFFu;
    case 15: return D(14);
    case 28: case 29: return orgb(cpu);
    default: return D(r);
    }
}

uint32_t gte_read_ctrl(CPUState* cpu, uint8_t r)
{
    r &= 31;
    switch (r) {
    case 4: case 12: case 20: case 26: case 27: case 29: case 30: return (uint32_t)(int32_t)(int16_t)C(r);
    default: return C(r);
    }
}

void gte_write_data(CPUState* cpu, uint8_t r, uint32_t v)
{
    r &= 31;
    switch (r) {
    case 15: D(12) = D(13); D(13) = D(14); D(14) = v; D(15) = v; break;
    case 28:
        D(28) = v & 0x7FFF;
        D(9) = (v & 0x1F) << 7; D(10) = ((v >> 5) & 0x1F) << 7; D(11) = ((v >> 10) & 0x1F) << 7;
        break;
    case 29: break;
    case 30: {
        D(30) = v;
        uint32_t x = (v & 0x80000000u) ? ~v : v;
        uint32_t n = 0;
        while (n < 32 && !(x & 0x80000000u)) { x <<= 1; n++; }
        D(31) = n;
        break;
    }
    case 31: break;
    default: D(r) = v; break;
    }
}

void gte_write_ctrl(CPUState* cpu, uint8_t r, uint32_t v)
{
    r &= 31;
    if (r == 31) {
        v &= 0x7FFFF000u;
        if (v & 0x7F87E000u) v |= 0x80000000u;
    }
    C(r) = v;
}
