/* dc_cheats.c - a "Trucos" entry under Nuevo / Continuar / Audio on the
 * title screen of Xenogears, with a small menu of starting cheats.
 *
 * The entry is drawn as a fourth row of the game's own title selector: the
 * game's sphere and hand sprites are reused, the label is drawn with the
 * game's small font (read from RAM while the title runs). The selector
 * itself stays the game's; this module only watches its cursor and filters
 * the pad while the extra row or the menu has it.
 *
 * Addresses (SLUS-006.64 and the Spanish translation built on it):
 *   0x800625A0  menu context G; G+0x336 title cursor (2 Nuevo, 1 Continuar,
 *               0 Audio: Down decrements), G+0x337 the
 *               cursor last drawn, G+0x2D8 idle counter (attract after 600)
 *   0x801C58EC  RunLoadSaveTitleSelectionLoop, in the menu overlay
 *   0x8004F34C  field map to load (0x1EA: the title; 0: the debug room)
 *   0x8006D8DC  character records, 0xA4 bytes each, 11 of them
 *   0x8006ECF4  technique records, 0x20 bytes each
 *   0x8006EF58  gold
 *   0x8005934C / 0x8005935C / 0x80059364  small font: two-byte lead, glyph
 *               data (11 rows of 16 bits each), first code
 */
#include <stdint.h>
#include <string.h>
#include "dc_runtime.h"
#include "dc_gpu.h"

void dc_gpu_pvr_ovl_upload(const uint16_t* argb4444, int w, int h);
void dc_gpu_pvr_ovl_quad(int textured, float x0, float y0, float x1, float y1,
                         float u0, float v0, float u1, float v1, uint32_t argb);
void dc_gpu_pvr_origin(int* ox, int* oy);

/* PS1 pad bits, active high */
#define B_UP     0x0010
#define B_RIGHT  0x0020
#define B_DOWN   0x0040
#define B_LEFT   0x0080
#define B_CIRCLE 0x2000
#define B_CROSS  0x4000
#define B_TRI    0x1000
#define B_OK     (B_CIRCLE | B_CROSS)   /* the title confirms with either */

enum { OPT_LEVEL, OPT_GOLD, OPT_TECH, OPT_DEBUG, OPT_BACK, NOPT };
static int s_opt[NOPT];

static uint32_t rd32(uint32_t a) { uint32_t v; memcpy(&v, dc_ram_ptr(a), 4); return v; }
static uint16_t rd16(uint32_t a) { uint16_t v; memcpy(&v, dc_ram_ptr(a), 2); return v; }
static uint8_t  rd8(uint32_t a) { return *dc_ram_ptr(a); }
static void wr32(uint32_t a, uint32_t v) { memcpy(dc_ram_ptr(a), &v, 4); }
static void wr16(uint32_t a, uint16_t v) { memcpy(dc_ram_ptr(a), &v, 2); }
static void wr8(uint32_t a, uint8_t v) { *dc_ram_ptr(a) = v; }
static int ram_ptr_ok(uint32_t a) { return (a & 0xFFE00000u) == 0x80000000u && (a & 0x1FFFFFu) >= 0x10000u; }

/* ---- the title selector ------------------------------------------------ */
static uint32_t s_vbl;              /* VBlanks */
static uint32_t s_title_vbl;        /* last VBlank a title frame was seen */
static int s_title;                 /* the selector is on screen (last frames) */
static int s_row4;                  /* the extra row has the cursor */
static int s_menu, s_sel;           /* the cheats menu is open, its cursor */
static uint16_t s_prev;             /* buttons at the last VBlank */
static uint16_t s_held_mask;        /* buttons kept from the game until released */
static int s_inject;                /* VBlanks of a synthetic Circle press left */
static int s_debug;                 /* "Sala debug" chosen: the next map is the debug room */
static uint32_t s_debug_out;        /* VBlanks since the title was left */

static int overlay_is_title(void)
{
    /* first words of RunLoadSaveTitleSelectionLoop */
    return rd32(0x801C58ECu) == 0x27BDFFD0u && rd32(0x801C58F0u) == 0xAFB00020u;
}
static uint32_t menu_ctx(void)
{
    uint32_t g = rd32(0x800625A0u);
    return ram_ptr_ok(g) ? g : 0;
}

/* ---- text with the game's small font ----------------------------------- */
#define TW 256
#define TH 128
static uint16_t s_tex[TW * TH] __attribute__((aligned(32)));
static int s_tex_ok, s_tex_dirty;
typedef struct { int x, y, w; } Str;
enum { S_TRUCOS, S_LEVEL, S_GOLD, S_TECH, S_DEBUG, S_BACK, S_SI, S_NO, S_HEAD, NSTR };
static Str s_str[NSTR];
static const char* const s_text[NSTR] = {
    "Trucos", "Nivel 99", "Dinero m\xE1ximo", "Todas las t\xE9" "cnicas",
    "Ir a la sala debug", "Volver", "S\xED", "No", "Trucos para la partida nueva",
};
/* glyph order of the font (Latin-1 for the accented letters) */
static const char s_order[] =
    " +,-./0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ[]=abcdefghijklmnopqrstuvwxyz!\"#%&'():?"
    "\xE0\xE1\xE2\xC1;\xE8\xE9\xC8\xC9\xEC\xED\xEE\xCD\xF2\xF3\xF6\xD3\xF5\xBF\xF9\xFA\xFC\xDA\xE7\xF1";

static const uint8_t* glyph(uint32_t font, unsigned char ch)
{
    const char* p = memchr(s_order, ch, sizeof s_order - 1);
    if (!p) return 0;
    return dc_ram_ptr(font + (uint32_t)(p - s_order) * 22u);
}
static int draw_text(uint32_t font, int x, int y, const char* s)
{
    const int x0 = x;
    for (; *s; s++) {
        const unsigned char ch = (unsigned char)*s;
        if (ch == ' ') { x += 4; continue; }
        const uint8_t* g = glyph(font, ch);
        if (!g) { x += 4; continue; }
        int lo = 16, hi = -1;
        for (int r = 0; r < 11; r++) {
            const unsigned v = (unsigned)g[r * 2] | (unsigned)g[r * 2 + 1] << 8;
            for (int b = 0; b < 16; b++) if (v >> (15 - b) & 1) { if (b < lo) lo = b; if (b > hi) hi = b; }
        }
        if (hi < 0) { x += 4; continue; }
        for (int r = 0; r < 11; r++) {
            const unsigned v = (unsigned)g[r * 2] | (unsigned)g[r * 2 + 1] << 8;
            for (int b = lo; b <= hi; b++) {
                if (!(v >> (15 - b) & 1)) continue;
                const int px = x + b - lo, py = y + r;
                if (px + 1 >= TW || py + 1 >= TH) continue;
                /* a dark drop shadow, as the game's text has */
                uint16_t* sh = &s_tex[(py + 1) * TW + px + 1];
                if (!(*sh & 0x0FFF)) *sh = 0xF111;
                s_tex[py * TW + px] = 0xFFFF;
            }
        }
        x += hi - lo + 2;
    }
    return x - x0 + 1;
}
static int build_text(void)
{
    const uint32_t font = rd32(0x8005935Cu);
    if (!ram_ptr_ok(font) || rd32(0x80059364u) != 0x10u) return 0;
    /* sanity: 'A' has pixels, ' ' has none */
    const uint8_t* a = glyph(font, 'A');
    unsigned any = 0;
    for (int i = 0; i < 22; i++) any |= a[i];
    if (!any) return 0;
    memset(s_tex, 0, sizeof s_tex);
    for (int i = 0; i < NSTR; i++) {
        s_str[i].x = 2 + (i / 9) * 128; s_str[i].y = 1 + (i % 9) * 13;
        s_str[i].w = draw_text(font, s_str[i].x, s_str[i].y, s_text[i]);
    }
    for (int j = 0; j < 4; j++) for (int i = 0; i < 4; i++) s_tex[(TH - 4 + j) * TW + TW - 4 + i] = 0xFFFF;  /* solid */
    return 1;
}

/* ---- the game's title sprites ------------------------------------------ */
/* tp 448,0: words (4-bit, CLUT 272,509), spheres (8-bit, CLUT 0,495 lit /
   0,496 dim, uv 40,132 lit / 24,132 dim) and the hand (CLUT 288,511) */
static int box_of(const DcPrim* p, int* x, int* y, int* w, int* h, int* u, int* v)
{
    if (p->n != 4 || !p->tex || p->tp_x != 448 || p->tp_y != 0) return 0;
    int x0 = p->v[0].x, y0 = p->v[0].y, x1 = x0, y1 = y0, u0 = p->v[0].u, v0 = p->v[0].v;
    for (int k = 1; k < 4; k++) {
        if (p->v[k].x < x0) x0 = p->v[k].x; if (p->v[k].x > x1) x1 = p->v[k].x;
        if (p->v[k].y < y0) y0 = p->v[k].y; if (p->v[k].y > y1) y1 = p->v[k].y;
        if (p->v[k].u < u0) u0 = p->v[k].u; if (p->v[k].v < v0) v0 = p->v[k].v;
    }
    *x = x0; *y = y0; *w = x1 - x0; *h = y1 - y0; *u = u0; *v = v0;
    return 1;
}
enum { K_NONE, K_WORD_NUEVO, K_WORD_CONT, K_WORD_AUDIO, K_SPHERE, K_HAND };
static int kind_of(const DcPrim* p, int* x, int* y)
{
    int w, h, u, v;
    if (!box_of(p, x, y, &w, &h, &u, &v)) return K_NONE;
    if (p->depth == 0 && p->clut_x == 272 && p->clut_y == 509 && h == 9) {
        if (u == 0 && v == 166 && w == 28) return K_WORD_NUEVO;
        if (u == 28 && v == 166 && w == 43) return K_WORD_CONT;
        if (u == 96 && v == 193 && w == 24) return K_WORD_AUDIO;
    }
    if (p->depth == 1 && p->clut_x == 0 && (p->clut_y == 495 || p->clut_y == 496) && v == 132 && (u == 24 || u == 40) && w == 16 && h == 16)
        return K_SPHERE;
    if (p->depth == 0 && p->clut_x == 288 && p->clut_y == 511 && u == 192 && v == 16 && w == 32 && h == 32) return K_HAND;
    return K_NONE;
}

#define ROW 20          /* rows of the selector are ~19.5 lines apart */
#define LIFT 10         /* the selector moves up to leave room for a fourth row */
static int s_audio_x, s_audio_y, s_audio_seen;
static int s_in_emit;

static void move(DcPrim* p, int dx, int dy)
{
    for (int k = 0; k < p->n; k++) { p->v[k].x += dx; p->v[k].y += dy; }
}
static void set_lit(DcPrim* p, int lit)
{
    const int du = (lit ? 40 : 24) - (p->v[0].u < p->v[1].u ? p->v[0].u : p->v[1].u);
    for (int k = 0; k < p->n; k++) p->v[k].u += du;
    p->clut_y = lit ? 495 : 496;
}

/* Called by the PowerVR layer for each primitive; may change it (into *q)
 * and draw extra ones. Returns 1 when q replaces p. */
int dc_cheats_prim(const DcPrim* p, DcPrim* q)
{
    if (s_in_emit) return 0;
    int x, y;
    const int k = kind_of(p, &x, &y);
    if (k == K_NONE) return 0;
    int ox, oy; dc_gpu_pvr_origin(&ox, &oy);
    if (k == K_WORD_AUDIO && !p->semi) { s_audio_x = x - ox; s_audio_y = y - oy; s_audio_seen = 1; s_title_vbl = s_vbl; }
    if (!s_title || p->semi) return 0;
    *q = *p;
    if (k == K_SPHERE) {
        /* the Audio row's sphere: also the fourth row's */
        const int audio_row = s_audio_seen ? (y - oy >= s_audio_y - 8 && y - oy <= s_audio_y) : 0;
        if (audio_row) {
            if (s_row4) set_lit(q, 0);
            DcPrim e = *p;
            move(&e, 1, ROW - LIFT);
            set_lit(&e, s_row4);
            s_in_emit = 1; dc_gpu_hw_prim(&e); s_in_emit = 0;
        }
    }
    if (k == K_HAND && s_row4) move(q, 1, ROW);
    move(q, 0, -LIFT);
    return 1;
}

/* Drawn by the PowerVR layer last in each frame. */
void dc_cheats_draw(void)
{
    if (!s_title || !s_audio_seen) return;
    if (!s_tex_ok || s_tex_dirty) {
        if (!build_text()) return;
        dc_gpu_pvr_ovl_upload(s_tex, TW, TH);
        s_tex_ok = 1; s_tex_dirty = 0;
    }
    const float iu = 1.0f / TW, iv = 1.0f / TH;
    /* the fourth row's label, where the game would put it */
    {
        const Str* s = &s_str[S_TRUCOS];
        int ox, oy; dc_gpu_pvr_origin(&ox, &oy);
        const float x = (float)(ox + s_audio_x + 1), y = (float)(oy + s_audio_y + ROW - LIFT - 1);
        const uint32_t c = s_row4 ? 0xFFFFFFFFu : 0xFFD8D8D8u;
        dc_gpu_pvr_ovl_quad(1, x, y, x + (float)s->w, y + 12.0f,
                            (float)s->x * iu, (float)s->y * iv, (float)(s->x + s->w) * iu, (float)(s->y + 12) * iv, c);
    }
    if (!s_menu) return;
    /* the menu: a dark panel over the middle of the screen */
    int ox, oy; dc_gpu_pvr_origin(&ox, &oy);
    const float bx = (float)ox + 110.0f, by = (float)oy + 52.0f, bw = 196.0f, bh = 112.0f;
    const float su = (float)(TW - 2) * iu, sv = (float)(TH - 2) * iv;
    dc_gpu_pvr_ovl_quad(1, bx - 1, by - 1, bx + bw + 1, by + bh + 1, su, sv, su, sv, 0xC0A0A8D0u);   /* edge */
    dc_gpu_pvr_ovl_quad(1, bx, by, bx + bw, by + bh, su, sv, su, sv, 0xD0101838u);
    struct { int str; int opt; } rows[NOPT] = {
        {S_LEVEL, OPT_LEVEL}, {S_GOLD, OPT_GOLD}, {S_TECH, OPT_TECH}, {S_DEBUG, -1}, {S_BACK, -1}};
    const Str* hd = &s_str[S_HEAD];
    dc_gpu_pvr_ovl_quad(1, bx + 8, by + 6, bx + 8 + (float)hd->w, by + 18,
                        (float)hd->x * iu, (float)hd->y * iv, (float)(hd->x + hd->w) * iu, (float)(hd->y + 12) * iv, 0xFFF0E0A0u);
    for (int i = 0; i < NOPT; i++) {
        const float ry = by + 26.0f + (float)i * 16.0f;
        const Str* s = &s_str[rows[i].str];
        const uint32_t c = i == s_sel ? 0xFFFFFFFFu : 0xFFA0A0A0u;
        if (i == s_sel)
            dc_gpu_pvr_ovl_quad(1, bx + 4, ry - 2, bx + bw - 4, ry + 13, su, sv, su, sv, 0x60A0B0FFu);
        dc_gpu_pvr_ovl_quad(1, bx + 14, ry, bx + 14 + (float)s->w, ry + 12,
                            (float)s->x * iu, (float)s->y * iv, (float)(s->x + s->w) * iu, (float)(s->y + 12) * iv, c);
        if (rows[i].opt >= 0) {
            const Str* v = &s_str[s_opt[rows[i].opt] ? S_SI : S_NO];
            const uint32_t vc = s_opt[rows[i].opt] ? 0xFF80FF80u : 0xFFFF9090u;
            dc_gpu_pvr_ovl_quad(1, bx + bw - 30, ry, bx + bw - 30 + (float)v->w, ry + 12,
                                (float)v->x * iu, (float)v->y * iv, (float)(v->x + v->w) * iu, (float)(v->y + 12) * iv, vc);
        }
    }
}

/* ---- cheats in the game's data ------------------------------------------ */
static void apply(void)
{
    if (s_opt[OPT_LEVEL])
        for (int i = 0; i < 11; i++) {
            const uint32_t b = 0x8006D8DCu + (uint32_t)i * 0xA4u;
            if (rd8(b + 0x26) == 99) continue;
            wr8(b + 0x26, 99);
            wr32(b + 0x08, 99999999u); wr32(b + 0x0C, 99999999u);     /* no level after 99 */
            wr16(b + 0x12, 9999); wr16(b + 0x10, 9999);               /* HP */
            wr16(b + 0x16, 999); wr16(b + 0x14, 999);                 /* EP */
            wr8(b + 0x1C, 255); wr8(b + 0x1D, 255);                   /* attack, defense */
            wr8(b + 0x1F, 255); wr8(b + 0x20, 255);                   /* ether, ether defense */
        }
    if (s_opt[OPT_GOLD] && rd32(0x8006EF58u) < 9999999u) wr32(0x8006EF58u, 9999999u);
    if (s_opt[OPT_TECH])
        for (int i = 0; i < 11; i++) {
            const uint32_t b = 0x8006ECF4u + (uint32_t)i * 0x20u;
            if (rd16(b) != 0xFFFF) wr16(b, 0xFFFF);
            if (rd16(b + 2) != 0xFFFF) wr16(b + 2, 0xFFFF);
            if (rd8(b + 0x17) < 7) wr8(b + 0x17, 7);
        }
}

/* ---- per VBlank: state and the pad ------------------------------------- */
uint16_t dc_cheats_pad(uint16_t m)
{
    s_vbl++;
    const uint16_t press = (uint16_t)(m & ~s_prev);
    s_prev = m;
    const uint32_t g = menu_ctx();
    s_title = overlay_is_title() && g && s_vbl - s_title_vbl < 16;   /* the title may run at 15 fps */
    if (!s_title) { s_row4 = 0; s_menu = 0; s_audio_seen = 0; }

    if (s_debug) {
        /* the new game asks for its first map: make it map 0, for ten
           seconds after the title is gone */
        wr32(0x8004F34Cu, 0);
        if (!s_title && ++s_debug_out > 600) s_debug = 0;
    }
    if ((s_vbl & 31) == 0) apply();

    if (s_inject) {                     /* "Sala debug": confirm Nuevo for the player */
        s_inject--;
        return s_inject < 6 && s_inject >= 2 ? B_CROSS : 0;
    }
    if (!s_title) return m;
#ifdef DC_TEST_NUEVO
    wr8(g + 0x336, 2);                  /* emulator test runs: the title always starts a new game */
#endif
    uint16_t out = m;
    if (s_menu) {
        out = 0;
        wr32(g + 0x2D8, 0);             /* no attract while choosing */
        if (press & B_UP) s_sel = (s_sel + NOPT - 1) % NOPT;
        if (press & B_DOWN) s_sel = (s_sel + 1) % NOPT;
        if (press & (B_LEFT | B_RIGHT | B_OK)) {
            if (s_sel <= OPT_TECH) s_opt[s_sel] ^= 1;
            else if ((press & B_OK) && s_sel == OPT_DEBUG) {
                s_menu = 0; s_row4 = 0;
                wr8(g + 0x336, 2);          /* Nuevo */
                s_inject = 12;
                s_debug = 1; s_debug_out = 0;
            } else if ((press & B_OK) && s_sel == OPT_BACK) s_menu = 0;
        }
        if (press & B_TRI) s_menu = 0;
        s_held_mask = 0xFFFF;
    } else if (s_row4) {
        out = 0;
        wr32(g + 0x2D8, 0);
        if (press & B_UP) s_row4 = 0;                       /* back to Audio */
        else if (press & B_DOWN) { s_row4 = 0; wr8(g + 0x336, 2); }   /* round to Nuevo */
        else if (press & B_OK) { s_menu = 1; s_sel = 0; }
        s_held_mask = 0xFFFF;
    } else if ((press & B_DOWN) && rd8(g + 0x336) == 0) {   /* Down from Audio */
        s_row4 = 1; out = 0; s_held_mask = 0xFFFF;
    }
    /* buttons pressed while the extra row had the pad reach the game only
       once released */
    if (s_held_mask) {
        s_held_mask &= m;
        if (!s_menu && !s_row4) out &= (uint16_t)~s_held_mask;
    }
    return out;
}
