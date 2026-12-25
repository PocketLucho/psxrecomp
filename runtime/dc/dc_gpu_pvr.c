/* dc_gpu_pvr.c - PS1 polygons and sprites on the Dreamcast PowerVR.
 *
 * Polygons and rectangles drawn into the frame being built (a drawing area
 * about the size of the display) go to the PowerVR instead of the software
 * rasterizer; anything drawn elsewhere in VRAM (render to texture) still goes
 * through software so it can be used as a texture later.
 *
 * - Everything is sent to the translucent list with presorting off, so the
 *   PowerVR draws primitives in submission order like the PS1 (painter's
 *   order, no depth test).
 * - 4-bit texture pages become paletted PowerVR textures (one twiddled page
 *   per VRAM page, CLUTs in the 64 palette banks). 8-bit and 15-bit pages
 *   are converted per (page, CLUT) to ARGB1555 in 16x16-texel cells as
 *   they are needed. Colour 0 is transparent. Everything is checked against VRAM
 *   write generations, so uploads and CLUT changes are seen.
 * - Texture windows are converted as small repeating textures.
 * - Semi-transparency: average = alpha 0.5, add = ONE, subtract is
 *   approximated by dst * (1 - src), B + F/4 = alpha 0.25 added.
 * - A frame that textures from itself (the heat haze over a burning village)
 *   is rendered to a texture first, then shown with those tiles on top.
 * - Light frames (menus, text) are also drawn in software and VRAM's copy is
 *   shown, which keeps mask bits, subtraction and frame feedback exact.
 * - A frame is closed when the game moves its display start (buffer flip).
 *
 * Not done yet: lines, the 2x colour range of texture modulation, exact
 * subtractive blending.
 */
#include "dc_gpu.h"
#include "dc_runtime.h"
#include <kos.h>
#include <dc/pvr.h>
#include <string.h>
#include <stdio.h>

/* Waits on the PowerVR, timed for the speed meter (dc_host_kos.c). */
#ifdef DC_PERFHUD
unsigned g_dc_pvr_wait_us[8];   /* [0..3] on the HUD; 4-7 split B for DC_PROFILE */
#define PW_(k, call) do { uint64_t t0_ = timer_us_gettime64(); call; \
    unsigned d_ = (unsigned)(timer_us_gettime64() - t0_); g_dc_pvr_wait_us[(k) > 3 ? 2 : (k)] += d_; \
    if ((k) > 3) g_dc_pvr_wait_us[k] += d_; } while (0)
#else
#define PW_(k, call) call
#endif
#ifndef DC_PVR_NO_DR
static void dq_flush(void);
#define PW_DONE(k) do { dq_flush(); PW_(k, pvr_wait_render_done()); } while (0)
#else
#define PW_DONE(k) PW_(k, pvr_wait_render_done())
#endif
#define PW_READY(k) PW_(k, pvr_wait_ready())

/* Vertices and headers go straight to the tile accelerator through the
   store queues (KOS direct rendering, as the Silent Hill port does): the
   open list holds the store queue mapping, so nothing is gathered in RAM
   and copied again. -DDC_PVR_NO_DR gathers them in a buffer sent with one
   store-queue copy, as before. */
#ifndef DC_PVR_NO_DR
#define TA_BUF 0
static int s_ta_n;                  /* unused: kept for the gathered build */
static inline void ta_flush(void) {}
/* Deferred part of a frame. A frame that reads itself is rendered in two
   scenes (rtt_split): the first into a texture, the rest on screen. The
   second could only be opened once the PowerVR took the first, that is once
   it had finished rendering the previous frame: 12-37% of the console's time
   was spent waiting there in the flames. Instead its vertices are gathered
   in RAM (s_defer 1) and sent when the PowerVR is ready: on a later check,
   at the latest before the next frame or any wait on the PowerVR. A frame
   closed before that stays pending (s_defer 2). */
#define DQ_MAX (256 * 1024)
static uint8_t s_dq[DQ_MAX] __attribute__((aligned(32)));
static int s_dq_n, s_defer;
static void dq_flush(void);
static inline void* dq_slot(void)
{
    if (s_dq_n + 32 > DQ_MAX) { dq_flush(); return 0; }
    void* t = s_dq + s_dq_n; s_dq_n += 32; return t;
}
static inline void ta_put(const void* d, size_t n)
{
    const uint32_t* s = (const uint32_t*)d;
    for (; n >= 32 && s_defer; n -= 32, s += 8) {
        uint32_t* t = (uint32_t*)dq_slot();
        if (!t) break;                  /* sent: the rest goes straight */
        t[0] = s[0]; t[1] = s[1]; t[2] = s[2]; t[3] = s[3];
        t[4] = s[4]; t[5] = s[5]; t[6] = s[6]; t[7] = s[7];
    }
    for (; n >= 32; n -= 32, s += 8) {
        uint32_t* t = (uint32_t*)pvr_dr_target();
        t[0] = s[0]; t[1] = s[1]; t[2] = s[2]; t[3] = s[3];
        t[4] = s[4]; t[5] = s[5]; t[6] = s[6]; t[7] = s[7];
        pvr_dr_commit(t);
    }
}
#else
#define TA_BUF 2048
static uint8_t s_ta[TA_BUF] __attribute__((aligned(32)));
static int s_ta_n;
static void ta_flush(void)
{
    if (s_ta_n) { pvr_prim(s_ta, (size_t)s_ta_n); s_ta_n = 0; }
}
static inline void ta_put(const void* d, size_t n)
{
    if (s_ta_n + (int)n > TA_BUF) ta_flush();
    memcpy(s_ta + s_ta_n, d, n); s_ta_n += (int)n;
}
#endif

int g_dc_pvr_on;                    /* set once dc_gpu_pvr_init() ran */
static int s_scene;                 /* a scene and the TR list are open */
static int s_ox, s_oy;              /* VRAM origin of the frame being built */
static float s_sx = 2.0f, s_sy = 2.0f;
static uint32_t s_frame;
static int s_trace_on;
#if defined(DC_PVR_TRACE_FROM) && !defined(DC_PVR_TRACE)
#define DC_PVR_TRACE (-1)
#endif
#ifdef DC_PVR_TRACE
#ifdef DC_PVR_TRACE_FROM
static unsigned s_trace_left = 3;
static unsigned s_trace_arm, s_trace_from;
#else
static unsigned s_trace_left = 20;
#endif
#define TRACE(...) do { if (s_trace_on && s_trace_left) { char tb_[160]; snprintf(tb_, sizeof tb_, __VA_ARGS__); dbgio_write_str(tb_); } } while (0)
#else
#define TRACE(...) do {} while (0)
#endif

static uint32_t s_hdr_key = ~0u;
/* Bilinear filtering for 3D polygons (DC_PVR_NO_FILTER: off). Sprites,
   text and anything drawn texel for pixel stay sharp, as do primitives
   sampling the frame itself. */
static int s_filter;
static unsigned s_prims, s_vblanks_open;
#ifdef DC_SHLOG
static unsigned s_shl[5], s_shl_cl;
#endif
static int s_bg;
unsigned g_dc_pvr_stat[4];
unsigned g_dc_tex_stat[8];   /* DC_LOG: cells filled, clut resets, band resets, new entries, texture_for calls, stamp_of calls */
/* Frames left to draw in software: set when the game textures from a frame
   buffer (feedback effects), which the PowerVR's frames never reach. */
unsigned g_dc_pvr_frame;
#ifdef DC_SOFTLOG
unsigned g_dc_softlog[4][2], g_dc_softlog_shown[3], g_dc_softlog_why[4];   /* see dc_gpu_hw_prim */
#endif
unsigned g_dc_sw_shown;     /* frames shown from VRAM (drawn in software): SW on the speed meter */
static unsigned s_soft_frames;          /* prims drawn, prims declined, textures converted, scenes */

/* Render to texture, for frames that texture from themselves (the heat
   haze over a burning village redraws the whole frame as 280 distorted
   tiles). Such a frame is first rendered into s_rtt; at the first tile the
   scene is finished there and a new one shows s_rtt and the tiles over it. */
#define RTT_W 1024
#define RTT_H 512
/* Render targets are 640x480 with a 640-pixel stride (600 KB) instead of a
   1024x512 power-of-two texture (1 MB): headers still say 1024x512, so
   u and v keep their scale, and X32_STRIDE makes the PowerVR step rows by
   the stride. The two lent feedback targets then take 10 texture slots
   instead of 16, which kept the title logo out of feedback (it ran out of
   slots and went back to software). */
#define RTT_STRIDE 640
#define RTT_BYTES (RTT_STRIDE * 480 * 2)
/* The PowerVR writes the render target in the display's pixel format, 0555
   here (PM_RGB555), with bit 15 from FB_W_CTRL's K value, set to 1 at init:
   read as ARGB1555 that is opaque. */
#define RTT_FMT (PVR_TXRFMT_ARGB1555 | PVR_TXRFMT_NONTWIDDLED | PVR_TXRFMT_X32_STRIDE)
static pvr_ptr_t s_rtt;
static int s_rtt_want;              /* the last frames read themselves */
static int s_rtt_scene;             /* the open scene renders into s_rtt */
static int s_rtt_split;             /* s_rtt holds this frame's start */
static int s_rtt_hit;               /* this frame read itself */
static unsigned s_rtt_idle;         /* frames since one read itself */

/* VRAM copies of the frame being built. The heat haze distorts the frame,
   then scrolls it up with a copy inside the frame, and draws back a strip
   it had copied out of the frame first. VRAM never sees the PowerVR's
   picture, so these are done on the PowerVR: a copy inside the frame draws
   s_rtt's part of the source where it goes, then what was drawn since s_rtt
   was finished, moved and clipped the same way; a copy out of the frame
   leaves a note (s_alias) and prims that sample it read s_rtt instead. */
#define NREC 512
typedef struct { DcPrim p; int16_t atx, aty; uint8_t rtt; } RecPrim;
static RecPrim s_rec[NREC];
static int s_nrec;
typedef struct { int dx, dy, w, h, sx, sy; } Alias;
#define NALIAS 32
static Alias s_alias[NALIAS];
static int s_nalias;
typedef struct { float dx, dy, cx0, cy0, cx1, cy1; } Xf;   /* screen offset and clip */

/* ---- texture cache ------------------------------------------------------ */
#define NTEX 28            /* at most; as many as fit in video memory */
static int s_ntex;
/* Full pages (banded) keep a stamp per 16-row band and the CLUT's block
   stamp and contents hash, so a write elsewhere on the page or in the CLUT
   row only redoes what it touched. */
typedef struct { uint32_t key, win, stamp, used, cst, chash; uint16_t cells[16]; uint32_t bst[16]; pvr_ptr_t tex;
#ifdef DC_CONVSTAT
 uint32_t bh[16], fh;
#endif
} TexEnt;
static TexEnt s_tex[NTEX];
/* Frame in which a light frame ran out of texture slots: with two of the
   render targets on loan only a few are left, and a text screen using six
   8-bit pages/CLUTs reconverted all of them every frame (and overwrote
   textures still to be drawn). Light frames keep the slots for a while. */
static uint32_t s_starved = ~0u >> 1;
#define STARVE_HOLD 240
/* A frame that starves draws wrong (some texture is rewritten after being
   drawn from), so a scene that starves again soon after the hold gets a
   hold twice as long each time, up to a minute. */
static uint32_t s_hold = STARVE_HOLD;
#ifdef DC_SOFTLOG
static void starve_log(void);
#endif
static void starve(void)
{
    if (s_frame == s_starved) return;
#ifdef DC_SOFTLOG
    starve_log();
#endif
    s_hold = (uint32_t)(s_frame - s_starved) < s_hold + 600u ? (s_hold * 2 > 3600u ? 3600u : s_hold * 2) : STARVE_HOLD;
    s_starved = s_frame;
}
/* Light frames render to a texture and start from the last picture
   (s_fbk, see scene_open_ex); the two extra targets they need are the
   memory of the first LEND_SLOTS texture slots, lent while they last. */
#define LEND_SLOTS 10
_Static_assert(LEND_SLOTS * 256 * 256 * 2 >= 2 * RTT_BYTES, "lent slots hold two render targets");
static pvr_ptr_t s_lend;
#ifdef DC_PVR_LEND_TEST2
static int s_tex0 = LEND_SLOTS;
#else
static int s_tex0;                  /* first texture slot in use */
#endif
#ifdef DC_SOFTLOG
static void starve_log(void)
{
    { static uint32_t last; if (s_frame - last >= 60) { last = s_frame; unsigned n[4] = {0}, busy = 0, win = 0;
        for (int i = s_tex0; i < s_ntex; i++) if (s_frame - s_tex[i].used < 2) { busy++; n[s_tex[i].key >> 30]++; win += s_tex[i].win != 0; }
        char b[128]; snprintf(b, sizeof b, "[starve %u] slots %d-%d busy %u: d0 %u d1 %u d2 %u blit %u windowed %u\n", s_frame, s_tex0, s_ntex, busy, n[0], n[1], n[2], n[3], win);
        dbgio_write_str(b);
        int o = 0; for (int i = s_tex0; i < s_ntex && o < 110; i++) if (s_frame - s_tex[i].used < 2)
            o += snprintf(b + o, sizeof b - o, " %u:%ux%u", s_frame - s_tex[i].used, s_tex[i].win & 511, s_tex[i].win >> 9 & 511);
        snprintf(b + o, sizeof b - o, "\n"); dbgio_write_str(b); } }
}
#endif
static int s_fbk, s_fbk_next;
static uint16_t s_conv[256 * 256] __attribute__((aligned(32)));
static uint16_t s_clut[256];

/* Texture window of a primitive: w x h texels at (u0, v0) of the page. */
static inline int win_w(const DcPrim* p) { return p->tw_w > 0 && p->tw_w < 256 ? p->tw_w : 256; }
static inline int win_h(const DcPrim* p) { return p->tw_h > 0 && p->tw_h < 256 ? p->tw_h : 256; }

/* Texels kept by the textures being made: all (0), only the semi-transparent
   ones (1, STP set) or only the opaque ones (2), for subtractive primitives,
   where only STP texels blend. Part of every cache key. */
static int s_clmask;
static inline uint16_t to1555(uint16_t c)
{
    if (!c) return 0;
    if (s_clmask && ((c >> 15) ^ (s_clmask == 1))) return 0;
    return (uint16_t)(0x8000 | ((c & 31) << 10) | (c & (31 << 5)) | ((c >> 10) & 31));
}

static uint32_t stamp_of(int x, int w, int y, int h)
{
#ifdef DC_LOG
    g_dc_tex_stat[5]++;
#endif
    uint32_t s = 0;
    int bx0 = (x & 1023) >> 6, bx1 = ((x + w - 1) & 1023) >> 6;
    int by0 = (y & 511) >> 4, by1 = ((y + h - 1) & 511) >> 4;
    for (int by = by0;; by = (by + 1) & 31) {
        for (int bx = bx0;; bx = (bx + 1) & 15) {
            s += g_dc_vram_gen[by][bx] * (uint32_t)(1 + bx + by * 16);
            if (bx == bx1) break;
        }
        if (by == by1) break;
    }
    return s;
}

/* window size and offset (offsets are multiples of 8) */
static inline uint32_t win_key(const DcPrim* p)
{
    return (uint32_t)(win_w(p) & 511) | (uint32_t)(win_h(p) & 511) << 9 |
           (uint32_t)((p->tw_u0 >> 3) & 31) << 18 | (uint32_t)((p->tw_v0 >> 3) & 31) << 23;
}

static uint32_t clut_hash(const DcPrim* p)
{
    const uint16_t* cl = &g_dc_vram[(p->clut_y & 511) << 10];
    int n = p->depth == 0 ? 16 : 256;
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) h = (h ^ cl[(p->clut_x + (uint32_t)i) & 1023]) * 16777619u;
    return h;
}

/* Convert rows y0..y1-1 of a full page (window-less), or the whole texture
   for texture windows and VRAM blits. */
#ifdef DC_CONVSTAT
typedef struct { uint32_t k; uint32_t n, calls; } CvSt; static CvSt s_cv[32];
static unsigned s_cvh[4];
static uint32_t area_hash(int x, int w, int y, int h)
{
    uint32_t hh = 2166136261u;
    for (int v = 0; v < h; v++) { const uint16_t* r = &g_dc_vram[((y + v) & 511) << 10];
        for (int u = 0; u < w; u++) hh = (hh ^ r[(x + u) & 1023]) * 16777619u; }
    return hh;
}
unsigned g_tile_st[8]; uint32_t g_tile_seen[2][512]; unsigned g_tile_n[2], g_tile_fr;
void dc_convstat_dump(void)
{
    char b[96];
    { extern int dc_pvr_pagestat(int*, int*, int*); int np, live, sm; int nt = dc_pvr_pagestat(&np, &live, &sm);
      snprintf(b, sizeof b, "[pages] slots %d pages %d live2 %d small %d\n", nt, np, live, sm); dbgio_write_str(b); }
    snprintf(b, sizeof b, "[tile] hit %u stamp %u new %u full %u maxkeys64 %u maxkeys128 %u waits %u inframe %u\n", g_tile_st[0], g_tile_st[1], g_tile_st[2], g_tile_st[3], g_tile_st[4], g_tile_st[5], g_tile_st[6], g_tile_st[7]); dbgio_write_str(b); memset(g_tile_st, 0, sizeof g_tile_st);
    snprintf(b, sizeof b, "[cvh] band same %u diff %u  starved light %u heavy %u\n", s_cvh[0], s_cvh[1], s_cvh[2], s_cvh[3]); dbgio_write_str(b); memset(s_cvh, 0, sizeof s_cvh);
    for (int i = 0; i < 32; i++) if (s_cv[i].calls) {
        snprintf(b, sizeof b, "[cv] d%u tp=%u,%u win=%ux%u texels %u calls %u\n", s_cv[i].k >> 28, (s_cv[i].k >> 18) & 1023, (s_cv[i].k >> 9) & 511, (s_cv[i].k & 511) ? 0 : 0, 0u, s_cv[i].n, s_cv[i].calls);
        dbgio_write_str(b);
    }
    memset(s_cv, 0, sizeof s_cv);
}
#endif
static void convert(const DcPrim* p, int y0, int y1, int x0, int x1)
{
#ifdef DC_CONVSTAT
    { uint32_t k = (uint32_t)(p->depth & 15) << 28 | (p->tp_x & 1023) << 18 | (p->tp_y & 511) << 9;
      int ww = win_w(p), wh = win_h(p); uint32_t n = (ww < 256 || wh < 256 || p->depth == 3) ? (uint32_t)(p->depth == 3 ? 65536 : ww * wh) : (uint32_t)((y1 - y0) * (x1 - x0));
      int i; for (i = 0; i < 31 && s_cv[i].calls && s_cv[i].k != k; i++) ;
      s_cv[i].k = k; s_cv[i].n += n; s_cv[i].calls++; }
#endif
    if (p->depth == 3) {            /* VRAM as is, opaque (copies and uploads) */
        uint16_t* o = s_conv;
        for (int v = 0; v < 256; v++) {
            const uint16_t* row = &g_dc_vram[((p->tp_y + (uint32_t)v) & 511) << 10];
            for (int u = 0; u < 256; u++) {
                uint16_t c = row[(p->tp_x + (uint32_t)u) & 1023];
                *o++ = (uint16_t)(0x8000 | ((c & 31) << 10) | (c & (31 << 5)) | ((c >> 10) & 31));
            }
        }
        return;
    }
    const int depth = p->depth > 2 ? 2 : p->depth;
    if (depth < 2) {
        const uint16_t* cl = &g_dc_vram[(p->clut_y & 511) << 10];
        int n = depth == 0 ? 16 : 256;
        for (int i = 0; i < n; i++) s_clut[i] = to1555(cl[(p->clut_x + (uint32_t)i) & 1023]);
    }
    const int ww = win_w(p), wh = win_h(p);
    if (ww < 256 || wh < 256) {         /* texture window: just that area */
        /* one loop per depth: the test per texel was a good part of it */
        uint16_t* o = s_conv;
        const int u0 = p->tw_u0, u1 = p->tw_u0 + ww;
        const uint32_t tx = p->tp_x;
        for (int v = 0; v < wh; v++) {
            const uint16_t* row = &g_dc_vram[((p->tp_y + (uint32_t)(p->tw_v0 + v)) & 511) << 10];
            if (depth == 0)
                for (int u = u0; u < u1; u++) *o++ = s_clut[(row[(tx + (uint32_t)(u >> 2)) & 1023] >> ((u & 3) * 4)) & 15];
            else if (depth == 1)
                for (int u = u0; u < u1; u++) *o++ = s_clut[(row[(tx + (uint32_t)(u >> 1)) & 1023] >> ((u & 1) * 8)) & 255];
            else
                for (int u = u0; u < u1; u++) *o++ = to1555(row[(tx + (uint32_t)u) & 1023]);
        }
        return;
    }
    for (int v = y0; v < y1; v++) {
        const uint16_t* row = &g_dc_vram[((p->tp_y + (uint32_t)v) & 511) << 10];
        uint16_t* o = s_conv + v * 256 + x0;
        if (depth == 0) {
            for (int u = x0; u < x1; u += 4) {
                uint16_t w = row[(p->tp_x + (uint32_t)(u >> 2)) & 1023];
                o[0] = s_clut[w & 15]; o[1] = s_clut[(w >> 4) & 15];
                o[2] = s_clut[(w >> 8) & 15]; o[3] = s_clut[w >> 12];
                o += 4;
            }
        } else if (depth == 1) {
            for (int u = x0; u < x1; u += 2) {
                uint16_t w = row[(p->tp_x + (uint32_t)(u >> 1)) & 1023];
                o[0] = s_clut[w & 255]; o[1] = s_clut[w >> 8];
                o += 2;
            }
        } else {
            for (int u = x0; u < x1; u++) *o++ = to1555(row[(p->tp_x + (uint32_t)u) & 1023]);
        }
    }
}

/* Convert and upload the 16x16-texel cells of band b set in cols. */
static void fill_cells(TexEnt* e, const DcPrim* p, int b, uint32_t cols)
{
    for (int c = 0; c < 16;) {
        if (!(cols >> c & 1)) { c++; continue; }
        int c1 = c;
        while (c1 + 1 < 16 && (cols >> (c1 + 1) & 1)) c1++;
        int x0 = c * 16, x1 = (c1 + 1) * 16;
        convert(p, b * 16, b * 16 + 16, x0, x1);
#ifdef DC_LOG
        g_dc_tex_stat[0] += (unsigned)(c1 - c + 1);
#endif
        for (int y = b * 16; y < b * 16 + 16; y++) {
            uint32_t* d = (uint32_t*)e->tex + (y * 256 + x0) / 2;
            const uint32_t* sr = (const uint32_t*)s_conv + (y * 256 + x0) / 2;
            for (int j = 0; j < (x1 - x0) / 2; j += 8) {
                d[j] = sr[j]; d[j + 1] = sr[j + 1]; d[j + 2] = sr[j + 2]; d[j + 3] = sr[j + 3];
                d[j + 4] = sr[j + 4]; d[j + 5] = sr[j + 5]; d[j + 6] = sr[j + 6]; d[j + 7] = sr[j + 7];
            }
        }
        c = c1 + 1;
    }
}

#ifdef DC_PVR_TEXSTAT
static unsigned s_tstat[4][2];      /* conversions by depth: new key, refresh */
static unsigned s_pstat[7];         /* paletted pages converted, banks loaded, fallbacks */
#endif
/* Small texture windows (window borders: 16x8 and 16x16 tiles) get cells
   of 8 KB of their own instead of a 128 KB slot each: a dialog window uses
   a dozen of them a frame, twice that with its opaque texels apart, and
   running out of slots made later ones overwrite tiles still to be drawn. */
#define NSMALL 112
#define SMALL_BYTES (64 * 64 * 2)
typedef struct { uint32_t key, win, stamp, used; pvr_ptr_t tex; } SmallEnt;
static SmallEnt s_small[NSMALL];
static int s_nsmall;
static pvr_ptr_t small_for(const DcPrim* p, uint32_t key, uint32_t win, uint32_t st)
{
    int victim = -1;
#ifdef DC_CONVSTAT
    extern unsigned g_tile_st[8]; int seen = 0;
#endif
    /* the cell this key had last: most lookups end here */
    static uint8_t hint[256];
    const unsigned h = ((key ^ win * 0x9E3779B1u) * 0x9E3779B1u) >> 24;
    {   SmallEnt* e = &s_small[hint[h] < s_nsmall ? hint[h] : 0];
        if (e->key == key && e->win == win && e->stamp == st) { e->used = s_frame;
#ifdef DC_CONVSTAT
            g_tile_st[0]++;
#endif
            return e->tex; } }
    for (int i = 0; i < s_nsmall; i++) {
        SmallEnt* e = &s_small[i];
        if (e->key == key && e->win == win) {
#ifdef DC_CONVSTAT
            seen = 1;
#endif
            if (e->stamp == st) { e->used = s_frame; hint[h] = (uint8_t)i;
#ifdef DC_CONVSTAT
                g_tile_st[0]++;
#endif
                return e->tex; }
            if (s_frame - e->used >= 2) { victim = i; break; }     /* refresh in place */
            continue;               /* changed but still drawn from: another cell */
        }
        if (s_frame - e->used >= 2 && (victim < 0 || e->used < s_small[victim].used)) victim = i;
    }
#ifdef DC_CONVSTAT
    g_tile_st[victim < 0 ? 3 : seen ? 1 : 2]++;
#endif
    if (victim < 0) return 0;
    SmallEnt* e = &s_small[victim];
    convert(p, 0, 256, 0, 256);
    uint32_t* d = (uint32_t*)e->tex;
    const uint32_t* sp = (const uint32_t*)s_conv;
    const int words = win_w(p) * win_h(p) / 2;
    for (int i = 0; i < words; i += 4) { d[i] = sp[i]; d[i + 1] = sp[i + 1]; d[i + 2] = sp[i + 2]; d[i + 3] = sp[i + 3]; }
    e->key = key; e->win = win; e->stamp = st; e->used = s_frame;
    hint[h] = (uint8_t)victim;
    return e->tex;
}

/* The PowerVR draws frame N while frame N+1 is built: a texture drawn in
   the previous frame must not be rewritten until that render is over, or
   its sprites show the new contents for a frame (on the console only;
   emulators render at once). Waits at most once a frame. */
static uint32_t s_render_waited;
#ifdef DC_PROFILE
unsigned g_dc_rw_stat[8]; static int s_rw_site;
#define REWRITE(u, site) (s_rw_site = (site), before_rewrite(u))
#else
#define REWRITE(u, site) before_rewrite(u)
#endif
static void before_rewrite(uint32_t used)
{
#ifdef DC_CONVSTAT
    if (used == s_frame) { extern unsigned g_tile_st[8]; g_tile_st[7]++; }
#endif
    if (used + 1 == s_frame && s_render_waited != s_frame) {
#ifdef DC_CONVSTAT
        { extern unsigned g_tile_st[8]; g_tile_st[6]++; }
#endif
        PW_DONE(1);
        s_render_waited = s_frame;
#ifdef DC_PROFILE
        g_dc_rw_stat[s_rw_site & 7]++;
#endif
    }
}

/* CLUT contents by stamp: a write anywhere in a CLUT's 64x16 VRAM block
   changes its stamp (the world map animates some of its 30-odd CLUTs, all
   in two blocks), so tiles are keyed on the contents, hashed once per
   change. */
#define NCLM 64
typedef struct { uint32_t key, stamp, hash; } ClutMemo;
static ClutMemo s_clm[NCLM];
static uint32_t clut_id(const DcPrim* p)
{
    const uint32_t key = (p->clut_x >> 4) << 9 | (p->clut_y & 511) | (uint32_t)p->depth << 16;
    const uint32_t st = stamp_of((int)p->clut_x, p->depth == 0 ? 16 : 256, (int)p->clut_y, 1);
    ClutMemo* m = &s_clm[(key ^ key >> 6) & (NCLM - 1)];
    if (m->key != key || m->stamp != st) { m->key = key; m->stamp = st; m->hash = clut_hash(p); }
    return m->hash;
}

/* Texture entries given up because VRAM changed under a texture already
   drawn from in this frame (DC_CONVSTAT counts them). */
static inline void retired(void)
{
#ifdef DC_CONVSTAT
    extern unsigned g_tile_st[8]; g_tile_st[4]++;
#endif
}
static uint32_t clut_hash(const DcPrim* p);
/* A slot neither this frame nor the last one drew from: a texture the
   previous frame used goes there instead of being rewritten in place, which
   would first wait for the PowerVR to finish that frame. */
static int have_free_slot(void)
{
    for (int i = s_tex0; i < s_ntex; i++) if (s_frame - s_tex[i].used >= 2) return 1;
    return 0;
}
/* A full-page entry whose CLUT or rows b0..b1 changed since converted. */
static int banded_dirty(const TexEnt* e, const DcPrim* p, int depth, int tw, uint32_t cs, int b0, int b1)
{
    if (depth < 2 && cs != e->cst && clut_hash(p) != e->chash) return 1;
    for (int b = b0; b <= b1; b++)
        if (stamp_of((int)p->tp_x, tw, (int)p->tp_y + b * 16, 16) != e->bst[b]) return 1;
    return 0;
}

/* Side of the tile the last texture_for() gave (0: the primitive's own
   window or page). */
static int s_tile;
#define TILE 64
static pvr_ptr_t texture_for_(const DcPrim* p);
/* 8- and 15-bit primitives of a full page whose texels lie in one 64x64
   tile get that tile alone, as a 64x64 window, from the small cells: the
   world map draws its ground from two 8-bit pages with some 30 CLUTs, one
   full-page texture per page and CLUT, and ~20 slots could not hold a
   frame's (each was reconverted several times a frame, and textures still
   to be drawn were overwritten). */
static pvr_ptr_t texture_for(const DcPrim* p)
{
    s_tile = 0;
    if (p->depth == 1 || p->depth == 2) {
        if (win_w(p) == 256 && win_h(p) == 256 && s_nsmall) {
            int u0 = p->v[0].u, u1 = u0, v0 = p->v[0].v, v1 = v0;
            for (int k = 1; k < p->n; k++) {
                u0 = p->v[k].u < u0 ? p->v[k].u : u0; u1 = p->v[k].u > u1 ? p->v[k].u : u1;
                v0 = p->v[k].v < v0 ? p->v[k].v : v0; v1 = p->v[k].v > v1 ? p->v[k].v : v1;
            }
            if (u0 >= 0 && v0 >= 0 && u1 <= 255 && v1 <= 255 && (u0 & -TILE) == (u1 & -TILE) && (v0 & -TILE) == (v1 & -TILE)) {
                DcPrim q;
                q.depth = p->depth; q.tp_x = p->tp_x; q.tp_y = p->tp_y; q.clut_x = p->clut_x; q.clut_y = p->clut_y;
                q.tw_w = q.tw_h = TILE; q.tw_u0 = u0 & -TILE; q.tw_v0 = v0 & -TILE;
                const int sh = p->depth == 1 ? 1 : 0;
                uint32_t key = (uint32_t)p->depth << 30 | (p->tp_x >> 6) << 26 | (p->tp_y >> 8) << 25 | (uint32_t)s_clmask << 20;
                if (p->depth == 1) key |= (p->clut_x >> 4) << 9 | (p->clut_y & 511);
                uint32_t cs = p->depth == 1 ? clut_id(p) : 0;
                uint32_t st = stamp_of((int)p->tp_x + (q.tw_u0 >> sh), TILE >> sh, (int)p->tp_y + q.tw_v0, TILE) * 31u + cs;
                pvr_ptr_t t = small_for(&q, key, win_key(&q), st);
                if (t) { s_tile = TILE; return t; }
            }
        }
    }
    return texture_for_(p);
}

static pvr_ptr_t texture_for_(const DcPrim* p)
{
#ifdef DC_LOG
    g_dc_tex_stat[4]++;
#endif
    const int depth = p->depth > 3 ? 2 : p->depth;
    uint32_t key = (uint32_t)depth << 30 | (p->tp_x >> 6) << 26 | (p->tp_y >> 8) << 25;
    if (depth < 2) key |= (p->clut_x >> 4) << 9 | (p->clut_y & 511);
    if (depth == 3) key = 3u << 30 | (p->tp_x & 1023) << 9 | (p->tp_y & 511);
    else key |= (uint32_t)s_clmask << 20;
    int tw = depth == 3 ? 256 : 64 << depth;
    uint32_t cs = depth < 2 ? stamp_of((int)p->clut_x, depth == 0 ? 16 : 256, (int)p->clut_y, 1) : 0;
    const uint32_t win = depth == 3 ? 0 : win_key(p);
    /* full pages are converted in cells of 16x16 texels, as primitives need them */
    const int banded = depth != 3 && win_w(p) == 256 && win_h(p) == 256;
    int b0 = 0, b1 = 15;
    uint32_t cols = 0xFFFF;
    if (banded) {
        int u0 = p->v[0].u, u1 = u0, v0 = p->v[0].v, v1 = v0;
        for (int k = 1; k < p->n; k++) {
            u0 = p->v[k].u < u0 ? p->v[k].u : u0; u1 = p->v[k].u > u1 ? p->v[k].u : u1;
            v0 = p->v[k].v < v0 ? p->v[k].v : v0; v1 = p->v[k].v > v1 ? p->v[k].v : v1;
        }
        u0 = u0 < 0 ? 0 : u0 > 255 ? 255 : u0; u1 = u1 < 0 ? 0 : u1 > 255 ? 255 : u1;
        v0 = v0 < 0 ? 0 : v0 > 255 ? 255 : v0; v1 = v1 < 0 ? 0 : v1 > 255 ? 255 : v1;
        b0 = v0 >> 4; b1 = v1 >> 4;
        cols = (0xFFFFu >> (15 - (u1 >> 4))) & (0xFFFFu << (u0 >> 4));
    }
    uint32_t st = 0;
    if (!banded) st = stamp_of((int)p->tp_x, tw, (int)p->tp_y, 256) * 31u + cs;
    if (!banded && depth != 3 && win_w(p) * win_h(p) * 2 <= SMALL_BYTES && s_nsmall) {
        pvr_ptr_t t = small_for(p, key, win, st);
        if (t) return t;
    }
    int victim = -1;
    for (int i = s_tex0; i < s_ntex; i++) {
        TexEnt* e = &s_tex[i];
        if (e->key == key && e->win == win && banded) {
            const uint32_t was = e->used;
            if (was + 1u >= s_frame && banded_dirty(e, p, depth, tw, cs, b0, b1) && (was == s_frame || have_free_slot())) {
                /* changed in VRAM after prims of this frame drew from it:
                   the PowerVR draws the whole frame at the end, so they
                   would all show the new texels (an effect drawing a
                   picture in strips, each refreshed in turn, showed one
                   strip repeated). The new contents go elsewhere. */
                e->key = ~0u;
                retired();
                continue;
            }
            e->used = s_frame;
            if (depth < 2 && cs != e->cst) {
                e->cst = cs;
                uint32_t h = clut_hash(p);
                if (h != e->chash) { e->chash = h; memset(e->cells, 0, sizeof e->cells); REWRITE(was, 1);
#ifdef DC_LOG
                    g_dc_tex_stat[1]++;
#endif
                }
            }
            for (int b = b0; b <= b1; b++) {
                uint32_t bs = stamp_of((int)p->tp_x, tw, (int)p->tp_y + b * 16, 16);
                if (bs != e->bst[b]) {
#ifdef DC_CONVSTAT
                    { uint32_t hh = area_hash((int)p->tp_x, tw, (int)p->tp_y + b * 16, 16); s_cvh[hh == e->bh[b] ? 0 : 1]++; e->bh[b] = hh; }
#endif
                    e->bst[b] = bs; e->cells[b] = 0; REWRITE(was, 2);
#ifdef DC_LOG
                    g_dc_tex_stat[2]++;
#endif
#ifdef DC_PVR_TEXSTAT
                    s_tstat[depth][1]++;
#endif
                }
                uint32_t miss = cols & ~(uint32_t)e->cells[b];
                if (!miss) continue;
                fill_cells(e, p, b, miss);
                e->cells[b] |= (uint16_t)miss;
            }
            return e->tex;
        }
        if (e->key == key && e->win == win) {
            if (e->stamp != st && (e->used == s_frame || (e->used + 1u == s_frame && have_free_slot()))) { e->key = ~0u; retired(); continue; }   /* as above */
            if (e->stamp == st) {
                e->used = s_frame;
                /* cells not drawn from before: safe to add while in use */
                for (int b = b0; b <= b1; b++) {
                    uint32_t miss = cols & ~(uint32_t)e->cells[b];
                    if (!miss) continue;
                    fill_cells(e, p, b, miss);
                    e->cells[b] |= (uint16_t)miss;
                }
                return e->tex;
            }
            victim = i;                 /* same page, VRAM changed: refresh */
#ifdef DC_PVR_TEXSTAT
            { static int n; if (n < 30 && depth == 2) { n++; char b[96]; snprintf(b, sizeof b, "[t15] refresh tp=%u,%u frame %u\n", p->tp_x, p->tp_y, s_frame); dbgio_write_str(b); } }
#endif
            break;
        }
        /* oldest entry not used in this or the previous frame (the PowerVR
           may still be drawing that one) */
        if (s_frame - e->used >= 2 && (victim < 0 || e->used < s_tex[victim].used)) victim = i;
    }
    if (victim < 0) {
        /* every slot was drawn from in this frame or the last: wait for the
           PowerVR to finish the last frame (once a frame), then its slots
           are free. The village fly-over in the prologue needs more slots
           over two frames than a feedback frame has, and starving sent it
           to software for good. */
        if (s_render_waited != s_frame) { PW_DONE(1); s_render_waited = s_frame; }
        for (int i = s_tex0; i < s_ntex; i++)
            if (s_tex[i].used != s_frame && (victim < 0 || s_tex[i].used < s_tex[victim].used)) victim = i;
    }
    if (victim < 0 && s_fbk) starve();   /* the lent slots are missed */
#ifdef DC_CONVSTAT
    if (victim < 0) s_cvh[s_fbk ? 2 : 3]++;
#endif
    if (victim < 0) {               /* everything is in use: take the oldest */
        victim = s_tex0;
        for (int i = s_tex0 + 1; i < s_ntex; i++) if (s_tex[i].used < s_tex[victim].used) victim = i;
#ifdef DC_PVR_SCENELOG
        { static int nl; if (nl < 40) { nl++; char b[96]; snprintf(b, sizeof b, "[evict %u] slot %d used %u d=%d tp=%u,%u\n", s_frame, victim, s_tex[victim].used, depth, p->tp_x, p->tp_y); dbgio_write_str(b); } }
#endif
    }
#ifdef DC_PVR_TEXSTAT
    s_tstat[depth][victim >= 0 && s_tex[victim].key == key && s_tex[victim].win == win]++;
#endif
    g_dc_pvr_stat[2]++;
#ifdef DC_LOG
    g_dc_tex_stat[3]++;
#endif
    TexEnt* e = &s_tex[victim];
#ifdef DC_CONVSTAT
    { static unsigned nl; if (g_dc_pvr_stat[3] > 0 && s_frame % 64 == 0 && nl < 400) { nl++; char b[128];
        snprintf(b, sizeof b, "[new %u] slot %d/%d-%d d%d tp=%u,%u clut=%u,%u win=%dx%d+%d,%d old key %08lx used %u\n", s_frame, victim, s_tex0, s_ntex, depth, p->tp_x, p->tp_y, p->clut_x, p->clut_y, win_w(p), win_h(p), p->tw_u0, p->tw_v0, (unsigned long)e->key, e->used); dbgio_write_str(b); } }

#endif
    REWRITE(e->used, s_tex[victim].key == key && s_tex[victim].win == win ? 3 : 4);
    /* plain CPU copy: the store queues are busy feeding the TA */
    if (banded) {
        memset(e->cells, 0, sizeof e->cells);
        e->cst = cs; e->chash = depth < 2 ? clut_hash(p) : 0;
        for (int b = 0; b < 16; b++) e->bst[b] = stamp_of((int)p->tp_x, tw, (int)p->tp_y + b * 16, 16);
        for (int b = b0; b <= b1; b++) { fill_cells(e, p, b, cols); e->cells[b] = (uint16_t)cols; }
    } else if (depth == 3) {
        /* VRAM as is (the frame blitted over a software-drawn light frame,
           every frame): converted straight into the texture, two texels a
           store, without the bounce through s_conv */
        uint32_t* d = (uint32_t*)e->tex;
        const uint32_t tx = p->tp_x & 1023;
        for (int v = 0; v < 256; v++, d += 128) {
            const uint16_t* row = &g_dc_vram[((p->tp_y + (uint32_t)v) & 511) << 10];
            if (tx + 256 <= 1024) {
                const uint16_t* r = row + tx;
                for (int u = 0; u < 256; u += 2) {
                    uint32_t c0 = r[u], c1 = r[u + 1];
                    c0 = 0x8000 | ((c0 & 31) << 10) | (c0 & (31 << 5)) | ((c0 >> 10) & 31);
                    c1 = 0x8000 | ((c1 & 31) << 10) | (c1 & (31 << 5)) | ((c1 >> 10) & 31);
                    d[u >> 1] = c0 | c1 << 16;
                }
            } else
                for (int u = 0; u < 256; u += 2) {
                    uint32_t c0 = row[(tx + (uint32_t)u) & 1023], c1 = row[(tx + (uint32_t)u + 1) & 1023];
                    c0 = 0x8000 | ((c0 & 31) << 10) | (c0 & (31 << 5)) | ((c0 >> 10) & 31);
                    c1 = 0x8000 | ((c1 & 31) << 10) | (c1 & (31 << 5)) | ((c1 >> 10) & 31);
                    d[u >> 1] = c0 | c1 << 16;
                }
        }
    } else {
        convert(p, 0, 256, 0, 256);
        uint32_t* d = (uint32_t*)e->tex;
        const uint32_t* s = (const uint32_t*)s_conv;
        const int words = win_w(p) * win_h(p) / 2;
        for (int i = 0; i < words; i += 4) { d[i] = s[i]; d[i + 1] = s[i + 1]; d[i + 2] = s[i + 2]; d[i + 3] = s[i + 3]; }
    }
    if (!banded) memset(e->cells, 0xFF, sizeof e->cells);
    e->key = key; e->win = win; e->stamp = st; e->used = s_frame;
    return e->tex;
}

/* ---- 4-bit pages as paletted PowerVR textures ---------------------------
   A 4-bit page is converted once (32 KB, twiddled) whatever CLUT it is
   drawn with; each CLUT goes into one of the PowerVR's 64 palette banks of
   16 colours. Banks and pages used in this or the previous frame (which the
   PowerVR may still be drawing) are never replaced. */
#define NPAGE 64
#define NPAGE8 0           /* 8-bit pages: frames use up to ~18 CLUTs, more than the 4 banks */
typedef struct { uint32_t key, stamp, used; pvr_ptr_t tex; uint32_t gen[16]; } PageEnt;
static PageEnt s_page[NPAGE], s_page8[NPAGE8 ? NPAGE8 : 1];
static int s_npage, s_npage8;
typedef struct { uint32_t key, stamp, used; } BankEnt;
/* palette RAM: all 64 banks of 16 for 4-bit CLUTs (frames use up to ~40) */
#define NBANK4 64
#define NBANK8 1
#define BANK8_FIRST 3
static BankEnt s_bank[NBANK4], s_bank8[NBANK8];
static uint16_t s_twid[256];

#ifdef DC_PVR_TEXSTAT
static uint32_t s_cl_seen[2][64]; static int s_cl_n[2], s_cl_max[2]; static uint32_t s_cl_frame;
static void clut_count(int eight, uint32_t key)
{
    if (s_cl_frame != s_frame) {
        for (int k = 0; k < 2; k++) { if (s_cl_n[k] > s_cl_max[k]) s_cl_max[k] = s_cl_n[k]; s_cl_n[k] = 0; }
        s_cl_frame = s_frame;
    }
    for (int i = 0; i < s_cl_n[eight]; i++) if (s_cl_seen[eight][i] == key) return;
    if (s_cl_n[eight] < 64) s_cl_seen[eight][s_cl_n[eight]++] = key;
}
#endif
/* Lookups remembered while VRAM is unchanged (g_dc_vram_wgen): stamps
   are then the same, so the slot found last time is still the answer.
   Most primitives in a row use the same page and CLUT; the searches
   below were ~7% of a heavy 3D scene. wgen is stored + 1, 0 = empty. */
typedef struct { uint32_t key, wgen; int idx; } LookMemo;
static LookMemo s_bmemo[256], s_pmemo[64];
static int bank_for_(const DcPrim* p, uint32_t key);
static int bank_for(const DcPrim* p)
{
    const int eight = p->depth == 1;
    uint32_t key = (p->clut_x >> 4) << 9 | (p->clut_y & 511) | (uint32_t)s_clmask << 20 | (uint32_t)eight << 22;
    LookMemo* m = &s_bmemo[(key ^ key >> 8 ^ key >> 16) & 255];
    if (m->wgen == g_dc_vram_wgen + 1 && m->key == key) {
        BankEnt* b = eight ? &s_bank8[m->idx] : &s_bank[m->idx];
        if (b->key == key) { b->used = s_frame; return eight ? m->idx + BANK8_FIRST : m->idx; }
    }
    int r = bank_for_(p, key);
    if (r >= 0) { m->key = key; m->wgen = g_dc_vram_wgen + 1; m->idx = eight ? r - BANK8_FIRST : r; }
    return r;
}
static int bank_for_(const DcPrim* p, uint32_t key)
{
    const int eight = p->depth == 1, nb = eight ? NBANK8 : NBANK4, nc = eight ? 256 : 16;
    BankEnt* banks = eight ? s_bank8 : s_bank;
    uint32_t st = stamp_of((int)p->clut_x, nc, (int)p->clut_y, 1);
#ifdef DC_PVR_TEXSTAT
    clut_count(eight, key);
#endif
    int victim = -1;
    for (int i = 0; i < nb; i++) {
        BankEnt* b = &banks[i];
        if (b->key == key && b->stamp == st) { b->used = s_frame; return eight ? i + BANK8_FIRST : i; }
        if (s_frame - b->used >= 2 && (victim < 0 || b->used < banks[victim].used)) victim = i;
    }
    if (victim < 0) return -1;
    const uint16_t* cl = &g_dc_vram[(p->clut_y & 511) << 10];
    const uint32_t base = eight ? (uint32_t)(victim + BANK8_FIRST) * 256 : (uint32_t)victim * 16;
    for (int i = 0; i < nc; i++) pvr_set_pal_entry(base + (uint32_t)i, to1555(cl[(p->clut_x + (uint32_t)i) & 1023]));
    banks[victim].key = key; banks[victim].stamp = st; banks[victim].used = s_frame;
    if (eight) victim += BANK8_FIRST;
#ifdef DC_PVR_TEXSTAT
    s_pstat[1]++;
#endif
    return victim;
}

static pvr_ptr_t page4_for_(const DcPrim* p, uint32_t key, int* slot);
static pvr_ptr_t page4_for(const DcPrim* p)
{
    const int eight = p->depth == 1;
    uint32_t key = (p->tp_x >> 6) << 1 | (p->tp_y >> 8);
    LookMemo* m = &s_pmemo[(key + (uint32_t)eight * 32) & 63];
    PageEnt* pages = eight ? s_page8 : s_page;
    if (m->wgen == g_dc_vram_wgen + 1 && pages[m->idx].key == key) { pages[m->idx].used = s_frame; return pages[m->idx].tex; }
    int slot = -1;
    pvr_ptr_t t = page4_for_(p, key, &slot);
    if (t && slot >= 0) { m->wgen = g_dc_vram_wgen + 1; m->idx = slot; }
    return t;
}
static pvr_ptr_t page4_for_(const DcPrim* p, uint32_t key, int* slot)
{
    const int eight = p->depth == 1, np = eight ? s_npage8 : s_npage;
    PageEnt* pages = eight ? s_page8 : s_page;
    uint32_t st = stamp_of((int)p->tp_x, eight ? 128 : 64, (int)p->tp_y, 256);
    int victim = -1;
    const int bx = (int)((p->tp_x & 1023) >> 6), by0 = (int)((p->tp_y & 511) >> 4);
    for (int i = 0; i < np; i++) {
        PageEnt* e = &pages[i];
        if (e->key == key) {
            if (e->stamp == st) { e->used = s_frame; *slot = i; return e->tex; }
            if (e->used == s_frame) { e->key = ~0u; retired(); continue; }   /* drawn from in this frame: elsewhere */
            if (!eight) {
                /* drawn from by the previous frame, which the PowerVR may
                   still be rendering: rewriting it in place would wait for
                   that (a page the game changes every frame, in battles and
                   dialogs, cost 20-30% of the console's time). Converted
                   again into a free page instead. */
                if (e->used + 1u == s_frame) {
                    int changed = 0;
                    for (int b = 0; b < 16 && !changed; b++) changed = g_dc_vram_gen[(by0 + b) & 31][bx] != e->gen[b];
                    if (changed) {
                        int fr = 0;
                        for (int j = 0; j < np && !fr; j++) fr = j != i && s_frame - pages[j].used >= 2;
                        if (fr) { e->key = ~0u; retired(); continue; }
                    }
                }
                /* 4-bit page (one 64-wide block column): redo only the
                   16-row bands written since, in place */
                uint16_t* t = (uint16_t*)e->tex;
                for (int b = 0; b < 16; b++) {
                    uint32_t g = g_dc_vram_gen[(by0 + b) & 31][bx];
                    if (g == e->gen[b]) continue;
                    e->gen[b] = g;
                    REWRITE(e->used, 5);
                    for (int y = b * 16; y < b * 16 + 16; y += 2) {
                        const uint16_t* r0 = &g_dc_vram[((p->tp_y + (uint32_t)y) & 511) << 10];
                        const uint16_t* r1 = &g_dc_vram[((p->tp_y + (uint32_t)y + 1) & 511) << 10];
                        uint32_t ty = s_twid[y >> 1];
                        for (int x = 0; x < 256; x += 4) {
                            uint32_t w0 = r0[(p->tp_x + (uint32_t)(x >> 2)) & 1023], w1 = r1[(p->tp_x + (uint32_t)(x >> 2)) & 1023];
                            t[ty | (uint32_t)s_twid[x >> 1] << 1] =
                                (uint16_t)((w0 & 0xF) | (w1 & 0xF) << 4 | (w0 & 0xF0) << 4 | (w1 & 0xF0) << 8);
                            t[ty | (uint32_t)s_twid[(x >> 1) + 1] << 1] =
                                (uint16_t)((w0 >> 8 & 0xF) | (w1 >> 8 & 0xF) << 4 | (w0 >> 12 & 0xF) << 8 | (w1 >> 12 & 0xF) << 12);
                        }
                    }
#ifdef DC_PVR_TEXSTAT
                    s_pstat[2]++;
#endif
                }
                e->stamp = st; e->used = s_frame; *slot = i;
                return e->tex;
            }
            if (s_frame - e->used >= 2) { victim = i; break; }
            continue;                   /* changed but still in use: another slot */
        }
        if (s_frame - e->used >= 2 && (victim < 0 || e->used < pages[victim].used)) victim = i;
    }
    if (victim < 0) return 0;
    uint16_t* o = s_conv;
    if (eight) {
        /* twiddled 8bpp: each 16-bit word is texels (x,y) and (x,y+1) */
        for (int y = 0; y < 256; y += 2) {
            const uint16_t* r0 = &g_dc_vram[((p->tp_y + (uint32_t)y) & 511) << 10];
            const uint16_t* r1 = &g_dc_vram[((p->tp_y + (uint32_t)y + 1) & 511) << 10];
            uint32_t ty = (uint32_t)s_twid[y >> 1] << 1;
            for (int x = 0; x < 256; x += 2) {
                uint32_t w0 = r0[(p->tp_x + (uint32_t)(x >> 1)) & 1023], w1 = r1[(p->tp_x + (uint32_t)(x >> 1)) & 1023];
                o[ty | s_twid[x]] = (uint16_t)((w0 & 0xFF) | (w1 & 0xFF) << 8);
                o[ty | s_twid[x + 1]] = (uint16_t)((w0 >> 8) | (w1 & 0xFF00));
            }
        }
        PageEnt* e = &pages[victim];
        uint32_t* d = (uint32_t*)e->tex;
        const uint32_t* src = (const uint32_t*)s_conv;
        for (int i = 0; i < 256 * 256 / 4; i += 4) { d[i] = src[i]; d[i + 1] = src[i + 1]; d[i + 2] = src[i + 2]; d[i + 3] = src[i + 3]; }
        e->key = key; e->stamp = st; e->used = s_frame; *slot = victim;
#ifdef DC_PVR_TEXSTAT
        s_pstat[0]++;
#endif
        return e->tex;
    }
    /* twiddled 4bpp: each 16-bit word is a 2x2 block, texels (x,y) (x,y+1)
       (x+1,y) (x+1,y+1) from the low nibble up */
    for (int y = 0; y < 256; y += 2) {
        const uint16_t* r0 = &g_dc_vram[((p->tp_y + (uint32_t)y) & 511) << 10];
        const uint16_t* r1 = &g_dc_vram[((p->tp_y + (uint32_t)y + 1) & 511) << 10];
        uint32_t ty = s_twid[y >> 1];
        for (int x = 0; x < 256; x += 4) {
            uint32_t w0 = r0[(p->tp_x + (uint32_t)(x >> 2)) & 1023], w1 = r1[(p->tp_x + (uint32_t)(x >> 2)) & 1023];
            o[ty | (uint32_t)s_twid[x >> 1] << 1] =
                (uint16_t)((w0 & 0xF) | (w1 & 0xF) << 4 | (w0 & 0xF0) << 4 | (w1 & 0xF0) << 8);
            o[ty | (uint32_t)s_twid[(x >> 1) + 1] << 1] =
                (uint16_t)((w0 >> 8 & 0xF) | (w1 >> 8 & 0xF) << 4 | (w0 >> 12 & 0xF) << 8 | (w1 >> 12 & 0xF) << 12);
        }
    }
    PageEnt* e = &s_page[victim];
    for (int b = 0; b < 16; b++) e->gen[b] = g_dc_vram_gen[(by0 + b) & 31][bx];
    uint32_t* d = (uint32_t*)e->tex;
    const uint32_t* src = (const uint32_t*)s_conv;
    for (int i = 0; i < 256 * 256 / 8; i += 4) { d[i] = src[i]; d[i + 1] = src[i + 1]; d[i + 2] = src[i + 2]; d[i + 3] = src[i + 3]; }
    e->key = key; e->stamp = st; e->used = s_frame; *slot = victim;
#ifdef DC_PVR_TEXSTAT
    s_pstat[0]++;
#endif
    return e->tex;
}

/* ---- scenes ------------------------------------------------------------- */
static void blit(int x, int y, int w, int h);
static void blit_bg(int x, int y, int w, int h);
static void bg_commit(void);

/* Light frames (menus, text screens) are also drawn in software, so VRAM keeps
   a true copy of their frame buffer: games that draw on top of the previous
   picture without clearing it (the title menu) then get that picture back
   as the background of the next frame. Heavy 3D frames redraw everything
   and are left to the PowerVR alone. */
/* Light frames used to be drawn in software as well (SHADOW_MAX prims or
   fewer), so VRAM kept a true copy for games that draw over the previous
   picture (the title menu over the logo). That made text screens 3x slower,
   so now only frames of at most 40 prims (the title logo) are shadowed:
   the title menu keeps the logo behind it and text screens stay on the
   PowerVR. -DSHADOW_MAX=96 restores the old way, 0 turns it off.
   DC_PVR_FEEDBACK renders every frame into a render target and starts a
   frame the game did not clear from the last picture of the same buffer:
   work in progress. Its three 1 MB targets leave only 7 texture slots
   (23 without), too few for the 3D scenes. */
#ifdef DC_PVR_FEEDBACK
#define PVR_FEEDBACK 1
#else
#define PVR_FEEDBACK 0
#endif
#ifndef SHADOW_MAX
#define SHADOW_MAX 40
#endif
/* One render target per frame buffer the game draws in (double buffering
   at 0,0 and 0,256): a frame the game does not clear continues the last one
   drawn in the same buffer.
   A frame is rendered into a free target and reads the background from
   the slot's last one (a target is never read while it is rendered to);
   at the end the two swap. */
static pvr_ptr_t s_rtts[3];
static int s_cur[2] = {0, 1}, s_scr = 2;
static int s_rtt_valid[2];          /* the slot holds a whole frame */
static int s_slot_o[2][2];          /* where its frame is in VRAM */
static uint32_t s_rtt_stamp[2];     /* VRAM's generation stamp at that frame */
static int s_slot;
static int buf_slot(int ox, int oy) { return ox >= 300 || oy >= 200; }
/* Frames are drawn in software too only while they stay light: a frame
   after a heavy one is taken for heavy from the start. */
static int s_shadow = 1;
static int s_open_fill;     /* the scene being opened starts with a fill over the whole picture */
static unsigned s_last_prims;
/* A shadowed frame whose picture came out (almost) black: the game draws on
   black, so the software copy buys nothing (the prologue's text screens, a
   few glyphs under a full-screen fade quad, ran at half speed). Shadowing
   resumes when a frame brings a large textured picture (the title logo). */
static int s_dark, s_big;
static int picture_dark(int x0, int y0, int w, int h)
{
    unsigned lit = 0;
    for (int j = 0; j < 24; j++) {
        const uint16_t* row = &g_dc_vram[((y0 + j * h / 24) & 511) << 10];
        for (int i = 0; i < 32; i++) lit += (row[(x0 + i * w / 32) & 1023] & 0x739Cu) != 0;
    }
    return lit < 32 * 24 / 16;
}
/* VRAM blocks (64x16) where the PowerVR drew something software did not:
   VRAM's copy is wrong there. Software writes (fills, uploads, copies)
   make a block right again. */
static uint8_t s_stale[32][16];

static void mark_blocks(int x, int y, int w, int h, uint8_t v)
{
    if (w <= 0 || h <= 0) return;
    if (w > 1024) w = 1024;
    if (h > 512) h = 512;
    int bx0 = (x & 1023) >> 6, bx1 = ((x + w - 1) & 1023) >> 6;
    int by0 = (y & 511) >> 4, by1 = ((y + h - 1) & 511) >> 4;
    for (int by = by0;; by = (by + 1) & 31) {
        for (int bx = bx0;; bx = (bx + 1) & 15) {
            s_stale[by][bx] = v;
            if (bx == bx1) break;
        }
        if (by == by1) break;
    }
}

static int vram_true(int x, int y, int w, int h)
{
    int bx0 = (x & 1023) >> 6, bx1 = ((x + w - 1) & 1023) >> 6;
    int by0 = (y & 511) >> 4, by1 = ((y + h - 1) & 511) >> 4;
    for (int by = by0;; by = (by + 1) & 31) {
        for (int bx = bx0;; bx = (bx + 1) & 15) {
            if (s_stale[by][bx]) return 0;
            if (bx == bx1) break;
        }
        if (by == by1) break;
    }
    return 1;
}

/* Open a scene for the frame at (ox, oy). A frame that is not cleared first
   starts from VRAM's copy of the area when that copy is up to date. */
static void scene_open_ex(int ox, int oy, int cleared);
static void scene_open(int ox, int oy) { scene_open_ex(ox, oy, 1); }

/* Where the display-sized picture sits inside a drawing area: the display's
   own position when the area covers it (a drawing area wider than the
   picture, as on Xenogears' field), else the nearest place inside the area
   (the other buffer of a double-buffered pair). */
static int fit_axis(int disp, int size, int a0, int a1)
{
    if (size <= 0 || a1 - a0 + 1 <= size) return a0;
    if (disp < a0) return a0;
    if (disp + size - 1 > a1) return a1 - size + 1;
    return disp;
}
static void scene_open_area_ex(int x0, int y0, int x1, int y1, int cleared)
{
    DcGpuDisplay d; dc_gpu_display(&d);
    scene_open_ex(fit_axis(d.x, d.w, x0, x1), fit_axis(d.y, d.h, y0, y1), cleared);
}
static void scene_open_area(int x0, int y0, int x1, int y1) { scene_open_area_ex(x0, y0, x1, y1, 1); }
static void rtt_quad(void);
static void rtt_quad_of(pvr_ptr_t t);
/* Light frames (a title logo the menu is drawn over without clearing)
   used to be drawn in software as well, to keep VRAM's copy to start the
   next frame from. Now they render to a texture, and a frame that is not
   cleared starts from the last one; the targets are lent texture slots. */
static void fbk_set(int on)
{
    if (PVR_FEEDBACK || on == s_fbk) return;
    if (on) {
        if (!s_lend) return;
        s_tex0 = LEND_SLOTS;
        /* written once by the CPU: a texture cache keyed on these addresses
           (an emulator's) lets go of the slots' old pages */
        PW_DONE(3);
        /* the PowerVR is done with every frame so far: slots drawn from in
           the last two frames (the blit of a software-shadowed frame takes
           four) are free to replace, else the first feedback frame found
           none free, starved and went back to software (the prologue's
           village fly-over stayed in software for good) */
        for (int i = 0; i < s_ntex; i++) if ((uint32_t)(s_frame - s_tex[i].used) < 2u) s_tex[i].used = s_frame - 2u;
        sq_set32(s_lend, 0, 2 * RTT_BYTES);
        s_rtts[1] = s_lend; s_rtts[2] = (uint8_t*)s_lend + RTT_BYTES;
    } else {
        PW_DONE(3);         /* the PowerVR may still draw into them */
#ifndef DC_PVR_LEND_TEST2
        s_tex0 = 0;
#endif
        for (int i = 0; i < LEND_SLOTS; i++) { s_tex[i].key = ~0u; s_tex[i].used = 0; }
        s_rtts[1] = s_rtts[2] = 0;
        s_rtt = s_rtts[0];
    }
    s_cur[0] = 0; s_cur[1] = 1; s_scr = 2;
    s_rtt_valid[0] = s_rtt_valid[1] = 0;
    s_fbk = on;
}
static void scene_open_ex(int ox, int oy, int cleared)
{
#ifndef DC_PVR_NO_DR
    dq_flush();
#endif
    PW_READY(0);
    if (s_fbk) {
        s_slot = buf_slot(ox, oy);
        s_rtt = s_rtts[s_scr];
        s_slot_o[s_slot][0] = ox; s_slot_o[s_slot][1] = oy;
    }
    s_rtt_scene = s_rtt && (s_rtt_want || s_fbk);
    if (s_rtt_scene) pvr_scene_begin_rtt(s_rtt, 640, 480, RTT_STRIDE);
    else pvr_scene_begin();
    s_rtt_split = 0; s_rtt_hit = 0;
    if (s_big) s_dark = 0;
    s_big = 0;
    /* a frame that starts with a fill over the whole picture is drawn from
       scratch: the PowerVR's picture is the whole picture, no software copy
       needed (the prologue's map fly-over ran in software for that) */
    s_shadow = s_last_prims <= SHADOW_MAX && !s_dark && !s_fbk && !s_open_fill;
    s_open_fill = 0;
#ifdef DC_SOFTLOG
    /* why a shadowed frame has no feedback target: reads itself, texture
       hold after starving, software frames, other (first light frame) */
    if (s_shadow) g_dc_softlog_why[s_rtt_want ? 0 : (uint32_t)(s_frame - s_starved) <= s_hold ? 1 : s_soft_frames ? 2 : 3]++;
#endif
#ifdef DC_SHLOG
    s_shl_cl = cleared;
#endif
    pvr_list_begin(PVR_LIST_TR_POLY);
    s_scene = 1; s_hdr_key = ~0u; s_frame++; g_dc_pvr_frame = s_frame; s_prims = 0; s_vblanks_open = 0;
    s_ox = ox; s_oy = oy;
    s_nrec = 0; s_nalias = 0;
#ifdef DC_PVR_TRACE
#ifdef DC_PVR_TRACE_FROM
    { static unsigned soft0; unsigned soft = g_dc_pvr_stat[1] - soft0; soft0 = g_dc_pvr_stat[1];
      if (s_trace_on) s_trace_on = 0;
      if (s_frame % 30 == 0) { char b[80]; snprintf(b, sizeof b, "[tr %u] sum prims=%u soft=%u at %d,%d\n", s_frame, s_last_prims, soft, ox, oy); dbgio_write_str(b); }
      if (s_trace_arm > 0 && --s_trace_arm == 0) s_trace_from = s_frame;
      if (s_trace_from && s_frame >= s_trace_from && s_trace_left) { s_trace_on = 1; s_trace_left--;
          char b[64]; snprintf(b, sizeof b, "[tr %u] open soft=%u last=%u\n", s_frame, soft, s_last_prims); dbgio_write_str(b); } }
#else
    if (oy == DC_PVR_TRACE && s_trace_left) { s_trace_on = 1; s_trace_left--; }
#endif
#endif
    DcGpuDisplay d; dc_gpu_display(&d);
    s_sx = 640.0f / (float)(d.w > 0 ? d.w : 320);
    s_sy = 480.0f / (float)(d.h > 0 ? d.h : 240);
    int bw = d.w > 0 ? d.w : 320, bh = d.h > 0 ? d.h : 240;
    /* the slot's last frame when VRAM has not changed since (it also has what
       the PowerVR drew), else VRAM when its copy is true */
    int prev = !cleared && s_rtt_scene && s_rtt_valid[s_slot];
    int same = prev && stamp_of(ox, bw, oy, bh) == s_rtt_stamp[s_slot];
    /* (a light frame on a render target leaves VRAM's copy marked stale:
       VRAM is used only when the game wrote the frame there since, as a
       restored copy) */
    /* the lines the display shows: a game restoring its picture copies
       those (224 of 240) */
    const int vh = d.vis_h > 0 && d.vis_h < bh ? d.vis_h : bh;
    int ok = !cleared && !same && vram_true(ox, oy, bw, vh);
    s_bg = cleared ? 0 : ok ? 2 : 1;
    /* only the render target has this frame: copies out of it go there */
    if (s_fbk) mark_blocks(ox, oy, bw, bh, 1);
#ifdef DC_PVR_SCENELOG
    if (s_fbk && ok && s_frame % 50 == 0) {
      dbgio_write_str("[bgdump]\n");
      for (int j = 0; j < 12; j++) { char l[48]; int o = 0; for (int i = 0; i < 32; i++) { uint16_t c = g_dc_vram[(((oy + j * vh / 12) & 511) << 10) | ((ox + i * bw / 32) & 1023)];
          int v = (c & 31) + ((c >> 5) & 31) + ((c >> 10) & 31); l[o++] = " .:-=+*#%@"[v * 10 / 94]; } l[o++] = '\n'; l[o] = 0; dbgio_write_str(l); } }
#endif
    /* only the lines the display shows: below them VRAM holds other data
       (the prologue's text screens), black on a TV */
    if (ok) blit_bg(ox, oy, bw, s_fbk ? vh : bh);
    else if (prev) { rtt_quad_of(s_rtts[s_cur[s_slot]]); s_bg = 4; }
}

static void send_header_ex(const DcPrim* p, pvr_ptr_t tex, uint32_t fmt, int tw, int th);

/* ---- reading the PowerVR's picture back into VRAM ----------------------
   Some effects copy the frame being drawn to elsewhere in VRAM (the screen
   breaking apart at the end of the burning village copies it in strips and
   draws them as quads). While such copies keep coming (s_sync), frames are
   rendered to s_rtt and read back, halved, into the VRAM frame. */
static unsigned s_sync;
static void rtt_readback(void)
{
    PW_DONE(4);
    DcGpuDisplay d; dc_gpu_display(&d);
    int w = d.w > 0 ? d.w : 320, h = d.h > 0 ? d.h : 240;
    const volatile uint16_t* src = (const volatile uint16_t*)s_rtt;
    for (int y = 0; y < h; y++) {
        const volatile uint16_t* row = src + (y * 480 / h) * RTT_STRIDE;
        uint16_t* o = &g_dc_vram[((s_oy + y) & 511) << 10];
        for (int x = 0; x < w; x++) {
            uint16_t c = row[x * 640 / w];
            o[(s_ox + x) & 1023] = (uint16_t)(((c >> 10) & 31) | (c & (31 << 5)) | ((c & 31) << 10));
        }
    }
    mark_blocks(s_ox, s_oy, w, h, 0);
    int bx0 = (s_ox & 1023) >> 6, bx1 = ((s_ox + w - 1) & 1023) >> 6;
    int by0 = (s_oy & 511) >> 4, by1 = ((s_oy + h - 1) & 511) >> 4;
    g_dc_vram_wgen++;
    for (int by = by0;; by = (by + 1) & 31) {
        for (int bx = bx0;; bx = (bx + 1) & 15) { g_dc_vram_gen[by][bx]++; if (bx == bx1) break; }
        if (by == by1) break;
    }
}

/* Finish the part of the frame rendered into s_rtt and start the visible
   scene from it. */
static void rtt_split(void)
{
    bg_commit();
    ta_flush();
    pvr_list_finish();
    pvr_scene_finish();
    if (s_sync) rtt_readback();
#ifndef DC_PVR_NO_DR
    if (pvr_check_ready() < 0) { s_defer = 1; s_dq_n = 0; }   /* not taken yet: gather */
    else
#else
    PW_READY(5);
#endif
    { pvr_scene_begin(); pvr_list_begin(PVR_LIST_TR_POLY); }
    s_rtt_scene = 0; s_rtt_split = 1; s_hdr_key = ~0u;
    rtt_quad();
}
#ifndef DC_PVR_NO_DR
/* Send the gathered part (waiting for the PowerVR if it still has not taken
   the previous scene): an open part goes on straight to the TA, a closed
   one is finished. */
static void dq_flush(void)
{
    if (!s_defer) return;
    const int closed = s_defer == 2;
    s_defer = 0;
    PW_READY(5);
    pvr_scene_begin();
    pvr_list_begin(PVR_LIST_TR_POLY);
    if (s_dq_n) pvr_prim(s_dq, (size_t)s_dq_n);
    s_dq_n = 0;
    if (closed) { pvr_list_finish(); pvr_scene_finish(); }
}
#endif

/* s_rtt over the whole screen, texel for pixel. */
static void rtt_quad(void) { rtt_quad_of(s_rtt); }
static void rtt_quad_of(pvr_ptr_t t)
{
    s_filter = 0;
    DcPrim p;
    memset(&p, 0, sizeof p);
    p.tex = 1; p.raw = 1;
    s_hdr_key = ~0u;
    send_header_ex(&p, t, RTT_FMT, RTT_W, RTT_H);
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = (float)(cx[k] * 640); vx.y = (float)(cy[k] * 480); vx.z = 1.0f;
        vx.u = (float)(cx[k] * 640) * (1.0f / RTT_W);
        vx.v = (float)(cy[k] * 480) * (1.0f / RTT_H);
        vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
}

/* The frame drawn so far, into VRAM, to go on rendering on top of it. */
static void scene_sync(void)
{
    ta_flush();
    pvr_list_finish();
    pvr_scene_finish();
    rtt_readback();
    PW_READY(4);
    pvr_scene_begin_rtt(s_rtt, 640, 480, RTT_STRIDE);
    pvr_list_begin(PVR_LIST_TR_POLY);
    s_hdr_key = ~0u;
    DcGpuDisplay d; dc_gpu_display(&d);
    blit(s_ox, s_oy, d.w > 0 ? d.w : 320, d.h > 0 ? d.h : 240);
}

static int overlaps(int ax, int ay, int aw, int ah, int bx, int by, int bw, int bh);
/* The picture on screen, read back from the PowerVR's front buffer into
   VRAM where the game shows it: a copy out of the shown frame (the battle
   intro's shattering screen copies it, then draws it as triangles) then
   finds what the player saw instead of what VRAM held before. */
static void front_readback(int x, int y, int w, int h)
{
    DcGpuDisplay d; dc_gpu_display(&d);
    if (!d.enabled || d.depth24 || d.w <= 0 || d.h <= 0) return;
    if (s_scene && s_ox == d.x && s_oy == d.y) return;     /* still being drawn */
    int x0 = x > d.x ? x : d.x, y0 = y > d.y ? y : d.y;
    int x1 = x + w < d.x + d.w ? x + w : d.x + d.w, y1 = y + h < d.y + d.h ? y + h : d.y + d.h;
    if (x0 >= x1 || y0 >= y1 || vram_true(x0, y0, x1 - x0, y1 - y0)) return;
    const uint32_t sof = PVR_GET(PVR_FB_ADDR) & 0x7FFFFFu;
    const volatile uint16_t* fb = (const volatile uint16_t*)(0xA5000000u + sof);
    const float sx = 640.0f / (float)d.w, sy = 480.0f / (float)d.h;
    for (int vy = y0; vy < y1; vy++) {
        int fy = (int)((float)(vy - d.y) * sy); if (fy > 479) fy = 479;
        const volatile uint16_t* row = fb + fy * 640;
        uint16_t* out = &g_dc_vram[((vy & 511) << 10)];
        for (int vx = x0; vx < x1; vx++) {
            const uint16_t c = row[(int)((float)(vx - d.x) * sx)];
            out[vx & 1023] = (uint16_t)(((c >> 10) & 31) | (c & (31 << 5)) | ((c & 31) << 10));
        }
    }
    mark_blocks(x0, y0, x1 - x0, y1 - y0, 0);
    dc_host_log("[pvr] shown frame read back into VRAM\n");
}

void dc_gpu_hw_sync(int x, int y, int w, int h)
{
    TRACE("[tr %u] sync %d,%d %dx%d\n", s_frame, x, y, w, h);
    if (g_dc_pvr_on && !s_soft_frames) front_readback(x, y, w, h);
#ifndef DC_PVR_READBACK
    /* off by default: in Flycast the frames read back come out scrambled
       and the battle intro drops to ~4 fps; to be tried on hardware */
    (void)x; (void)y; (void)w; (void)h; (void)scene_sync; return;
#endif
    if (!g_dc_pvr_on || s_soft_frames || !s_rtt || vram_true(x, y, w, h)) return;
    if (!s_sync) dc_host_log("[pvr] frame copied in VRAM: reading frames back\n");
    s_sync = 60;
    s_rtt_want = 1; s_rtt_idle = 0;
    DcGpuDisplay d; dc_gpu_display(&d);
    if (s_scene && s_rtt_scene && overlaps(x, y, w, h, s_ox, s_oy, d.w > 0 ? d.w : 320, d.h > 0 ? d.h : 240))
        scene_sync();
}

#ifdef DC_PERFHUD
#include <dc/biosfont.h>
extern char g_dc_hud_text[DC_HUD_LINES][64]; extern volatile unsigned g_dc_hud_gen;
static pvr_ptr_t s_hud_tex;
static void hud_draw(void)
{
    pvr_ptr_t tex = s_hud_tex; static unsigned gen = ~0u;
    static uint16_t buf[512 * 24 * DC_HUD_LINES] __attribute__((aligned(32)));
    if (!tex) return;
    if (gen != g_dc_hud_gen) {
        gen = g_dc_hud_gen;
        memset(buf, 0, sizeof buf);
        for (int l = 0; l < DC_HUD_LINES; l++)
            bfont_draw_str_ex(buf + l * 24 * 512, 512, 0xFFFFFF00u, 0xFF000000u, 16, true, g_dc_hud_text[l]);
        sq_cpy(tex, buf, sizeof buf);
    }
    DcPrim p; memset(&p, 0, sizeof p);
    p.n = 4; p.tex = 1; p.raw = 1; p.depth = 3;
    s_filter = 0;
    send_header_ex(&p, tex, PVR_TXRFMT_RGB565 | PVR_TXRFMT_NONTWIDDLED, 512, DC_HUD_TEXH);
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = 40.0f + (float)(cx[k] * 384); vx.y = 36.0f + (float)(cy[k] * 24 * DC_HUD_LINES);  /* inside a CRT's visible area */ vx.z = 1.0f;
        vx.u = (float)(cx[k] * 384) * (1.0f / 512.0f);
        vx.v = (float)(cy[k] * 24 * DC_HUD_LINES) * (1.0f / DC_HUD_TEXH);
        vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
}
#endif
void dc_cheats_draw(void);
/* ---- quads for dc_cheats.c, over the frame (game coordinates) ---------- */
static pvr_ptr_t s_ovl_tex; static int s_ovl_w, s_ovl_h;
void dc_gpu_pvr_ovl_upload(const uint16_t* argb4444, int w, int h)
{
    if (!s_ovl_tex) { s_ovl_tex = pvr_mem_malloc((size_t)w * (size_t)h * 2); s_ovl_w = w; s_ovl_h = h; }
    if (!s_ovl_tex || w != s_ovl_w || h != s_ovl_h) return;
    PW_DONE(3);
    memcpy((void*)s_ovl_tex, argb4444, (size_t)w * (size_t)h * 2);
}
void dc_gpu_pvr_origin(int* ox, int* oy) { *ox = s_ox; *oy = s_oy; }
void dc_gpu_pvr_ovl_quad(int textured, float x0, float y0, float x1, float y1,
                         float u0, float v0, float u1, float v1, uint32_t argb)
{
    if (!s_scene || (textured && !s_ovl_tex)) return;
    DcPrim p; memset(&p, 0, sizeof p);
    p.n = 4; p.tex = textured; p.raw = 1;
    s_filter = 0;
    send_header_ex(&p, s_ovl_tex, PVR_TXRFMT_ARGB4444 | PVR_TXRFMT_NONTWIDDLED, s_ovl_w ? s_ovl_w : 8, s_ovl_h ? s_ovl_h : 8);
    const float xs[2] = {(x0 - (float)s_ox) * s_sx, (x1 - (float)s_ox) * s_sx};
    const float ys[2] = {(y0 - (float)s_oy) * s_sy, (y1 - (float)s_oy) * s_sy};
    const float us[2] = {u0, u1}, vs[2] = {v0, v1};
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = xs[cx[k]]; vx.y = ys[cy[k]]; vx.z = 1.0f;
        vx.u = us[cx[k]]; vx.v = vs[cy[k]];
        vx.argb = argb; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
}

static void scene_close(void)
{
    if (!s_scene) return;
    bg_commit();
    if (s_sync) { s_sync--; s_rtt_idle = 0; }
    /* A light frame was drawn in software too, exactly (mask bits,
       subtraction, frame feedback): show that picture over the PowerVR's
       (into the render target when there is one: the next frame starts
       from it) */
    if (s_shadow && s_prims && s_prims <= SHADOW_MAX) {
        /* the display area as the game now shows it (closing follows a
           flip), mapped to the full screen */
        DcGpuDisplay d; dc_gpu_display(&d);
        if (d.enabled && !d.depth24 && d.w > 0 && d.h > 0) {
            const int ox = s_ox, oy = s_oy;
            s_ox = d.x; s_oy = d.y;
            blit(d.x, d.y, d.w, d.h);
            g_dc_sw_shown++;
#ifdef DC_SOFTLOG
            g_dc_softlog_shown[0]++;
#endif
            s_ox = ox; s_oy = oy;
            s_dark = picture_dark(d.x, d.y, d.w, d.h);
        }
        s_bg = 3;
    }
    s_rtt_valid[s_slot] = s_rtt_scene && s_fbk;     /* the whole frame went to s_rtt */
    if (s_rtt_valid[s_slot]) { DcGpuDisplay d_; dc_gpu_display(&d_);
        s_rtt_stamp[s_slot] = stamp_of(s_ox, d_.w > 0 ? d_.w : 320, s_oy, d_.h > 0 ? d_.h : 240);
        int t = s_cur[s_slot]; s_cur[s_slot] = s_scr; s_scr = t; }
    if (s_rtt_scene) rtt_split();       /* nothing read the frame after all */
    if (s_rtt_hit) s_rtt_idle = 0;
    else if (s_rtt_want && ++s_rtt_idle > 30) s_rtt_want = 0;
    s_last_prims = s_prims;
    /* the next frame: light ones render to a texture (decided now, so that
       its first prim or fill already knows whether it clears) */
    { int light = s_prims <= SHADOW_MAX && !s_dark && !s_rtt_want && !s_soft_frames &&
                  (uint32_t)(s_frame - s_starved) > s_hold;
      s_fbk_next = light; }
#ifdef DC_SHLOG
    if (s_frame % 8 == 0) { char b[128]; snprintf(b, sizeof b, "[sh %u] dark=%d prims=%u cl=%u sh=%d tex=%u flat=%u big=%u semi=%u d15=%u\n", s_frame, s_dark, s_prims, s_shl_cl, s_shadow, s_shl[0], s_shl[1], s_shl[2], s_shl[3], s_shl[4]); dbgio_write_str(b); }
    memset(s_shl, 0, sizeof s_shl);
#endif
#ifdef DC_PVR_SCENELOG
    { DcGpuDisplay d_; dc_gpu_display(&d_); char b[128]; snprintf(b, sizeof b, "[sc %u] fbk%d/%d v%d%d at %d,%d prims %u bg %d disp %d,%d %dx%d en%d rtt%d\n", s_frame, s_fbk, s_fbk_next, s_rtt_valid[0], s_rtt_valid[1], s_ox, s_oy, s_prims, s_bg, d_.x, d_.y, d_.w, d_.h, d_.enabled, s_rtt_split); dbgio_write_str(b); }
#endif
    dc_cheats_draw();
#ifdef DC_PERFHUD
    hud_draw();
#endif
    ta_flush();
#ifndef DC_PVR_NO_DR
    if (s_defer) { s_defer = 2; if (pvr_check_ready() == 0) dq_flush(); }
    else
#endif
    { pvr_list_finish(); pvr_scene_finish(); }
    s_scene = 0;
    g_dc_pvr_stat[3]++;
#ifdef DC_PVR_LEND_TEST3
    if (s_fbk_next && !s_fbk) fbk_set(1);
#else
    if (s_fbk_next != s_fbk) fbk_set(s_fbk_next);
#endif
}

/* Show the VRAM display area as it is (software frames). */
static void show_vram_display(void)
{
    DcGpuDisplay d; dc_gpu_display(&d);
    if (!d.enabled || d.depth24) return;
    g_dc_sw_shown++;
#ifdef DC_SOFTLOG
    g_dc_softlog_shown[1]++;
#endif
    scene_open_ex(d.x, d.y, 1);
    blit(d.x, d.y, d.w, d.h);
    scene_close();
}

#ifdef DC_PVR_SCENELOG
static int s_rf_n, s_rf_dymin = 9999, s_rf_dymax = -9999, s_rf_dxmin = 9999, s_rf_dxmax = -9999, s_rf_ymin = 9999, s_rf_ymax = -9999;
#endif
static unsigned s_vbl_since_flip = ~0u >> 1;
static void dc_gpu_hw_flip_(void);
void dc_gpu_hw_flip(void) { DC_PHASE(DC_PH_PVR); dc_gpu_hw_flip_(); DC_PHASE_END(); }
static void dc_gpu_hw_flip_(void)
{
    s_vbl_since_flip = 0;
#ifdef DC_PVR_SCENELOG
    { static int lines; static unsigned flips; flips++;
      if (s_rf_n && lines < 400) { lines++; char b[128]; snprintf(b, sizeof b, "[rfs %u] n=%d dx=%d..%d dy=%d..%d y=%d..%d\n", flips, s_rf_n, s_rf_dxmin, s_rf_dxmax, s_rf_dymin, s_rf_dymax, s_rf_ymin, s_rf_ymax); dbgio_write_str(b); }
      s_rf_n = 0; s_rf_dymin = s_rf_dxmin = s_rf_ymin = 9999; s_rf_dymax = s_rf_dxmax = s_rf_ymax = -9999; }
#endif
    { DcGpuDisplay d; dc_gpu_display(&d); TRACE("[tr %u] flip disp=%d,%d\n", s_frame, d.x, d.y); }
    if (!g_dc_pvr_on) return;
    scene_close();
    if (s_soft_frames) { s_soft_frames--; show_vram_display(); }
}

/* 24-bit display (movies): the MDEC's frames are copied into VRAM as packed
   RGB888; convert the display area into a 512x256 RGB565 texture and show
   it full screen, whenever that VRAM changed. */
static pvr_ptr_t s_tex24;
static uint32_t s_gen24 = ~0u;
static uint32_t s_tex24_bg = ~0u;   /* the frame that last drew it as a background */
/* The background a frame starts from when the game restored it in VRAM (a
   copy of a kept picture: the prologue's map fly-over, every frame) goes
   through the movie texture, not two texture slots: those slots are few in
   a feedback frame, and the fly-over's eleven 8-bit pages left none, so it
   starved and went back to software. */
static int s_bg_pend, s_bg_wait, s_bgr[4];
static void bg_commit(void)
{
    if (!s_bg_pend) return;
    s_bg_pend = 0;
    if (s_bg_wait) PW_(1, pvr_wait_render_done());
    uint32_t* d = (uint32_t*)s_tex24;
    const uint32_t tx = (uint32_t)s_bgr[0] & 1023;
    const int w2 = (s_bgr[2] + 1) & ~1;
    for (int v = 0; v < s_bgr[3]; v++, d += 256) {
        const uint16_t* row = &g_dc_vram[(((uint32_t)s_bgr[1] + (uint32_t)v) & 511) << 10];
        for (int u = 0; u < w2; u += 2) {
            uint32_t c0 = row[(tx + (uint32_t)u) & 1023], c1 = row[(tx + (uint32_t)u + 1) & 1023];
            c0 = 0x8000 | ((c0 & 31) << 10) | (c0 & (31 << 5)) | ((c0 >> 10) & 31);
            c1 = 0x8000 | ((c1 & 31) << 10) | (c1 & (31 << 5)) | ((c1 >> 10) & 31);
            d[u >> 1] = c0 | c1 << 16;
        }
    }
}
static void blit_bg(int x, int y, int w, int h)
{
    if (w > 512 || h > 256 || w <= 0 || h <= 0) { blit(x, y, w, h); return; }
    if (!s_tex24) s_tex24 = pvr_mem_malloc(512 * 256 * 2);
    if (!s_tex24) { blit(x, y, w, h); return; }
    /* the last frame drew from it too: the PowerVR may still be at it, so
       the texels go in at the end of this frame (its render has long ended
       by then), before this frame is sent */
    s_bgr[0] = x; s_bgr[1] = y; s_bgr[2] = w; s_bgr[3] = h;
    s_bg_pend = 1; s_bg_wait = s_tex24_bg + 1u == s_frame;
    /* (a frame drawn in software too changes that VRAM as it goes: now) */
    if (!s_bg_wait || s_shadow) bg_commit();
    s_tex24_bg = s_frame;
    s_gen24 = ~0u;                  /* a 24-bit display converts it again */
    s_filter = 0;
    DcPrim p;
    memset(&p, 0, sizeof p);
    p.n = 4; p.tex = 1; p.raw = 1; p.depth = 3;
    send_header_ex(&p, s_tex24, PVR_TXRFMT_ARGB1555 | PVR_TXRFMT_NONTWIDDLED, 512, 256);
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = (float)(x + cx[k] * w - s_ox) * s_sx;
        vx.y = (float)(y + cy[k] * h - s_oy) * s_sy;
        vx.z = 1.0f;
        vx.u = (float)(cx[k] * w) * (1.0f / 512.0f);
        vx.v = (float)(cy[k] * h) * (1.0f / 256.0f);
        vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
    s_hdr_key = ~0u;
}
static void show_depth24(const DcGpuDisplay* d)
{
    int w = d->w > 512 ? 512 : d->w, h = d->h > 256 ? 256 : d->h;
    if (w <= 0 || h <= 0) return;
    /* only the lines the display range shows, centred, black around them */
    float y0 = 0.0f, y1 = 480.0f;
    if (d->vis_h > 0 && d->vis_h < h) {
        float sh = 480.0f * (float)d->vis_h / (float)d->h;
        y0 = (480.0f - sh) * 0.5f; y1 = y0 + sh; h = d->vis_h;
    }
    uint32_t gen = (uint32_t)d->x * 7u + (uint32_t)d->y * 131u + (uint32_t)w;
    int bx0 = (d->x & 1023) >> 6, bx1 = ((d->x + (w * 3 + 1) / 2 - 1) & 1023) >> 6;
    for (int y = 0; y < h; y += 16) {
        int by = ((d->y + y) & 511) >> 4;
        for (int bx = bx0;; bx = (bx + 1) & 15) { gen = gen * 33u + g_dc_vram_gen[by][bx]; if (bx == bx1) break; }
    }
    if (gen == s_gen24) return;
    /* a movie writes its frame a slice at a time: converted once it has
       stopped changing for a vblank, not again at every vblank meanwhile */
    static uint32_t last; static unsigned waited;
    if (gen != last && waited < 3) { last = gen; waited++; return; }
    last = gen; waited = 0;
    if (!s_tex24) s_tex24 = pvr_mem_malloc(512 * 256 * 2);
    if (!s_tex24) return;
    if (s_tex24_bg + 1u >= s_frame) PW_DONE(3);     /* the last frame's background */
    s_tex24_bg = ~0u;
    s_gen24 = gen;
    static uint16_t line[512] __attribute__((aligned(32)));
    int bytes = (w * 2 + 31) & ~31;
    for (int y = 0; y < h; y++) {
        const uint8_t* row = (const uint8_t*)&g_dc_vram[((d->y + y) & 511) << 10];
        int o = (d->x & 1023) * 2;
        /* pixels whose three bytes lie inside the VRAM line */
        int wv = o > 2045 ? 0 : (2045 - o) / 3 + 1; if (wv > w) wv = w; if (wv < 0) wv = 0;
        int x = 0;
        if (!(o & 3)) {
            /* four pixels from three aligned words */
            const uint32_t* q = (const uint32_t*)(row + o);
            uint32_t* l32 = (uint32_t*)line;
            for (; x + 4 <= wv; x += 4, q += 3) {
                uint32_t a = q[0], b = q[1], c = q[2];
                uint32_t p0 = ((a & 0xF8) << 8) | ((a >> 5) & 0x7E0) | ((a >> 19) & 0x1F);
                uint32_t p1 = ((a >> 16) & 0xF800) | ((b << 3) & 0x7E0) | ((b >> 11) & 0x1F);
                uint32_t p2 = ((b >> 8) & 0xF800) | ((b >> 21) & 0x7E0) | ((c >> 3) & 0x1F);
                uint32_t p3 = (c & 0xF800) | ((c >> 13) & 0x7E0) | (c >> 27);
                l32[x >> 1] = p0 | (p1 << 16);
                l32[(x >> 1) + 1] = p2 | (p3 << 16);
            }
            o += x * 3;
        }
        for (; x < wv; x++, o += 3)
            line[x] = (uint16_t)(((row[o] & 0xF8) << 8) | ((row[o + 1] & 0xFC) << 3) | (row[o + 2] >> 3));
        for (; x < w; x++) line[x] = 0;
        sq_cpy((uint8_t*)s_tex24 + y * 1024, line, (size_t)bytes);
    }
    scene_open_ex(d->x, d->y, 1);
    DcPrim p; memset(&p, 0, sizeof p);
    p.n = 4; p.tex = 1; p.raw = 1; p.depth = 3;
#ifndef DC_PVR_NO_FILTER
    s_filter = 1;        /* movies are shown at twice their size: smoothed */
#endif
    send_header_ex(&p, s_tex24, PVR_TXRFMT_RGB565 | PVR_TXRFMT_NONTWIDDLED, 512, 256);
    s_filter = 0;
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = (float)(cx[k] * 640); vx.y = cy[k] ? y1 : y0; vx.z = 1.0f;
        vx.u = (float)(cx[k] * w) * (1.0f / 512.0f);
        vx.v = (float)(cy[k] * h) * (1.0f / 256.0f);
        vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
    s_prims = 0;
    scene_close();
}

/* A frame of a converted movie (dc_host_kos.c plays them): planar YCbCr
   4:2:0 (studio range, BT.601) into the 24-bit texture as RGB565, shown at
   twice its size, centred. */
static int16_t s_yuv_rv[256], s_yuv_gu[256], s_yuv_gv[256], s_yuv_bu[256], s_yuv_y[256];
static uint8_t s_yuv_clip[1024];
void dc_gpu_pvr_movie_frame(const uint8_t* yp, const uint8_t* cbp, const uint8_t* crp,
                            int w, int h, int ys, int cs)
{
    if (!g_dc_pvr_on) return;
    if (!s_tex24) s_tex24 = pvr_mem_malloc(512 * 256 * 2);
    if (!s_tex24) return;
    if (!s_yuv_clip[1023]) {
        for (int i = 0; i < 256; i++) {
            const int c = i - 128;
            s_yuv_rv[i] = (int16_t)((c * 1634 + 512) >> 10);      /* 1.596 */
            s_yuv_gu[i] = (int16_t)((c * 401 + 512) >> 10);       /* 0.392 */
            s_yuv_gv[i] = (int16_t)((c * 833 + 512) >> 10);       /* 0.813 */
            s_yuv_bu[i] = (int16_t)((c * 2066 + 512) >> 10);      /* 2.017 */
            s_yuv_y[i] = (int16_t)(((i - 16) * 1192 + 512) >> 10); /* 1.164 */
        }
        for (int i = 0; i < 1024; i++) { int v = i - 384; s_yuv_clip[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v); }
    }
    if (w > 512) w = 512;
    if (h > 256) h = 256;
    /* The movie can start while the game is half way through a frame (the
       CD command that starts it may come from an interrupt callback): end
       that scene first. Opening a new one on top of an unfinished list left
       the PowerVR's TA waiting for a list end forever (no picture again until
       a reset). */
    scene_close();
    PW_DONE(3);             /* the last frame may still be drawn from it */
#ifndef DC_PVR_SOFT_YUV
    /* The PowerVR's YUV converter does the colour conversion: the planes go
       in as 16x16 macroblocks (U 8x8, V 8x8, then Y as four 8x8 blocks)
       through the store queues to the TA's YUV input and come out as a
       YUV422 texture. Rows of blocks are padded to the 512-texel texture
       width with dummy blocks. The TA takes them in order, so the frame's
       polygon (sent after) sees the finished texture. */
    const int bw = (w + 15) >> 4, bh = (h + 15) >> 4;
    PVR_SET(PVR_YUV_ADDR, ((uint32_t)(uintptr_t)s_tex24) & 0xFFFFFF);
    PVR_SET(PVR_YUV_CFG, ((uint32_t)(bh - 1) << 8) | (512 / 16 - 1));
    (void)PVR_GET(PVR_YUV_CFG);
    {
        uint32_t* d = sq_lock((void*)PVR_TA_YUV_CONV);
        unsigned q = 0;     /* which half of the store queues is next */
        for (int by = 0; by < bh; by++) {
            for (int bx = 0; bx < bw; bx++) {
                /* 384 bytes = 12 queue flushes of 32 bytes (4 rows of 8) */
                const uint8_t* pl[2] = { cbp + by * 8 * cs + bx * 8, crp + by * 8 * cs + bx * 8 };
                for (int c = 0; c < 2; c++)
                    for (int r = 0; r < 8; r += 4) {
                        for (int k = 0; k < 4; k++) {
                            const uint32_t* s_ = (const uint32_t*)(pl[c] + (r + k) * cs);
                            d[q + k * 2] = s_[0]; d[q + k * 2 + 1] = s_[1];
                        }
                        sq_flush(d + q); q ^= 8;
                    }
                for (int b = 0; b < 4; b++) {
                    const uint8_t* yb = yp + (by * 16 + (b >> 1) * 8) * ys + bx * 16 + (b & 1) * 8;
                    for (int r = 0; r < 8; r += 4) {
                        for (int k = 0; k < 4; k++) {
                            const uint32_t* s_ = (const uint32_t*)(yb + (r + k) * ys);
                            d[q + k * 2] = s_[0]; d[q + k * 2 + 1] = s_[1];
                        }
                        sq_flush(d + q); q ^= 8;
                    }
                }
            }
            for (int n = (512 / 16 - bw) * 12; n > 0; n--) {
                for (int k = 0; k < 8; k++) d[q + k] = 0;
                sq_flush(d + q); q ^= 8;
            }
        }
        sq_wait();
        sq_unlock();
    }
    const uint32_t tfmt = PVR_TXRFMT_YUV422 | PVR_TXRFMT_NONTWIDDLED;
#else
    static uint16_t line[2][512] __attribute__((aligned(32)));
    const uint8_t* cl = s_yuv_clip + 384;
    const int bytes = (w * 2 + 31) & ~31;
    for (int y = 0; y < h; y += 2) {
        const uint8_t* cb = cbp + (y >> 1) * cs;
        const uint8_t* cr = crp + (y >> 1) * cs;
        for (int k = 0; k < 2; k++) {
            const uint8_t* yr = yp + (y + k) * ys;
            uint16_t* o = line[k];
            for (int x = 0; x < w; x += 2) {
                const int u = cb[x >> 1], v = cr[x >> 1];
                const int rv = s_yuv_rv[v], g = s_yuv_gu[u] + s_yuv_gv[v], bu = s_yuv_bu[u];
                int l = s_yuv_y[yr[x]];
                o[x] = (uint16_t)((cl[l + rv] >> 3) << 11 | (cl[l - g] >> 2) << 5 | cl[l + bu] >> 3);
                l = s_yuv_y[yr[x + 1]];
                o[x + 1] = (uint16_t)((cl[l + rv] >> 3) << 11 | (cl[l - g] >> 2) << 5 | cl[l + bu] >> 3);
            }
            sq_cpy((uint8_t*)s_tex24 + (y + k) * 1024, o, (size_t)bytes);
        }
    }
    const uint32_t tfmt = PVR_TXRFMT_RGB565 | PVR_TXRFMT_NONTWIDDLED;
#endif
    scene_open_ex(0, 0, 1);
    DcPrim p; memset(&p, 0, sizeof p);
    p.n = 4; p.tex = 1; p.raw = 1; p.depth = 3;
#ifndef DC_PVR_NO_FILTER
    s_filter = 1;
#endif
    send_header_ex(&p, s_tex24, tfmt, 512, 256);
    s_filter = 0;
    const float sw = (float)(w * 2), sh = (float)(h * 2);
    const float x0 = (640.0f - sw) * 0.5f, y0 = (480.0f - sh) * 0.5f;
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = x0 + (float)cx[k] * sw; vx.y = y0 + (float)cy[k] * sh; vx.z = 1.0f;
        vx.u = (float)(cx[k] * w) * (1.0f / 512.0f);
        vx.v = (float)(cy[k] * h) * (1.0f / 256.0f);
        vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
    s_prims = 0;
    scene_close();
    s_gen24 = ~0u;
}

/* Called every VBlank: a game that draws without flipping still gets
   its picture shown. */
static void dc_gpu_pvr_vblank_(void);
void dc_gpu_pvr_vblank(void) { DC_PHASE(DC_PH_PVR); dc_gpu_pvr_vblank_(); DC_PHASE_END(); }
static void dc_gpu_pvr_vblank_(void)
{
    { DcGpuDisplay d; dc_gpu_display(&d);
      if (d.enabled && d.depth24) { if (!s_scene) show_depth24(&d); return; }
      s_gen24 = ~0u; }
    static unsigned soft_vbl;
    /* only for games that do not flip: a slow frame of a flipping game is
       still being drawn */
    if (s_vbl_since_flip < 1000) s_vbl_since_flip++;
#ifdef DC_PVR_TEXSTAT
    { static unsigned n; if (++n >= 600) { n = 0; char b[200];
      snprintf(b, sizeof b, "[tex] 4bit %u+%u 8bit %u+%u 15bit %u+%u vram %u+%u (new+refresh) pal pages %u banks %u fallback/bands %u (page4 %u page8 %u bank4 %u bank8 %u)\n",
               s_tstat[0][0], s_tstat[0][1], s_tstat[1][0], s_tstat[1][1], s_tstat[2][0], s_tstat[2][1], s_tstat[3][0], s_tstat[3][1],
               s_pstat[0], s_pstat[1], s_pstat[2], s_pstat[3], s_pstat[4], s_pstat[5], s_pstat[6]);
      dbgio_write_str(b);
      snprintf(b, sizeof b, "[clut] max distinct per frame: 4-bit %d 8-bit %d\n", s_cl_max[0], s_cl_max[1]);
      s_cl_max[0] = s_cl_max[1] = 0;
      dbgio_write_str(b); memset(s_tstat, 0, sizeof s_tstat); memset(s_pstat, 0, sizeof s_pstat); } }
#endif
#ifndef DC_PVR_NO_DR
    if (s_defer && pvr_check_ready() == 0) dq_flush();
#endif
    if (s_scene && s_prims && ++s_vblanks_open >= 4 && s_vbl_since_flip > 120) scene_close();
    /* software frames in a game that does not flip */
    if (s_soft_frames && !s_scene && ++soft_vbl >= 4) { soft_vbl = 0; show_vram_display(); }
}

/* Is this drawing area the frame buffer being built? */
static int frame_area_(int x0, int y0, int x1, int y1);
static int frame_area(int x0, int y0, int x1, int y1)
{
    /* asked several times for each primitive, with the same drawing area */
    static uint32_t c_key = ~0u; static int c_x0, c_y0, c_x1, c_y1, c_r;
    const uint32_t k = dc_gpu_disp_key();
    if (k != c_key || x0 != c_x0 || y0 != c_y0 || x1 != c_x1 || y1 != c_y1) {
        c_key = k; c_x0 = x0; c_y0 = y0; c_x1 = x1; c_y1 = y1; c_r = frame_area_(x0, y0, x1, y1);
    }
    return c_r;
}
static int frame_area_(int x0, int y0, int x1, int y1)
{
    DcGpuDisplay d; dc_gpu_display(&d);
    if (!d.enabled || d.depth24) return 0;
    int w = x1 - x0 + 1, h = y1 - y0 + 1;
    return w * 4 >= d.w * 3 && h * 4 >= d.h * 3 && w * 4 <= d.w * 5 && h * 4 <= d.h * 5;
}

#ifdef DC_PRIMLOG
static char s_plring[4096][192] __attribute__((used)); static unsigned s_plnl;
static char* pl_line(void) { if (!s_plnl) memcpy(s_plring[0], "PLRING>>", 8); s_plnl++; return s_plring[1 + s_plnl % 4095]; }
#endif
/* ---- primitives --------------------------------------------------------- */
static void send_header(const DcPrim* p, pvr_ptr_t tex)
{
    int tw = 256, th = 256;
    if (p->depth != 3) { tw = win_w(p); th = win_h(p); }
    send_header_ex(p, tex, PVR_TXRFMT_ARGB1555 | PVR_TXRFMT_NONTWIDDLED, tw, th);
}
#define NHDR 64
typedef struct { pvr_poly_hdr_t h; pvr_ptr_t tex; uint32_t fmt, fl, valid; } HdrEnt;
static HdrEnt s_hdrc[NHDR] __attribute__((aligned(32)));
static void send_header_ex(const DcPrim* p, pvr_ptr_t tex, uint32_t fmt, int tw, int th)
{
    /* Compiled headers are kept by their exact inputs: building one with
       KOS (context, compile) was ~2% of a 3D scene. The last one sent is
       not sent again. */
    const uint32_t fl = (uint32_t)(p->tex != 0) | (uint32_t)(p->semi != 0) << 1 | (uint32_t)(p->semi_mode & 7) << 2 |
                        (uint32_t)(p->gouraud != 0) << 5 | (uint32_t)(s_filter != 0) << 6 |
                        (uint32_t)(tw & 2047) << 8 | (uint32_t)(th & 2047) << 20;   /* sizes up to 1024 */
    const uint32_t key = (uint32_t)(uintptr_t)tex ^ fl * 0x9E3779B1u ^ fmt * 0x85EBCA6Bu;
    HdrEnt* he = &s_hdrc[(key ^ key >> 11 ^ key >> 23) & (NHDR - 1)];
    const int same = he->valid && he->tex == tex && he->fmt == fmt && he->fl == fl;
    if (same && key == s_hdr_key) return;     /* same key, same slot: this tuple was the last sent */
    s_hdr_key = key;
    if (same) { ta_put(&he->h, sizeof he->h); return; }
    pvr_poly_cxt_t c;
    if (p->tex) {
        pvr_poly_cxt_txr(&c, PVR_LIST_TR_POLY, fmt, tw, th, tex, s_filter ? PVR_FILTER_BILINEAR : PVR_FILTER_NONE);
        c.txr.env = PVR_TXRENV_MODULATEALPHA;
    } else {
        pvr_poly_cxt_col(&c, PVR_LIST_TR_POLY);
    }
    c.gen.shading = p->gouraud;
    c.gen.culling = PVR_CULLING_NONE;
    c.depth.comparison = PVR_DEPTHCMP_ALWAYS;
    c.depth.write = false;
    c.blend.src = PVR_BLEND_SRCALPHA; c.blend.dst = PVR_BLEND_INVSRCALPHA;
    if (p->semi) {
        switch (p->semi_mode) {
        case 1: case 3: c.blend.src = PVR_BLEND_SRCALPHA; c.blend.dst = PVR_BLEND_ONE; break;
        case 2: c.blend.src = PVR_BLEND_ZERO; c.blend.dst = PVR_BLEND_INVDESTCOLOR; break;  /* dst*(1-src) */
        case 4: c.blend.src = PVR_BLEND_INVDESTCOLOR; c.blend.dst = PVR_BLEND_ZERO; break;  /* white: 1-dst */
        case 5: c.blend.src = PVR_BLEND_SRCALPHA; c.blend.dst = PVR_BLEND_ONE; break;       /* add */
        default: break;
        }
    }
    pvr_poly_compile(&he->h, &c);
    he->valid = 1; he->tex = tex; he->fmt = fmt; he->fl = fl;
    ta_put(&he->h, sizeof he->h);
}

static inline uint32_t colour(const DcPrim* p, const DcPrimVtx* v, uint32_t a)
{
    int r = v->r, g = v->g, b = v->b;
    if (p->tex) {
        if (p->raw) r = g = b = 255;
        else { r = r >= 128 ? 255 : r * 2; g = g >= 128 ? 255 : g * 2; b = b >= 128 ? 255 : b * 2; }
    }
    return a << 24 | (uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)b;
}


static int overlaps(int ax, int ay, int aw, int ah, int bx, int by, int bw, int bh)
{
    return ax < bx + bw && bx < ax + aw && ay < by + bh && by < ay + ah;
}

/* The VRAM rectangle a primitive's texels come from. */
static void tex_rect(const DcPrim* p, int* x, int* y, int* w, int* h)
{
    int u0 = p->v[0].u, u1 = u0, v0 = p->v[0].v, v1 = v0;
    for (int k = 1; k < p->n; k++) {
        u0 = p->v[k].u < u0 ? p->v[k].u : u0; u1 = p->v[k].u > u1 ? p->v[k].u : u1;
        v0 = p->v[k].v < v0 ? p->v[k].v : v0; v1 = p->v[k].v > v1 ? p->v[k].v : v1;
    }
    if (win_w(p) < 256) { u0 = p->tw_u0; u1 = p->tw_u0 + win_w(p) - 1; }
    if (win_h(p) < 256) { v0 = p->tw_v0; v1 = p->tw_v0 + win_h(p) - 1; }
    u0 = u0 < 0 ? 0 : u0; u1 = u1 > 255 ? 255 : u1; v0 = v0 < 0 ? 0 : v0; v1 = v1 > 255 ? 255 : v1;
    int sh = p->depth == 0 ? 2 : p->depth == 1 ? 1 : 0;
    *x = (int)p->tp_x + (u0 >> sh); *w = (u1 >> sh) - (u0 >> sh) + 1;
    *y = (int)p->tp_y + v0; *h = v1 - v0 + 1;
}

/* Does this primitive sample a frame buffer (the displayed one or the one
   being drawn)? */
static int reads_frame(const DcPrim* p)
{
    if (!p->tex) return 0;
    DcGpuDisplay d; dc_gpu_display(&d);
    int tx, ty, tw, th; tex_rect(p, &tx, &ty, &tw, &th);
    /* the displayed buffer is as tall as the one being drawn (the display
       range often shows a few more lines) */
    int fh = p->clip_y1 - p->clip_y0 + 1 < d.h ? p->clip_y1 - p->clip_y0 + 1 : d.h;
    return overlaps(tx, ty, tw, th, d.x, d.y, d.w, fh) ||
           overlaps(tx, ty, tw, th, p->clip_x0, p->clip_y0,
                    p->clip_x1 - p->clip_x0 + 1, p->clip_y1 - p->clip_y0 + 1);
}

/* Does this primitive texture from the frame being built? */
static int reads_scene(const DcPrim* p)
{
    if (!p->tex || !s_scene) return 0;
    DcGpuDisplay d; dc_gpu_display(&d);
    int tx, ty, tw, th; tex_rect(p, &tx, &ty, &tw, &th);
    int fh = p->clip_y1 - p->clip_y0 + 1 < d.h ? p->clip_y1 - p->clip_y0 + 1 : d.h;
    return overlaps(tx, ty, tw, th, s_ox, s_oy, d.w, fh);
}

/* Could the texture page touch a frame at all? Most pages sit away from
   the frame buffers: then the exact texel rectangle is not needed. */
static int page_near_frame(const DcPrim* p)
{
    if (!p->tex) return 0;
    DcGpuDisplay d; dc_gpu_display(&d);
    const int pw = p->depth == 0 ? 64 : p->depth == 1 ? 128 : 256;
    const int tx = (int)p->tp_x, ty = (int)p->tp_y;
    return overlaps(tx, ty, pw, 256, d.x, d.y, d.w, d.h) ||
           overlaps(tx, ty, pw, 256, p->clip_x0, p->clip_y0, p->clip_x1 - p->clip_x0 + 1, p->clip_y1 - p->clip_y0 + 1) ||
           (s_scene && overlaps(tx, ty, pw, 256, s_ox, s_oy, d.w, d.h)) ||
           tx + pw > 1024;     /* wraps around */
}

/* Sutherland-Hodgman against one edge of the clip rectangle. */
static int clip_edge(const pvr_vertex_t* in, int n, pvr_vertex_t* out, int axis, float lim, int keep_ge)
{
    int m = 0;
    for (int i = 0; i < n; i++) {
        const pvr_vertex_t* a = &in[i];
        const pvr_vertex_t* b = &in[(i + 1) % n];
        float va = axis ? a->y : a->x, vb = axis ? b->y : b->x;
        int ia = keep_ge ? va >= lim : va <= lim, ib = keep_ge ? vb >= lim : vb <= lim;
        if (ia) out[m++] = *a;
        if (ia != ib) {
            float t = (lim - va) / (vb - va);
            pvr_vertex_t c = *a;
            c.x = a->x + (b->x - a->x) * t; c.y = a->y + (b->y - a->y) * t;
            c.u = a->u + (b->u - a->u) * t; c.v = a->v + (b->v - a->v) * t;
            uint32_t col = 0;
            for (int sh = 0; sh < 32; sh += 8) {
                int ca = (int)(a->argb >> sh & 255), cb = (int)(b->argb >> sh & 255);
                col |= (uint32_t)((int)(ca + (cb - ca) * t + 0.5f) & 255) << sh;
            }
            c.argb = col;
            out[m++] = c;
        }
    }
    return m;
}

/* A primitive's vertices (strip order), clipped to xf's rectangle, moved by
   xf's offset and sent as a strip. */
static void emit_clipped(const pvr_vertex_t* v, int n, const Xf* xf)
{
    pvr_vertex_t a[12], b[12];
    if (n == 4) { a[0] = v[0]; a[1] = v[1]; a[2] = v[3]; a[3] = v[2]; }
    else for (int i = 0; i < n; i++) a[i] = v[i];
    n = clip_edge(a, n, b, 0, xf->cx0, 1); if (n < 3) return;
    n = clip_edge(b, n, a, 0, xf->cx1, 0); if (n < 3) return;
    n = clip_edge(a, n, b, 1, xf->cy0, 1); if (n < 3) return;
    n = clip_edge(b, n, a, 1, xf->cy1, 0); if (n < 3) return;
    pvr_vertex_t o[12] __attribute__((aligned(32)));
    int lo = 1, hi = n - 1, k = 0;
    o[k++] = a[0];
    while (lo <= hi) { o[k++] = a[lo++]; if (lo <= hi) o[k++] = a[hi--]; }
    for (int i = 0; i < k; i++) {
        o[i].flags = i == k - 1 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        o[i].x += xf->dx; o[i].y += xf->dy;
    }
    ta_put(o, (size_t)k * 32);
}

/* Send a primitive: its header and vertices. rtt: it samples s_rtt, with
   (atx, aty) as its texture page's place in the frame. */
static void emit_prim1(const DcPrim* p, int rtt, int atx, int aty, const Xf* xf);
/* Subtractive blending (mode 2, B - F: the dark dialog windows) has no
   PowerVR blend mode: invert what is behind the primitive, add F, invert
   back: 1 - ((1 - B) + F) = B - F, clamped at 0 like the PlayStation. */
static void emit_prim(const DcPrim* p, int rtt, int atx, int aty, const Xf* xf)
{
    if (!p->semi || p->semi_mode != 2) { emit_prim1(p, rtt, atx, aty, xf); return; }
    DcPrim q = *p;
    q.tex = 0; q.semi_mode = 4; q.gouraud = 0;
    for (int k = 0; k < q.n; k++) q.v[k].r = q.v[k].g = q.v[k].b = 255;
    DcPrim a = *p; a.semi_mode = 5;
    /* textured: only STP texels are subtracted, the others are drawn opaque */
    const int split = p->tex && !rtt;
    /* untextured windows (dialogs): half as dark, as asked, lighter than
       the PlayStation's B - F; whole-screen ones (the title menu's
       dimming, fades) as they are */
    int wx0 = p->v[0].x, wx1 = wx0, wy0 = p->v[0].y, wy1 = wy0;
    for (int k = 1; k < p->n; k++) {
        wx0 = p->v[k].x < wx0 ? p->v[k].x : wx0; wx1 = p->v[k].x > wx1 ? p->v[k].x : wx1;
        wy0 = p->v[k].y < wy0 ? p->v[k].y : wy0; wy1 = p->v[k].y > wy1 ? p->v[k].y : wy1;
    }
    if (!p->tex && (wx1 - wx0 < 300 || wy1 - wy0 < 200)) for (int k = 0; k < a.n; k++) { a.v[k].r >>= 1; a.v[k].g >>= 1; a.v[k].b >>= 1; }
    emit_prim1(&q, 0, atx, aty, xf);
    s_clmask = split;
    emit_prim1(&a, rtt, atx, aty, xf);
    s_clmask = 0;
    emit_prim1(&q, 0, atx, aty, xf);
    if (split) { DcPrim o = *p; o.semi = 0; s_clmask = 2; emit_prim1(&o, 0, atx, aty, xf); s_clmask = 0; }
}
static void emit_prim1(const DcPrim* p, int rtt, int atx, int aty, const Xf* xf)
{
    s_filter = 0;
#ifndef DC_PVR_NO_FILTER
    if (p->tex && !rtt) {
        /* 2D art: an upright rectangle (corners in any order, mirrored or
           not), at any scale: portraits, and field characters, which are
           sprites scaled with distance. Only 3D surfaces are smoothed. */
        int flat = p->n == 4;
        if (flat) {
            int x0 = p->v[0].x, x1 = x0, y0 = p->v[0].y, y1 = y0, u0 = p->v[0].u, u1 = u0, v0 = p->v[0].v, v1 = v0;
            for (int k = 1; k < 4; k++) {
                const DcPrimVtx* v = &p->v[k];
                x0 = v->x < x0 ? v->x : x0; x1 = v->x > x1 ? v->x : x1; y0 = v->y < y0 ? v->y : y0; y1 = v->y > y1 ? v->y : y1;
                u0 = v->u < u0 ? v->u : u0; u1 = v->u > u1 ? v->u : u1; v0 = v->v < v0 ? v->v : v0; v1 = v->v > v1 ? v->v : v1;
            }
            for (int k = 0; k < 4 && flat; k++)
                flat = (p->v[k].x == x0 || p->v[k].x == x1) && (p->v[k].y == y0 || p->v[k].y == y1);
        }
        s_filter = !flat;
    }
#endif
    pvr_ptr_t tex = 0;
    s_tile = 0;
    if (rtt) send_header_ex(p, s_rtt, RTT_FMT, RTT_W, RTT_H);
    else {
        int done = 0;
        if (p->tex && p->depth <= 1 && win_w(p) == 256 && win_h(p) == 256 && (p->depth ? s_npage8 : s_npage)) {
            pvr_ptr_t pg = page4_for(p);
            int bank = pg ? bank_for(p) : -1;
#ifdef DC_PVR_TEXSTAT
            if (!pg) s_pstat[3 + p->depth]++; else if (bank < 0) s_pstat[5 + p->depth]++;
#endif
            if (bank >= 0) {
                send_header_ex(p, pg, p->depth ? PVR_TXRFMT_PAL8BPP | PVR_TXRFMT_8BPP_PAL(bank) | PVR_TXRFMT_TWIDDLED
                                               : PVR_TXRFMT_PAL4BPP | PVR_TXRFMT_4BPP_PAL(bank) | PVR_TXRFMT_TWIDDLED, 256, 256);
                done = 1;
            }
#ifdef DC_PVR_TEXSTAT
            else s_pstat[2]++;
#endif
        }
        if (!done) {
            tex = p->tex ? texture_for(p) : 0;
            if (s_tile) send_header_ex(p, tex, PVR_TXRFMT_ARGB1555 | PVR_TXRFMT_NONTWIDDLED, s_tile, s_tile);
            else send_header(p, tex);
        }
#ifdef DC_PRIMLOG
        if (s_frame % 30 == 0 && p->tex && !done && win_w(p) < 256) {
            const volatile uint16_t* t = (const volatile uint16_t*)tex; char* b = pl_line(); int o = 0;
            o += snprintf(b, 192, "[tx %u #%u] tex%08x m%d s%d/%d tw%d,%d@%d,%d hdr%08x:", s_frame, s_plnl, (unsigned)(uintptr_t)tex, s_clmask, p->semi, p->semi_mode, p->tw_w, p->tw_h, p->tw_u0, p->tw_v0, s_hdr_key);
            for (int i = 0; i < 16 && o < 180; i++) o += snprintf(b + o, 192 - o, "%04x", t[i]);
        }
#endif
    }
    uint32_t a = 255;
    if (p->semi) a = p->semi_mode == 0 ? 128 : p->semi_mode == 3 ? 64 : 255;
    Xf own;
    if (!xf) {
        /* the PowerVR draws the whole screen: a primitive reaching out of
           its drawing area (the heat haze's tiles below a 224-line frame)
           is cut to it */
        int minx = p->v[0].x, maxx = minx, miny = p->v[0].y, maxy = miny;
        for (int k = 1; k < p->n; k++) {
            minx = p->v[k].x < minx ? p->v[k].x : minx; maxx = p->v[k].x > maxx ? p->v[k].x : maxx;
            miny = p->v[k].y < miny ? p->v[k].y : miny; maxy = p->v[k].y > maxy ? p->v[k].y : maxy;
        }
        /* edges of the screen cut it anyway */
        static float c_sx = -1.0f, c_sy = -1.0f; static int c_wx, c_wy;
        if (s_sx != c_sx || s_sy != c_sy) { c_sx = s_sx; c_sy = s_sy; c_wx = (int)(640.0f / s_sx + 0.5f); c_wy = (int)(480.0f / s_sy + 0.5f); }
        const int sx1 = s_ox + c_wx, sy1 = s_oy + c_wy;
        if ((minx < p->clip_x0 && p->clip_x0 > s_ox) || (miny < p->clip_y0 && p->clip_y0 > s_oy) ||
            (maxx > p->clip_x1 + 1 && p->clip_x1 + 1 < sx1) || (maxy > p->clip_y1 + 1 && p->clip_y1 + 1 < sy1)) {
            own.dx = own.dy = 0;
            own.cx0 = (float)(p->clip_x0 - s_ox) * s_sx; own.cx1 = (float)(p->clip_x1 + 1 - s_ox) * s_sx;
            own.cy0 = (float)(p->clip_y0 - s_oy) * s_sy; own.cy1 = (float)(p->clip_y1 + 1 - s_oy) * s_sy;
            xf = &own;
        }
    }
    pvr_vertex_t vb[4];
#ifdef DC_PVR_NO_DR
    if (!xf && s_ta_n + p->n * 32 > TA_BUF) ta_flush();
    pvr_vertex_t* o = xf ? vb : (pvr_vertex_t*)(s_ta + s_ta_n);
#endif
    float su, sv, bu = 0, bv = 0;
    if (rtt) {
        su = s_sx * (1.0f / RTT_W); sv = s_sy * (1.0f / RTT_H);
        bu = (float)(atx - s_ox) * su; bv = (float)(aty - s_oy) * sv;
    } else {
        static float inv[257]; if (inv[1] == 0.0f) for (int i = 1; i <= 256; i++) inv[i] = 1.0f / (float)i;
        su = inv[s_tile ? s_tile : win_w(p)]; sv = inv[s_tile ? s_tile : win_h(p)];
    }
    const float fox = (float)s_ox, foy = (float)s_oy;
    /* Filtered: the texture is the whole 256x256 page, so at a primitive's
       edge the filter would blend in the next texel, which belongs to another
       tile (often transparent black): dark seams between ground polygons.
       Pull the outermost texel coordinates in by half a texel. */
    int fu0 = 0, fu1 = -1, fv0 = 0, fv1 = -1;
    if (s_filter && p->tex && !rtt) {
        fu0 = fu1 = p->v[0].u; fv0 = fv1 = p->v[0].v;
        for (int k = 1; k < p->n; k++) {
            fu0 = p->v[k].u < fu0 ? p->v[k].u : fu0; fu1 = p->v[k].u > fu1 ? p->v[k].u : fu1;
            fv0 = p->v[k].v < fv0 ? p->v[k].v : fv0; fv1 = p->v[k].v > fv1 ? p->v[k].v : fv1;
        }
    }
    /* Mirrored 2D art (window corners and right edges drawn with the
       texture flipped): the PlayStation takes a pixel's texel at its
       top-left corner, the PowerVR at its centre, which on a decreasing
       coordinate lands one texel further: start that axis a texel up. */
    float mu = 0.0f, mv = 0.0f;
    if (p->tex && !rtt && !s_filter) {
        const DcPrimVtx *a0 = &p->v[0], *a1 = &p->v[1], *a2 = &p->v[2];
        const float ex1 = (float)(a1->x - a0->x), ey1 = (float)(a1->y - a0->y);
        const float ex2 = (float)(a2->x - a0->x), ey2 = (float)(a2->y - a0->y);
        const float det = ex1 * ey2 - ex2 * ey1;
        if (det != 0.0f) {
            const float du1 = (float)(a1->u - a0->u), du2 = (float)(a2->u - a0->u);
            const float dv1 = (float)(a1->v - a0->v), dv2 = (float)(a2->v - a0->v);
            const float dudx = (du1 * ey2 - du2 * ey1) / det, dvdy = (dv2 * ex1 - dv1 * ex2) / det;
            if (dudx < -0.01f) mu = 0.99f;
            if (dvdy < -0.01f) mv = 0.99f;
        }
    }
    for (int k = 0; k < p->n; k++) {
#ifdef DC_PVR_NO_DR
        pvr_vertex_t* const o = xf ? &vb[k] : (pvr_vertex_t*)(s_ta + s_ta_n) + k;
#else
        pvr_vertex_t* o = xf ? &vb[k] : 0;
        int dq = 0;
        if (!xf && s_defer) { o = (pvr_vertex_t*)dq_slot(); dq = o != 0; }
        if (!o) o = (pvr_vertex_t*)pvr_dr_target();   /* written straight to the TA */
#endif
        const DcPrimVtx* v = &p->v[k];
        o->flags = k == p->n - 1 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        o->x = ((float)v->x - fox) * s_sx;
        o->y = ((float)v->y - foy) * s_sy;
        o->z = 1.0f;
        float tu = (float)v->u + mu, tv = (float)v->v + mv;
        if (fu1 - fu0 >= 2) tu += v->u == fu0 ? 0.5f : v->u == fu1 ? -0.5f : 0.0f;
        if (fv1 - fv0 >= 2) tv += v->v == fv0 ? 0.5f : v->v == fv1 ? -0.5f : 0.0f;
        o->u = tu * su + bu;
        o->v = tv * sv + bv;
        o->argb = colour(p, v, a);
        o->oargb = 0;
#ifndef DC_PVR_NO_DR
        if (!xf && !dq) pvr_dr_commit(o);
#endif
    }
#ifdef DC_PVR_NO_DR
    if (!xf) s_ta_n += p->n * 32;
#endif
    if (xf) emit_clipped(vb, p->n, xf);
}

int dc_cheats_prim(const DcPrim* p, DcPrim* q);
void dc_cheats_draw(void);
#ifdef DC_SOFTLOG
/* Diagnostic: which prims still go to software, and why. [0] shadowed light
   frame, [1] software frames (frame buffer read as a texture), [2] drawn
   outside the frame buffer (into VRAM), [3] other declined; count and box
   area of each, read by dc_host_kos.c. Also scenes and software frames shown. */
static int hw_prim_(const DcPrim* p);
int dc_gpu_hw_prim(const DcPrim* p)
{
    const unsigned sf = s_soft_frames;
    const int r = hw_prim_(p);
    if (r == 1) return r;
    int x0 = p->v[0].x, x1 = x0, y0 = p->v[0].y, y1 = y0;
    for (int k = 1; k < p->n; k++) { x0 = p->v[k].x < x0 ? p->v[k].x : x0; x1 = p->v[k].x > x1 ? p->v[k].x : x1; y0 = p->v[k].y < y0 ? p->v[k].y : y0; y1 = p->v[k].y > y1 ? p->v[k].y : y1; }
    x0 = x0 < p->clip_x0 ? p->clip_x0 : x0; x1 = x1 > p->clip_x1 ? p->clip_x1 : x1;
    y0 = y0 < p->clip_y0 ? p->clip_y0 : y0; y1 = y1 > p->clip_y1 ? p->clip_y1 : y1;
    const unsigned ar = x1 >= x0 && y1 >= y0 ? (unsigned)(x1 - x0 + 1) * (unsigned)(y1 - y0 + 1) : 0;
    const int k = r == 2 ? 0 : (sf || s_soft_frames) ? 1 : !frame_area(p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1) ? 2 : 3;
    g_dc_softlog[k][0]++; g_dc_softlog[k][1] += ar;
    return r;
}
static int hw_prim_(const DcPrim* p)
#else
int dc_gpu_hw_prim(const DcPrim* p)
#endif
{
    if (!g_dc_pvr_on) return 0;
    DcPrim cq;                  /* the title's cheats entry moves a few sprites */
    if (dc_cheats_prim(p, &cq)) p = &cq;
#ifdef DC_PRIMLOG
    /* window prims, kept in RAM (a ring of lines after a marker) for a RAM dump */
    if (s_frame % 30 == 0) {
        int x0 = p->v[0].x, x1 = x0, y0 = p->v[0].y, y1 = y0;
        for (int k = 1; k < p->n; k++) { x0 = p->v[k].x < x0 ? p->v[k].x : x0; x1 = p->v[k].x > x1 ? p->v[k].x : x1; y0 = p->v[k].y < y0 ? p->v[k].y : y0; y1 = p->v[k].y > y1 ? p->v[k].y : y1; }
        char* b = pl_line();
        snprintf(b, 192, "[pl %u #%u] n%d t%d d%d s%d/%d g%d raw%d %d,%d-%d,%d c%02x%02x%02x tp%u,%u clut%u,%u uv%d,%d/%d,%d/%d,%d/%d,%d tw%d,%d@%d,%d m%x,%x o%x,%x clip%d,%d-%d,%d\n", s_frame, s_plnl, p->n, p->tex, p->depth, p->semi, p->semi_mode, p->gouraud, p->raw,
                 x0, y0, x1, y1, p->v[0].r, p->v[0].g, p->v[0].b, p->tp_x, p->tp_y, p->clut_x, p->clut_y,
                 p->v[0].u, p->v[0].v, p->v[1].u, p->v[1].v, p->v[2].u, p->v[2].v, p->v[3].u, p->v[3].v, p->tw_w, p->tw_h, p->tw_u0, p->tw_v0, p->tw_mx, p->tw_my, p->tw_ox, p->tw_oy, p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1);
    }
#endif
    int rtt = 0, atx = (int)p->tp_x, aty = (int)p->tp_y;
    const int near = page_near_frame(p);
    if (s_nalias && s_rtt_split && p->tex && p->depth == 2) {
        int tx, ty, tw, th; tex_rect(p, &tx, &ty, &tw, &th);
        for (int i = s_nalias - 1; i >= 0; i--) {
            const Alias* al = &s_alias[i];
            if (tx >= al->dx && ty >= al->dy && tx + tw <= al->dx + al->w + 1 && ty + th <= al->dy + al->h + 1) {
                rtt = 1; atx += al->sx - al->dx; aty += al->sy - al->dy; s_rtt_hit = 1; break;
            }
        }
    }
    if (!rtt && near && s_rtt && !s_soft_frames && reads_scene(p) && frame_area(p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1)) {
        s_rtt_hit = 1;
        if (!s_rtt_want) {
            /* first time: from the next frame on, render to texture; this
               one loses the effect */
            s_rtt_want = 1; s_rtt_idle = 0;
            dc_host_log("[pvr] frame reads itself: render to texture\n");
#ifdef DC_PVR_TRACE_FROM
            if (!s_trace_from && !s_trace_arm) s_trace_arm = DC_PVR_TRACE_FROM;
#endif
        }
        if (s_rtt_scene) rtt_split();
        if (!s_rtt_split) { g_dc_pvr_stat[1]++; return 1; }
        rtt = 1;
#ifdef DC_PVR_SCENELOG
        { static int nl; if (nl < 120) { nl++; char b[200];
          snprintf(b, sizeof b, "[rt %u] n=%d d=%d tp=%u,%u semi=%d/%d clip=%d,%d-%d,%d o=%d,%d v0=%d,%d uv0=%d,%d v1=%d,%d uv1=%d,%d tw=%d,%d\n", s_frame, p->n, p->depth,
                   p->tp_x, p->tp_y, p->semi, p->semi_mode, p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1, s_ox, s_oy,
                   p->v[0].x, p->v[0].y, p->v[0].u, p->v[0].v, p->v[p->n-1].x, p->v[p->n-1].y, p->v[p->n-1].u, p->v[p->n-1].v, p->tw_w, p->tw_h);
          dbgio_write_str(b); } }
#endif
    }
    if (!rtt && near && reads_frame(p) && frame_area(p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1)) {
        if (!s_soft_frames) dc_host_log("[pvr] frame buffer used as a texture: software frames\n");
#ifdef DC_PVR_SCENELOG
        { int dy = p->v[0].y - ((int)p->tp_y + p->v[0].u * 0 + p->v[0].v), dx = p->v[0].x - ((int)p->tp_x + p->v[0].u);
          s_rf_n++; if (dy < s_rf_dymin) s_rf_dymin = dy; if (dy > s_rf_dymax) s_rf_dymax = dy;
          if (dx < s_rf_dxmin) s_rf_dxmin = dx; if (dx > s_rf_dxmax) s_rf_dxmax = dx;
          if (p->v[0].y < s_rf_ymin) s_rf_ymin = p->v[0].y; if (p->v[0].y > s_rf_ymax) s_rf_ymax = p->v[0].y; }
        { static int n; if (n < 60) { n++; DcGpuDisplay d; dc_gpu_display(&d); char b[160];
          snprintf(b, sizeof b, "[rf] tp=%u,%u d=%d clut=%u,%u n=%d semi=%d/%d clip=%d,%d-%d,%d disp=%d,%d %dx%d uv0=%d,%d v0=%d,%d\n",
                   p->tp_x, p->tp_y, p->depth, p->clut_x, p->clut_y, p->n, p->semi, p->semi_mode, p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1,
                   d.x, d.y, d.w, d.h, p->v[0].u, p->v[0].v, p->v[0].x, p->v[0].y); dbgio_write_str(b); } }
#endif
        s_soft_frames = 60;
        if (s_scene) scene_close();
    }
    TRACE("[tr %u] prim n=%d tex=%d d=%d tp=%u,%u clut=%u,%u semi=%d/%d clip=%d,%d-%d,%d v0=%d,%d c=%02x%02x%02x fa=%d\n", s_frame,
          p->n, p->tex, p->depth, p->tp_x, p->tp_y, p->clut_x, p->clut_y, p->semi, p->semi_mode,
          p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1, p->v[0].x, p->v[0].y, p->v[0].r, p->v[0].g, p->v[0].b,
          frame_area(p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1));
    for (int k_ = 0; k_ < p->n; k_++) TRACE("    v%d %d,%d uv %d,%d c=%02x%02x%02x\n", k_, p->v[k_].x, p->v[k_].y, p->v[k_].u, p->v[k_].v, p->v[k_].r, p->v[k_].g, p->v[k_].b);
    if (s_soft_frames) { g_dc_pvr_stat[1]++; return 0; }
    if (!frame_area(p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1)) { g_dc_pvr_stat[1]++; return 0; }
    g_dc_pvr_stat[0]++;
#ifdef DC_PVR_SCENELOG
    if (p->tex && p->depth == 2 && p->tp_x >= 640 && p->tp_y == 256) { static int nl; if (nl < 400) { nl++; char b[256];
        snprintf(b, sizeof b, "[p5 %u] n=%d tex=%d d=%d tp=%u,%u clut=%u,%u semi=%d/%d v0=%d,%d uv0=%d,%d v3=%d,%d uv3=%d,%d c=%d,%d,%d raw=%d clip=%d,%d-%d,%d tw=%d,%d\n", s_frame, p->n, p->tex, p->depth,
                 p->tp_x, p->tp_y, p->clut_x, p->clut_y, p->semi, p->semi_mode, p->v[0].x, p->v[0].y, p->v[0].u, p->v[0].v, p->v[p->n-1].x, p->v[p->n-1].y, p->v[p->n-1].u, p->v[p->n-1].v, p->v[0].r, p->v[0].g, p->v[0].b, p->raw, p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1, p->tw_w, p->tw_h);
        dbgio_write_str(b); } }
#endif
    if (!s_scene) scene_open_area_ex(p->clip_x0, p->clip_y0, p->clip_x1, p->clip_y1, !s_fbk);
    emit_prim(p, rtt, atx, aty, NULL);
    if (s_rtt_split && !s_rtt_scene && s_nrec < NREC) {
        RecPrim* r = &s_rec[s_nrec++]; r->p = *p; r->rtt = (uint8_t)rtt; r->atx = (int16_t)atx; r->aty = (int16_t)aty;
    }
#ifdef DC_PVR_SHADOW_ALL
    ++s_prims; return 2;
#endif
#ifdef DC_SHLOG
    { int x0 = p->v[0].x, x1 = x0, y0 = p->v[0].y, y1 = y0;
      for (int k = 1; k < p->n; k++) { x0 = p->v[k].x < x0 ? p->v[k].x : x0; x1 = p->v[k].x > x1 ? p->v[k].x : x1; y0 = p->v[k].y < y0 ? p->v[k].y : y0; y1 = p->v[k].y > y1 ? p->v[k].y : y1; }
      unsigned ar = (unsigned)(x1 - x0) * (unsigned)(y1 - y0); s_shl[p->tex ? 0 : 1] += ar; if (p->tex && ar > s_shl[2]) s_shl[2] = ar; if (p->semi) s_shl[3] += ar; s_shl[4] += p->depth == 2; }
#endif
    if (s_dark && p->tex && !s_big && s_prims < SHADOW_MAX) {
        int x0 = p->v[0].x, x1 = x0, y0 = p->v[0].y, y1 = y0;
        for (int k = 1; k < p->n; k++) { x0 = p->v[k].x < x0 ? p->v[k].x : x0; x1 = p->v[k].x > x1 ? p->v[k].x : x1; y0 = p->v[k].y < y0 ? p->v[k].y : y0; y1 = p->v[k].y > y1 ? p->v[k].y : y1; }
        s_big = (x1 - x0) * (y1 - y0) >= 16384;
    }
    if (++s_prims <= SHADOW_MAX && s_shadow) return 2;
    int minx = p->v[0].x, maxx = minx, miny = p->v[0].y, maxy = miny;
    for (int k = 1; k < p->n; k++) {
        minx = p->v[k].x < minx ? p->v[k].x : minx; maxx = p->v[k].x > maxx ? p->v[k].x : maxx;
        miny = p->v[k].y < miny ? p->v[k].y : miny; maxy = p->v[k].y > maxy ? p->v[k].y : maxy;
    }
    minx = minx < p->clip_x0 ? p->clip_x0 : minx; maxx = maxx > p->clip_x1 ? p->clip_x1 : maxx;
    miny = miny < p->clip_y0 ? p->clip_y0 : miny; maxy = maxy > p->clip_y1 ? p->clip_y1 : maxy;
    if (minx <= maxx && miny <= maxy) mark_blocks(minx, miny, maxx - minx + 1, maxy - miny + 1, 1);
    return 1;
}

void dc_gpu_hw_fill(int x, int y, int w, int h, uint16_t c)
{
    mark_blocks(x, y, w, h, 0);
    TRACE("[tr %u] fill %d,%d %dx%d c=%04x scene=%d\n", s_frame, x, y, w, h, c, s_scene);
#ifdef DC_PVR_SCENELOG
#endif
    if (!g_dc_pvr_on || s_soft_frames) return;
    if (!s_scene) {
        if (!frame_area(x, y, x + w - 1, y + h - 1)) return;
        /* only a fill over the whole picture clears the frame */
        DcGpuDisplay d; dc_gpu_display(&d);
        const int covers = w >= (d.w > 0 ? d.w : 320) && h >= (d.h > 0 ? d.h : 240) - 16;
        int whole = !s_fbk || covers;
        s_open_fill = covers;
        scene_open_area_ex(x, y, x + w - 1, y + h - 1, whole);
    } else {
        /* a smaller fill (a window background...) inside the frame */
        DcGpuDisplay d; dc_gpu_display(&d);
        if (x >= s_ox + d.w || y >= s_oy + d.h || x + w <= s_ox || y + h <= s_oy) return;
    }
    DcPrim p;
    memset(&p, 0, sizeof p);
    p.n = 4;
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    int r = (c & 31) << 3, g = ((c >> 5) & 31) << 3, b = ((c >> 10) & 31) << 3;
    for (int k = 0; k < 4; k++) {
        p.v[k].x = x + cx[k] * w; p.v[k].y = y + cy[k] * h;
        p.v[k].r = r; p.v[k].g = g; p.v[k].b = b;
    }
    send_header(&p, 0);
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = (float)(p.v[k].x - s_ox) * s_sx;
        vx.y = (float)(p.v[k].y - s_oy) * s_sy;
        vx.z = 1.0f; vx.u = vx.v = 0;
        vx.argb = colour(&p, &p.v[k], 255);
        vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
}

/* ---- copies and uploads into the frame -------------------------------- */
/* Draw a VRAM rectangle as opaque textured quads, 256x256 at a time. */
static void blit(int x, int y, int w, int h)
{
    s_filter = 0;
    DcPrim p;
    memset(&p, 0, sizeof p);
    p.n = 4; p.tex = 1; p.raw = 1; p.depth = 3;
    for (int ty = 0; ty < h; ty += 256)
        for (int tx = 0; tx < w; tx += 256) {
            int tw = w - tx < 256 ? w - tx : 256, th = h - ty < 256 ? h - ty : 256;
            p.tp_x = (uint32_t)((x + tx) & 1023); p.tp_y = (uint32_t)((y + ty) & 511);
            pvr_ptr_t tex = texture_for(&p);
            send_header(&p, tex);
            const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
            pvr_vertex_t vx;
            for (int k = 0; k < 4; k++) {
                vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
                vx.x = (float)(x + tx + cx[k] * tw - s_ox) * s_sx;
                vx.y = (float)(y + ty + cy[k] * th - s_oy) * s_sy;
                vx.z = 1.0f;
                vx.u = (float)(cx[k] * tw) * (1.0f / 256.0f);
                vx.v = (float)(cy[k] * th) * (1.0f / 256.0f);
                vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
                ta_put(&vx, sizeof vx);
            }
        }
}

void dc_gpu_hw_blit(int x, int y, int w, int h, int cx0, int cy0, int cx1, int cy1)
{
    mark_blocks(x, y, w, h, 0);
    TRACE("[tr %u] blit %d,%d %dx%d clip=%d,%d-%d,%d\n", s_frame, x, y, w, h, cx0, cy0, cx1, cy1);
#ifdef DC_PVR_SCENELOG
#endif
    if (!g_dc_pvr_on || s_soft_frames || !frame_area(cx0, cy0, cx1, cy1)) return;
    /* only the part inside the drawing area */
    int x0 = x > cx0 ? x : cx0, y0 = y > cy0 ? y : cy0;
    int x1 = x + w - 1 < cx1 ? x + w - 1 : cx1, y1 = y + h - 1 < cy1 ? y + h - 1 : cy1;
    if (x0 > x1 || y0 > y1) return;
    /* uploads between frames (new textures, often next to the frame) do not
       start a frame of their own */
    if (s_scene) blit(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
}

/* s_rtt's (sx, sy) w x h drawn at (dx, dy) of the frame. */
static void rtt_rect(int sx, int sy, int dx, int dy, int w, int h)
{
    s_filter = 0;
    DcPrim p;
    memset(&p, 0, sizeof p);
    p.tex = 1; p.raw = 1;
    s_hdr_key = ~0u;
    send_header_ex(&p, s_rtt, RTT_FMT, RTT_W, RTT_H);
    const int cx[4] = {0, 1, 0, 1}, cy[4] = {0, 0, 1, 1};
    pvr_vertex_t vx;
    for (int k = 0; k < 4; k++) {
        vx.flags = k == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
        vx.x = (float)(dx + cx[k] * w - s_ox) * s_sx; vx.y = (float)(dy + cy[k] * h - s_oy) * s_sy;
        vx.z = 1.0f;
        vx.u = (float)(sx + cx[k] * w - s_ox) * s_sx * (1.0f / RTT_W);
        vx.v = (float)(sy + cy[k] * h - s_oy) * s_sy * (1.0f / RTT_H);
        vx.argb = 0xFFFFFFFFu; vx.oargb = 0;
        ta_put(&vx, sizeof vx);
    }
    s_hdr_key = ~0u;
}

/* Part of the frame rendered to s_rtt, read back into VRAM at (dx, dy):
   a light frame on the render target saved off screen (the title menu
   keeps a copy of the logo screen and restores it every frame). */
static void rtt_read_rect(pvr_ptr_t t, int ox, int oy, int sx, int sy, int dx, int dy, int w, int h)
{
    PW_DONE(6);
    const volatile uint16_t* src = (const volatile uint16_t*)t;
    for (int y = 0; y < h; y++) {
        int ry = (int)((float)(sy - oy + y) * s_sy);
        if (ry < 0 || ry >= 480) continue;
        const volatile uint16_t* row = src + ry * RTT_STRIDE;
        uint16_t* o = &g_dc_vram[((dy + y) & 511) << 10];
        for (int x = 0; x < w; x++) {
            int rx = (int)((float)(sx - ox + x) * s_sx);
            if (rx < 0 || rx >= 640) continue;
            uint16_t c = row[rx];
            o[(dx + x) & 1023] = (uint16_t)(((c >> 10) & 31) | (c & (31 << 5)) | ((c & 31) << 10));
        }
    }
#ifdef DC_PVR_SCENELOG
    { unsigned nz = 0; for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) nz += g_dc_vram[(((dy + y) & 511) << 10) | ((dx + x) & 1023)] != 0;
      char b[96]; snprintf(b, sizeof b, "[rb %u] %s %d,%d %dx%d nonzero %u\n", s_frame, t == s_rtt ? "cur" : "last", sx, sy, w, h, nz); dbgio_write_str(b);
      for (int j = 0; j < 12; j++) { char l[48]; int o = 0; for (int i = 0; i < 32; i++) { uint16_t c = g_dc_vram[(((dy + j * h / 12) & 511) << 10) | ((dx + i * w / 32) & 1023)];
          int v = (c & 31) + ((c >> 5) & 31) + ((c >> 10) & 31); l[o++] = " .:-=+*#%@"[v * 10 / 94]; } l[o++] = '\n'; l[o] = 0; dbgio_write_str(l); } }
#endif
    mark_blocks(dx, dy, w, h, 0);
    int bx0 = (dx & 1023) >> 6, bx1 = ((dx + w - 1) & 1023) >> 6;
    int by0 = (dy & 511) >> 4, by1 = ((dy + h - 1) & 511) >> 4;
    g_dc_vram_wgen++;
    for (int by = by0;; by = (by + 1) & 31) {
        for (int bx = bx0;; bx = (bx + 1) & 15) { g_dc_vram_gen[by][bx]++; if (bx == bx1) break; }
        if (by == by1) break;
    }
}

int dc_gpu_hw_copy(int sx, int sy, int dx, int dy, int w, int h)
{
    TRACE("[tr %u] copy %d,%d -> %d,%d %dx%d\n", s_frame, sx, sy, dx, dy, w, h);
#ifdef DC_PVR_SCENELOG
    { static int nl; if (nl < 300) { nl++; char b[128]; snprintf(b, sizeof b, "[cp %u] fbk%d %d,%d -> %d,%d %dx%d scene%d true%d\n", s_frame, s_fbk, sx, sy, dx, dy, w, h, s_scene, vram_true(sx, sy, w, h)); dbgio_write_str(b); } }
    { static int nd; if (sx == 704 && sy == 256 && nd < 8 && (s_frame % 25 == 0 || s_frame < 1862)) { nd++; dbgio_write_str("[srcdump]\n");
      for (int j = 0; j < 12; j++) { char l[48]; int o = 0; for (int i = 0; i < 32; i++) { uint16_t c = g_dc_vram[(((sy + j * h / 12) & 511) << 10) | ((sx + i * w / 32) & 1023)];
          int v = (c & 31) + ((c >> 5) & 31) + ((c >> 10) & 31); l[o++] = " .:-=+*#%@"[v * 10 / 94]; } l[o++] = '\n'; l[o] = 0; dbgio_write_str(l); } } }
#endif
    if (!g_dc_pvr_on || s_soft_frames || !s_rtt) return 0;
    DcGpuDisplay d; dc_gpu_display(&d);
    const int fw = d.w > 0 ? d.w : 320, fh = d.h > 0 ? d.h : 240;
    /* Light frames on render targets: VRAM does not have them. A copy out
       of one (the title keeps the logo screen off screen and restores it
       under the menu every frame) is read back from its picture. */
    if (s_fbk) for (int k = 0; k < 2; k++) {
        const int cur = s_scene && k == s_slot;
        if (!cur && !s_rtt_valid[k]) continue;
        const int ox = s_slot_o[k][0], oy = s_slot_o[k][1];
        if (sx < ox || sy < oy || sx + w > ox + fw || sy + h > oy + fh) continue;
        if (dx < ox + fw && dy < oy + fh && dx + w > ox && dy + h > oy) continue;   /* within the frame */
        pvr_ptr_t t = s_rtts[s_cur[k]];
        if (cur) { if (s_rtt_scene) rtt_split(); t = s_rtt; }
        rtt_read_rect(t, ox, oy, sx, sy, dx, dy, w, h);
        return 2;                       /* VRAM has it: no copy within VRAM */
    }
    if (!s_scene) return 0;
    /* the source lies in the frame being built, which VRAM does not have */
    if (sx < s_ox || sy < s_oy || sx + w > s_ox + fw || sy + h > s_oy + fh) return 0;
    if (vram_true(sx, sy, w, h)) return 0;
    s_rtt_hit = 1; s_rtt_idle = 0;
    if (!s_rtt_scene && !s_rtt_split) {
        /* first time: from the next frame on, render to texture */
        if (!s_rtt_want) dc_host_log("[pvr] frame copied in VRAM: render to texture\n");
        s_rtt_want = 1;
        return 0;
    }
    if (s_rtt_scene) rtt_split();
    const int inside = dx >= s_ox && dy >= s_oy && dx + w <= s_ox + fw && dy + h <= s_oy + fh;
    if (!inside) {
        /* out of the frame: prims textured from there read s_rtt */
        if (s_nalias < NALIAS) { Alias* al = &s_alias[s_nalias++]; al->dx = dx; al->dy = dy; al->w = w; al->h = h; al->sx = sx; al->sy = sy; }
        else memmove(s_alias, s_alias + 1, sizeof s_alias - sizeof s_alias[0]), s_alias[NALIAS - 1] = (Alias){dx, dy, w, h, sx, sy};
        mark_blocks(dx, dy, w, h, 1);
        return 1;
    }
    rtt_rect(sx, sy, dx, dy, w, h);
    Xf xf;
    xf.dx = (float)(dx - sx) * s_sx; xf.dy = (float)(dy - sy) * s_sy;
    const int n = s_nrec;
    for (int i = 0; i < n; i++) {
        const RecPrim* r = &s_rec[i];
        const DcPrim* p = &r->p;
        int x0 = sx > p->clip_x0 ? sx : p->clip_x0, y0 = sy > p->clip_y0 ? sy : p->clip_y0;
        int x1 = sx + w - 1 < p->clip_x1 ? sx + w - 1 : p->clip_x1, y1 = sy + h - 1 < p->clip_y1 ? sy + h - 1 : p->clip_y1;
        if (x0 > x1 || y0 > y1) continue;
        xf.cx0 = (float)(x0 - s_ox) * s_sx; xf.cx1 = (float)(x1 + 1 - s_ox) * s_sx;
        xf.cy0 = (float)(y0 - s_oy) * s_sy; xf.cy1 = (float)(y1 + 1 - s_oy) * s_sy;
        emit_prim(p, r->rtt, r->atx, r->aty, &xf);
    }
    s_hdr_key = ~0u;
    mark_blocks(dx, dy, w, h, 1);
    return 1;
}

#ifdef DC_CONVSTAT
int dc_pvr_pagestat(int* np, int* live, int* sm)
{
    *np = s_npage; *live = 0; *sm = s_nsmall;
    for (int i = 0; i < s_npage; i++) if (s_frame - s_page[i].used < 2) (*live)++;
    return s_ntex;
}
#endif
/* ---- init --------------------------------------------------------------- */
int dc_gpu_pvr_init(void)
{
    pvr_init_params_t params;
    memset(&params, 0, sizeof params);
    params.opb_sizes[PVR_LIST_TR_POLY] = PVR_BINSIZE_32;
    params.vertex_buf_size = 512 * 1024;   /* x2, double-buffered; ~3000 quads */
    params.autosort_disabled = 1;       /* translucent list in submission order */
    params.opb_overflow_count = 3;
    if (pvr_init(&params) < 0) { dc_host_log("[pvr] pvr_init failed\n"); return -1; }
    /* allocated first: the texture cache later takes what is left */
    s_tex24 = pvr_mem_malloc(512 * 256 * 2);
#ifdef DC_PERFHUD
    s_hud_tex = pvr_mem_malloc(512 * DC_HUD_TEXH * 2);
#endif
    pvr_set_bg_color(0, 0, 0);
    /* K = 1: render targets read as opaque 1555; no dithering, which would
       pile up in frames read back and drawn again */
    PVR_SET(PVR_FB_CFG_2, (PVR_GET(PVR_FB_CFG_2) | 0x8000) & ~8u);
    /* keep 256 KB free for the PowerVR's own use */
    pvr_ptr_t reserve = pvr_mem_malloc(256 * 1024);
    s_rtt = s_rtts[0] = pvr_mem_malloc(RTT_BYTES);
    pvr_txr_set_stride(RTT_STRIDE);
#if PVR_FEEDBACK
    s_rtts[1] = pvr_mem_malloc(RTT_BYTES);
    s_rtts[2] = pvr_mem_malloc(RTT_BYTES);
    s_fbk = 1;
#else
    /* two more targets' worth, used as texture slots until lent */
    s_lend = pvr_mem_malloc(LEND_SLOTS * 256 * 256 * 2);    /* >= 2 * RTT_BYTES */
#ifndef DC_PVR_LEND_TEST
    if (s_lend) for (s_ntex = 0; s_ntex < LEND_SLOTS; s_ntex++) {
        s_tex[s_ntex].tex = (uint8_t*)s_lend + s_ntex * 256 * 256 * 2;
        s_tex[s_ntex].key = ~0u; s_tex[s_ntex].used = 0;
    }
#endif
#endif
    { char b[64]; snprintf(b, sizeof b, "[pvr] rtt at %08x\n", (unsigned)(uintptr_t)s_rtt); dbgio_write_str(b); }
    pvr_set_pal_format(PVR_PAL_ARGB1555);
    for (int i = 0; i < 256; i++) {
        uint16_t t = 0;
        for (int b = 0; b < 8; b++) if (i >> b & 1) t |= (uint16_t)(1 << (2 * b));
        s_twid[i] = t;
    }
    for (int i = 0; i < NBANK4; i++) { s_bank[i].key = ~0u; s_bank[i].used = 0; }
    for (int i = 0; i < NBANK8; i++) { s_bank8[i].key = ~0u; s_bank8[i].used = 0; }
    /* 1555 slots first: a frame of the Gear battle samples ~25 different
       8-bit pages/CLUTs and 15-bit areas, and a slot drawn from earlier in
       the frame cannot be replaced (the PowerVR draws at the end) */
    {   pvr_ptr_t pool = pvr_mem_malloc(NSMALL * SMALL_BYTES);
        if (pool) for (s_nsmall = 0; s_nsmall < NSMALL; s_nsmall++) {
            s_small[s_nsmall].tex = (uint8_t*)pool + s_nsmall * SMALL_BYTES;
            s_small[s_nsmall].key = ~0u; s_small[s_nsmall].used = 0;
        } }
    for (; s_ntex < NTEX; s_ntex++) {
        if (pvr_mem_available() < 512 * 1024 + 256 * 256 * 2) break;     /* room for 4-bit pages */
        s_tex[s_ntex].tex = pvr_mem_malloc(256 * 256 * 2);
        if (!s_tex[s_ntex].tex) break;
        s_tex[s_ntex].key = ~0u; s_tex[s_ntex].used = 0;
    }
    for (s_npage = 0; s_npage < NPAGE; s_npage++) {
        if (pvr_mem_available() < 64 * 1024) break;
        s_page[s_npage].tex = pvr_mem_malloc(256 * 256 / 2);
        if (!s_page[s_npage].tex) break;
        s_page[s_npage].key = ~0u; s_page[s_npage].used = 0;
    }
    s_npage8 = 0;
    if (reserve) pvr_mem_free(reserve);
    char b[80]; snprintf(b, sizeof b, "[pvr] %d texture slots, %d 4-bit pages, %d 8-bit pages\n", s_ntex, s_npage, s_npage8);
    dc_host_log(b);
    if (s_ntex < 8) return -1;
    g_dc_pvr_on = 1;
    return 0;
}
