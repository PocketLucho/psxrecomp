/* dc_host_kos.c - Dreamcast platform layer on KallistiOS.
 *
 * Boots the PS-X EXE found next to the program, reads the game disc from a
 * raw 2352-byte image file, takes VBlank from the PowerVR's interrupt, reads
 * the first controller through maple, and shows the PS1 display area in a
 * 640x480 RGB555 framebuffer (pixel doubled; the PowerVR renderer comes later).
 *
 * File locations (first that opens wins):
 *   EXE:  /hd/PSX.EXE, /cd/PSX.EXE, /pc/PSX.EXE, /rd/PSX.EXE
 *   disc: /hd/DISC.BIN, /cd/DISC.BIN, /pc/DISC.BIN
 * "/hd/" is the ISO9660 filesystem of the GD-ROM high-density area, read
 * here directly: KallistiOS's /cd only mounts the low-density area of a
 * GD-ROM (track 1), so on a GDI it only sees the small track-1 filesystem.
 */
#include "dc_runtime.h"
#ifdef DC_SPCHK
volatile uint32_t g_dc_spbad, g_dc_spbad_a, g_dc_spgood;
#endif
#include "dc_overlay.h"
#include "dc_gpu.h"
#include <kos.h>
#include <dc/vblank.h>
#include <dc/maple.h>
#include <dc/maple/controller.h>
#include <dc/video.h>
#include <dc/cdrom.h>
#include <dc/biosfont.h>
#include <dc/sq.h>
#include <dc/sound/stream.h>
#include <dc/sound/sound.h>
#include <dc/sound/aica_comm.h>
#include <dc/spu.h>
#include <dc/sound/sfxmgr.h>
#include <dc/g2bus.h>
#include <arch/timer.h>
#include <arch/cache.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Release builds keep the serial port silent (KOS banner included): every
   byte out of it costs CPU time. Build with -DDC_LOG for the debug output. */
#if defined(DC_LOG) || defined(DC_PROFILE) || defined(DC_SOFTLOG)
KOS_INIT_FLAGS(INIT_DEFAULT);
#else
KOS_INIT_FLAGS(INIT_DEFAULT | INIT_QUIET);
#endif

int dc_boot_exe(const void* exe, size_t size);

/* ---- on-screen text ---------------------------------------------------- */
/* Lines of log text drawn with the BIOS font until the PS1 picture takes over
 * the framebuffer; a fatal error stays readable since nothing redraws then. */
static int s_text_y = 16;
static char s_line[96]; static int s_line_n;

extern int g_dc_pvr_on;
int dc_gpu_pvr_init(void);
void dc_gpu_pvr_vblank(void);

static void screen_line(const char* t)
{
    if (g_dc_pvr_on) return;        /* the PowerVR owns the screen now */
    if (s_text_y + 24 > 480) { vid_clear(0, 0, 0); s_text_y = 16; }
    char buf[56]; int n = 0;
    for (; *t && n < 52; t++) buf[n++] = *t;
    buf[n] = 0;
    bfont_draw_str(vram_s + s_text_y * 640 + 12, 640, 1, buf);
    s_text_y += 24;
}

void dc_host_log(const char* s)
{
#ifdef DC_LOG
    dbgio_write_str(s);
#else
    if (g_dc_pvr_on) return;        /* nowhere to show it */
#endif
    for (; *s; s++) {
        if (*s == '\n' || s_line_n == (int)sizeof s_line - 1) {
            s_line[s_line_n] = 0; screen_line(s_line); s_line_n = 0;
            if (*s == '\n') continue;
        }
        if (*s != '\r') s_line[s_line_n++] = *s;
    }
}

/* ---- GD-ROM high-density area ------------------------------------------ */
/* Sectors are read in 32-sector chunks through a cache, which serves the
 * 2352-byte disc-image sectors (they straddle 2048-byte sectors) and
 * sequential reads with few drive commands. FADs are LBA + 150. */
#define HD_CHUNK 32
static uint8_t s_hd_buf[HD_CHUNK * 2048] __attribute__((aligned(32)));
static uint32_t s_hd_buf_fad = 0xFFFFFFFFu;
static uint32_t s_hd_root_fad, s_hd_root_size;
static int s_hd_ok = -1;                       /* -1 untried, 0 no, 1 yes */
static mutex_t s_hd_lock = MUTEX_INITIALIZER;

static int hd_chunk(uint32_t fad)
{
    uint32_t base = fad - fad % HD_CHUNK;
    if (base == s_hd_buf_fad) return 0;
    s_hd_buf_fad = 0xFFFFFFFFu;
    for (int tries = 0; tries < 3; tries++)
        if (cdrom_read_sectors(s_hd_buf, base, HD_CHUNK) == ERR_OK) { s_hd_buf_fad = base; return 0; }
    /* the chunk may run past the end of the disc: read sector by sector */
    for (uint32_t i = 0; i < HD_CHUNK; i++)
        if (cdrom_read_sectors(s_hd_buf + i * 2048, base + i, 1) != ERR_OK) {
            if (base + i <= fad) return -1;
            break;
        }
    s_hd_buf_fad = base;
    return 0;
}

/* Read `len` bytes at byte offset `off` of the extent starting at `fad`. */
static int hd_read(uint32_t fad, uint64_t off, void* out, uint32_t len)
{
    uint8_t* o = out;
    mutex_lock(&s_hd_lock);
    while (len) {
        uint32_t sec = fad + (uint32_t)(off / 2048), in = (uint32_t)(off % 2048);
        if (hd_chunk(sec)) { mutex_unlock(&s_hd_lock); return -1; }
        uint32_t avail = (s_hd_buf_fad + HD_CHUNK - sec) * 2048 - in;
        uint32_t n = len < avail ? len : avail;
        memcpy(o, s_hd_buf + (sec - s_hd_buf_fad) * 2048 + in, n);
        o += n; off += n; len -= n;
    }
    mutex_unlock(&s_hd_lock);
    return 0;
}

static uint32_t le32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static int hd_init(void)
{
    if (s_hd_ok >= 0) return s_hd_ok ? 0 : -1;
    s_hd_ok = 0;
    cd_toc_t toc;
    if (cdrom_read_toc(&toc, true) != ERR_OK) return -1;   /* no high-density area: a CD */
    uint32_t base = cdrom_locate_data_track(&toc);
    if (!base) return -1;
    uint8_t pvd[2048];
    if (hd_read(base + 16, 0, pvd, 2048) || memcmp(pvd, "\001CD001", 6)) return -1;
    s_hd_root_fad = le32(pvd + 156 + 2) + 150;
    s_hd_root_size = le32(pvd + 156 + 10);
    s_hd_ok = 1;
    return 0;
}

static int name_eq(const uint8_t* iso, int n, const char* want, int wn)
{
    int k = 0;
    while (k < n && iso[k] != ';') k++;
    if (k && iso[k - 1] == '.') k--;
    if (k != wn) return 0;
    for (int i = 0; i < k; i++) {
        char a = (char)iso[i], b = want[i];
        if (a >= 'a' && a <= 'z') a -= 32;
        if (b >= 'a' && b <= 'z') b -= 32;
        if (a != b) return 0;
    }
    return 1;
}

/* Find `path` (relative to the root, '/' separated). */
static int hd_find(const char* path, uint32_t* fad, uint32_t* size)
{
    if (hd_init()) return -1;
    uint32_t dfad = s_hd_root_fad, dsize = s_hd_root_size;
    while (*path == '/') path++;
    while (*path) {
        const char* end = strchr(path, '/');
        int wn = end ? (int)(end - path) : (int)strlen(path);
        int found = 0;
        for (uint32_t off = 0; off < dsize && !found; off += 2048) {
            uint8_t sec[2048];
            if (hd_read(dfad, off, sec, 2048)) return -1;
            for (uint32_t p = 0; p < 2048 && sec[p]; p += sec[p]) {
                const uint8_t* r = sec + p;
                if (r[32] == 1 && (r[33] == 0 || r[33] == 1)) continue;
                if (name_eq(r + 33, r[32], path, wn)) {
                    dfad = le32(r + 2) + 150; dsize = le32(r + 10);
                    found = 1; break;
                }
            }
        }
        if (!found) return -1;
        if (!end) break;
        path = end + 1;
    }
    *fad = dfad; *size = dsize;
    return 0;
}

/* Guest time: stopped while a converted movie plays (the game is blocked
   in the CD command that started it, and its timeouts must not run). */
static uint64_t s_pause_us;
uint64_t dc_host_ticks_us(void) { return timer_us_gettime64() - s_pause_us; }

int dc_host_read_file(const char* path, void** data, size_t* size)
{
    if (!strncmp(path, "/hd/", 4)) {
        uint32_t fad, n;
        if (hd_find(path + 4, &fad, &n)) return -1;
        void* p = malloc(n ? n : 1);
        if (!p || hd_read(fad, 0, p, n)) { free(p); return -1; }
        *data = p; *size = n; return 0;
    }
    FILE* f = fopen(path, "rb"); if (!f) return -1;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    void* p = malloc((size_t)n);
    if (!p || fread(p, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(p); return -1; }
    fclose(f); *data = p; *size = (size_t)n; return 0;
}

/* ---- disc ------------------------------------------------------------- */
static file_t s_disc = FILEHND_INVALID;
static uint32_t s_disc_fad, s_disc_size;    /* DISC.BIN in the high-density area */

int dc_host_cd_read_sector(uint32_t lba, uint8_t* out)
{
    if (s_disc_fad) {
        if ((uint64_t)(lba + 1) * 2352 > s_disc_size) return -1;
        return hd_read(s_disc_fad, (uint64_t)lba * 2352, out, 2352);
    }
    if (s_disc == FILEHND_INVALID) return -1;
    if (fs_seek(s_disc, (off_t)lba * 2352, SEEK_SET) < 0) return -1;
    return fs_read(s_disc, out, 2352) == 2352 ? 0 : -1;
}

/* ---- loadable overlays ---------------------------------------------- */
int dc_host_load_overlay(const char* file, void* dst, uint32_t max)
{
    char hp[64]; snprintf(hp, sizeof hp, "OV/%s", file);
    uint32_t fad, n;
    if (hd_find(hp, &fad, &n) == 0) {
        if (n > max) n = max;
        return hd_read(fad, 0, dst, n) ? -1 : (int)n;
    }
    static const char* const dirs[] = {"/cd/OV/", "/pc/OV/", "/rd/OV/", 0};
    for (int i = 0; dirs[i]; i++) {
        char path[128]; snprintf(path, sizeof path, "%s%s", dirs[i], file);
        file_t f = fs_open(path, O_RDONLY);
        if (f == FILEHND_INVALID) continue;
        ssize_t n = fs_read(f, dst, max);
        fs_close(f);
        return n < 0 ? -1 : (int)n;
    }
    return -1;
}

void dc_host_code_written(void* p, uint32_t n)
{
    dcache_wback_range((uintptr_t)p, n);
    icache_sync_range((uintptr_t)p, n);
}

/* ---- VBlank ----------------------------------------------------------- */
static volatile unsigned s_vblanks, s_vblanks_total;

unsigned dc_host_take_vblanks(void) { return __atomic_exchange_n(&s_vblanks, 0u, __ATOMIC_ACQ_REL); }

/* PowerVR VBlank interrupt (60 Hz on NTSC/VGA). It only counts; the core
 * raises the PS1 interrupt from the guest thread at its next poll. */
static void on_vblank(uint32_t code, void* data)
{
    (void)code; (void)data;
    s_vblanks++; s_vblanks_total++;
#ifdef DC_PERFHUD
    { extern unsigned g_dc_hud_cnt[DC_PH_N]; uint32_t dc_last_poll_pc(void);
      unsigned ph = g_dc_phase;
      if (ph == DC_PH_GAME && dc_last_poll_pc() - 0x8004B54Cu < 0x1E4u) ph = DC_PH_WAIT;   /* libetc VSync() */
      if (ph < DC_PH_N) g_dc_hud_cnt[ph]++; }
#endif
    g_irq_pending = 1;
}

#ifdef DC_PROFHUD
/* Console profile on the HUD: TMU1 samples the PC at 211 Hz; every few
   seconds the busiest 256-byte blocks of code are listed (address bits
   8-27), to be looked up in the build's ELF. */
#define PH_N 2048
static uint32_t s_ph_pc[PH_N]; static volatile unsigned s_ph_n;
static void prof_tick(irq_t src, irq_context_t* c, void* data)
{
    (void)src; (void)data;
    timer_clear(TMU1);
    if (s_ph_n < PH_N) s_ph_pc[s_ph_n++] = c->pc >> 8;
}
static int ph_cmp(const void* a, const void* b) { uint32_t x = *(const uint32_t*)a, y = *(const uint32_t*)b; return x < y ? -1 : x > y; }
static void ph_report(char lines[][64], int nl)
{
    static uint32_t v[PH_N];
    unsigned n = s_ph_n; if (n > PH_N) n = PH_N;
    memcpy(v, s_ph_pc, n * 4); s_ph_n = 0;
    qsort(v, n, 4, ph_cmp);
    uint32_t top[12] = {0}, cnt[12] = {0};
    for (unsigned i = 0; i < n;) {
        unsigned j = i; while (j < n && v[j] == v[i]) j++;
        uint32_t c = j - i;
        for (int k = 0; k < 12; k++) if (c > cnt[k]) {
            memmove(top + k + 1, top + k, (11 - k) * 4); memmove(cnt + k + 1, cnt + k, (11 - k) * 4);
            top[k] = v[i]; cnt[k] = c; break; }
        i = j;
    }
    if (!n) n = 1;
    for (int l = 0; l < nl; l++) {
        int o = 0;
        for (int k = l * 3; k < l * 3 + 3 && k < 12; k++)
            o += snprintf(lines[l] + o, 64 - o, "%05X %2u%% ", (unsigned)(top[k] & 0xFFFFFu), (unsigned)(cnt[k] * 100u / n));
    }
}
#endif
#ifdef DC_PROFILE
/* PC samples from TMU1 at 211 Hz, a rate unrelated to the 60 Hz the game
   runs locked to (samples taken at VBlank always land at the same points
   of a frame). */
#define PROF_N 16384
uint32_t g_prof_pc[PROF_N], g_prof_pr[PROF_N]; volatile unsigned g_prof_n;
static void prof_tick(irq_t src, irq_context_t* c, void* data)
{
    (void)src; (void)data;
    timer_clear(TMU1);
    if (g_prof_n < PROF_N) { g_prof_pc[g_prof_n] = c->pc; g_prof_pr[g_prof_n] = c->pr; g_prof_n++; }
}
#endif
void dc_host_start_vblank_timer(void)
{
    vblank_handler_add(on_vblank, 0);
#if defined(DC_PROFILE) || defined(DC_PROFHUD)
    irq_set_handler(EXC_TMU1_TUNI1, prof_tick, 0);
    timer_prime(TMU1, 211, 1);
    timer_start(TMU1);
#endif
}

/* ---- controller ------------------------------------------------------- */
/* Dreamcast pad to PS1 bits: A=Cross, B=Circle, X=Square, Y=Triangle,
 * Start=Start, L/R triggers=L1/R1, D-pad as is. Start+A+B+X+Y is left to
 * the BIOS-less environment (no reset combo). */
static int s_mv_hide_start;             /* START skipped a movie: the game must not see it */
uint16_t dc_host_pad_buttons(int port)
{
    maple_device_t* dev = maple_enum_type(port, MAPLE_FUNC_CONTROLLER);
    if (!dev) return 0;
    cont_state_t* st = (cont_state_t*)maple_dev_status(dev);
    if (!st) return 0;
    uint32_t b = st->buttons;
    uint16_t m = 0;
    if (port == 0 && s_mv_hide_start) { if (b & CONT_START) b &= ~CONT_START; else s_mv_hide_start = 0; }
    if (b & CONT_START)      m |= 0x0008;
    if (b & CONT_DPAD_UP)    m |= 0x0010;
    if (b & CONT_DPAD_RIGHT) m |= 0x0020;
    if (b & CONT_DPAD_DOWN)  m |= 0x0040;
    if (b & CONT_DPAD_LEFT)  m |= 0x0080;
    if (st->ltrig > 128)     m |= 0x0400;
    if (st->rtrig > 128)     m |= 0x0800;
    if (b & CONT_Y)          m |= 0x1000;
    if (b & CONT_B)          m |= 0x2000;
    if (b & CONT_A)          m |= 0x4000;
    if (b & CONT_X)          m |= 0x8000;
    /* analog stick: past a dead zone it is the d-pad; pushed far, it also
       holds B (Circle) to run */
    if (!(m & 0x00F0)) {
        const int jx = st->joyx, jy = st->joyy, ax = jx < 0 ? -jx : jx, ay = jy < 0 ? -jy : jy;
        const int dz = 40;
        if (ay > dz && ay * 5 > ax * 2) m |= jy < 0 ? 0x0010 : 0x0040;
        if (ax > dz && ax * 5 > ay * 2) m |= jx < 0 ? 0x0080 : 0x0020;
        if ((m & 0x00F0) && (ax > 100 || ay > 100)) m |= 0x2000;
    }
    return m;
}

/* ---- CD audio (XA) through an AICA stream ------------------------------ */
/* The CD emulation pushes decoded frames into a ring; the stream callback
 * takes them at the XA rate (37.8 or 18.9 kHz). Everything runs on the guest
 * thread: pushes come from sector reads, polls from VBlanks and pushes. */
#define AUD_RING 32768                      /* stereo frames, ~0.9 s at 37.8 kHz */
static int16_t s_aud[AUD_RING * 2];
static unsigned s_aud_r, s_aud_w;           /* frame indices, free-running */
static unsigned s_aud_rate;
static snd_stream_hnd_t s_aud_hnd = SND_STREAM_INVALID;
static int16_t s_aud_out[16384] __attribute__((aligned(32)));

static void* aud_cb(snd_stream_hnd_t hnd, int req, int* recv)
{
    (void)hnd;
    unsigned want = (unsigned)req / 4;        /* bytes -> stereo frames */
    if (want > sizeof s_aud_out / 4) want = sizeof s_aud_out / 4;
    unsigned have = s_aud_w - s_aud_r, n = have < want ? have : want;
    for (unsigned i = 0; i < n; i++) {
        unsigned k = (s_aud_r + i) % AUD_RING;
        s_aud_out[i * 2] = s_aud[k * 2]; s_aud_out[i * 2 + 1] = s_aud[k * 2 + 1];
    }
    s_aud_r += n;
    if (n < want) memset(s_aud_out + n * 2, 0, (want - n) * 4);
    *recv = (int)(want * 4);
    return s_aud_out;
}

static void audio_poll(void)
{
    if (s_aud_hnd != SND_STREAM_INVALID && s_aud_rate) snd_stream_poll(s_aud_hnd);
}

void dc_host_audio_push(const int16_t* lr, unsigned frames, unsigned rate)
{
    if (s_aud_hnd == SND_STREAM_INVALID) {
        if (snd_stream_init() < 0) return;
        s_aud_hnd = snd_stream_alloc(aud_cb, 32768);   /* room for a movie frame's decode between polls */
        if (s_aud_hnd == SND_STREAM_INVALID) return;
        snd_stream_volume(s_aud_hnd, 240);
    }
    if (rate != s_aud_rate) {
        if (s_aud_rate) snd_stream_stop(s_aud_hnd);
        s_aud_r = s_aud_w = 0;
        s_aud_rate = rate;
        snd_stream_start(s_aud_hnd, rate, 1);
    }
    for (unsigned i = 0; i < frames; i++) {
        if (s_aud_w - s_aud_r >= AUD_RING) s_aud_r++;     /* full: drop the oldest */
        unsigned k = s_aud_w % AUD_RING;
        s_aud[k * 2] = lr[i * 2]; s_aud[k * 2 + 1] = lr[i * 2 + 1];
        s_aud_w++;
    }
    audio_poll();
}

/* ---- AICA wavetable channels -------------------------------------------
 * The SPU's voices play on AICA channels through the KOS ARM driver's
 * channel commands. The stream (CD audio) takes the first channels; the
 * SPU gets 8 upward. */
static int s_snd_up, s_chn[24];
static void snd_up(void)
{
    if (s_snd_up) return;
    if (snd_stream_init() < 0) { s_snd_up = -1; return; }   /* also starts the ARM driver */
    for (int i = 0; i < 24; i++) {
        s_chn[i] = snd_sfx_chn_alloc();
        if (s_chn[i] < 0) { s_snd_up = -1; dbgio_write_str("[snd] no free AICA channels\n"); return; }
    }
    s_snd_up = 1;
}
int dc_host_snd_hw(void) { snd_up(); return s_snd_up > 0; }

uint32_t dc_host_snd_alloc(uint32_t bytes) { snd_up(); return snd_mem_malloc((bytes + 31u) & ~31u); }
void dc_host_snd_write(uint32_t off, const int16_t* pcm, unsigned samples)
{
    spu_memload(off, pcm, (samples * 2u + 3u) & ~3u);
}
void dc_host_snd_free(uint32_t off) { if (off) snd_mem_free(off); }

static void snd_chan_cmd(int ch, uint32_t cmdv, uint32_t off, unsigned samples, int loop,
                         unsigned loopstart, unsigned freq, unsigned vol, unsigned pan)
{
    AICA_CMDSTR_CHANNEL(tmp, cmd, chan);
    memset(tmp, 0, sizeof tmp);
    cmd->cmd = AICA_CMD_CHAN;
    cmd->timestamp = 0;
    cmd->size = AICA_CMDSTR_CHANNEL_SIZE;
    cmd->cmd_id = (uint32_t)s_chn[ch];
    chan->cmd = cmdv;
    chan->base = off;
    chan->type = AICA_SM_16BIT;
    chan->length = samples;
    chan->loop = (uint32_t)loop;
    chan->loopstart = loopstart;
    chan->loopend = samples;
    chan->freq = freq;
    chan->vol = vol;
    chan->pan = pan;
    snd_sh4_to_aica(tmp, cmd->size);
}
void dc_host_snd_start(int ch, uint32_t off, unsigned samples, int loop, unsigned loopstart,
                       unsigned freq, unsigned vol, unsigned pan)
{ snd_chan_cmd(ch, AICA_CH_CMD_START, off, samples, loop, loopstart, freq, vol, pan); }
void dc_host_snd_update(int ch, unsigned freq, unsigned vol, unsigned pan)
{ snd_chan_cmd(ch, AICA_CH_CMD_UPDATE | AICA_CH_UPDATE_SET_FREQ | AICA_CH_UPDATE_SET_VOL | AICA_CH_UPDATE_SET_PAN, 0, 0, 0, 0, freq, vol, pan); }
void dc_host_snd_stop(int ch) { snd_chan_cmd(ch, AICA_CH_CMD_STOP, 0, 0, 0, 0, 44100, 0, 0); }

/* ---- AICA effects DSP: a small stereo reverb -----------------------------
 * The PS1 reverb is approximated with four feedback delay lines (combs) fed
 * from DSP mix input 0: voices send to it with their channel's IMXL level,
 * combs 1+3 come out on EFREG0 (left) and 2+4 on EFREG1 (right). The ring
 * buffer is 8 K words of sound RAM. Step layout: reads on odd steps land in
 * MEMS two steps later; a value written to memory, TEMP or EFREG is the
 * accumulator of the step before. */
#define AICA_REG(o) (0xA0700000u + (o))
static int s_rev_up;
static uint32_t mpro_word(int w, unsigned tra, int twt, unsigned twa, int xsel, unsigned ysel, unsigned ira,
                          int iwt, unsigned iwa, int mwt, int mrd, int ewt, unsigned ewa, int zero, int bsel, unsigned masa)
{
    switch (w) {
    case 0: return (tra << 9) | ((unsigned)twt << 8) | (twa << 1);
    case 1: return ((unsigned)xsel << 15) | (ysel << 13) | (ira << 7) | ((unsigned)iwt << 6) | (iwa << 1);
    case 2: return ((unsigned)mwt << 14) | ((unsigned)mrd << 13) | ((unsigned)ewt << 12) | (ewa << 8) | ((unsigned)zero << 1) | (unsigned)bsel;
    default: return masa << 9;
    }
}
static void rev_setup(void)
{
    static const int dly[4] = {1557, 1617, 1491, 1422};
    uint32_t mpro[128][4];
    int16_t coef[128];
    memset(mpro, 0, sizeof mpro); memset(coef, 0, sizeof coef);
#define STEP(s, tra, twt, twa, xsel, ysel, ira, iwt, iwa, mwt, mrd, ewt, ewa, zero, bsel, masa) \
    for (int w = 0; w < 4; w++) mpro[s][w] = mpro_word(w, tra, twt, twa, xsel, ysel, ira, iwt, iwa, mwt, mrd, ewt, ewa, zero, bsel, masa)
    const int16_t gi = 4095, fb = 3277, go = 2048;      /* x/4096: 1.0 in, 0.8 feedback, 0.5 out */
    for (int s = 0; s < 25; s++) STEP(s, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0);   /* nops: ACC = 0 */
    STEP(1, 0,0,0, 0,0,0, 0,0, 0,1, 0,0, 1,0, 0);          /* read comb 1 */
    STEP(3, 0,0,0, 0,0,0, 1,0, 0,1, 0,0, 1,0, 1);          /* MEMS0 = comb 1, read comb 2 */
    STEP(5, 0,0,0, 0,0,0, 1,1, 0,1, 0,0, 1,0, 2);
    STEP(7, 0,0,0, 0,0,0, 1,2, 0,1, 0,0, 1,0, 3);
    STEP(9, 0,0,0, 0,0,0, 1,3, 0,0, 0,0, 1,0, 0);          /* MEMS3 = comb 4 */
    STEP(10, 0,0,0, 1,1,0x20, 0,0, 0,0, 0,0, 1,0, 0); coef[10] = gi;   /* ACC = in * gi */
    STEP(11, 0,1,0, 0,0,0, 0,0, 0,0, 0,0, 1,0, 0);         /* TEMP0 = in * gi */
    for (int k = 0; k < 4; k++) {
        STEP(12 + 2 * k, 0,0,0, 1,1,(unsigned)k, 0,0, 0,0, 0,0, 0,0, 0); coef[12 + 2 * k] = fb;  /* comb*fb + TEMP0 */
        STEP(13 + 2 * k, 0,0,0, 0,0,0, 0,0, 1,0, 0,0, 1,0, (unsigned)(4 + k));                 /* write it */
    }
    STEP(20, 0,0,0, 1,1,0, 0,0, 0,0, 0,0, 1,0, 0); coef[20] = go;
    STEP(21, 0,0,0, 1,1,2, 0,0, 0,0, 0,0, 0,1, 0); coef[21] = go;
    STEP(22, 0,0,0, 1,1,1, 0,0, 0,0, 1,0, 1,0, 0); coef[22] = go;      /* EFREG0 = c1+c3 */
    STEP(23, 0,0,0, 1,1,3, 0,0, 0,0, 0,0, 0,1, 0); coef[23] = go;
    STEP(24, 0,0,0, 0,0,0, 0,0, 0,0, 1,1, 1,0, 0);                     /* EFREG1 = c2+c4 */
#undef STEP
    /* ring buffer: 8 K words, 2 KB aligned */
    uint32_t raw = snd_mem_malloc(16384 + 2048);
    if (!raw) { dbgio_write_str("[rev] no sound RAM for the ring buffer\n"); return; }
    uint32_t rb = (raw + 2047u) & ~2047u;
    spu_memset_sq(rb, 0x60006000u, 16384);      /* 0x6000 is the DSP's packed zero */
    uint16_t madrs[8];
    int w = 0;
    for (int k = 0; k < 4; k++) { madrs[4 + k] = (uint16_t)w; madrs[k] = (uint16_t)(w + dly[k]); w += dly[k] + 1; }
    for (int i = 0; i < 64; i++) g2_write_32(AICA_REG(0x3200 + i * 4), i < 8 ? madrs[i] : 0);
    for (int i = 0; i < 128; i++) g2_write_32(AICA_REG(0x3000 + i * 4), (uint16_t)(coef[i] << 3));
    for (int i = 0; i < 128; i++) for (int j = 0; j < 4; j++) g2_write_32(AICA_REG(0x3400 + i * 16 + j * 4), mpro[i][j]);
    g2_write_32(AICA_REG(0x2804), (rb / 2048u) & 0xFFFu);                /* RBP, RBL = 0 (8 K words) */
    g2_write_32(AICA_REG(0x2000 + 0 * 4), 0x1F);                         /* EFREG0: left, muted for now */
    g2_write_32(AICA_REG(0x2000 + 1 * 4), 0x0F);                         /* EFREG1: right */
    s_rev_up = 1;
    { char b[80]; snprintf(b, sizeof b, "[rev] DSP up, ring at %08X, mpro[10] %04X\n", (unsigned)rb,
                           (unsigned)(g2_read_32(AICA_REG(0x3400 + 10 * 16 + 4)) & 0xFFFF)); dbgio_write_str(b); }
}
/* level 0-15 (0 = off) for the reverb return */
void dc_host_snd_reverb(unsigned level)
{
    if (s_snd_up <= 0) return;
    if (!s_rev_up) rev_setup();
    if (!s_rev_up) return;
    if (level > 15) level = 15;
    g2_write_32(AICA_REG(0x2000 + 0 * 4), (level << 8) | 0x1F);
    g2_write_32(AICA_REG(0x2000 + 1 * 4), (level << 8) | 0x0F);
}
/* reverb send of one SPU voice's channel, 0-15 */
void dc_host_snd_send(int ch, unsigned level)
{
    if (s_snd_up <= 0 || ch < 0 || ch >= 24) return;
    if (level > 15) level = 15;
    g2_write_32(AICA_REG((uint32_t)s_chn[ch] * 0x80u + 0x20u), level << 4);   /* IMXL, ISEL 0 */
}

/* ---- video ------------------------------------------------------------ */
/* PS1 15-bit is BGR (R in the low bits); the framebuffer is RGB555. */
static uint16_t s_bgr2rgb[32768];

static void video_init(void)
{
    vid_set_mode(DM_640x480, PM_RGB555);
    vid_clear(0, 0, 0);
    for (unsigned c = 0; c < 32768; c++)
        s_bgr2rgb[c] = (uint16_t)(((c & 31) << 10) | (c & (31 << 5)) | ((c >> 10) & 31));
}

/* Copy the PS1 display area to the 640x480 framebuffer, doubling pixels for
 * 320-wide modes and lines for 240-line modes. 24-bit (movie) modes are not
 * shown yet. */
/* Speed report on the serial console every 10 s of console time: how many
 * VBlanks the guest saw and how many times it moved its display area (one
 * per finished game frame), against the 600 real VBlanks. */
#ifdef DC_PROFILE
extern uint32_t g_prof_pc[], g_prof_pr[]; extern volatile unsigned g_prof_n;
#endif
#ifdef DC_PERFHUD
/* On-screen speed meter: once a second, the frames the game finished, the
 * VBlanks it saw, and where the console spent its time (VBlank samples). */
unsigned g_dc_hud_cnt[DC_PH_N];
char g_dc_hud_text[DC_HUD_LINES][64]; volatile unsigned g_dc_hud_gen;
static void hud_update(const DcGpuDisplay* d)
{
    static unsigned polls, flips, last, lx = ~0u, ly = ~0u;
    polls++;
    if ((unsigned)d->x != lx || (unsigned)d->y != ly) { flips++; lx = (unsigned)d->x; ly = (unsigned)d->y; }
    unsigned t = s_vblanks_total;
    if (t - last < 60) return;
    unsigned c[DC_PH_N], n = 0;
    for (int i = 0; i < DC_PH_N; i++) { c[i] = g_dc_hud_cnt[i]; g_dc_hud_cnt[i] = 0; n += c[i]; }
    if (!n) n = 1;
#define P_(i) (c[i] * 100u / n)
    snprintf(g_dc_hud_text[0], sizeof g_dc_hud_text[0], "FPS %2u  VBL %2u/%2u  CPU %3u%%", flips * 60u / (t - last), polls * 60u / (t - last), 60u,
             100u - P_(DC_PH_WAIT));
    snprintf(g_dc_hud_text[1], sizeof g_dc_hud_text[1], "J%2u E%2u G%2u P%2u S%2u C%2u M%2u I%2u",
             P_(DC_PH_GAME), P_(DC_PH_WAIT), P_(DC_PH_GPU), P_(DC_PH_PVR), P_(DC_PH_SPU), P_(DC_PH_CD), P_(DC_PH_MDEC), P_(DC_PH_IRQ));
#undef P_
    /* time the CPU spent blocked on the PowerVR, in ms per second, by
       where: R scene start (previous frame still rendering), T texture
       rewrite, B frame read back, O other */
    { extern unsigned g_dc_pvr_wait_us[8]; unsigned s = t - last, w[4];
      for (int i = 0; i < 4; i++) { w[i] = g_dc_pvr_wait_us[i] * 60u / s / 1000u; g_dc_pvr_wait_us[i] = 0; }
      /* SW: frames a second shown as drawn in software (0 = all PowerVR) */
      extern unsigned g_dc_sw_shown; static unsigned sw0; unsigned sw = (g_dc_sw_shown - sw0) * 60u / s; sw0 = g_dc_sw_shown;
      snprintf(g_dc_hud_text[2], sizeof g_dc_hud_text[2], "W R%3u T%3u B%3u O%3u SW%2u", w[0], w[1], w[2], w[3], sw); }
#ifdef DC_SLOWCNT
    { extern volatile uint32_t g_dc_slowcnt; static uint32_t c0; uint32_t c = g_dc_slowcnt;
      extern uint32_t g_dc_slowh[1025]; unsigned top[3] = {0, 0, 0}, tc[3] = {0, 0, 0};
      for (unsigned i = 0; i < 1025; i++) { unsigned v = g_dc_slowh[i]; g_dc_slowh[i] = 0;
        for (int k = 0; k < 3; k++) if (v > tc[k]) { for (int j = 2; j > k; j--) { tc[j] = tc[j-1]; top[j] = top[j-1]; } tc[k] = v; top[k] = i; break; } }
      snprintf(g_dc_hud_text[1], sizeof g_dc_hud_text[1], "%u %X:%u %X:%u %X:%u", (unsigned)(c - c0), top[0]*4, tc[0], top[1]*4, tc[1], top[2]*4, tc[2]); c0 = c;
#ifdef DC_LOG
      { char b[80]; snprintf(b, sizeof b, "[slow] %s\n", g_dc_hud_text[1]); dc_host_log(b); }
#endif
    }
#endif
#ifdef DC_SPCHK
    { static uint32_t b0, g0; uint32_t b = g_dc_spbad, g = g_dc_spgood;
      snprintf(g_dc_hud_text[0], sizeof g_dc_hud_text[0], "SPAD %u RAM %u", (unsigned)(b - b0), (unsigned)(g - g0)); b0 = b; g0 = g; }
#endif
#ifdef DC_LOG
    { static unsigned long long g0, d0, w0; char b[96];
      snprintf(b, sizeof b, "[sec] gte=%u disp=%u gp0=%u flips=%u\n", (unsigned)(g_dc_stats.gte_ops - g0), (unsigned)(g_dc_stats.dispatches - d0), (unsigned)(g_dc_stats.gp0_words - w0), flips);
      dc_host_log(b);
      { extern unsigned g_dc_gte_cmd[64]; dc_host_log("[gtecmd]"); for (int i = 0; i < 64; i++) if (g_dc_gte_cmd[i]) { snprintf(b, sizeof b, " %02X:%u", i, g_dc_gte_cmd[i]); dc_host_log(b); g_dc_gte_cmd[i] = 0; } dc_host_log("\n"); }
      { extern unsigned g_dc_tex_stat[8]; snprintf(b, sizeof b, "[tex] cells=%u clutreset=%u bandreset=%u new=%u calls=%u stamps=%u\n", g_dc_tex_stat[0], g_dc_tex_stat[1], g_dc_tex_stat[2], g_dc_tex_stat[3], g_dc_tex_stat[4], g_dc_tex_stat[5]); dc_host_log(b); memset(g_dc_tex_stat, 0, sizeof g_dc_tex_stat); }
      { extern unsigned g_dc_adsr_stat[16]; unsigned* a = g_dc_adsr_stat; snprintf(b, sizeof b, "[adsr] A%u/%u D%u/%u S%u/%u R%u/%u adv%u calc%u fast%u run%u tight%u loop%u\n", a[0],a[1],a[2],a[3],a[4],a[5],a[6],a[7],a[8],a[9],a[10],a[11],a[12],a[13]); dc_host_log(b); memset(g_dc_adsr_stat, 0, sizeof g_dc_adsr_stat); }
      g0 = g_dc_stats.gte_ops; d0 = g_dc_stats.dispatches; w0 = g_dc_stats.gp0_words; }
#endif
#ifdef DC_PROFHUD
    { static unsigned secs; if (++secs % 4 == 0) ph_report(g_dc_hud_text + 3, DC_HUD_LINES - 3); }
#endif
    g_dc_hud_gen++;
    last = t; polls = flips = 0;
}
#endif
static void perf_report(const DcGpuDisplay* d)
{
    static unsigned polls, flips, last_total, lx = ~0u, ly = ~0u;
#ifdef DC_PERFHUD
    hud_update(d);
#endif
    polls++;
    if ((unsigned)d->x != lx || (unsigned)d->y != ly) { flips++; lx = (unsigned)d->x; ly = (unsigned)d->y; }
    unsigned t = s_vblanks_total;
#ifdef DC_SOFTLOG
    { static unsigned lsw; extern unsigned g_dc_softlog[4][2], g_dc_softlog_shown[3], g_dc_softlog_why[4];
      if (t - lsw >= 120) { lsw = t; char b[200];
        snprintf(b, sizeof b, "[sw %u] shadow %u/%u softfr %u/%u vram %u/%u other %u/%u blits %u softshow %u why %u %u %u %u\n", t,
                 g_dc_softlog[0][0], g_dc_softlog[0][1] >> 10, g_dc_softlog[1][0], g_dc_softlog[1][1] >> 10,
                 g_dc_softlog[2][0], g_dc_softlog[2][1] >> 10, g_dc_softlog[3][0], g_dc_softlog[3][1] >> 10,
                 g_dc_softlog_shown[0], g_dc_softlog_shown[1], g_dc_softlog_why[0], g_dc_softlog_why[1], g_dc_softlog_why[2], g_dc_softlog_why[3]);
        dbgio_write_str(b); memset(g_dc_softlog_why, 0, sizeof g_dc_softlog_why); memset(g_dc_softlog, 0, sizeof g_dc_softlog); memset(g_dc_softlog_shown, 0, sizeof g_dc_softlog_shown); } }
#endif
#if defined(DC_LOG) || defined(DC_PROFILE)
    if (t - last_total >= 600) {
        char b[96];
        snprintf(b, sizeof b, "[perf] %u vblanks: guest saw %u, %u frames drawn\n", t - last_total, polls, flips);
        dbgio_write_str(b);
        { extern uint32_t g_dc_spu_peak, g_dc_spu_keyons, g_dc_tmr_irqs[3], g_dc_spu_us, g_dc_spu_frames, g_dc_drv_us, g_dc_spu_smp_bytes, g_dc_spu_smp_fail;
          char sb[128];
          snprintf(sb, sizeof sb, "[snd] keyons %u peak %u tmr2 %u mix %u ms/%u fr drv %u ms smp %u KB fail %u\n", (unsigned)g_dc_spu_keyons, (unsigned)g_dc_spu_peak,
                   (unsigned)g_dc_tmr_irqs[2], (unsigned)(g_dc_spu_us / 1000), (unsigned)g_dc_spu_frames, (unsigned)(g_dc_drv_us / 1000),
                   (unsigned)(g_dc_spu_smp_bytes >> 10), (unsigned)g_dc_spu_smp_fail);
          dbgio_write_str(sb);
          g_dc_spu_peak = 0; g_dc_spu_us = g_dc_spu_frames = g_dc_drv_us = 0; }
        if (g_dc_pvr_on) {
            extern unsigned g_dc_pvr_stat[4];
            snprintf(b, sizeof b, "[pvr] prims %u, software %u, textures %u, scenes %u\n",
                     g_dc_pvr_stat[0], g_dc_pvr_stat[1], g_dc_pvr_stat[2], g_dc_pvr_stat[3]);
            dbgio_write_str(b);
            memset(g_dc_pvr_stat, 0, sizeof g_dc_pvr_stat);
#ifdef DC_PROFILE
            { extern unsigned g_dc_soft_stat[4];
              snprintf(b, sizeof b, "[soft] shadowed %u other %u triangles %u area %u\n", g_dc_soft_stat[0], g_dc_soft_stat[1], g_dc_soft_stat[2], g_dc_soft_stat[3]);
              dbgio_write_str(b); memset(g_dc_soft_stat, 0, sizeof g_dc_soft_stat); }
            { extern unsigned g_dc_rw_stat[8], g_dc_pvr_wait_us[8];
              snprintf(b, sizeof b, "[rw] clut %u band %u refresh %u new %u page4 %u  W rb %u split %u rect %u\n", g_dc_rw_stat[1], g_dc_rw_stat[2], g_dc_rw_stat[3], g_dc_rw_stat[4], g_dc_rw_stat[5],
                       g_dc_pvr_wait_us[4] / 1000, g_dc_pvr_wait_us[5] / 1000, g_dc_pvr_wait_us[6] / 1000); g_dc_pvr_wait_us[4] = g_dc_pvr_wait_us[5] = g_dc_pvr_wait_us[6] = 0;
              dbgio_write_str(b); memset(g_dc_rw_stat, 0, sizeof g_dc_rw_stat); }
#endif
        }
#ifdef DC_LOG
        { void dc_cd_debug(char*, unsigned); void dc_mdec_debug(char*, unsigned); int dc_dma1_debug(void);
          char db[200]; dc_cd_debug(db, sizeof db); dbgio_write_str(db); dc_mdec_debug(db, sizeof db); dbgio_write_str(db);
          snprintf(db, sizeof db, "[dma1] %d\n", dc_dma1_debug()); dbgio_write_str(db); }
        { static unsigned had, dumped; void dc_cd_dump_recent(void);
          if (flips > 50) had = 1; else if (flips == 0 && had && !dumped) { dumped = 1; dc_cd_dump_recent(); } }
#endif
        last_total = t; polls = flips = 0;
#ifdef DC_PROFILE
        unsigned n = g_prof_n;
        for (unsigned i = 0; i < n; i++) {
            snprintf(b, sizeof b, "[pc] %08lx %08lx\n", (unsigned long)g_prof_pc[i], (unsigned long)g_prof_pr[i]);
            dbgio_write_str(b);
        }
        g_prof_n = 0;
#endif
#ifdef DC_CONVSTAT
        { void dc_convstat_dump(void); dc_convstat_dump(); }
#endif
    }
#endif
}

void dc_host_vblank(void)
{
    static unsigned n;
    DcGpuDisplay d; dc_gpu_display(&d);
    perf_report(&d);
    audio_poll();
    if (g_dc_pvr_on) { dc_gpu_pvr_vblank(); return; }
    if (++n < 180) return;          /* leave the boot messages up for ~3 s */
    if (!d.enabled || d.depth24 || d.w <= 0 || d.h <= 0) return;
    int sx = d.w <= 320 ? 2 : 1, sy = d.h <= 240 ? 2 : 1;
    int w = d.w * sx > 640 ? 640 / sx : d.w, h = d.h * sy > 480 ? 480 / sy : d.h;
    /* Each output line is built in a cached buffer and sent to video memory
     * with the store queues (32-byte bursts), once or twice for doubled
     * lines: writing video memory a pixel at a time, and reading it back to
     * double a line, cost several milliseconds per frame. */
    static uint32_t line[320] __attribute__((aligned(32)));
    int bytes = ((w * sx * 2) + 31) & ~31;
    for (int y = 0; y < h; y++) {
        const uint16_t* src = &g_dc_vram[((d.y + y) & 511) * 1024];
        if (sx == 2) {
            for (int x = 0; x < w; x++) {
                uint32_t p = s_bgr2rgb[src[(d.x + x) & 1023] & 0x7FFF];
                line[x] = p | (p << 16);
            }
        } else {
            uint16_t* l16 = (uint16_t*)line;
            for (int x = 0; x < w; x++) l16[x] = s_bgr2rgb[src[(d.x + x) & 1023] & 0x7FFF];
        }
        uint16_t* dst = vram_s + (y * sy) * 640;
        sq_cpy(dst, line, (size_t)bytes);
        if (sy == 2) sq_cpy(dst + 640, line, (size_t)bytes);
    }
}

/* ---- entry ------------------------------------------------------------ */
static int open_first(const char* const* paths, void** data, size_t* size, const char** used)
{
    for (int i = 0; paths[i]; i++)
        if (dc_host_read_file(paths[i], data, size) == 0) { *used = paths[i]; return 0; }
    return -1;
}

/* Boot steps are printed on screen with a pause after each, so a crash
 * leaves the last step reached visible. The PS1 picture replaces them once
 * the game has run for a few seconds. */
static void step(const char* msg)
{
    dc_host_log(msg); dc_host_log("\n");
    thd_sleep(700);
}

/* Keep the screen as it is after a fatal error instead of rebooting. */
static void hang_at_exit(void) { for (;;) thd_sleep(1000); }

static void* s_exe; static size_t s_exe_size;

static void* game_thread(void* arg)
{
    (void)arg;
    step("[xg] 5/5 starting the game");
#ifndef DC_SOFT_GPU
    /* PowerVR rendering; build with -DDC_SOFT_GPU for the software one */
    if (dc_gpu_pvr_init()) dc_host_log("[xg] PowerVR init failed, software rendering\n");
#endif
    return (void*)(intptr_t)dc_boot_exe(s_exe, s_exe_size);
}

int main(int argc, char** argv)
{
    (void)argc; (void)argv;
    video_init();
    atexit(hang_at_exit);
    step("[xg] XenoTest Dreamcast - diagnostic boot");
    step("[xg] 1/5 KallistiOS and video ready");
    static const char* const exe_paths[] = {"/hd/PSX.EXE", "/cd/PSX.EXE", "/pc/PSX.EXE", "/rd/PSX.EXE", 0};
    static const char* const disc_paths[] = {"/cd/DISC.BIN", "/pc/DISC.BIN", 0};
    const char* used;
    char msg[96];
    if (open_first(exe_paths, &s_exe, &s_exe_size, &used)) { step("[xg] ERROR: PSX.EXE not found"); return 1; }
    snprintf(msg, sizeof msg, "[xg] 2/5 EXE %s (%u bytes)", used, (unsigned)s_exe_size);
    step(msg);
    if (hd_find("DISC.BIN", &s_disc_fad, &s_disc_size)) s_disc_fad = 0;
    for (int i = 0; disc_paths[i] && !s_disc_fad && s_disc == FILEHND_INVALID; i++)
        s_disc = fs_open(disc_paths[i], O_RDONLY);
    step(!s_disc_fad && s_disc == FILEHND_INVALID ? "[xg] 3/5 WARNING: DISC.BIN not found" :
         s_disc_fad ? "[xg] 3/5 disc image open (GD-ROM)" : "[xg] 3/5 disc image open");
    uint8_t sec[2352];
    step(dc_host_cd_read_sector(16, sec) == 0 ? "[xg] 4/5 disc sector read ok" : "[xg] 4/5 ERROR: disc sector read failed");
    /* The kernel thread has a 64 KB stack; give the game 1 MB. */
    kthread_attr_t at = {0};
    at.stack_size = 1024 * 1024;
    at.label = "game";
    kthread_t* t = thd_create_ex(&at, game_thread, 0);
    if (!t) { step("[xg] ERROR: cannot create the game thread"); return 1; }
    void* rv = 0;
    thd_join(t, &rv);
    return (int)(intptr_t)rv;
}

/* ---- converted movies -------------------------------------------------
 * make_gdi.py turns each movie of the disc (an STR stream: MDEC frames and
 * XA audio, read in real time) into MPEG-1 video + MP2 audio (MV/Mnnnnnn.MPG,
 * nnnnnn = its first LBA on the PS1 disc; MV/INDEX.BIN lists first and last
 * LBAs). When the game starts streaming a movie, the CD emulation hands it
 * here: it plays in full (START skips), then the game is given the movie's
 * last frames, so its own player ends as it would. */
#include <stddef.h>
#define PL_MPEG_IMPLEMENTATION
#define PLM_NO_STDIO
#include "pl_mpeg.h"

void dc_gpu_pvr_movie_frame(const uint8_t* y, const uint8_t* cb, const uint8_t* cr, int w, int h, int ys, int cs);
typedef struct { uint32_t fad, size, off; } MvSrc;
static uint8_t s_mv_chunk[16384] __attribute__((aligned(32)));
static void mv_load(plm_buffer_t* b, void* user)
{
    MvSrc* m = user;
    if (m->off >= m->size) { plm_buffer_signal_end(b); return; }
    uint32_t n = m->size - m->off;
    if (n > sizeof s_mv_chunk) n = sizeof s_mv_chunk;
    if (hd_read(m->fad, m->off, s_mv_chunk, n)) { plm_buffer_signal_end(b); return; }
    m->off += n;
    plm_buffer_write(b, s_mv_chunk, n);
    audio_poll();                       /* a disc read can take a while */
}

static uint32_t* s_mv_index;            /* first, last LBA pairs */
static unsigned s_mv_n;
static int s_mv_tried;

static int mv_start_pressed(void)
{
    maple_device_t* dev = maple_enum_type(0, MAPLE_FUNC_CONTROLLER);
    if (!dev) return 0;
    cont_state_t* st = (cont_state_t*)maple_dev_status(dev);
    return st && (st->buttons & CONT_START);
}

/* The first sector of the last-but-one frame of the stream ending at `last`. */
#ifndef MV_BACK
#define MV_BACK 2
#endif
static uint32_t mv_tail(uint32_t first, uint32_t last)
{
    static uint8_t sec[2352];
    int found = 0;
    for (uint32_t l = last; l > first && l + 40u * MV_BACK + 200u > last; l--) {
        if (dc_host_cd_read_sector(l, sec)) break;
        const uint8_t* h = sec + 24;
        if (h[0] == 0x60 && h[1] == 0x01 && h[2] == 0x01 && h[3] == 0x80 && h[4] == 0 && h[5] == 0)
            if (++found == MV_BACK) return l;
    }
    return last > first + 20 ? last - 20 : first;
}

unsigned g_dc_movie_vblanks;            /* VBlanks the last movie lasted */
int dc_host_movie_play(uint32_t lba, uint32_t* resume)
{
    if (!s_mv_tried) {
        s_mv_tried = 1;
        uint32_t fad, n;
        if (hd_find("MV/INDEX.BIN", &fad, &n) == 0 && n >= 8 && n < 4096) {
            s_mv_index = malloc(n);
            if (s_mv_index && hd_read(fad, 0, s_mv_index, n) == 0) s_mv_n = n / 8;
        }
    }
    unsigned i;
    for (i = 0; i < s_mv_n; i++)
        if (lba + 4 >= s_mv_index[i * 2] && lba < s_mv_index[i * 2] + 16) break;
    if (i == s_mv_n) return 0;
    const uint32_t first = s_mv_index[i * 2], last = s_mv_index[i * 2 + 1];
    /* the game's player may start the stream again right after: it was
       played, go on with its end */
    static uint32_t played_first = ~0u; static uint64_t played_t;
    if (first == played_first && timer_us_gettime64() - played_t < 5000000u) { *resume = mv_tail(first, last); return 1; }
    char name[32]; snprintf(name, sizeof name, "MV/M%06u.MPG", (unsigned)first);
    static MvSrc src;
    if (hd_find(name, &src.fad, &src.size)) return 0;
    src.off = 0;
    plm_buffer_t* buf = plm_buffer_create_with_capacity(64 * 1024);
    if (!buf) return 0;
    plm_buffer_set_load_callback(buf, mv_load, &src);
    plm_t* p = plm_create_with_buffer(buf, 1);
    if (!p) return 0;
    plm_set_audio_enabled(p, 1);
    plm_set_loop(p, 0);
    { char b[80]; snprintf(b, sizeof b, "[mv] playing %s (%u bytes)\n", name, (unsigned)src.size); dbgio_write_str(b); }
    const unsigned rate = (unsigned)plm_get_samplerate(p);
    static int16_t pcm[1152 * 2];
    if (rate) dc_host_audio_push(pcm, 0, rate);     /* the stream at the movie's rate (restarts the ring) */
    const unsigned a0 = s_aud_w;
    int audio_done = !rate, held = mv_start_pressed();
    const uint64_t t0 = timer_us_gettime64();
    unsigned shown = 0, frames = 0, late = 0;
    /* the sound is the clock while it plays; if the stream stops taking
       samples, the timer carries on from where it was */
    int aclock = rate != 0;
    uint64_t tbase = t0, a_seen_t = t0; unsigned a_seen = a0;
    for (;;) {
        /* keep about a third of a second of sound queued */
        while (!audio_done && s_aud_w - s_aud_r < rate / 2) {
            plm_samples_t* sm = plm_decode_audio(p);
            if (!sm) { audio_done = 1; break; }
            for (unsigned k = 0; k < sm->count * 2; k++) {
                float v = sm->interleaved[k] * 32767.0f;
                pcm[k] = (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int)v);
            }
            dc_host_audio_push(pcm, sm->count, rate);
        }
        plm_frame_t* f = plm_decode_video(p);
        if (!f) break;
        frames++;
        /* the clock: sound played so far, else the timer (15 frames a second) */
        const uint64_t due = (uint64_t)frames * 1000000u / 15u;
        for (;;) {
            const uint64_t tn = timer_us_gettime64();
            if (aclock && !audio_done) {
                if (s_aud_r != a_seen) { a_seen = s_aud_r; a_seen_t = tn; }
                else if (tn - a_seen_t > 300000u) aclock = 0;
            } else if (aclock) aclock = 0;
            uint64_t now;
            if (aclock) { now = (uint64_t)(s_aud_r - a0) * 1000000u / rate; tbase = tn - now; }
            else now = tn - tbase;
            if (now + 2000u >= due || now > due + 200000u) {
                /* late frames are not shown, but never more than two in a
                   row: a decoder slower than the movie plays it slowly
                   instead of holding one picture */
                if (now < due + 2u * 66667u || late >= 2) { dc_gpu_pvr_movie_frame(f->y.data, f->cb.data, f->cr.data, (int)f->width, (int)f->height, (int)f->y.width, (int)f->cb.width); shown++; late = 0; }
                else late++;
                break;
            }
            audio_poll();
            thd_sleep(1);
        }
        int st = mv_start_pressed();
        /* the game's own player would take the same press as a skip of
           the few frames it is given after this, and stop on a black screen */
        if (st && !held) { s_mv_hide_start = 1; break; }
        held = st;
    }
    plm_destroy(p);
    *resume = mv_tail(first, last);
    played_first = first; played_t = timer_us_gettime64();
    s_pause_us += played_t - t0;                    /* the game did not see that time */
    g_dc_movie_vblanks = (unsigned)((played_t - t0) * 60u / 1000000u);
    /* skipped or not, the game's player is told the whole movie went by
       (2x drive: 150 sectors a second); credited less, it waits on for
       frames that never come */
    { const unsigned full = (last - first + 1u) * 2u / 5u;
      if (g_dc_movie_vblanks < full) g_dc_movie_vblanks = full; }
    (void)dc_host_take_vblanks();
    { char b[80]; snprintf(b, sizeof b, "[mv] %u frames decoded, %u shown, resume at %u\n", frames, shown, (unsigned)*resume); dbgio_write_str(b); }
    return 1;
}

/* ---- memory card on the VMU ------------------------------------------- */
/* Each PS1 card file is one VMU file named "XG" + a hash of its name, with
 * a VMS header (title, icon taken from the PS1 save's own icon) and as
 * payload the 20-byte PS1 name followed by the file's blocks. The first
 * memory card found on the maple bus is used. */
#include <dc/vmu_pkg.h>
#include <dc/vmufs.h>
#include <kos/fs.h>

int dc_host_card_save(const char* name, const uint8_t* data, uint32_t size);
static int vmu_dir(char* out, size_t n)
{
    maple_device_t* dev = maple_enum_type(0, MAPLE_FUNC_MEMCARD);
    if (!dev) return -1;
    snprintf(out, n, "/vmu/%c%d", 'a' + dev->port, dev->unit);
    return 0;
}

static void vmu_name(const char* psx, char* out, size_t n)
{
    uint32_t h = 2166136261u;
    for (const char* p = psx; *p; p++) h = (h ^ (uint8_t)*p) * 16777619u;
    snprintf(out, n, "XG%08lX", (unsigned long)h);
}

int dc_host_card_load(void (*add)(const char* name, const uint8_t* data, uint32_t size))
{
    char dir[16], path[48];
    if (vmu_dir(dir, sizeof dir)) { dc_host_log("[card] no VMU\n"); return -1; }
#ifdef DC_CARD_SELFTEST
    { static uint8_t t[8192]; memset(t, 0x5A, sizeof t); t[0] = 'S'; t[1] = 'C';
      int r = dc_host_card_save("BASLUS-00664TEST", t, sizeof t);
      char b[48]; snprintf(b, sizeof b, "[card] selftest save %d\n", r); dc_host_log(b); }
#endif
    file_t d = fs_open(dir, O_RDONLY | O_DIR);
    if (d < 0) return -1;
    char names[24][16]; int cnt = 0;
    const dirent_t* e;
    while ((e = fs_readdir(d)) && cnt < 24)
        if (!strncmp(e->name, "XG", 2) && strlen(e->name) < 16) strcpy(names[cnt++], e->name);
    fs_close(d);
    for (int i = 0; i < cnt; i++) {
        snprintf(path, sizeof path, "%s/%s", dir, names[i]);
        file_t f = fs_open(path, O_RDONLY);
        if (f < 0) continue;
        size_t sz = fs_total(f);
        uint8_t* buf = (uint8_t*)malloc(sz);
        /* KallistiOS's VMU file system reads past the VMS header: what comes
           back is the payload, padded to whole 512-byte blocks */
        vmu_pkg_t pkg;
        const uint8_t* pay = buf; int len = (int)sz;
        if (buf && fs_read(f, buf, sz) == (ssize_t)sz && len > 20) {
            if (!vmu_pkg_parse(buf, sz, &pkg)) { pay = pkg.data; len = pkg.data_len; }
            char nm[21]; memcpy(nm, pay, 20); nm[20] = 0;
            add(nm, pay + 20, (uint32_t)len - 20u);
#ifdef DC_LOG
            { char b[80]; snprintf(b, sizeof b, "[card] %s: %s, %d bytes\n", names[i], nm, len - 20); dc_host_log(b); }
#endif
        }
#ifdef DC_LOG
        else { char b[64]; snprintf(b, sizeof b, "[card] %s: unreadable (%d bytes)\n", names[i], (int)sz); dc_host_log(b); }
#endif
        free(buf);
        fs_close(f);
    }
    return cnt;
}

int dc_host_card_save(const char* name, const uint8_t* data, uint32_t size)
{
    char dir[16], vn[16], path[48];
    if (vmu_dir(dir, sizeof dir)) return -1;
    vmu_name(name, vn, sizeof vn);
    snprintf(path, sizeof path, "%s/%s", dir, vn);
    uint8_t* pay = (uint8_t*)malloc(size + 20u);
    if (!pay) return -1;
    memset(pay, 0, 20); strncpy((char*)pay, name, 20);
    memcpy(pay + 20, data, size);
    static uint8_t icon[512];
    vmu_pkg_t pkg;
    memset(&pkg, 0, sizeof pkg);
    strcpy(pkg.desc_short, "XENOGEARS");
    strncpy(pkg.desc_long, name, sizeof pkg.desc_long - 1);
    strcpy(pkg.app_id, "XENOGEARS-DC");
    pkg.icon_cnt = 1; pkg.icon_anim_speed = 0; pkg.eyecatch_type = VMUPKG_EC_NONE;
    pkg.icon_data = icon;
    /* PS1 save header: 16-colour palette (BGR555) at 0x60, 16x16 4bpp icon at
       0x80, low nibble first. VMU icon: 32x32 4bpp, high nibble first, ARGB4444. */
    if (size >= 0x100 && data[0] == 'S' && data[1] == 'C') {
        for (int i = 0; i < 16; i++) {
            uint16_t c = (uint16_t)(data[0x60 + 2 * i] | data[0x61 + 2 * i] << 8);
            unsigned r = (c & 31) >> 1, g = ((c >> 5) & 31) >> 1, b = ((c >> 10) & 31) >> 1;
            pkg.icon_pal[i] = (uint16_t)((i || c ? 0xF000 : 0) | r << 8 | g << 4 | b);
        }
        for (int y = 0; y < 32; y++) for (int x = 0; x < 32; x += 2) {
            uint8_t s = data[0x80 + (y / 2) * 8 + (x / 2) / 2];
            unsigned p = (x / 2) & 1 ? s >> 4 : s & 15;
            icon[y * 16 + x / 2] = (uint8_t)(p << 4 | p);
        }
    } else {
        pkg.icon_pal[0] = 0xF000; pkg.icon_pal[1] = 0xF8CF;
        for (int i = 0; i < 512; i++) icon[i] = (uint8_t)(((i / 16) / 4 + (i % 16) / 2) & 1 ? 0x11 : 0x00);
    }
    pkg.data_len = (int)size + 20;
    pkg.data = pay;
    uint8_t* out; int outsz;
    int r = -1;
    if (!vmu_pkg_build(&pkg, &out, &outsz)) {
        fs_unlink(path);
        file_t f = fs_open(path, O_WRONLY);
        if (f >= 0) { r = fs_write(f, out, outsz) == outsz ? 0 : -1; fs_close(f); }
        free(out);
    }
    free(pay);
    return r;
}

int dc_host_card_erase(const char* name)
{
    char dir[16], vn[16], path[48];
    if (vmu_dir(dir, sizeof dir)) return -1;
    vmu_name(name, vn, sizeof vn);
    snprintf(path, sizeof path, "%s/%s", dir, vn);
    return fs_unlink(path);
}
