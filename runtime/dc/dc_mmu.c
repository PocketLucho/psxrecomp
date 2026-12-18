/* dc_mmu.c - guest memory through the SH-4 MMU (DC_GUEST_RAM_MMU).
 *
 * Generated code built with DC_GUEST_RAM_MMU accesses guest address a as the
 * host pointer (a & 0x0FFFFFFF), with no range check. That pointer is in the
 * SH-4 P0 area, which the MMU translates:
 *   0x00000000-0x007FFFFF  -> g_dc_ram (2 MB, mirrored 4 times; 1 MB pages)
 *   0x0F800000-0x0F800FFF  -> g_dc_scratch (4 KB page; guest 0x1F800000; the
 *                             bytes after the 1 KB scratchpad are unused)
 * (Bit 28 is dropped so that no pointer falls in the SH-4 area 7,
 * 0x1C000000-0x1FFFFFFF, which is not translated like the rest of P0.)
 * Everything else (PS1 I/O, BIOS ROM, expansion) has no TLB entry, so the
 * access raises a TLB-miss exception. The handler decodes the faulting SH-4
 * load/store, and sends the CPU to dc_mmio_tramp, which saves every register,
 * calls the normal slow accessor (dc_read32/dc_write32...) in thread context
 * (it may wait on the PVR, start DMA, and so on), writes the loaded value into
 * the destination register and resumes after the instruction. A faulting
 * access in a branch delay slot is handled too: the branch is emulated.
 *
 * The pages are cached; g_dc_ram is 1 MB aligned and g_dc_scratch 16 KB
 * aligned, so P0 and P1 views of the same byte use the same cache line.
 */
#if defined(DC_GUEST_RAM_MMU) && defined(_arch_dreamcast)
#include "dc_runtime.h"
#include <arch/mmu.h>
#include <arch/irq.h>
#include <arch/arch.h>
#include <kos/dbgio.h>
#include <stdio.h>

extern uint8_t g_dc_ram[0x200000];
extern uint8_t g_dc_scratch[1024];
uint32_t dc_read32(uint32_t a);
uint16_t dc_read16(uint32_t a);
uint8_t dc_read8(uint32_t a);
void dc_write32(uint32_t a, uint32_t v);
void dc_write16(uint32_t a, uint16_t v);
void dc_write8(uint32_t a, uint8_t v);

/* Register frame built by dc_mmio_tramp, lowest address first. */
typedef struct {
    uint32_t fr_rev[16];   /* fr15 .. fr0 */
    uint32_t fpscr, fpul, t, macl, mach, pr;
    uint32_t r_rev[13];    /* r14 .. r2 */
    uint32_t r0, retpc, r1;
} MmioFrame;

/* One pending access, filled by the exception handler and consumed by the
   trampoline. Only the game thread runs guest code, so one slot is enough. */
static volatile struct {
    uint32_t addr, val, retpc;
    uint8_t store, size, reg, fp;
} s_pend;
volatile uint32_t g_dc_mmio_traps;
uint32_t dc_lw_slow(uint32_t a); uint32_t dc_lh_slow(uint32_t a); uint32_t dc_lb_slow(uint32_t a);
void dc_sw_slow(uint32_t a, uint32_t v); void dc_sh_slow(uint32_t a, uint32_t v); void dc_sb_slow(uint32_t a, uint32_t v);

void dc_mmio_tramp(void);

static uint32_t* frame_reg(MmioFrame* f, int n)
{
    if (n == 0) return &f->r0;
    if (n == 1) return &f->r1;
    return &f->r_rev[14 - n];
}

#ifdef DC_LOG
/* last 64 traps (pc, address, sr, pr) and service enter/exit counts, for RAM dumps */
volatile uint32_t g_mmu_ring[4 + 64 * 4] __attribute__((used));
#define RING(x) x
#else
#define RING(x)
#endif
void dc_mmio_service(MmioFrame* f)
{
    RING(g_mmu_ring[2]++);
    /* Copy first: the accessor may run guest code (DMA callbacks, interrupt
       delivery) that traps again and reuses s_pend. */
    uint32_t a = s_pend.addr, val = s_pend.val, retpc = s_pend.retpc;
    unsigned store = s_pend.store, size = s_pend.size, reg = s_pend.reg, fp = s_pend.fp;
    if (store) {
        if (size == 4) dc_sw_slow(a, val);
        else if (size == 2) dc_sh_slow(a, val);
        else dc_sb_slow(a, val);
    } else {
        uint32_t v;
        if (size == 4) v = dc_lw_slow(a);
        else if (size == 2) v = (uint32_t)(int32_t)(int16_t)dc_lh_slow(a);
        else v = (uint32_t)(int32_t)(int8_t)dc_lb_slow(a);
        if (fp) f->fr_rev[15 - reg] = v;
        else *frame_reg(f, (int)reg) = v;
    }
    f->retpc = retpc;
    RING(g_mmu_ring[3]++);
#ifdef DC_LOG
    if (g_dc_mmio_traps <= 40) { char b[128]; snprintf(b, sizeof b, "[trap] a=%08lX st=%u sz=%u reg=%u fp=%u next=%08lX\n",
        (unsigned long)a, store, size, reg, fp, (unsigned long)retpc); dc_host_log(b); }
#endif
}

__asm__(
"   .text\n"
"   .align 2\n"
"   .globl _dc_mmio_tramp\n"
"_dc_mmio_tramp:\n"
"   mov.l   r1,@-r15\n"
"   add     #-4,r15\n"
"   mov.l   r0,@-r15\n"
"   mov.l   r2,@-r15\n"
"   mov.l   r3,@-r15\n"
"   mov.l   r4,@-r15\n"
"   mov.l   r5,@-r15\n"
"   mov.l   r6,@-r15\n"
"   mov.l   r7,@-r15\n"
"   mov.l   r8,@-r15\n"
"   mov.l   r9,@-r15\n"
"   mov.l   r10,@-r15\n"
"   mov.l   r11,@-r15\n"
"   mov.l   r12,@-r15\n"
"   mov.l   r13,@-r15\n"
"   mov.l   r14,@-r15\n"
"   sts.l   pr,@-r15\n"
"   sts.l   mach,@-r15\n"
"   sts.l   macl,@-r15\n"
"   movt    r0\n"
"   mov.l   r0,@-r15\n"
"   sts.l   fpul,@-r15\n"
"   sts.l   fpscr,@-r15\n"
"   sts     fpscr,r0\n"
"   mov.l   2f,r1\n"
"   and     r1,r0\n"
"   lds     r0,fpscr\n"          /* clear SZ, PR, FR; keep DN and rounding */
"   fmov.s  fr0,@-r15\n"
"   fmov.s  fr1,@-r15\n"
"   fmov.s  fr2,@-r15\n"
"   fmov.s  fr3,@-r15\n"
"   fmov.s  fr4,@-r15\n"
"   fmov.s  fr5,@-r15\n"
"   fmov.s  fr6,@-r15\n"
"   fmov.s  fr7,@-r15\n"
"   fmov.s  fr8,@-r15\n"
"   fmov.s  fr9,@-r15\n"
"   fmov.s  fr10,@-r15\n"
"   fmov.s  fr11,@-r15\n"
"   fmov.s  fr12,@-r15\n"
"   fmov.s  fr13,@-r15\n"
"   fmov.s  fr14,@-r15\n"
"   fmov.s  fr15,@-r15\n"
"   mov     r15,r4\n"
"   mov.l   1f,r0\n"
"   jsr     @r0\n"
"   nop\n"
"   fmov.s  @r15+,fr15\n"
"   fmov.s  @r15+,fr14\n"
"   fmov.s  @r15+,fr13\n"
"   fmov.s  @r15+,fr12\n"
"   fmov.s  @r15+,fr11\n"
"   fmov.s  @r15+,fr10\n"
"   fmov.s  @r15+,fr9\n"
"   fmov.s  @r15+,fr8\n"
"   fmov.s  @r15+,fr7\n"
"   fmov.s  @r15+,fr6\n"
"   fmov.s  @r15+,fr5\n"
"   fmov.s  @r15+,fr4\n"
"   fmov.s  @r15+,fr3\n"
"   fmov.s  @r15+,fr2\n"
"   fmov.s  @r15+,fr1\n"
"   fmov.s  @r15+,fr0\n"
"   lds.l   @r15+,fpscr\n"
"   lds.l   @r15+,fpul\n"
"   mov.l   @r15+,r0\n"
"   shlr    r0\n"                 /* T = saved T */
"   lds.l   @r15+,macl\n"
"   lds.l   @r15+,mach\n"
"   lds.l   @r15+,pr\n"
"   mov.l   @r15+,r14\n"
"   mov.l   @r15+,r13\n"
"   mov.l   @r15+,r12\n"
"   mov.l   @r15+,r11\n"
"   mov.l   @r15+,r10\n"
"   mov.l   @r15+,r9\n"
"   mov.l   @r15+,r8\n"
"   mov.l   @r15+,r7\n"
"   mov.l   @r15+,r6\n"
"   mov.l   @r15+,r5\n"
"   mov.l   @r15+,r4\n"
"   mov.l   @r15+,r3\n"
"   mov.l   @r15+,r2\n"
"   mov.l   @r15+,r0\n"
"   mov.l   @r15+,r1\n"           /* r1 = resume pc */
"   jmp     @r1\n"
"   mov.l   @r15+,r1\n"           /* delay slot: real r1 */
"   .align 2\n"
"1: .long   _dc_mmio_service\n"
"2: .long   0xFFC7FFFF\n"
);

static void mmu_fail(const char* why, irq_context_t* c, uint32_t tea)
{
    char b[160];
    snprintf(b, sizeof b, "[mmu] %s pc=%08lX op=%04X tea=%08lX pr=%08lX\n", why, (unsigned long)c->pc,
             (unsigned)*(const uint16_t*)c->pc, (unsigned long)tea, (unsigned long)c->pr);
    dc_host_log(b);
    dbgio_printf("%s", b);
    arch_panic("guest MMU fault");
}

/* Decodes one SH-4 load/store. Returns 0 if op is not one we emulate. */
static int decode_access(uint16_t op, irq_context_t* c)
{
    unsigned n = (op >> 8) & 15, m = (op >> 4) & 15, lo = op & 15;
    static const uint8_t sz3[3] = { 1, 2, 4 };
    switch (op >> 12) {
    case 0x6:   /* mov.x @Rm,Rn / @Rm+,Rn */
        if (lo <= 2) { s_pend.store = 0; s_pend.size = sz3[lo]; s_pend.reg = n; return 1; }
        if (lo >= 4 && lo <= 6) { s_pend.store = 0; s_pend.size = sz3[lo - 4]; s_pend.reg = n; c->r[m] += s_pend.size; return 1; }
        return 0;
    case 0x2:   /* mov.x Rm,@Rn / Rm,@-Rn */
        if (lo <= 2) { s_pend.store = 1; s_pend.size = sz3[lo]; s_pend.val = c->r[m]; return 1; }
        if (lo >= 4 && lo <= 6) { s_pend.store = 1; s_pend.size = sz3[lo - 4]; s_pend.val = c->r[m]; c->r[n] -= s_pend.size; return 1; }
        return 0;
    case 0x0:
        if (lo >= 0xC && lo <= 0xE) { s_pend.store = 0; s_pend.size = sz3[lo - 0xC]; s_pend.reg = n; return 1; }  /* @(R0,Rm),Rn */
        if (lo >= 0x4 && lo <= 0x6) { s_pend.store = 1; s_pend.size = sz3[lo - 4]; s_pend.val = c->r[m]; return 1; } /* Rm,@(R0,Rn) */
        return 0;
    case 0x5: s_pend.store = 0; s_pend.size = 4; s_pend.reg = n; return 1;              /* mov.l @(d,Rm),Rn */
    case 0x1: s_pend.store = 1; s_pend.size = 4; s_pend.val = c->r[m]; return 1;        /* mov.l Rm,@(d,Rn) */
    case 0x8:
        switch (n) {
        case 0x4: s_pend.store = 0; s_pend.size = 1; s_pend.reg = 0; return 1;          /* mov.b @(d,Rm),R0 */
        case 0x5: s_pend.store = 0; s_pend.size = 2; s_pend.reg = 0; return 1;          /* mov.w @(d,Rm),R0 */
        case 0x0: s_pend.store = 1; s_pend.size = 1; s_pend.val = c->r[0]; return 1;    /* mov.b R0,@(d,Rn) */
        case 0x1: s_pend.store = 1; s_pend.size = 2; s_pend.val = c->r[0]; return 1;    /* mov.w R0,@(d,Rn) */
        }
        return 0;
    case 0xF:   /* fmov.s, only with FPSCR.SZ = 0 */
        if (c->fpscr & (1u << 20)) return 0;
        s_pend.size = 4; s_pend.fp = 1;
        switch (lo) {
        case 0x8: s_pend.store = 0; s_pend.reg = n; return 1;                          /* @Rm,FRn */
        case 0x9: s_pend.store = 0; s_pend.reg = n; c->r[m] += 4; return 1;            /* @Rm+,FRn */
        case 0x6: s_pend.store = 0; s_pend.reg = n; return 1;                          /* @(R0,Rm),FRn */
        case 0xA: s_pend.store = 1; s_pend.val = c->fr[m]; return 1;                   /* FRm,@Rn */
        case 0xB: s_pend.store = 1; s_pend.val = c->fr[m]; c->r[n] -= 4; return 1;     /* FRm,@-Rn */
        case 0x7: s_pend.store = 1; s_pend.val = c->fr[m]; return 1;                   /* FRm,@(R0,Rn) */
        }
        return 0;
    }
    return 0;
}

/* If op is a delayed branch, returns 1 and its target (after the delay slot). */
static int branch_target(uint16_t op, uint32_t pc, irq_context_t* c, uint32_t* to)
{
    unsigned n = (op >> 8) & 15;
    int t = c->sr & 1;
    if ((op & 0xF000) == 0xA000 || (op & 0xF000) == 0xB000) {            /* bra / bsr */
        int32_t d = (int32_t)((uint32_t)(op & 0xFFF) << 20) >> 19;
        *to = pc + 4 + d;
        if ((op & 0xF000) == 0xB000) c->pr = pc + 4;
        return 1;
    }
    if ((op & 0xFF00) == 0x8D00 || (op & 0xFF00) == 0x8F00) {             /* bt/s, bf/s */
        int taken = ((op & 0xFF00) == 0x8D00) ? t : !t;
        *to = taken ? pc + 4 + ((int32_t)(int8_t)(op & 0xFF) << 1) : pc + 4;
        return 1;
    }
    if ((op & 0xF0FF) == 0x402B) { *to = c->r[n]; return 1; }               /* jmp @Rn */
    if ((op & 0xF0FF) == 0x400B) { *to = c->r[n]; c->pr = pc + 4; return 1; } /* jsr @Rn */
    if ((op & 0xF0FF) == 0x0023) { *to = pc + 4 + c->r[n]; return 1; }      /* braf */
    if ((op & 0xF0FF) == 0x0003) { *to = pc + 4 + c->r[n]; c->pr = pc + 4; return 1; } /* bsrf */
    if (op == 0x000B) { *to = c->pr; return 1; }                            /* rts */
    return 0;
}

static void tlb_miss(irq_t code, irq_context_t* c, void* d)
{
    (void)code; (void)d;
    uint32_t tea = *(volatile uint32_t*)0xFF00000Cu;
    uint32_t pc = c->pc;
#ifdef DC_LOG
    { uint32_t i = g_mmu_ring[0]++ & 63u; g_mmu_ring[1] = 0xFEEDF00Du; volatile uint32_t* e = &g_mmu_ring[4 + i * 4];
      e[0] = pc; e[1] = tea; e[2] = c->sr; e[3] = c->pr; }
#endif
    if (pc < 0x8C000000u || pc >= 0x8D000000u) mmu_fail("fault outside code", c, tea);
    if (tea >= 0x10000000u) mmu_fail("not a guest address", c, tea);
    if ((tea & 0x0F000000u) == 0x0F000000u) tea |= 0x10000000u;   /* 0x0Fxxxxxx is guest 0x1Fxxxxxx */
    uint16_t op = *(const uint16_t*)pc;
    uint32_t next = pc + 2;
    s_pend.fp = 0;
    if (!decode_access(op, c)) {
        uint32_t to;
        uint16_t slot = *(const uint16_t*)(pc + 2);
        /* compute the branch first: it reads its registers before the slot */
        uint32_t pr0 = c->pr;
        if (!branch_target(op, pc, c, &to)) mmu_fail("unknown access", c, tea);
        if (!decode_access(slot, c)) { c->pr = pr0; mmu_fail("unknown slot access", c, tea); }
        next = to;
    }
    if (!s_pend.store && !s_pend.fp && s_pend.reg == 15) mmu_fail("load into r15", c, tea);
    s_pend.addr = tea;
    s_pend.retpc = next;
    g_dc_mmio_traps++;
    c->pc = (uint32_t)(uintptr_t)dc_mmio_tramp;
}

static int s_mmu_on;
#ifdef DC_LOG
/* Each access form against DPCR (0x1F8010F0, read/write) through the trap. */
static void mmu_selftest(void)
{
    char b[200];
    volatile uint32_t* dp = (volatile uint32_t*)0x0F8010F0u;
    uint32_t r1, r2, r3, r4, r5, t1;
    dc_write32(0x1F8010F0u, 0x87654321u);
    __asm__ volatile("mov.l @%1,%0" : "=r"(r1) : "r"(dp) : "memory");
    __asm__ volatile("mov.l @(4,%1),%0" : "=r"(r2) : "r"((uint32_t)dp - 4) : "memory");
    __asm__ volatile("mov.w @(2,%1),r0\n\tmov r0,%0" : "=r"(r3) : "r"(dp) : "r0", "memory");
    __asm__ volatile("mov %1,r0\n\tmov.b @(r0,%2),%0" : "=r"(r4) : "r"(3), "r"(dp) : "r0", "memory");
    { uint32_t q = (uint32_t)dp; __asm__ volatile("mov.l @%1+,%0" : "=r"(r5), "+r"(q) : : "memory"); t1 = q - (uint32_t)dp; }
    snprintf(b, sizeof b, "[mmut] l %08lX ld %08lX w %08lX b %08lX postinc %08lX/%lu (want 87654321 87654321 FFFF8765 FFFFFF87 87654321/4)\n",
             (unsigned long)r1, (unsigned long)r2, (unsigned long)r3, (unsigned long)r4, (unsigned long)r5, (unsigned long)t1);
    dc_host_log(b);
    __asm__ volatile("mov.l %0,@%1" : : "r"(0x11223344u), "r"(dp) : "memory");
    uint32_t w1 = dc_read32(0x1F8010F0u);
    __asm__ volatile("mov.l %0,@(8,%1)" : : "r"(0x55667788u), "r"((uint32_t)dp - 8) : "memory");
    uint32_t w2 = dc_read32(0x1F8010F0u);
    { uint32_t q = (uint32_t)dp + 4; __asm__ volatile("mov.l %1,@-%0" : "+r"(q) : "r"(0x99AABBCCu) : "memory"); t1 = (uint32_t)dp - q; }
    uint32_t w3 = dc_read32(0x1F8010F0u);
    /* T bit and a delay-slot load */
    uint32_t tv, ds;
    __asm__ volatile("sett\n\tmov.l @%2,%1\n\tmovt %0" : "=r"(tv), "=r"(ds) : "r"(dp) : "t", "memory");
    uint32_t bra;
    __asm__ volatile("bra 1f\n\tmov.l @%1,%0\n\tnop\n1:" : "=r"(bra) : "r"(dp) : "memory");
    snprintf(b, sizeof b, "[mmut] st %08lX std %08lX stpre %08lX/%lu T %lu ld %08lX slot %08lX traps %lu (want 11223344 55667788 99AABBCC/0 1 99AABBCC 99AABBCC)\n",
             (unsigned long)w1, (unsigned long)w2, (unsigned long)w3, (unsigned long)t1, (unsigned long)tv, (unsigned long)ds, (unsigned long)bra, (unsigned long)g_dc_mmio_traps);
    dc_host_log(b);
    dc_write32(0x1F8010F0u, 0x07654321u);
}
#endif

void dc_mmu_init(void)
{
    if (s_mmu_on) return;
    uint32_t ram = (uint32_t)(uintptr_t)g_dc_ram, spad = (uint32_t)(uintptr_t)g_dc_scratch;
    if ((ram & 0xFFFFFu) || (spad & 0x3FFFu)) {
        char b[96]; snprintf(b, sizeof b, "[mmu] bad alignment ram=%08lX spad=%08lX\n", (unsigned long)ram, (unsigned long)spad);
        dc_host_log(b); arch_panic("guest MMU alignment");
    }
    irq_set_handler(EXC_DTLB_MISS_READ, tlb_miss, NULL);
    irq_set_handler(EXC_DTLB_MISS_WRITE, tlb_miss, NULL);
    mmu_init_basic();     /* store-queue entries; turns the MMU on */
    for (uint32_t i = 0; i < 8; i++)
        mmu_page_map_static(i << 20, ram + ((i & 1) << 20), PAGE_SIZE_1M, MMU_KERNEL_RDWR, true);
    mmu_page_map_static(0x0F800000u, spad, PAGE_SIZE_4K, MMU_KERNEL_RDWR, true);
    s_mmu_on = 1;
    dc_host_log("[mmu] guest RAM mapped through the SH-4 MMU\n");
#ifdef DC_LOG
    mmu_selftest();
#endif
}
#else
void dc_mmu_init(void) {}
#endif
