/* dc_target.h - overrides for generated code built with `psxrecomp-game --target dc`.
 *
 * Included by every TU the recompiler rewrites for the Dreamcast (SH-4) runtime,
 * right after the TU's normal declarations. It replaces the PC runtime's
 * tooling hooks and per-instruction timing with direct guest-memory access.
 *
 * Guest memory model:
 *   default            main RAM (2 MB, mirrored to 8 MB) and the 1 KB scratchpad
 *                      are accessed inline; everything else calls dc_*_slow().
 *   DC_GUEST_RAM_MMU   every access is mask + base. The DC runtime maps guest RAM
 *                      with the SH-4 MMU and services MMIO from the TLB-miss /
 *                      address-error handler, so no range check is emitted.
 *
 * The DC runtime provides: g_dc_ram, g_dc_scratch, g_irq_pending, dc_irq_slow
 * and the dc_*_slow accessors.
 *
 * dc_irq_slow must service the interrupt in place and return 0: only call
 * returns are registered as resumable continuations, unless the code was
 * generated with PSXRECOMP_DC_RESUME_ALL_LEADERS=1.
 */
#pragma once
#include <stdint.h>

extern uint8_t g_dc_ram[0x200000];
extern uint8_t g_dc_scratch[1024];
extern volatile int g_irq_pending;
uint32_t dc_lw_slow(uint32_t a);
uint32_t dc_lh_slow(uint32_t a);
uint32_t dc_lb_slow(uint32_t a);
void dc_sw_slow(uint32_t a, uint32_t v);
void dc_sh_slow(uint32_t a, uint32_t v);
void dc_sb_slow(uint32_t a, uint32_t v);
int dc_irq_slow(CPUState* cpu, uint32_t pc);

#define DC_P(a) ((a) & 0x1FFFFFFFu)

#define DC_FAST_CHK(T, a, slow) ({ uint32_t _a = (a), _p = DC_P(_a); \
    __builtin_expect(_p < 0x00800000u, 1) ? (uint32_t)*(const T*)(g_dc_ram + (_p & 0x1FFFFFu)) : \
    ((_p - 0x1F800000u) < 0x400u ? (uint32_t)*(const T*)(g_dc_scratch + (_p & 0x3FFu)) : slow(_a)); })
#define DC_STORE_CHK(T, a, v, slow) do { uint32_t _a = (a), _p = DC_P(_a); uint32_t _v = (v); \
    if (__builtin_expect(_p < 0x00800000u, 1)) *(T*)(g_dc_ram + (_p & 0x1FFFFFu)) = (T)_v; \
    else if ((_p - 0x1F800000u) < 0x400u) *(T*)(g_dc_scratch + (_p & 0x3FFu)) = (T)_v; \
    else slow(_a, _v); } while (0)
#if defined(DC_GUEST_RAM_MMU)
/* Guest address a is the P0 pointer a & 0x0FFFFFFF; the MMU maps RAM and the
   scratchpad, and anything else traps into dc_mmu.c (see there). Compile generated code
   with -fno-delete-null-pointer-checks (guest address 0 is host pointer 0).
   Addresses known at compile time keep the checked path: no trap for I/O.
   The pointer is volatile: an I/O register polled in a guest loop must be
   read on every pass, not hoisted out of the loop. */
#define DC_GPTR(T, a) ((volatile T*)(uintptr_t)((uint32_t)(a) & 0x0FFFFFFFu))
#define DC_FAST(T, a, slow) (__builtin_constant_p(a) ? DC_FAST_CHK(T, a, slow) : (uint32_t)*DC_GPTR(T, a))
#define DC_STORE(T, a, v, slow) do { if (__builtin_constant_p(a)) DC_STORE_CHK(T, a, v, slow); \
    else *DC_GPTR(T, a) = (T)(v); } while (0)
#else
#define DC_FAST(T, a, slow) DC_FAST_CHK(T, a, slow)
#define DC_STORE(T, a, v, slow) DC_STORE_CHK(T, a, v, slow)
#endif

/* Stack accesses (base register $sp = r29): the recompiler emits DC_S*_SP for
   stores based on r29, and loads see it through the dependency mask
   m == 1 << 29. Xenogears keeps its stacks in main RAM most of the time, but
   some code runs with $sp in the scratchpad, so normally these are the same
   as the plain accessors. DC_SPCHK builds count RAM and non-RAM stack
   accesses (g_dc_spgood, g_dc_spbad) for measurements. */
#if defined(DC_SPCHK)
extern volatile uint32_t g_dc_spbad, g_dc_spbad_a, g_dc_spgood;
#define DC_SPOK(a) ((DC_P(a) < 0x00800000u) ? (g_dc_spgood++, 1) : (g_dc_spbad++, g_dc_spbad_a = (a), 0))
#define DC_SPLOAD(T, a, slow) (DC_SPOK(a), DC_FAST(T, a, slow))
#define DC_SPSTORE(T, a, v, slow) do { (void)DC_SPOK(a); DC_STORE(T, a, v, slow); } while (0)
#else
#define DC_SPLOAD(T, a, slow) DC_FAST(T, a, slow)
#define DC_SPSTORE(T, a, v, slow) DC_STORE(T, a, v, slow)
#endif
#define DC_SW_SP(a, v) DC_SPSTORE(uint32_t, a, v, dc_sw_slow)
#define DC_SH_SP(a, v) DC_SPSTORE(uint16_t, a, v, dc_sh_slow)
#define DC_SB_SP(a, v) DC_SPSTORE(uint8_t,  a, v, dc_sb_slow)
#define DC_LD(T, a, m, slow) ((m) == 0x20000000u ? DC_SPLOAD(T, a, slow) : DC_FAST(T, a, slow))

#define DC_SW(a, v) DC_STORE(uint32_t, a, v, dc_sw_slow)
#define DC_SH(a, v) DC_STORE(uint16_t, a, v, dc_sh_slow)
#define DC_SB(a, v) DC_STORE(uint8_t,  a, v, dc_sb_slow)

#undef PGXP_LOAD
#undef PGXP_STORE
#undef PGXP_ALU
#undef PGXP_MULDIV
#undef PGXP_COP2
#define PGXP_LOAD(...) ((void)0)
#define PGXP_STORE(...) ((void)0)
#define PGXP_ALU(...) ((void)0)
#define PGXP_MULDIV(...) ((void)0)
#define PGXP_COP2(...) ((void)0)
#define psx_store_cycle_barrier() ((void)0)
/* Native versions of a few hot game functions (runtime/dc/dc_hle.c). The hook
   is at the top of every generated function and folds away except for the
   listed addresses; dc_hle_entry returns 1 when it did the call itself. */
int dc_hle_entry(CPUState* cpu, uint32_t func);
#define DC_HLE_FUNC(x) ((x) == 0x8004B54Cu)
#define debug_server_log_call_entry(x) do { if (DC_HLE_FUNC(x) && dc_hle_entry(cpu, (x))) return; } while (0)
#define gte_precision_store_word(...) ((void)0)
#define psx_cyc_load_word(cpu, a, rt, m) DC_LD(uint32_t, a, m, dc_lw_slow)
#define psx_cyc_load_half(cpu, a, rt, m) ((uint16_t)DC_LD(uint16_t, a, m, dc_lh_slow))
#define psx_cyc_load_byte(cpu, a, rt, m) ((uint8_t)DC_LD(uint8_t, a, m, dc_lb_slow))
#define psx_check_interrupts_at(cpu, pc) (__builtin_expect(g_irq_pending, 0) ? dc_irq_slow(cpu, pc) : 0)
#define psx_muldiv_stall(...) ((void)0)
#define psx_muldiv_set(...) ((void)0)

/* GTE: plain register moves are done inline and the common commands (RTPS,
   RTPT with sf=1 lm=0, NCLIP) go straight to their handlers in dc_gte.c,
   skipping the register switch and the command dispatch. Register numbers
   and commands are constants in generated code; anything else takes the
   general function. */
void dc_gte_rtpt(CPUState* cpu);
void dc_gte_rtps(CPUState* cpu);
void dc_gte_nclip(CPUState* cpu);
void dc_gte_mvmva(CPUState* cpu, uint32_t cmd);
#define psx_cyc_lwc2_read(cpu, a) DC_FAST(uint32_t, a, dc_lw_slow)
#define DC_GTE_K(r) (__builtin_constant_p(r) ? (unsigned)(r) & 31u : 99u)
#define gte_write_data(cpu, r, v) \
    ((DC_GTE_K(r) < 28u && DC_GTE_K(r) != 15u) ? (void)((cpu)->gte_data[DC_GTE_K(r)] = (uint32_t)(v)) \
                                               : (gte_write_data)(cpu, r, v))
#define DC_GTE_S16(k) ((k) == 1u || (k) == 3u || (k) == 5u || ((k) >= 8u && (k) <= 11u))
#define DC_GTE_U16(k) ((k) == 7u || ((k) >= 16u && (k) <= 19u))
#define gte_read_data(cpu, r) \
    (DC_GTE_K(r) == 99u || DC_GTE_K(r) == 28u || DC_GTE_K(r) == 29u ? (gte_read_data)(cpu, r) : \
     DC_GTE_S16(DC_GTE_K(r)) ? (uint32_t)(int32_t)(int16_t)(cpu)->gte_data[DC_GTE_K(r) & 31u] : \
     DC_GTE_U16(DC_GTE_K(r)) ? (cpu)->gte_data[DC_GTE_K(r) & 31u] & 0xFFFFu : \
     DC_GTE_K(r) == 15u ? (cpu)->gte_data[14] : (cpu)->gte_data[DC_GTE_K(r) & 31u])
#define DC_GTE_IS(c, op) (__builtin_constant_p(c) && ((c) & 0x3Fu) == (op) && ((c) & 0x80400u) == 0x80000u)
#define gte_execute_at(cpu, cmd, pc) \
    (DC_GTE_IS(cmd, 0x30u) ? dc_gte_rtpt(cpu) : DC_GTE_IS(cmd, 0x01u) ? dc_gte_rtps(cpu) : \
     (__builtin_constant_p(cmd) && ((cmd) & 0x3Fu) == 6u) ? dc_gte_nclip(cpu) : \
     (__builtin_constant_p(cmd) && ((cmd) & 0x3Fu) == 0x12u) ? dc_gte_mvmva(cpu, cmd) : (gte_execute_at)(cpu, cmd, pc))

/* The native renderer's hooks do nothing on the Dreamcast (dc_core.c):
   skip the calls, which sit on every resume point. */
#define psx_xg_render_auth(...) ((void)0)
#define psx_xg_render_auth_resident_ft4_observe(...) 0
