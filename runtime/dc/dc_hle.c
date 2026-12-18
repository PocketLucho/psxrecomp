/* dc_hle.c - native versions of hot game functions.
 *
 * Generated code calls dc_hle_entry() at the top of the functions listed in
 * DC_HLE_FUNC (dc_target.h). Each handler first checks that guest RAM holds
 * the code it was written for, so a different game or version just runs the
 * generated body.
 *
 * Xenogears (SLUS-00664):
 *   0x8004B54C  PsyQ VSync(mode). The game polls VSync(-1) (the vblank
 *               counter) and VSync(1) (hblanks since the last vsync) tens of
 *               thousands of times a second while it waits. The generated
 *               body reads GPUSTAT and Timer1 on every call, which with the
 *               MMU guest-memory mode is two traps per call. Those two modes
 *               are done here with the same results and register effects;
 *               the waiting modes (0 and n > 1) run the generated body,
 *               except VSync(n > 1) called when n VBlanks or more have
 *               already passed since the last call. The PS1 code then still
 *               waits for the next VBlank (to swap buffers there), up to
 *               16 ms lost per frame in scenes slower than the game's pace;
 *               here the PowerVR flips at VBlank by itself, so the call
 *               returns at once. Never sooner than n VBlanks, so the game
 *               never runs faster than its own pace. Interlaced modes keep
 *               the generated body (it also waits for a field).
 */
#include "dc_runtime.h"

static uint32_t rd(uint32_t a) { return dc_read32(a); }

static int vsync_code_ok(void)
{
    static int ok = -1;
    if (ok < 0)
        ok = rd(0x8004B54Cu) == 0x3C028005u && rd(0x8004B550u) == 0x8C42783Cu &&
             rd(0x8004B554u) == 0x3C038005u && rd(0x8004B558u) == 0x8C637840u &&
             rd(0x8004B58Cu) == 0x3C028006u && rd(0x8004B590u) == 0x8C428960u &&
             rd(0x8004B5BCu) == 0x2442FFFFu && rd(0x8004B5C4u) == 0x00441021u &&
             rd(0x8004B5F4u) == 0x3C048006u && rd(0x8004B5F8u) == 0x8C848960u &&
             rd(0x8004B608u) == 0x3C020040u && rd(0x8004B668u) == 0xAC227848u &&
             rd(0x8004B678u) == 0xAC237844u;
    return ok;
}

int dc_hle_entry(CPUState* cpu, uint32_t func)
{
    if (func == 0x8004B54Cu) {
        int32_t mode = (int32_t)cpu->gpr[4];
        if (mode == 0 || !vsync_code_ok()) return 0;
        uint32_t last_t1 = rd(0x80057844u);
        if (mode > 1) {
            uint32_t vc = rd(0x80058960u), last = rd(0x80057848u);
            if ((int32_t)(vc - (last + (uint32_t)mode)) < 0) return 0;   /* on time: wait */
            if (dc_read32(rd(0x8005783Cu)) & 0x00400000u) return 0;       /* interlaced */
            uint32_t t1 = dc_read32(rd(0x80057840u));
            cpu->gpr[2] = (t1 - last_t1) & 0xFFFFu;                       /* hblanks */
            dc_write32(0x80057848u, vc);
            dc_write32(0x80057844u, t1);
            cpu->gpr[3] = t1;
            cpu->pc = cpu->gpr[31];
            return 1;
        }
        if (mode < 0) {
            cpu->gpr[2] = rd(0x80058960u);                 /* vblank counter */
        } else {
            uint32_t t1 = dc_read32(rd(0x80057840u));      /* Timer1 */
            cpu->gpr[2] = (t1 - last_t1) & 0xFFFFu;
        }
        cpu->gpr[3] = last_t1;
        cpu->pc = cpu->gpr[31];
        return 1;
    }
    return 0;
}
