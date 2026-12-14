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
 *               the waiting modes (0 and n > 1) run the generated body.
 */
#include "dc_runtime.h"

static uint32_t rd(uint32_t a) { return dc_read32(a); }

static int vsync_code_ok(void)
{
    static int ok = -1;
    if (ok < 0)
        ok = rd(0x8004B54Cu) == 0x3C028005u && rd(0x8004B550u) == 0x8C42783Cu &&
             rd(0x8004B554u) == 0x3C038005u && rd(0x8004B558u) == 0x8C637840u &&
             rd(0x8004B58Cu) == 0x3C028006u && rd(0x8004B590u) == 0x8C428960u;
    return ok;
}

int dc_hle_entry(CPUState* cpu, uint32_t func)
{
    if (func == 0x8004B54Cu) {
        int32_t mode = (int32_t)cpu->gpr[4];
        if ((mode >= 0 && mode != 1) || !vsync_code_ok()) return 0;
        uint32_t last_t1 = rd(0x80057844u);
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
