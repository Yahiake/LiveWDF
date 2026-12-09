#include "rig_budget.h"

#include <stdio.h>

/* The limit is the headroom share of the block minus the reserve, RAM is checked too, and shares are of the limit.
 * A patch whose slots run on the control CPU is bound by that CPU's window: at its edge the limit drops to the DSP
 * total, so the bars read 100 % where the real wall sits; an all-DSP patch keeps the plain DSP limit. */
int main(void)
{
    const rig_budget all_dsp = {278464u, 8400u, 122880u, 64u, 0u};
    const uint32_t limit = 278464u * RIG_BUDGET_HEADROOM_PERMILLE / 1000u - 8400u;
    rig_cost rig[3] = {{limit / 2u, 40000u, 0u}, {0u, 0u, 0u}, {limit - limit / 2u, 40000u, 0u}};
    rig_fit fit = rig_fits(&all_dsp, rig, 3u);
    int failures = !fit.fits || fit.limit_cycles != limit || fit.total_cycles != limit || fit.share_permille[0] != 500u;
    rig[2].cycles += 1u;
    failures += rig_fits(&all_dsp, rig, 3u).fits;
    rig[2].cycles -= 1u;
    rig[1].ram_bytes = 42881u;
    failures += rig_fits(&all_dsp, rig, 3u).fits;
    rig[1].ram_bytes = 0u;

    /* on the control CPU: the run sits exactly at the window while the DSP total is far under the DSP limit — the
     * limit becomes the DSP total itself, so the bar reads 1000 permille of the real wall (fits still true) */
    const rig_budget linked = {278464u, 8400u, 122880u, 32u, 452u}; /* the shipped build: a 271672 window per 64 */
    rig_cost run[3] = {{60000u, 0u, 135836u}, {0u, 0u, 0u}, {0u, 0u, 0u}};
    fit = rig_fits(&linked, run, 3u);
    failures += !fit.fits || fit.limit_cycles != 60000u || fit.share_permille[0] != 1000u;
    run[0].ctl_cycles = 10000u;                     /* well inside the window: the DSP limit stands */
    fit = rig_fits(&linked, run, 3u);
    failures += !fit.fits || fit.limit_cycles != limit;
    run[0].ctl_cycles = 400000u;                    /* past the window: refused */
    failures += rig_fits(&linked, run, 3u).fits;
    if (failures)
        fprintf(stderr, "rig_fits: %d failures\n", failures);
    return failures != 0;
}
