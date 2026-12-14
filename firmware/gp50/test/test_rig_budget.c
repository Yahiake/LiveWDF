#include "rig_budget.h"

#include <stdio.h>

/* The limit is the headroom share of the block minus the reserve, RAM is checked too, and shares are of the limit. */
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

    /* over the DSP limit: a run of neighbours moves to the control CPU, past an empty slot, never onto a slot that
     * cannot play there; within the DSP alone no run */
    const rig_budget linked = {278464u, 8400u, 122880u, 32u, 135836u, limit};
    rig_cost split[4] = {{limit / 2u, 0u, 0u}, {limit / 2u, 0u, 60000u}, {0u, 0u, 0u}, {limit / 2u, 0u, 60000u}};
    uint32_t run;
    const uint32_t wait = limit / 2u + 1u;          /* the DSP's time before the run hides all of it but 1 */
    fit = rig_split(&linked, split, 4u, wait, limit, 4u, &run);
    failures += !fit.fits || run != 0xEu;
    split[3].ctl_cycles = 0u;
    failures += rig_split(&linked, split, 4u, wait, limit, 4u, &run).fits;
    split[3].cycles = 0u;
    fit = rig_split(&linked, split, 4u, 1000u, limit, 4u, &run);
    failures += !fit.fits || run != 0u;
    if (failures)
        fprintf(stderr, "rig_budget: %d failures\n", failures);
    return failures != 0;
}
