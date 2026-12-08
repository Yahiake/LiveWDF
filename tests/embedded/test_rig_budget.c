#include "rig_budget.h"

#include <stdio.h>

/* The limit is the headroom share of the block minus the reserve, RAM is checked too, and shares are of the limit. */
int main(void)
{
    const rig_budget budget = {278464u, 8400u, 122880u};
    const uint32_t limit = 278464u * RIG_BUDGET_HEADROOM_PERMILLE / 1000u - 8400u;
    rig_cost rig[3] = {{limit / 2u, 40000u}, {0u, 0u}, {limit - limit / 2u, 40000u}};
    rig_fit fit = rig_fits(&budget, rig, 3u);
    int failures = !fit.fits || fit.limit_cycles != limit || fit.total_cycles != limit || fit.share_permille[0] != 500u;
    rig[2].cycles += 1u;
    failures += rig_fits(&budget, rig, 3u).fits;
    rig[2].cycles -= 1u;
    rig[1].ram_bytes = 42881u;
    failures += rig_fits(&budget, rig, 3u).fits;
    if (failures)
        fprintf(stderr, "rig_fits: %d failures\n", failures);
    return failures != 0;
}
