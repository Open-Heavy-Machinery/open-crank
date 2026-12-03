/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file machines.c
 * @brief The machines the runners know by name (--machine). Their numbers are
 *        profiles (the profiles in profiles/machines/), compiled at build time; the test
 *        machines_listed checks that every machine profile is here.
 */

#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/loop.h>

#include <string.h>

#include "oc_profiles.h"

static const struct {
    const char *name;
    const OcBenchConfig *cfg;
} MACHINES[] = {
    { "single", &OC_BENCH_SINGLE },
    { "twin", &OC_BENCH_TWIN },
    { "mixed", &OC_BENCH_MIXED },
    { "twin_conflict_a_wins", &OC_BENCH_TWIN_CONFLICT_A_WINS },
    { "twin_conflict_b_wins", &OC_BENCH_TWIN_CONFLICT_B_WINS },
};

const OcBenchConfig *oc_bench_machine(const char *name) {
    for (size_t i = 0U; i < sizeof(MACHINES) / sizeof(MACHINES[0]); i++) {
        if (strcmp(MACHINES[i].name, name) == 0) {
            return MACHINES[i].cfg;
        }
    }
    return NULL;
}

const char *oc_bench_machine_names(void) {
    return "single, twin, mixed, twin_conflict_a_wins, twin_conflict_b_wins";
}

const McParams *oc_loop_mc_params(const OcBenchConfig *cfg) {
    static McParams claiming;
    if (!cfg->address_claiming) {
        return &MC_DEFAULT_PARAMS;
    }
    claiming = MC_DEFAULT_PARAMS;
    claiming.address_claiming = true;
    return &claiming;
}
