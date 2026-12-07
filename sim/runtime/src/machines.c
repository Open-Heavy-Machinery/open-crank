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

/* The machine vessel (v0.6): its numbers are OC_VESSEL_VESSEL, a profile; the
 * bench's own fields that apply to it are its step (checked against the
 * profile's by tests/test_vessel.c). */
static const OcBenchConfig OC_BENCH_VESSEL = {
    .engines = NULL,
    .n_engines = 0U,
    .vessel = &OC_VESSEL_VESSEL,
    .address_claiming = false,
    .pump = NULL,
    .step_ms = 10U,
};

/* The machine crane_mj (v1.1): the machine crane, with its crane's mechanics
 * a peer's (OC_LOAD_EXTERNAL, MuJoCo through open-crane's ohm_cosim.py). Same
 * engines, pump, crane boom60 and periods as crane's profile; built from it at
 * the first call, so the two cannot drift (tests/test_crane_external.c). */
static const OcBenchConfig *crane_mj(void) {
    static OcBenchConfig cfg;
    static bool built = false;
    if (!built) {
        cfg = OC_BENCH_CRANE;
        cfg.crane_external = true;
        built = true;
    }
    return &cfg;
}

static const struct {
    const char *name;
    const OcBenchConfig *cfg;
} MACHINES[] = {
    { "single", &OC_BENCH_SINGLE },
    { "twin", &OC_BENCH_TWIN },
    { "mixed", &OC_BENCH_MIXED },
    { "twin_conflict_a_wins", &OC_BENCH_TWIN_CONFLICT_A_WINS },
    { "twin_conflict_b_wins", &OC_BENCH_TWIN_CONFLICT_B_WINS },
    { "vessel", &OC_BENCH_VESSEL },
    { "power", &OC_BENCH_POWER },
    { "crane", &OC_BENCH_CRANE },
};

const OcBenchConfig *oc_bench_machine(const char *name) {
    if (strcmp(name, "crane_mj") == 0) {
        return crane_mj();
    }
    for (size_t i = 0U; i < sizeof(MACHINES) / sizeof(MACHINES[0]); i++) {
        if (strcmp(MACHINES[i].name, name) == 0) {
            return MACHINES[i].cfg;
        }
    }
    return NULL;
}

const char *oc_bench_machine_names(void) {
    return "single, twin, mixed, twin_conflict_a_wins, twin_conflict_b_wins, vessel, power, crane, crane_mj";
}

const McParams *oc_loop_mc_params(const OcBenchConfig *cfg) {
    static McParams claiming;
    if (!cfg->address_claiming && (cfg->crane == NULL)) {
        return &MC_DEFAULT_PARAMS;
    }
    claiming = MC_DEFAULT_PARAMS;
    claiming.address_claiming = cfg->address_claiming;
    claiming.crane = (cfg->crane != NULL); /* v0.9: the crane's levers, LMB and spools */
    return &claiming;
}
