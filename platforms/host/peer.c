/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file peer.c
 * @brief The runners' side of the external crane (v1.1). See peer.h.
 */

#include "peer.h"

#include <stdio.h>
#include <string.h>

const char *oc_peer_check(const OcBenchConfig *cfg, const char *command) {
    const bool external = (cfg->crane != NULL) && cfg->crane_external;
    if (external && command == NULL) {
        return "this machine's crane is a peer's (v1.1): give its command with --peer, such as "
               "--peer \"<open-crane python> <open-crane>/ohm_cosim.py\" (docs/acceptance.md, \"The crane with MuJoCo\")";
    }
    if (!external && command != NULL) {
        return "--peer is for a machine whose crane is a peer's (crane_mj)";
    }
    return NULL;
}

bool oc_peer_start(OcPeer *p, OcBench *b, const char *command) {
    memset(p, 0, sizeof(*p));
    p->link.fd = -1;
    const OtkCosimDecl decl = { (uint64_t)b->cfg->step_ms * OTK_NS_PER_MS, (size_t)OC_EXT_N_TO_PEER,
                                OC_EXTERNAL_TO_PEER, (size_t)OC_EXT_N_TO_BENCH, OC_EXTERNAL_TO_BENCH };
    char *const argv[] = { (char *)"/bin/sh", (char *)"-c", (char *)command, NULL };
    p->started = true;
    if (!otk_cosim_spawn(&p->link, argv, &decl, NULL)) {
        return false;
    }
    oc_bench_attach_external(b, oc_peer_exchange, p);
    return true;
}

bool oc_peer_exchange(void *ctx, const double *to_peer, double *to_bench) {
    OcPeer *p = (OcPeer *)ctx;
    return otk_cosim_step(&p->link, to_peer, to_bench);
}

bool oc_peer_finish(OcPeer *p, const char *prog) {
    if (!p->started) {
        return true;
    }
    const bool failed = otk_cosim_error(&p->link) != OTK_COSIM_OK;
    const int status = otk_cosim_close(&p->link);
    p->started = false;
    if (failed) {
        fprintf(stderr, "%s: %s\n", prog, otk_cosim_message(&p->link));
        return false;
    }
    if (status != 0) {
        fprintf(stderr, "%s: co-simulation peer_exited: the peer ended with status %d after BYE\n", prog, status);
        return false;
    }
    return true;
}

const char *oc_peer_message(const OcPeer *p) {
    return otk_cosim_message(&p->link);
}
