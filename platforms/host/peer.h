/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file peer.h
 * @brief The runners' side of the external crane (v1.1): the peer process on
 *        open-tick's co-simulation link (open-tick docs/cosim-protocol.md),
 *        given to the bench as its exchange (OC_LOAD_EXTERNAL, load.h).
 *
 *     --machine crane_mj --peer "<command>"
 *
 * The command runs under /bin/sh -c, as otk-flywheel's --cosim-peer: for
 * open-crane's MuJoCo crane, "<open-crane python> <open-crane>/ohm_cosim.py".
 * A peer that does not answer within 500 ms, exits, or refuses the bench's
 * HELLO fails the run with the error named (co-simulation <name>: ...).
 */

#ifndef OPEN_CRANK_PLATFORMS_PEER_H
#define OPEN_CRANK_PLATFORMS_PEER_H

#include <stdbool.h>

#include <opencrank/runtime/bench.h>
#include <opentick/host/cosim.h>

/** @brief Exit status of open-crank-run and open-crank-sil when the co-simulation fails (as otk-flywheel's). */
#define OC_EXIT_COSIM 6

typedef struct {
    OtkCosimLink link;
    bool started;
} OcPeer;

/**
 * @brief Checks --peer against the machine: crane_mj needs one, another machine takes none.
 * @return NULL when they agree, else the sentence to print.
 */
const char *oc_peer_check(const OcBenchConfig *cfg, const char *command);

/**
 * @brief Starts the peer and does the handshake, then attaches it to @p b. Call after the bench is set up and
 *        before its first step. @return false with oc_peer_message() naming why.
 */
bool oc_peer_start(OcPeer *p, OcBench *b, const char *command);

/** @brief The exchange the bench calls once a step (OcExternalExchange); @p ctx is the OcPeer. */
bool oc_peer_exchange(void *ctx, const double *to_peer, double *to_bench);

/**
 * @brief Ends the run on the link: a BYE, then the peer's exit. Prints the error, or the peer's bad exit, on
 *        stderr after "@p prog: ". @return true when the link had no error and the peer exited with 0.
 */
bool oc_peer_finish(OcPeer *p, const char *prog);

/** @brief "co-simulation <name>: ..." once the link failed, "" otherwise. */
const char *oc_peer_message(const OcPeer *p);

#endif /* OPEN_CRANK_PLATFORMS_PEER_H */
