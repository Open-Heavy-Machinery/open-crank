/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file s50me.h
 * @brief Engine `s50me` (v0.6): modelled on the main engine of the RO-RO
 *        ship SHUREI II (IMO 9801990), a Mitsui-MAN B&W 9S50ME-C, built by
 *        Mitsui under MAN's licence. Its rating is the ClassNK Register of
 *        Ships' entry; the rest is cited or estimated, and it is not
 *        calibrated against that engine. The values are a profile,
 *        profiles/engines/s50me.yml, compiled to C at build time;
 *        docs/parameters.md shows the provenance of every number.
 */

#ifndef OPEN_CRANK_PLANTS_S50ME_H
#define OPEN_CRANK_PLANTS_S50ME_H

#include <opencrank/engine_ecs.h>
#include <opencrank/plants/two_stroke.h>

/** @brief Physical parameters of the s50me plant. */
extern const TwoStrokeParams PLANT2S_S50ME;

/** @brief Calibration of its simulated engine control system. */
extern const EngineEcsParams ENGINE_ECS_S50ME;

#endif /* OPEN_CRANK_PLANTS_S50ME_H */
