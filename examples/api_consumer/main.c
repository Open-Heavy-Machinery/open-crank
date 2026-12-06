/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file main.c
 * @brief open-crank's API in use (docs/api.md), through the installed headers
 *        alone: the four reference units' call pattern and the codecs.
 *
 * The machine controller governs the reference engine ECU in memory, over the
 * frames each one returns, with a toy engine in place of the plant: the
 * controller must reach RUN and hold the operator's 1500 rpm. Beside it the
 * PMS, the propulsion controller and the crane mode run their steps, and
 * every frame a step returns is decoded with the codecs. On the host it
 * returns 0 when all of that holds; on the Cortex-M4F it is linked, not run.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/ecu.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_81.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/machine_ctrl.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/pms_ctrl.h>
#include <opencrank/propulsion_ctrl.h>
#include <opencrank/version.h>

#if OC_VERSION_MAJOR != 1U
#error "this example is written against open-crank's API 1.x"
#endif

#define STEP_MS 10U

static McCtx g_mc;
static EcuCtx g_ecu;
static EcuWheel g_wheel;
static PmsCtx g_pms;
static PcCtx g_pc;
static McCtx g_crane;
static McParams g_crane_params;

/* A toy engine: the fuel speeds it up, friction slows it down. Not the plant: only something to govern. */
static float engine_step(float rpm, float fuel_pct) {
    const float accel = (fuel_pct * 40.0f) - (rpm * 0.8f); /* rpm per second */
    float next = rpm + (accel * ((float)STEP_MS / 1000.0f));
    if (next < 0.0f) {
        next = 0.0f;
    }
    return next;
}

/* Every frame a unit returns is one of the API's messages: decode it with the codecs. */
static bool known(const J1939Frame *f) {
    J1939Tsc1 tsc1;
    J1939Eec1 eec1;
    OcPumpCmd pump;
    OcMeTelegraph telegraph;
    OcEpBreaker breaker;
    J1939Dm1 dm1;
    uint64_t name = 0U;
    uint8_t src = 0U;
    uint32_t pgn = 0U;
    const bool dm1_frame = (j1939_id_pgn(f->id) == J1939_PGN_DM1) && j1939_decode_dm1(f->data, f->dlc, &dm1);
    const bool valves = j1939_id_pgn(f->id) == OC_PGN_CRANE_VALVES; /* the controller encodes it; the bench decodes */
    return j1939_decode_tsc1(f, &tsc1) || j1939_decode_eec1(f, &eec1) || oc_decode_pump_cmd(f, &pump) || valves ||
           oc_decode_me_telegraph(f, &telegraph) ||
           oc_decode_ep_breaker(f, &breaker) || dm1_frame || j1939_decode_address_claimed(f, &name, &src) ||
           j1939_decode_request(f, &pgn);
}

int main(void) {
    bool ok = true;
    J1939Frame out[MC_STEP_MAX_FRAMES];
    J1939Frame ecu_out[ECU_STEP_MAX_FRAMES];
    J1939Frame pms_out[PMS_MAX_FRAMES];
    J1939Frame pc_out[PC_STEP_MAX_FRAMES];
    float rpm = 0.0f;
    float held_ms = 0.0f;

    mc_init(&g_mc, &MC_DEFAULT_PARAMS);
    ecu_init(&g_ecu, &ECU_DEFAULT_PARAMS);
    ecu_wheel_init(&g_wheel, &ECU_DEFAULT_PARAMS);
    pms_init(&g_pms, &PMS_DEFAULT_PARAMS);
    pc_init(&g_pc, &PC_DEFAULT_PARAMS);
    g_crane_params = MC_DEFAULT_PARAMS; /* start from the default: a new field keeps its default */
    g_crane_params.crane = true;
    g_crane_params.address_claiming = true;
    mc_init(&g_crane, &g_crane_params);

    for (uint32_t now = 0U; now < 20000U; now += STEP_MS) {
        /* the operator asks for 1500 rpm from the bench */
        J1939Frame op_frame;
        const OcOperator op = { true, 1500.0f, true, 0.0f, false };
        oc_encode_operator(&op, OC_ADDR_BENCH, &op_frame);
        mc_handle_frame(&g_mc, &op_frame, now);

        /* the ECU: its wheel would come from the capture interrupt; here, FULL sync at the toy's speed */
        EcuWheelStatus ws;
        ecu_wheel_status(&g_wheel, &ws);
        ws.sync = (rpm > 0.0f) ? ECU_SYNC_FULL : ECU_SYNC_NONE;
        ws.rpm = rpm;
        const size_t n_ecu = ecu_step(&g_ecu, &ws, now, ecu_out, ECU_STEP_MAX_FRAMES);
        ecu_wheel_set_width(&g_wheel, ecu_width_ticks(&g_ecu));
        for (size_t i = 0U; i < n_ecu; i++) {
            ok = ok && known(&ecu_out[i]);
            mc_handle_frame(&g_mc, &ecu_out[i], now);
        }

        /* the controller, and its frames to the ECU */
        const size_t n = mc_step(&g_mc, now, out, MC_STEP_MAX_FRAMES);
        for (size_t i = 0U; i < n; i++) {
            ok = ok && known(&out[i]);
            ecu_handle_frame(&g_ecu, &out[i], now);
        }

        /* the toy engine: cranked by hand to 200 rpm for the first second */
        rpm = (now < 1000U) ? 200.0f : engine_step(rpm, g_ecu.fuel_pct);
        if ((g_mc.state == MC_STATE_RUN) && (rpm > 1450.0f) && (rpm < 1550.0f)) {
            held_ms += (float)STEP_MS;
        }

        /* the other units, stepped through the same pattern */
        const size_t n_pms = pms_step(&g_pms, now, pms_out, PMS_MAX_FRAMES);
        for (size_t i = 0U; i < n_pms; i++) {
            ok = ok && known(&pms_out[i]);
        }
        const size_t n_pc = pc_step(&g_pc, now, pc_out, PC_STEP_MAX_FRAMES);
        for (size_t i = 0U; i < n_pc; i++) {
            ok = ok && known(&pc_out[i]);
        }
        const size_t n_crane = mc_step(&g_crane, now, out, MC_STEP_MAX_FRAMES);
        for (size_t i = 0U; i < n_crane; i++) {
            ok = ok && known(&out[i]);
        }
        ok = ok && (n <= MC_STEP_MAX_FRAMES) && (n_pms <= PMS_MAX_FRAMES) && (n_pc <= PC_STEP_MAX_FRAMES);
    }
    ok = ok && (g_mc.fault == MC_FAULT_NONE) && (held_ms >= 5000.0f);
    return ok ? 0 : 1;
}
