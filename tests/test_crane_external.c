/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_crane_external.c
 * @brief The external crane (v1.1, OC_LOAD_EXTERNAL): the machine crane_mj is
 *        crane's but for its mechanics; what crosses each step (speed targets,
 *        force limits, the pose, the hook) and what comes back (the pressures
 *        of the next step, the luffing cylinder's sensor, the hook's load); a
 *        stall against relief; and a missing or failing exchange ends the run.
 *        The peer here is a C function with fixed answers: no process.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/crane.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/crane_bus.h>
#include <opencrank/runtime/load.h>
#include <opencrank/runtime/signals.h>

static const double PI = 3.14159265358979323846;
static const double G = 9.81;

/* The fake peer: it records what it was sent and answers fixed forces at a fixed pose. */
typedef struct {
    double sent[OC_EXT_N_TO_PEER];
    double reply[OC_EXT_N_TO_BENCH];
    int calls;
    int fail_at; /* the call that fails, or -1 */
} Fake;

static bool fake_exchange(void *ctx, const double *to_peer, double *to_bench) {
    Fake *f = (Fake *)ctx;
    memcpy(f->sent, to_peer, sizeof(f->sent));
    f->calls++;
    if (f->fail_at >= 0 && f->calls > f->fail_at) {
        return false;
    }
    memcpy(to_bench, f->reply, sizeof(f->reply));
    return true;
}

static const OcBenchConfig *crane_mj(void) {
    return oc_bench_machine("crane_mj");
}

static void fake_at(Fake *f, double luff_deg, double boom_m, double rope_m, double pull_n, double luff_nm) {
    memset(f, 0, sizeof(*f));
    f->fail_at = -1;
    f->reply[OC_EXT_ROPE_M] = rope_m;
    f->reply[OC_EXT_LUFF_RAD] = luff_deg * PI / 180.0;
    f->reply[OC_EXT_BOOM_M] = boom_m;
    f->reply[OC_EXT_HOIST_N] = pull_n;
    f->reply[OC_EXT_LUFF_NM] = luff_nm;
    f->reply[OC_EXT_HOOK_Z_M] = 5.0;
}

static void test_the_machine(void) {
    const OcBenchConfig *mj = crane_mj();
    const OcBenchConfig *c = oc_bench_machine("crane");
    CHECK(mj != NULL && c != NULL && mj != c);
    CHECK(mj->crane_external && !c->crane_external);
    /* Everything else is crane's: compare field by field the ones a run reads. */
    CHECK(mj->engines == c->engines && mj->n_engines == c->n_engines && mj->pump == c->pump);
    CHECK(mj->crane == c->crane && mj->elec == c->elec && mj->switchboard == c->switchboard);
    CHECK(mj->address_claiming == c->address_claiming && mj->step_ms == c->step_ms);
    CHECK(mj->pump_cmd_timeout_ms == c->pump_cmd_timeout_ms && mj->eec1_period_ms == c->eec1_period_ms);
    CHECK(mj->eflp1_period_ms == c->eflp1_period_ms && mj->et1_period_ms == c->et1_period_ms);
    CHECK(mj->operator_period_ms == c->operator_period_ms && mj->dm1_period_ms == c->dm1_period_ms);
    /* No profile machine is external. */
    static const char *const OTHERS[] = { "single", "twin", "mixed", "vessel", "power", "crane" };
    for (size_t i = 0U; i < sizeof(OTHERS) / sizeof(OTHERS[0]); i++) {
        CHECK(!oc_bench_machine(OTHERS[i])->crane_external);
    }
}

static void test_names(void) {
    /* The protocol's names: unique, and valid for open-tick ([a-z][a-z0-9_.]{0,62}). */
    for (size_t i = 0U; i < (size_t)OC_EXT_N_TO_PEER; i++) {
        CHECK(OC_EXTERNAL_TO_PEER[i] != NULL && OC_EXTERNAL_TO_PEER[i][0] >= 'a' && OC_EXTERNAL_TO_PEER[i][0] <= 'z');
        for (size_t j = 0U; j < i; j++) {
            CHECK(strcmp(OC_EXTERNAL_TO_PEER[i], OC_EXTERNAL_TO_PEER[j]) != 0);
        }
    }
    for (size_t i = 0U; i < (size_t)OC_EXT_N_TO_BENCH; i++) {
        CHECK(OC_EXTERNAL_TO_BENCH[i] != NULL && strlen(OC_EXTERNAL_TO_BENCH[i]) < 63U);
        for (size_t j = 0U; j < i; j++) {
            CHECK(strcmp(OC_EXTERNAL_TO_BENCH[i], OC_EXTERNAL_TO_BENCH[j]) != 0);
        }
    }
}

/* One load step with the scenario's signals. */
static double step(OcLoad *l, OcSignals *sig, double rpm) {
    OcLoadView v;
    memset(&v, 0, sizeof(v));
    v.n_engines = 2U;
    v.rpm[0] = rpm;
    v.sig = sig;
    double torque[OC_SIG_MAX_ENGINES] = { 0.0, 0.0, 0.0, 0.0 };
    oc_load_step(l, &v, 10U, torque);
    return torque[0];
}

static void test_what_crosses(void) {
    const OcBenchConfig *m = crane_mj();
    const CraneParams *p = m->crane;
    const HydraulicPumpParams *pump = m->pump;
    static OcLoad l;
    oc_load_init_external(&l, p, pump, 0U);
    CHECK(l.kind == OC_LOAD_EXTERNAL && oc_load_crane(&l) == &l.u.external.crane);

    /* 20 t on four falls at 60 degrees on a 30 m boom: the peer's static forces. */
    const double hook_t = 20.0;
    const double pull = hook_t * 1000.0 * G / 4.0;
    const double luff_nm = crane_cylinder_bar(p, 60.0 * PI / 180.0, 30.0, hook_t) * 1e5 * crane_disp_m3(p, CRANE_LUFF);
    Fake f;
    fake_at(&f, 60.0, 30.0, 60.0, pull, luff_nm);
    oc_load_external_attach(&l, fake_exchange, &f);
    OcSignals sig;
    memset(&sig, 0, sizeof(sig));
    sig.crane_hook_t = hook_t;
    sig.crane_reeving = 4.0;
    sig.crane_pose[CRANE_LUFF] = 60.0;
    sig.crane_pose[CRANE_TELE] = 30.0;
    sig.crane_pose[CRANE_HOIST] = 60.0;

    /* Step 0: no forces yet; the pose and the hook go to the peer. */
    (void)step(&l, &sig, 1000.0);
    CHECK(f.calls == 1 && !oc_load_external_failed(&l));
    CHECK_NEAR(f.sent[OC_EXT_POSE_LUFF_DEG], 60.0, 0.0);
    CHECK_NEAR(f.sent[OC_EXT_POSE_BOOM_M], 30.0, 0.0);
    CHECK_NEAR(f.sent[OC_EXT_POSE_ROPE_M], 60.0, 0.0);
    CHECK_NEAR(f.sent[OC_EXT_HOOK_T], 20.0, 0.0);
    CHECK_NEAR(f.sent[OC_EXT_REEVING], 4.0, 0.0);
    CHECK_NEAR(f.sent[OC_EXT_LUFF_SPEED], 0.0, 0.0);
    const OcLoadCrane *c = oc_load_crane(&l);
    /* The answer becomes the state: the sensor's cylinder pressure is the peer's moment over the displacement,
     * and equals the kinematic plant's at the same pose and load; the hook carries the rope's pull. */
    CHECK_NEAR(c->state.cylinder_bar, crane_cylinder_bar(p, 60.0 * PI / 180.0, 30.0, hook_t), 1e-9);
    CHECK_NEAR(c->state.hook_load_t, hook_t, 1e-9);
    CHECK_NEAR(c->state.luff_rad, 60.0 * PI / 180.0, 0.0);

    /* Luffing up at half a spool: the target is half the full speed times the share; the limit is relief minus
     * the margin times the displacement. The pressure the pump answers is last step's moment's. */
    const double spool[CRANE_AXES] = { 0.0, 0.5, -0.5, 0.0 };
    oc_load_crane_spools(&l, spool);
    oc_load_pump_command(&l, 100.0);
    for (int i = 0; i < 300; i++) {
        (void)step(&l, &sig, 1900.0);
    }
    const double pmax_pa = crane_hyd_pmax_bar(pump) * 1e5;
    CHECK_NEAR(c->state.share, 1.0, 1e-9);
    CHECK_NEAR(f.sent[OC_EXT_LUFF_SPEED], 0.5 * crane_full_speed(p, CRANE_LUFF), 1e-12);
    CHECK_NEAR(f.sent[OC_EXT_LUFF_FMAX], pmax_pa * crane_disp_m3(p, CRANE_LUFF), 1e-6);
    CHECK_NEAR(c->state.pressure_bar[CRANE_LUFF], c->state.cylinder_bar, 1e-9);
    /* Telescoping in is lowering: its brake valve holds, up to OC_EXTERNAL_HOLD_FACTOR times relief. */
    CHECK_NEAR(f.sent[OC_EXT_TELE_SPEED], -0.5 * crane_full_speed(p, CRANE_TELE), 1e-12);
    CHECK_NEAR(f.sent[OC_EXT_TELE_FMAX],
               OC_EXTERNAL_HOLD_FACTOR * pump->relief_pressure_bar * 1e5 * crane_disp_m3(p, CRANE_TELE), 1e-6);
    CHECK_NEAR(c->state.pressure_bar[CRANE_TELE], p->lowering_bar, 1e-9);
    /* The slew always has relief minus the margin: it accelerates and brakes against it. */
    CHECK_NEAR(f.sent[OC_EXT_SLEW_FMAX], pmax_pa * crane_disp_m3(p, CRANE_SLEW), 1e-6);

    /* The pump short of flow (a low command): every target is its spool times the share, below 1. */
    oc_load_pump_command(&l, 20.0);
    for (int i = 0; i < 100; i++) {
        (void)step(&l, &sig, 1000.0);
    }
    CHECK(c->state.share < 0.9 && c->state.share > 0.0);
    CHECK_NEAR(f.sent[OC_EXT_LUFF_SPEED], 0.5 * crane_full_speed(p, CRANE_LUFF) * c->state.share, 1e-12);
    oc_load_pump_command(&l, 100.0);

    /* OC_CRANE_SENSORS reads the peer's moment, not the kinematic formula: a moment 10 % above the static one
     * shows 10 % more pressure (bits 52-63, 0.1 bar/bit). */
    f.reply[OC_EXT_LUFF_NM] = 1.1 * luff_nm;
    (void)step(&l, &sig, 1900.0);
    J1939Frame sf;
    oc_crane_sensors_of(c, &sf);
    const uint32_t raw = ((uint32_t)sf.data[6] >> 4) | ((uint32_t)sf.data[7] << 4);
    CHECK_NEAR((double)raw * 0.1, 1.1 * crane_cylinder_bar(p, 60.0 * PI / 180.0, 30.0, hook_t), 0.06);
    f.reply[OC_EXT_LUFF_NM] = luff_nm;

    /* A pose change in the scenario reaches the peer. */
    sig.crane_pose[CRANE_SLEW] = 90.0;
    (void)step(&l, &sig, 1900.0);
    CHECK_NEAR(f.sent[OC_EXT_POSE_SLEW_DEG], 90.0, 0.0);

    /* A moment above relief: luffing up stalls, its target goes to 0 and its limit to the hold. */
    f.reply[OC_EXT_LUFF_NM] = 1.1 * pmax_pa * crane_disp_m3(p, CRANE_LUFF);
    (void)step(&l, &sig, 1900.0);
    (void)step(&l, &sig, 1900.0);
    CHECK(c->state.stalled[CRANE_LUFF]);
    CHECK_NEAR(f.sent[OC_EXT_LUFF_SPEED], 0.0, 0.0);
    CHECK(f.sent[OC_EXT_LUFF_FMAX] > pmax_pa * crane_disp_m3(p, CRANE_LUFF));

    /* The exchange fails: the load says so and stays failed, without calling the peer again. */
    f.fail_at = f.calls;
    (void)step(&l, &sig, 1900.0);
    CHECK(oc_load_external_failed(&l));
    const int calls = f.calls;
    (void)step(&l, &sig, 1900.0);
    CHECK(f.calls == calls);
}

static void test_no_peer_fails(void) {
    static OcBench b;
    oc_bench_init(&b, crane_mj());
    CHECK(oc_bench_external(&b) != NULL && oc_bench_crane(&b) != NULL && oc_bench_pump(&b) != NULL);
    CHECK(!oc_bench_external_failed(&b));
    J1939Frame tx[OC_BENCH_TX_MAX];
    (void)oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
    CHECK(oc_bench_external_failed(&b));
    /* The kinematic crane has none of it. */
    static OcBench k;
    oc_bench_init(&k, oc_bench_machine("crane"));
    CHECK(oc_bench_external(&k) == NULL);
    (void)oc_bench_step(&k, tx, OC_BENCH_TX_MAX);
    CHECK(!oc_bench_external_failed(&k));
}

int main(void) {
    RUN_TEST(test_the_machine);
    RUN_TEST(test_names);
    RUN_TEST(test_what_crosses);
    RUN_TEST(test_no_peer_fails);
    return check_report();
}
