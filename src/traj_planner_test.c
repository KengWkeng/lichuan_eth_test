/* 规划器回归：长 7 段 S、无巡航 6 段、短 4 段、梯形/三角、负向、jmax=0 回退、
   仅 S 失败、零位移保持、终末位置精确到 1 个计数，以及运动中途重规划不断开。 */
#include "traj_planner.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failed;

static void fail(const char *name, const char *msg)
{
    printf("FAIL %s: %s\n", name, msg);
    g_failed = 1;
}

static const char *shape_name(int shape)
{
    switch (shape) {
    case TRAJ_SHAPE_IDLE: return "idle";
    case TRAJ_SHAPE_SCURVE: return "scurve";
    case TRAJ_SHAPE_TRAP: return "trap";
    case TRAJ_SHAPE_TRI: return "tri";
    case TRAJ_SHAPE_HOLD: return "hold";
    case TRAJ_SHAPE_FAILED: return "failed";
    default: return "?";
    }
}

typedef struct {
    int samples;
    int32_t last;
    int overshoot;
    double vmax_seen;
    double amax_seen;
    int arrived;
} run_stats_t;

static int run_profile(traj_planner_t *p, const char *name, int32_t start,
                       int32_t target, double vmax, double amax, int monotonic_expect,
                       run_stats_t *out)
{
    int32_t pos = start;
    double vel = 0.0;
    double acc = 0.0;
    int running;
    int guard = 0;
    int max_iter;
    run_stats_t st;

    (void)name;
    memset(&st, 0, sizeof st);
    st.last = start;
    max_iter = (int)(p->Ttot / p->dt) + 50;
    if (max_iter < 20) {
        max_iter = 20;
    }
    if (max_iter > 500000) {
        max_iter = 500000;
    }
    do {
        running = traj_planner_sample(p, &pos, &vel, &acc);
        st.samples += 1;
        if (fabs(vel) > st.vmax_seen) {
            st.vmax_seen = fabs(vel);
        }
        if (fabs(acc) > st.amax_seen) {
            st.amax_seen = fabs(acc);
        }
        if (monotonic_expect) {
            if (target >= start && pos > target) {
                st.overshoot = 1;
            }
            if (target <= start && pos < target) {
                st.overshoot = 1;
            }
        }
        st.last = pos;
        guard += 1;
    } while (running && guard < max_iter);
    st.arrived = (st.last == target && !running);
    if (out) {
        *out = st;
    }
    if (!st.arrived) {
        return 0;
    }
    if (st.overshoot) {
        return 0;
    }
    if (st.vmax_seen > vmax * 1.02 + 1.0) {
        return 0;
    }
    if (st.amax_seen > amax * 1.02 + 1.0) {
        return 0;
    }
    return 1;
}

static void expect_case(const char *name, double p0, double v0, double a0,
                        int32_t target, double vmax, double amax, double jmax,
                        double dt, int pref, int want_shape, int want_ok)
{
    traj_planner_t p;
    run_stats_t st;
    int ok;
    char buf[256];
    int32_t start = (int32_t)llround(p0);
    int monotonic;

    traj_planner_init(&p);
    ok = traj_planner_plan(&p, p0, v0, a0, target, vmax, amax, jmax, dt, pref);
    if (ok != want_ok) {
        snprintf(buf, sizeof buf, "plan returned %d, want %d (%s, shape %s)",
                 ok, want_ok, p.reason, shape_name(p.shape));
        fail(name, buf);
        return;
    }
    if (p.shape != want_shape) {
        snprintf(buf, sizeof buf, "shape %s, want %s (%s, nseg=%d T=%.6f)",
                 shape_name(p.shape), shape_name(want_shape), p.reason, p.nseg, p.Ttot);
        fail(name, buf);
        return;
    }
    if (want_shape == TRAJ_SHAPE_FAILED || want_shape == TRAJ_SHAPE_HOLD) {
        int32_t pos = 0;
        double vel = 1.0;
        if (traj_planner_sample(&p, &pos, &vel, NULL)) {
            fail(name, "hold/fail should not run");
            return;
        }
        if (want_shape == TRAJ_SHAPE_HOLD && target == start && pos != target) {
            fail(name, "hold did not stay on target");
            return;
        }
        if (want_shape == TRAJ_SHAPE_FAILED && pos != start && pos != p.hold_pos) {
            fail(name, "failed plan moved the command");
            return;
        }
        printf("OK   %s  shape=%s  reason=%s\n", name, shape_name(p.shape), p.reason);
        return;
    }
    monotonic = p.monotonic;
    if (!run_profile(&p, name, start, target, vmax, amax, monotonic, &st)) {
        snprintf(buf, sizeof buf,
                 "end=%d want=%d overshoot=%d vmax_seen=%.3f amax_seen=%.3f samples=%d T=%.4f %s",
                 st.last, target, st.overshoot, st.vmax_seen, st.amax_seen, st.samples, p.Ttot,
                 p.reason);
        fail(name, buf);
        return;
    }
    printf("OK   %s  shape=%s  nseg=%d  T=%.4fs  samples=%d  vmax_seen=%.2f  amax_seen=%.2f  %s\n",
           name, shape_name(p.shape), p.nseg, p.Ttot, st.samples, st.vmax_seen, st.amax_seen,
           p.reason);
}

static void test_mid_replan(void)
{
    traj_planner_t p;
    int32_t pos = 0;
    double vel = 0.0;
    double acc = 0.0;
    double p_at, v_at, a_at;
    int i;
    int ok;
    run_stats_t st;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double jmax = 200000.0;
    const double dt = 0.001;

    traj_planner_init(&p);
    if (!traj_planner_plan(&p, 0.0, 0.0, 0.0, 100000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO)
        || p.shape != TRAJ_SHAPE_SCURVE) {
        fail("mid-replan", "initial long S-curve plan failed");
        return;
    }
    for (i = 0; i < 300; ++i) {
        if (!traj_planner_sample(&p, &pos, &vel, &acc)) {
            fail("mid-replan", "profile ended before replan sample");
            return;
        }
    }
    p_at = p.last_p;
    v_at = p.last_v;
    a_at = p.last_a;
    if (fabs(v_at) < 100.0) {
        fail("mid-replan", "not yet moving at replan instant");
        return;
    }
    ok = traj_planner_plan(&p, p_at, v_at, a_at, 20000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO);
    if (!ok || (p.shape != TRAJ_SHAPE_SCURVE && p.shape != TRAJ_SHAPE_TRAP && p.shape != TRAJ_SHAPE_TRI
                && p.shape != TRAJ_SHAPE_HOLD)) {
        fail("mid-replan", "replan failed");
        return;
    }
    if (fabs(p.seg[0].p0 - p_at) > 1e-6 && p.nseg > 0) {
        fail("mid-replan", "replan start position jumped");
        return;
    }
    if (p.nseg > 0 && fabs(p.seg[0].v0 - v_at) > 1e-6) {
        fail("mid-replan", "replan start velocity jumped");
        return;
    }
    if (!run_profile(&p, "mid-replan", pos, 20000, vmax, amax, 0, &st)) {
        char buf[256];
        snprintf(buf, sizeof buf, "after replan end=%d overshoot=%d vmax_seen=%.2f amax_seen=%.2f",
                 st.last, st.overshoot, st.vmax_seen, st.amax_seen);
        fail("mid-replan", buf);
        return;
    }
    printf("OK   mid-replan  from p=%.1f v=%.1f a=%.1f  shape=%s  end=%d  samples=%d  %s\n",
           p_at, v_at, a_at, shape_name(p.shape), st.last, st.samples, p.reason);
}

int main(void)
{
    const double dt = 0.001;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double jmax = 200000.0;

    /* D_cruise_s = vmax * (vmax/amax + amax/jmax) = 5000*(0.25+0.1)=1750? Wait
       Ta = vmax/amax - Tj = 0.25-0.1=0.15, D=vmax*(Ta+2Tj)=5000*0.35=17500. */
    expect_case("long-7seg-S", 0, 0, 0, 100000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_SCURVE, 1);
    expect_case("medium-no-cruise-S", 0, 0, 0, 1000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_SCURVE, 1);
    expect_case("short-S", 0, 0, 0, 100, vmax, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_SCURVE, 1);
    expect_case("trapezoid", 0, 0, 0, 20000, vmax, amax, jmax, dt, TRAJ_PREF_TRAP,
                TRAJ_SHAPE_TRAP, 1);
    expect_case("triangle", 0, 0, 0, 500, vmax, amax, jmax, dt, TRAJ_PREF_TRAP,
                TRAJ_SHAPE_TRI, 1);
    expect_case("negative-S", 0, 0, 0, -100000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_SCURVE, 1);
    expect_case("negative-tri", 2000, 0, 0, 1500, vmax, amax, jmax, dt, TRAJ_PREF_TRAP,
                TRAJ_SHAPE_TRI, 1);
    expect_case("zero-distance", 12345, 0, 0, 12345, vmax, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_HOLD, 1);
    expect_case("jmax0-fallback-trap", 0, 0, 0, 20000, vmax, amax, 0.0, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_TRAP, 1);
    expect_case("jmax0-fallback-tri", 0, 0, 0, 500, vmax, amax, 0.0, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_TRI, 1);
    expect_case("s-only-jmax0-fail", 0, 0, 0, 20000, vmax, amax, 0.0, dt, TRAJ_PREF_SCURVE,
                TRAJ_SHAPE_FAILED, 0);
    expect_case("vmax0-hold", 0, 0, 0, 1000, 0.0, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_HOLD, 1);
    expect_case("amax0-hold", 0, 0, 0, 1000, vmax, 0.0, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_HOLD, 1);
    expect_case("end-exact-one-count", 0, 0, 0, 1, vmax, amax, jmax, dt, TRAJ_PREF_AUTO,
                TRAJ_SHAPE_SCURVE, 1);
    expect_case("end-exact-trap-one", 10, 0, 0, 11, vmax, amax, jmax, dt, TRAJ_PREF_TRAP,
                TRAJ_SHAPE_TRI, 1);

    {
        traj_planner_t p;
        traj_planner_init(&p);
        traj_planner_plan(&p, 0, 0, 0, 100000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO);
        if (p.nseg != 7) {
            fail("long-7seg-S-nseg", "expected 7 segments");
        }
        traj_planner_init(&p);
        traj_planner_plan(&p, 0, 0, 0, 1000, vmax, amax, jmax, dt, TRAJ_PREF_AUTO);
        if (p.nseg != 6) {
            char buf[128];
            snprintf(buf, sizeof buf, "expected 6 segments (no cruise), got %d T=%.4f", p.nseg, p.Ttot);
            fail("medium-no-cruise-S-nseg", buf);
        }
        traj_planner_init(&p);
        traj_planner_plan(&p, 0, 0, 0, 100, vmax, amax, jmax, dt, TRAJ_PREF_AUTO);
        if (p.nseg != 4) {
            char buf[128];
            snprintf(buf, sizeof buf, "expected 4 segments (short S), got %d", p.nseg);
            fail("short-S-nseg", buf);
        }
    }

    test_mid_replan();

    if (g_failed) {
        printf("traj_planner_test failed\n");
        return 1;
    }
    printf("traj_planner_test passed\n");
    return 0;
}
