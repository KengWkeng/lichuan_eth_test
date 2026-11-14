/* 虚拟手轮跟随回归：加速到 vmax、demand 飞快时滞后增长且 |vel| 不超过 vmax、
   demand 停住后追上且到点 vel=0、反向换向、amax 被遵守、停止并保持减速后
   放弃滞后、零位移/非正限制保持、终点不超调。 */
#include "handwheel.h"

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

static int almost(double a, double b, double eps)
{
    return fabs(a - b) <= eps;
}

/* 单步后检查加速度限制（停止并保持的减速同样适用）。 */
static int accel_ok(double v_prev, double v_now, double amax, double dt)
{
    return fabs(v_now - v_prev) <= amax * dt + 1e-6;
}

static int32_t saturate_i32(int64_t v)
{
    if (v > 2147483647LL) {
        return 2147483647;
    }
    if (v < -2147483647LL - 1) {
        return (int32_t)(-2147483647 - 1);
    }
    return (int32_t)v;
}

static void test_accel_to_vmax(void)
{
    const char *name = "accel-to-vmax";
    handwheel_t h;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    double v_prev = 0.0;
    int i;
    int reached = 0;
    int a_viol = 0;
    int v_viol = 0;

    handwheel_init(&h);
    handwheel_sync(&h, 0.0);
    handwheel_set_demand(&h, 1000000);
    for (i = 0; i < 2000; ++i) {
        v_prev = h.vel;
        handwheel_step(&h, vmax, amax, dt, &pos);
        if (!accel_ok(v_prev, h.vel, amax, dt)) {
            a_viol = 1;
        }
        if (fabs(h.vel) > vmax + 1e-6) {
            v_viol = 1;
        }
        if (almost(h.vel, vmax, 1e-6)) {
            reached = 1;
            break;
        }
    }
    if (!reached) {
        fail(name, "did not reach vmax");
        return;
    }
    /* 从静止加速到 vmax 至少需要 vmax/amax 秒，不能一轮就到。 */
    if (i + 1 < (int)(vmax / amax / dt) - 1) {
        fail(name, "reached vmax faster than amax allows");
        return;
    }
    if (a_viol || v_viol) {
        fail(name, a_viol ? "amax violated while accelerating" : "|vel| exceeded vmax");
        return;
    }
    printf("OK   %s  reached vmax in %d samples  vel=%.3f  cmd=%.3f\n", name, i + 1, h.vel, h.cmd);
}

static void test_lag_and_vmax_when_demand_flies(void)
{
    const char *name = "lag-when-demand-flies";
    handwheel_t h;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    int i;
    double max_lag = 0.0;
    int v_viol = 0;
    int a_viol = 0;
    double v_prev;

    handwheel_init(&h);
    handwheel_sync(&h, 0.0);
    v_prev = 0.0;
    /* 每拍把 demand 向前甩 200 计数（相当于 200000 counts/s，远超 vmax）。 */
    for (i = 1; i <= 800; ++i) {
        handwheel_set_demand(&h, (int64_t)i * 200);
        v_prev = h.vel;
        handwheel_step(&h, vmax, amax, dt, &pos);
        if (fabs(h.vel) > vmax + 1e-6) {
            v_viol = 1;
        }
        if (!accel_ok(v_prev, h.vel, amax, dt)) {
            a_viol = 1;
        }
        if (fabs((double)h.demand - h.cmd) > max_lag) {
            max_lag = fabs((double)h.demand - h.cmd);
        }
    }
    if (v_viol) {
        fail(name, "|vel| exceeded vmax");
        return;
    }
    if (a_viol) {
        fail(name, "amax violated");
        return;
    }
    if (max_lag < 10000.0) {
        fail(name, "lag did not grow while demand flew ahead");
        return;
    }
    if (!almost(h.vel, vmax, 1e-4) && h.vel < vmax - 1.0) {
        fail(name, "did not settle at vmax while chasing a flying demand");
        return;
    }
    printf("OK   %s  max_lag=%.1f  vel=%.3f  cmd=%.3f  demand=%lld\n",
           name, max_lag, h.vel, h.cmd, (long long)h.demand);
}

static void test_catch_up_when_demand_stops(void)
{
    const char *name = "catch-up-when-demand-stops";
    handwheel_t h;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    int i;
    int arrived = 0;
    int overshoot = 0;
    int v_viol = 0;

    handwheel_init(&h);
    handwheel_sync(&h, 0.0);
    for (i = 1; i <= 400; ++i) {
        handwheel_set_demand(&h, (int64_t)i * 200);
        handwheel_step(&h, vmax, amax, dt, &pos);
    }
    /* 此后 demand 停住，应当在限制内追上并在到点时 vel=0。 */
    {
        const int64_t frozen = h.demand;
        for (i = 0; i < 20000; ++i) {
            handwheel_set_demand(&h, frozen);
            handwheel_step(&h, vmax, amax, dt, &pos);
            if (fabs(h.vel) > vmax + 1e-6) {
                v_viol = 1;
            }
            if ((int64_t)pos > frozen) {
                overshoot = 1;
            }
            if (h.vel == 0.0 && llround(h.cmd) == frozen && abs((int)pos - saturate_i32(frozen)) <= 1) {
                arrived = 1;
                break;
            }
        }
        if (!arrived) {
            fail(name, "did not catch up to a stopped demand with vel=0");
            return;
        }
        if (overshoot) {
            fail(name, "command overshot a stopped demand");
            return;
        }
        if (v_viol) {
            fail(name, "|vel| exceeded vmax while catching up");
            return;
        }
        printf("OK   %s  arrived in %d samples  cmd=%.3f  pos=%d  vel=%.3f\n",
               name, i + 1, h.cmd, pos, h.vel);
    }
}

static void test_reverse(void)
{
    const char *name = "reverse";
    handwheel_t h;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    int i;
    int saw_positive = 0;
    int saw_negative_vel = 0;
    int arrived = 0;
    int a_viol = 0;
    double v_prev;

    handwheel_init(&h);
    handwheel_sync(&h, 0.0);
    handwheel_set_demand(&h, 20000);
    for (i = 0; i < 8000; ++i) {
        v_prev = h.vel;
        handwheel_step(&h, vmax, amax, dt, &pos);
        if (!accel_ok(v_prev, h.vel, amax, dt)) {
            a_viol = 1;
        }
        if (h.vel > 100.0) {
            saw_positive = 1;
        }
        if (saw_positive && h.cmd > 4000.0) {
            break;
        }
    }
    if (!saw_positive) {
        fail(name, "never moved positive before reversal");
        return;
    }
    handwheel_set_demand(&h, -5000);
    for (i = 0; i < 20000; ++i) {
        v_prev = h.vel;
        handwheel_step(&h, vmax, amax, dt, &pos);
        /* 算法要求穿过 demand 的那一拍把 cmd 钉住并 vel=0，不按 amax 检验这一拍。 */
        if (!accel_ok(v_prev, h.vel, amax, dt)
            && !(h.vel == 0.0 && llround(h.cmd) == -5000)) {
            a_viol = 1;
        }
        if (h.vel < -100.0) {
            saw_negative_vel = 1;
        }
        if (h.vel == 0.0 && llround(h.cmd) == -5000 && abs(pos - (-5000)) <= 1) {
            arrived = 1;
            break;
        }
    }
    if (!saw_negative_vel) {
        fail(name, "velocity did not reverse");
        return;
    }
    if (!arrived) {
        fail(name, "did not arrive at the reversed demand");
        return;
    }
    if (a_viol) {
        fail(name, "amax violated during reversal");
        return;
    }
    printf("OK   %s  arrived pos=%d  vel=%.3f\n", name, pos, h.vel);
}

static void test_amax_respected(void)
{
    const char *name = "amax-respected";
    handwheel_t h;
    const double vmax = 8000.0;
    const double amax = 10000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    int i;
    double v_prev = 0.0;

    handwheel_init(&h);
    handwheel_sync(&h, 100.0);
    handwheel_set_demand(&h, -80000);
    for (i = 0; i < 5000; ++i) {
        v_prev = h.vel;
        handwheel_step(&h, vmax, amax, dt, &pos);
        if (!accel_ok(v_prev, h.vel, amax, dt)) {
            fail(name, "amax violated");
            return;
        }
    }
    printf("OK   %s  5000 samples within amax=%g\n", name, amax);
}

static void test_stop_and_hold_abandons_lag(void)
{
    const char *name = "stop-and-hold-abandons-lag";
    handwheel_t h;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    int i;
    int64_t old_demand;
    double v_at_stop;
    int running;
    int a_viol = 0;
    double v_prev;
    double cmd_at_stop;

    handwheel_init(&h);
    handwheel_sync(&h, 0.0);
    handwheel_set_demand(&h, 1000000);
    for (i = 0; i < 2000 && h.vel < vmax - 1.0; ++i) {
        handwheel_step(&h, vmax, amax, dt, &pos);
    }
    if (h.vel < vmax - 1.0) {
        fail(name, "setup did not reach cruising speed");
        return;
    }
    old_demand = h.demand;
    cmd_at_stop = h.cmd;
    v_at_stop = h.vel;
    handwheel_request_stop(&h);
    /* 停止期间再改 demand 必须被忽略。 */
    handwheel_set_demand(&h, old_demand + 500000);
    if (h.demand != old_demand) {
        fail(name, "demand was updated during stop-and-hold");
        return;
    }
    for (i = 0; i < 20000; ++i) {
        v_prev = h.vel;
        running = handwheel_step(&h, vmax, amax, dt, &pos);
        if (!accel_ok(v_prev, h.vel, amax, dt)) {
            a_viol = 1;
        }
        /* 减速过程中速度幅值不应再增大。 */
        if (fabs(h.vel) > fabs(v_prev) + 1e-6) {
            fail(name, "velocity magnitude increased during stop");
            return;
        }
        if (!running && h.vel == 0.0 && !h.stopping) {
            break;
        }
    }
    if (h.vel != 0.0 || h.stopping) {
        fail(name, "did not come to rest after stop-and-hold");
        return;
    }
    if (h.demand == old_demand) {
        fail(name, "lag was not abandoned; demand still at the old target");
        return;
    }
    if (llround(h.cmd) != h.demand) {
        fail(name, "after stop, demand was not snapped to cmd");
        return;
    }
    /* 停住的位置应在发出停止后按 amax 滑行的距离附近，绝不能跑到原 demand。 */
    if (fabs(h.cmd - (double)old_demand) < 1000.0) {
        fail(name, "still ended near the old demand");
        return;
    }
    if (h.cmd < cmd_at_stop - 1.0) {
        fail(name, "command jumped backward during a forward stop");
        return;
    }
    if (a_viol) {
        fail(name, "amax violated during stop");
        return;
    }
    printf("OK   %s  v_at_stop=%.1f  end_cmd=%.3f  abandoned_demand=%lld  samples=%d\n",
           name, v_at_stop, h.cmd, (long long)old_demand, i + 1);
}

static void test_zero_and_nonpositive_limits(void)
{
    const char *name = "zero-and-nonpositive-limits";
    handwheel_t h;
    int32_t pos = 0;
    int i;

    handwheel_init(&h);
    handwheel_sync(&h, 12345.0);
    /* 零位移：demand 已对齐，应保持。 */
    for (i = 0; i < 20; ++i) {
        if (handwheel_step(&h, 5000.0, 20000.0, 0.001, &pos)) {
            fail(name, "zero displacement should stay idle");
            return;
        }
        if (pos != 12345 || h.vel != 0.0) {
            fail(name, "zero displacement moved the command");
            return;
        }
    }

    handwheel_set_demand(&h, 20000);
    handwheel_step(&h, 0.0, 20000.0, 0.001, &pos);
    if (pos != 12345 || h.vel != 0.0) {
        fail(name, "vmax<=0 should hold still");
        return;
    }
    handwheel_set_demand(&h, 25000);
    handwheel_step(&h, 5000.0, 0.0, 0.001, &pos);
    if (pos != 12345 || h.vel != 0.0) {
        fail(name, "amax<=0 should hold still");
        return;
    }
    handwheel_step(&h, 5000.0, -10.0, 0.001, &pos);
    if (pos != 12345 || h.vel != 0.0) {
        fail(name, "negative amax should hold still");
        return;
    }
    handwheel_step(&h, 5000.0, 20000.0, 0.0, &pos);
    if (pos != 12345) {
        fail(name, "dt<=0 should hold still");
        return;
    }
    printf("OK   %s\n", name);
}

static void test_no_overshoot_at_end(void)
{
    const char *name = "no-overshoot-at-end";
    handwheel_t h;
    const double vmax = 5000.0;
    const double amax = 20000.0;
    const double dt = 0.001;
    int32_t pos = 0;
    int i;
    int overshoot = 0;
    const int64_t targets[] = {1, 11, 100, 625, 1000, 20000, -1, -333};
    unsigned t;

    for (t = 0; t < sizeof targets / sizeof targets[0]; ++t) {
        int64_t target = targets[t];
        int start = (target >= 0) ? 0 : 100;
        handwheel_init(&h);
        handwheel_sync(&h, (double)start);
        handwheel_set_demand(&h, target);
        overshoot = 0;
        for (i = 0; i < 30000; ++i) {
            handwheel_step(&h, vmax, amax, dt, &pos);
            if (target >= start && (int64_t)pos > target) {
                overshoot = 1;
            }
            if (target <= start && (int64_t)pos < target) {
                overshoot = 1;
            }
            if (h.vel == 0.0 && llround(h.cmd) == target) {
                break;
            }
        }
        if (overshoot) {
            char buf[128];
            snprintf(buf, sizeof buf, "overshot target %lld (pos=%d)", (long long)target, pos);
            fail(name, buf);
            return;
        }
        if (llround(h.cmd) != target || h.vel != 0.0 || abs(pos - saturate_i32(target)) > 1) {
            char buf[128];
            snprintf(buf, sizeof buf, "did not settle on target %lld (cmd=%.3f vel=%.3f pos=%d)",
                     (long long)target, h.cmd, h.vel, pos);
            fail(name, buf);
            return;
        }
    }
    printf("OK   %s  %u targets, no overshoot, end vel=0\n",
           name, (unsigned)(sizeof targets / sizeof targets[0]));
}

int main(void)
{
    test_accel_to_vmax();
    test_lag_and_vmax_when_demand_flies();
    test_catch_up_when_demand_stops();
    test_reverse();
    test_amax_respected();
    test_stop_and_hold_abandons_lag();
    test_zero_and_nonpositive_limits();
    test_no_overshoot_at_end();

    if (g_failed) {
        printf("handwheel_test failed\n");
        return 1;
    }
    printf("handwheel_test passed\n");
    return 0;
}
