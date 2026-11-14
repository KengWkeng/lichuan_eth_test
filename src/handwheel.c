/* 虚拟手轮跟随：每拍按当前 demand 用梯形约束走出一步。
   周期路径只用调用方提供的 handwheel_t，不得 malloc。 */
#include "handwheel.h"

#include <math.h>
#include <stddef.h>

#ifndef INT32_MAX
#define INT32_MAX 2147483647
#endif
#ifndef INT32_MIN
#define INT32_MIN (-2147483647 - 1)
#endif

static double hw_clamp(double v, double lo, double hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

static double hw_sign(double e)
{
    if (e > 0.0) {
        return 1.0;
    }
    if (e < 0.0) {
        return -1.0;
    }
    return 0.0;
}

void handwheel_init(handwheel_t *h)
{
    if (!h) {
        return;
    }
    h->cmd = 0.0;
    h->vel = 0.0;
    h->demand = 0;
    h->stopping = 0;
}

void handwheel_sync(handwheel_t *h, double pos)
{
    if (!h) {
        return;
    }
    h->cmd = pos;
    h->vel = 0.0;
    h->demand = (int64_t)llround(pos);
    h->stopping = 0;
}

void handwheel_set_demand(handwheel_t *h, int64_t demand)
{
    if (!h || h->stopping) {
        return;
    }
    h->demand = demand;
}

void handwheel_request_stop(handwheel_t *h)
{
    if (!h) {
        return;
    }
    h->stopping = 1;
}

int32_t handwheel_command(const handwheel_t *h)
{
    long long q;
    double cmd;
    int64_t demand;

    if (!h) {
        return 0;
    }
    cmd = h->cmd;
    demand = h->demand;
    q = llround(cmd);
    /* 不要让取整后的指令越过 demand。允许与 demand 相差 1 count。 */
    if (cmd <= (double)demand && q > demand) {
        q = demand;
    } else if (cmd >= (double)demand && q < demand) {
        q = demand;
    }
    if (q > (long long)INT32_MAX) {
        q = (long long)INT32_MAX;
    } else if (q < (long long)INT32_MIN) {
        q = (long long)INT32_MIN;
    }
    return (int32_t)q;
}

int handwheel_step(handwheel_t *h, double vmax, double amax, double dt, int32_t *pos)
{
    double e;
    double v_allow;
    double v_target;
    double max_dv;
    double dv;
    double next;
    int64_t demand;

    if (!h) {
        return 0;
    }
    if (dt <= 0.0 || vmax <= 0.0 || amax <= 0.0) {
        h->vel = 0.0;
        if (pos) {
            *pos = handwheel_command(h);
        }
        return 0;
    }

    demand = h->demand;

    if (h->stopping) {
        /* 只用 amax 把速度减到 0，不再朝 demand 加速。 */
        max_dv = amax * dt;
        if (h->vel > max_dv) {
            h->vel -= max_dv;
        } else if (h->vel < -max_dv) {
            h->vel += max_dv;
        } else {
            h->vel = 0.0;
        }
        h->cmd += h->vel * dt;
        if (h->vel == 0.0) {
            h->demand = (int64_t)llround(h->cmd);
            h->cmd = (double)h->demand;
            h->stopping = 0;
            if (pos) {
                *pos = handwheel_command(h);
            }
            return 0;
        }
        if (pos) {
            *pos = handwheel_command(h);
        }
        return 1;
    }

    e = (double)demand - h->cmd;
    /* 在 demand 处停稳（v=0）所允许的最大速度，再钳到 ±vmax。 */
    v_allow = hw_sign(e) * sqrt(2.0 * amax * fabs(e));
    v_allow = hw_clamp(v_allow, -vmax, vmax);
    v_target = v_allow;

    max_dv = amax * dt;
    dv = v_target - h->vel;
    if (dv > max_dv) {
        h->vel += max_dv;
    } else if (dv < -max_dv) {
        h->vel -= max_dv;
    } else {
        h->vel = v_target;
    }

    next = h->cmd + h->vel * dt;
    /* 离散抑制超调：本拍若穿过 demand，则钉在 demand 并清速度。 */
    if ((e > 0.0 && next > (double)demand) || (e < 0.0 && next < (double)demand)) {
        h->cmd = (double)demand;
        h->vel = 0.0;
    } else if (e == 0.0) {
        h->cmd = (double)demand;
        h->vel = 0.0;
    } else {
        h->cmd = next;
        /* 速度已降到可在本拍内停稳且误差不到 1 count，直接到点。 */
        if (fabs((double)demand - h->cmd) <= 1.0 && fabs(h->vel) <= amax * dt) {
            h->cmd = (double)demand;
            h->vel = 0.0;
        }
    }

    if (pos) {
        *pos = handwheel_command(h);
    }
    if (h->vel == 0.0 && (int64_t)llround(h->cmd) == demand) {
        return 0;
    }
    return 1;
}
