/* 规划一次、采样 O(1)。S 曲线在两端加速度为 0 的前提下把速度从 v0 变到 v1：
   若 |Δv| 能达到 amax（|Δv| >= amax²/jmax），用「加加速 / 匀加速 / 减加速」三段；
   否则用达不到 amax 的短 S（两段对称加加速）。完整从静止到静止且有巡航是 7 段；
   到不了 vmax 则去掉巡航（常见 6 段）；更短时峰值加速度也到不了（4 段）。
   反向或制动距离不够时先刹到 0 再折返。S 失败且允许回退时改走梯形/三角。 */
#include "traj_planner.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define TRAJ_EPS 1e-12
#define TRAJ_TIME_EPS 1e-10

static double traj_abs(double x)
{
    return x < 0.0 ? -x : x;
}


static double traj_max(double a, double b)
{
    return a > b ? a : b;
}

static int traj_sign(double x)
{
    if (x > TRAJ_EPS) {
        return 1;
    }
    if (x < -TRAJ_EPS) {
        return -1;
    }
    return 0;
}

static void set_reason(traj_planner_t *p, const char *text)
{
    if (!p || !text) {
        return;
    }
    snprintf(p->reason, sizeof p->reason, "%s", text);
}

void traj_planner_init(traj_planner_t *p)
{
    if (!p) {
        return;
    }
    memset(p, 0, sizeof(*p));
    p->shape = TRAJ_SHAPE_IDLE;
}

void traj_planner_cancel(traj_planner_t *p, int32_t hold_pos)
{
    if (!p) {
        return;
    }
    p->nseg = 0;
    p->running = 0;
    p->monotonic = 0;
    p->shape = TRAJ_SHAPE_IDLE;
    p->t = 0.0;
    p->Ttot = 0.0;
    p->target = hold_pos;
    p->hold_pos = hold_pos;
    p->last_p = (double)hold_pos;
    p->last_v = 0.0;
    p->last_a = 0.0;
    set_reason(p, "已取消，保持位置");
}

/* 追加一段恒定 jerk，同时把终点 (pos,vel,acc) 积分到段末，供下一段接着用。 */
static int add_seg(traj_planner_t *p, double j, double a0, double T,
                   double *pos, double *vel, double *acc)
{
    traj_segment_t *s;
    double T2;
    double T3;

    if (T < 0.0 && T > -TRAJ_TIME_EPS) {
        T = 0.0;
    }
    if (T < TRAJ_TIME_EPS) {
        *acc = a0;
        return 1;
    }
    if (p->nseg >= TRAJ_MAX_SEG) {
        return 0;
    }
    if (*pos < -2147483648.0 || *pos > 2147483647.0) {
        return 0;
    }
    s = &p->seg[p->nseg];
    s->T = T;
    s->j = j;
    s->p0 = *pos;
    s->v0 = *vel;
    s->a0 = a0;
    T2 = T * T;
    T3 = T2 * T;
    *pos = s->p0 + s->v0 * T + 0.5 * a0 * T2 + (1.0 / 6.0) * j * T3;
    *vel = s->v0 + a0 * T + 0.5 * j * T2;
    *acc = a0 + j * T;
    p->t0[p->nseg] = (p->nseg == 0) ? 0.0 : (p->t0[p->nseg - 1] + p->seg[p->nseg - 1].T);
    p->nseg += 1;
    if (*pos < -2147483648.0 || *pos > 2147483647.0) {
        return 0;
    }
    return 1;
}

/* 两端加速度为 0 时，把速度从 v0 变到 v1 所需时间和位移。位移为 0.5*(v0+v1)*T。 */
static int s_vel_td(double v0, double v1, double amax, double jmax, double *T, double *D)
{
    double dv = v1 - v0;
    double adv;
    double Tchg;

    if (traj_abs(dv) < TRAJ_EPS) {
        *T = 0.0;
        *D = 0.0;
        return 1;
    }
    if (jmax <= TRAJ_EPS || amax <= TRAJ_EPS) {
        return 0;
    }
    adv = traj_abs(dv);
    if (adv >= (amax * amax / jmax) - TRAJ_EPS) {
        double Tj = amax / jmax;
        double Ta = adv / amax - Tj;
        if (Ta < 0.0) {
            Ta = 0.0;
        }
        Tchg = Ta + 2.0 * Tj;
    } else {
        Tchg = 2.0 * sqrt(adv / jmax);
    }
    *T = Tchg;
    *D = 0.5 * (v0 + v1) * Tchg;
    return 1;
}

/* 生成一次 S 形速度切换：够到 amax 则 3 段，否则 2 段短 S。结束后 a=0、v=v1。 */
static int add_s_vel_change(traj_planner_t *p, double v1, double amax, double jmax,
                            double *pos, double *vel, double *acc)
{
    double v0 = *vel;
    double dv = v1 - v0;
    double sj;
    double adv;

    *acc = 0.0;
    if (traj_abs(dv) < 1e-9) {
        *vel = v1;
        return 1;
    }
    if (jmax <= TRAJ_EPS || amax <= TRAJ_EPS) {
        return 0;
    }
    sj = dv > 0.0 ? jmax : -jmax;
    adv = traj_abs(dv);
    if (adv >= (amax * amax / jmax) - TRAJ_EPS) {
        double Tj = amax / jmax;
        double Ta = adv / amax - Tj;
        if (Ta < 0.0) {
            Ta = 0.0;
        }
        if (!add_seg(p, sj, 0.0, Tj, pos, vel, acc)) {
            return 0;
        }
        if (!add_seg(p, 0.0, *acc, Ta, pos, vel, acc)) {
            return 0;
        }
        if (!add_seg(p, -sj, *acc, Tj, pos, vel, acc)) {
            return 0;
        }
    } else {
        double Tj = sqrt(adv / jmax);
        if (!add_seg(p, sj, 0.0, Tj, pos, vel, acc)) {
            return 0;
        }
        if (!add_seg(p, -sj, *acc, Tj, pos, vel, acc)) {
            return 0;
        }
    }
    *vel = v1;
    *acc = 0.0;
    return 1;
}

static int add_cruise(traj_planner_t *p, double T, double *pos, double *vel, double *acc)
{
    *acc = 0.0;
    return add_seg(p, 0.0, 0.0, T, pos, vel, acc);
}

/* 距离不够巡航时，二分峰值速度，使加速位移加减速位移刚好等于剩余距离 D。 */
static int solve_vpeak_s(double u0, double D, double vmax, double amax, double jmax, double *vpeak)
{
    double lo = u0;
    double hi = vmax;
    int i;

    if (hi < lo) {
        hi = lo;
    }
    for (i = 0; i < 80; ++i) {
        double mid = 0.5 * (lo + hi);
        double T, dacc, ddec;
        if (!s_vel_td(u0, mid, amax, jmax, &T, &dacc) || !s_vel_td(mid, 0.0, amax, jmax, &T, &ddec)) {
            return 0;
        }
        if (dacc + ddec > D) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *vpeak = 0.5 * (lo + hi);
    if (*vpeak < u0) {
        *vpeak = u0;
    }
    if (*vpeak > vmax) {
        *vpeak = vmax;
    }
    return 1;
}

/* 同方向 S 曲线。dir 为 +1 或 -1，u0 = v*dir >= 0，D = (pf-p)*dir >= 0。
   状态在世界坐标系。返回 1 成功；0 数值失败；-1 表示先要刹停（会超程或速度反了）。 */
static int plan_s_forward(traj_planner_t *p, int dir, double u0, double D,
                          double vmax, double amax, double jmax,
                          double *pos, double *vel, double *acc)
{
    double v_cruise = (double)dir * vmax;
    double Tstop, Dstop, Tacc, Dacc, Tdec, Ddec, Tv;
    double vpeak, upeak;

    if (D < TRAJ_EPS && u0 < TRAJ_EPS) {
        return 1;
    }
    if (!s_vel_td(u0, 0.0, amax, jmax, &Tstop, &Dstop)) {
        return 0;
    }
    if (Dstop > D + 1e-6) {
        return -1; /* caller should stop first (overshoot) then go back */
    }
    if (u0 > vmax + 1e-9) {
        if (!s_vel_td(u0, vmax, amax, jmax, &Tacc, &Dacc) || !s_vel_td(vmax, 0.0, amax, jmax, &Tdec, &Ddec)) {
            return 0;
        }
        if (Dacc + Ddec <= D + 1e-9) {
            if (!add_s_vel_change(p, v_cruise, amax, jmax, pos, vel, acc)) {
                return 0;
            }
            Tv = (D - Dacc - Ddec) / vmax;
            if (Tv > TRAJ_TIME_EPS && !add_cruise(p, Tv, pos, vel, acc)) {
                return 0;
            }
            if (!add_s_vel_change(p, 0.0, amax, jmax, pos, vel, acc)) {
                return 0;
            }
            return 1;
        }
        /* Not enough room to touch vmax with a=0 at the junction: stop, then finish. */
        return -1;
    }
    if (!s_vel_td(u0, vmax, amax, jmax, &Tacc, &Dacc) || !s_vel_td(vmax, 0.0, amax, jmax, &Tdec, &Ddec)) {
        return 0;
    }
    if (D + 1e-9 >= Dacc + Ddec) {
        if (vmax - u0 > 1e-9 && !add_s_vel_change(p, v_cruise, amax, jmax, pos, vel, acc)) {
            return 0;
        }
        Tv = (D - Dacc - Ddec) / vmax;
        if (Tv < 0.0) {
            Tv = 0.0;
        }
        if (Tv > TRAJ_TIME_EPS && !add_cruise(p, Tv, pos, vel, acc)) {
            return 0;
        }
        if (!add_s_vel_change(p, 0.0, amax, jmax, pos, vel, acc)) {
            return 0;
        }
        return 1;
    }
    if (!solve_vpeak_s(u0, D, vmax, amax, jmax, &upeak)) {
        return 0;
    }
    vpeak = (double)dir * upeak;
    if (upeak - u0 > 1e-9 && !add_s_vel_change(p, vpeak, amax, jmax, pos, vel, acc)) {
        return 0;
    }
    if (!add_s_vel_change(p, 0.0, amax, jmax, pos, vel, acc)) {
        return 0;
    }
    return 1;
}

static int add_trap_acc(traj_planner_t *p, double a, double v1,
                        double *pos, double *vel, double *acc)
{
    double dv = v1 - *vel;
    double T;

    if (traj_abs(a) < TRAJ_EPS) {
        return traj_abs(dv) < 1e-9;
    }
    T = dv / a;
    if (T < -TRAJ_TIME_EPS) {
        return 0;
    }
    if (T < TRAJ_TIME_EPS) {
        *vel = v1;
        *acc = 0.0;
        return 1;
    }
    if (!add_seg(p, 0.0, a, T, pos, vel, acc)) {
        return 0;
    }
    *vel = v1;
    *acc = 0.0;
    return 1;
}

/* 同方向梯形：匀加速、可选匀速、匀减速。巡航插不进去则峰值速度下降，退化成三角。 */
static int plan_trap_forward(traj_planner_t *p, int dir, double u0, double D,
                             double vmax, double amax,
                             double *pos, double *vel, double *acc, int *triangle)
{
    double v_cruise = (double)dir * vmax;
    double a_acc = (double)dir * amax;
    double a_dec = -(double)dir * amax;
    double Dstop = (u0 * u0) / (2.0 * amax);
    double Dacc, Ddec, Tv, vpeak, upeak;

    *triangle = 0;
    if (D < TRAJ_EPS && u0 < TRAJ_EPS) {
        return 1;
    }
    if (Dstop > D + 1e-6) {
        return -1;
    }
    if (u0 > vmax + 1e-9) {
        Dacc = (u0 * u0 - vmax * vmax) / (2.0 * amax);
        Ddec = (vmax * vmax) / (2.0 * amax);
        if (Dacc + Ddec <= D + 1e-9) {
            if (!add_trap_acc(p, a_dec, v_cruise, pos, vel, acc)) {
                return 0;
            }
            Tv = (D - Dacc - Ddec) / vmax;
            if (Tv > TRAJ_TIME_EPS && !add_cruise(p, Tv, pos, vel, acc)) {
                return 0;
            }
            if (!add_trap_acc(p, a_dec, 0.0, pos, vel, acc)) {
                return 0;
            }
            *triangle = (Tv <= TRAJ_TIME_EPS);
            return 1;
        }
        return -1;
    }
    Dacc = (vmax * vmax - u0 * u0) / (2.0 * amax);
    Ddec = (vmax * vmax) / (2.0 * amax);
    if (D + 1e-9 >= Dacc + Ddec) {
        if (vmax - u0 > 1e-9 && !add_trap_acc(p, a_acc, v_cruise, pos, vel, acc)) {
            return 0;
        }
        Tv = (D - Dacc - Ddec) / vmax;
        if (Tv < 0.0) {
            Tv = 0.0;
        }
        if (Tv > TRAJ_TIME_EPS && !add_cruise(p, Tv, pos, vel, acc)) {
            return 0;
        }
        if (!add_trap_acc(p, a_dec, 0.0, pos, vel, acc)) {
            return 0;
        }
        *triangle = (Tv <= TRAJ_TIME_EPS);
        return 1;
    }
    upeak = sqrt(amax * D + 0.5 * u0 * u0);
    if (upeak > vmax) {
        upeak = vmax;
    }
    if (upeak < u0) {
        upeak = u0;
    }
    vpeak = (double)dir * upeak;
    if (upeak - u0 > 1e-9 && !add_trap_acc(p, a_acc, vpeak, pos, vel, acc)) {
        return 0;
    }
    if (!add_trap_acc(p, a_dec, 0.0, pos, vel, acc)) {
        return 0;
    }
    *triangle = 1;
    return 1;
}

static int finish_profile(traj_planner_t *p, double p0, double v0, double a0,
                          int32_t target, int shape, int monotonic, const char *reason)
{
    int i;
    (void)p0;
    (void)v0;
    (void)a0;
    p->shape = shape;
    p->monotonic = monotonic;
    p->target = target;
    p->hold_pos = target;
    p->t = 0.0;
    p->Ttot = 0.0;
    for (i = 0; i < p->nseg; ++i) {
        p->Ttot += p->seg[i].T;
    }
    if (p->nseg == 0) {
        p->Ttot = 0.0;
        p->running = 0;
        p->last_p = (double)target;
        p->last_v = 0.0;
        p->last_a = 0.0;
    } else {
        p->running = (p->Ttot > TRAJ_TIME_EPS);
        p->last_p = p->seg[0].p0;
        p->last_v = p->seg[0].v0;
        p->last_a = p->seg[0].a0;
        if (!p->running) {
            p->last_p = (double)target;
            p->last_v = 0.0;
            p->last_a = 0.0;
        }
    }
    set_reason(p, reason);
    return 1;
}

static int plan_hold(traj_planner_t *p, int32_t pos, const char *reason)
{
    p->nseg = 0;
    p->running = 0;
    p->monotonic = 1;
    p->shape = TRAJ_SHAPE_HOLD;
    p->target = pos;
    p->hold_pos = pos;
    p->t = 0.0;
    p->Ttot = 0.0;
    p->last_p = (double)pos;
    p->last_v = 0.0;
    p->last_a = 0.0;
    set_reason(p, reason);
    return 1;
}

static int plan_fail(traj_planner_t *p, int32_t pos, const char *reason)
{
    p->nseg = 0;
    p->running = 0;
    p->monotonic = 0;
    p->shape = TRAJ_SHAPE_FAILED;
    p->target = pos;
    p->hold_pos = pos;
    p->t = 0.0;
    p->Ttot = 0.0;
    p->last_p = (double)pos;
    p->last_v = 0.0;
    p->last_a = 0.0;
    set_reason(p, reason);
    return 0;
}

/* S 曲线要求段间加速度连续且速度切换从 a=0 开始：先用一段恒定 jerk 把残差加速度收到 0。 */
static int null_accel(traj_planner_t *p, double jmax, double *pos, double *vel, double *acc)
{
    double a0 = *acc;
    double j;
    double T;

    if (traj_abs(a0) < 1e-9) {
        *acc = 0.0;
        return 1;
    }
    if (jmax <= TRAJ_EPS) {
        return 0;
    }
    j = a0 > 0.0 ? -jmax : jmax;
    T = traj_abs(a0) / jmax;
    if (!add_seg(p, j, a0, T, pos, vel, acc)) {
        return 0;
    }
    *acc = 0.0;
    return 1;
}

static int direction_of(double p0, double pf, double v0)
{
    int s = traj_sign(pf - p0);
    if (s != 0) {
        return s;
    }
    s = traj_sign(v0);
    return s == 0 ? 1 : s;
}

/* 最多三轮：先消掉残差加速度；速度与目标反向则先刹停；同向规划若会超程也先刹停再折返。 */
static int try_s_curve(traj_planner_t *p, double p0, double v0, double a0,
                       int32_t target, double vmax, double amax, double jmax)
{
    double pos = p0;
    double vel = v0;
    double acc = a0;
    double pf = (double)target;
    int phase;
    int monotonic = 1;

    p->nseg = 0;
    if (jmax <= TRAJ_EPS) {
        return 0;
    }
    if (!null_accel(p, jmax, &pos, &vel, &acc)) {
        return 0;
    }
    for (phase = 0; phase < 3; ++phase) {
        int dir;
        double u0;
        double D;
        int rc;

        dir = direction_of(pos, pf, vel);
        u0 = vel * (double)dir;
        D = (pf - pos) * (double)dir;
        if (D < 0.0) {
            D = 0.0;
        }
        if (u0 < -1e-9) {
            monotonic = 0;
            if (!add_s_vel_change(p, 0.0, amax, jmax, &pos, &vel, &acc)) {
                return 0;
            }
            continue;
        }
        rc = plan_s_forward(p, dir, traj_max(u0, 0.0), D, vmax, amax, jmax, &pos, &vel, &acc);
        if (rc > 0) {
            p->monotonic = monotonic && (traj_sign(pf - p0) == dir || traj_abs(pf - p0) < 0.5);
            return 1;
        }
        if (rc == 0) {
            return 0;
        }
        monotonic = 0;
        if (!add_s_vel_change(p, 0.0, amax, jmax, &pos, &vel, &acc)) {
            return 0;
        }
    }
    return 0;
}

static int try_trap(traj_planner_t *p, double p0, double v0, double a0,
                    int32_t target, double vmax, double amax, int *triangle)
{
    double pos = p0;
    double vel = v0;
    double acc = a0;
    double pf = (double)target;
    int phase;
    int monotonic = 1;

    (void)a0;
    p->nseg = 0;
    *triangle = 0;
    /* 梯形视为无限加加速度，残差加速度瞬时丢掉。 */
    acc = 0.0;
    for (phase = 0; phase < 3; ++phase) {
        int dir;
        double u0;
        double D;
        int tri = 0;
        int rc;

        dir = direction_of(pos, pf, vel);
        u0 = vel * (double)dir;
        D = (pf - pos) * (double)dir;
        if (D < 0.0) {
            D = 0.0;
        }
        if (u0 < -1e-9) {
            monotonic = 0;
            if (!add_trap_acc(p, (double)(-dir) * amax, 0.0, &pos, &vel, &acc)) {
                return 0;
            }
            continue;
        }
        rc = plan_trap_forward(p, dir, traj_max(u0, 0.0), D, vmax, amax, &pos, &vel, &acc, &tri);
        if (rc > 0) {
            *triangle = tri;
            p->monotonic = monotonic && (traj_sign(pf - p0) == dir || traj_abs(pf - p0) < 0.5);
            return 1;
        }
        if (rc == 0) {
            return 0;
        }
        monotonic = 0;
        if (!add_trap_acc(p, (double)(-dir) * amax, 0.0, &pos, &vel, &acc)) {
            return 0;
        }
    }
    return 0;
}

/* 偏好级联：非 TRAP 先试 S；仅 S 模式失败则拒绝运动；否则回退梯形，再短则三角。
   目标与当前状态几乎重合，或 vmax/amax 为 0，则保持。限制取绝对值。 */
int traj_planner_plan(traj_planner_t *p,
                      double p0, double v0, double a0,
                      int32_t target,
                      double vmax, double amax, double jmax,
                      double dt, int pref)
{
    double pf = (double)target;
    int triangle = 0;

    if (!p) {
        return 0;
    }
    memset(p, 0, sizeof(*p));
    p->dt = dt;
    p->hold_pos = (int32_t)llround(p0);
    p->target = target;
    p->last_p = p0;
    p->last_v = v0;
    p->last_a = a0;
    if (dt <= TRAJ_EPS) {
        return plan_fail(p, p->hold_pos, "周期时间无效");
    }
    if (vmax < 0.0) {
        vmax = -vmax;
    }
    if (amax < 0.0) {
        amax = -amax;
    }
    if (jmax < 0.0) {
        jmax = -jmax;
    }
    if (traj_abs(pf - p0) < 0.5 && traj_abs(v0) < 1e-6 && traj_abs(a0) < 1e-6) {
        return plan_hold(p, target, "目标与当前位置相同，保持");
    }
    if (vmax <= TRAJ_EPS || amax <= TRAJ_EPS) {
        return plan_hold(p, p->hold_pos, "速度或加速度限制为 0，保持当前位置");
    }
    if (pref != TRAJ_PREF_TRAP) {
        if (try_s_curve(p, p0, v0, a0, target, vmax, amax, jmax)) {
            return finish_profile(p, p0, v0, a0, target, TRAJ_SHAPE_SCURVE, p->monotonic,
                                  "S 曲线规划完成");
        }
        if (pref == TRAJ_PREF_SCURVE) {
            p->nseg = 0;
            if (jmax <= TRAJ_EPS) {
                return plan_fail(p, p->hold_pos, "仅 S 曲线模式需要大于 0 的加加速度");
            }
            return plan_fail(p, p->hold_pos, "仅 S 曲线模式规划失败");
        }
    }
    p->nseg = 0;
    if (try_trap(p, p0, v0, a0, target, vmax, amax, &triangle)) {
        if (pref != TRAJ_PREF_TRAP && pref != TRAJ_PREF_SCURVE && jmax <= TRAJ_EPS) {
            return finish_profile(p, p0, v0, a0, target,
                                  triangle ? TRAJ_SHAPE_TRI : TRAJ_SHAPE_TRAP,
                                  p->monotonic,
                                  triangle ? "加加速度为 0，已回退到三角速度轮廓"
                                           : "加加速度为 0，已回退到梯形");
        }
        if (pref != TRAJ_PREF_TRAP) {
            return finish_profile(p, p0, v0, a0, target,
                                  triangle ? TRAJ_SHAPE_TRI : TRAJ_SHAPE_TRAP,
                                  p->monotonic,
                                  triangle ? "S 曲线不可行，已回退到三角速度轮廓"
                                           : "S 曲线不可行，已回退到梯形");
        }
        return finish_profile(p, p0, v0, a0, target,
                              triangle ? TRAJ_SHAPE_TRI : TRAJ_SHAPE_TRAP,
                              p->monotonic,
                              triangle ? "距离较短，使用三角速度轮廓" : "梯形加减速");
    }
    return plan_fail(p, p->hold_pos, "规划数值失败");
}

/* 按累计时间落入哪一段，用该段起点闭式求本拍位置。单调轮廓把取整结果夹在目标内侧，
   结束时位置钉成整数 target，速度和加速度为 0。 */
int traj_planner_sample(traj_planner_t *p, int32_t *pos, double *vel, double *acc)
{
    int i;
    double tau;
    double p_d;
    double v_d;
    double a_d;
    const traj_segment_t *s;
    int32_t ip;
    int dir;

    if (!p) {
        return 0;
    }
    if (!p->running || p->nseg <= 0) {
        p->running = 0;
        p->last_p = (double)p->target;
        p->last_v = 0.0;
        p->last_a = 0.0;
        if (pos) {
            *pos = p->target;
        }
        if (vel) {
            *vel = 0.0;
        }
        if (acc) {
            *acc = 0.0;
        }
        return 0;
    }
    p->t += p->dt;
    if (p->t >= p->Ttot - 1e-15) {
        p->t = p->Ttot;
        p->running = 0;
        p->last_p = (double)p->target;
        p->last_v = 0.0;
        p->last_a = 0.0;
        if (pos) {
            *pos = p->target;
        }
        if (vel) {
            *vel = 0.0;
        }
        if (acc) {
            *acc = 0.0;
        }
        return 0;
    }
    i = 0;
    while (i + 1 < p->nseg && p->t >= p->t0[i + 1] - 1e-15) {
        i += 1;
    }
    s = &p->seg[i];
    tau = p->t - p->t0[i];
    if (tau < 0.0) {
        tau = 0.0;
    }
    if (tau > s->T) {
        tau = s->T;
    }
    p_d = s->p0 + s->v0 * tau + 0.5 * s->a0 * tau * tau + (1.0 / 6.0) * s->j * tau * tau * tau;
    v_d = s->v0 + s->a0 * tau + 0.5 * s->j * tau * tau;
    a_d = s->a0 + s->j * tau;
    dir = traj_sign((double)p->target - s->p0);
    if (p->monotonic) {
        if (dir > 0 && p_d > (double)p->target) {
            p_d = (double)p->target;
        } else if (dir < 0 && p_d < (double)p->target) {
            p_d = (double)p->target;
        }
    }
    ip = (int32_t)llround(p_d);
    if (p->monotonic) {
        if (dir > 0 && ip > p->target) {
            ip = p->target;
        } else if (dir < 0 && ip < p->target) {
            ip = p->target;
        }
    }
    p->last_p = p_d;
    p->last_v = v_d;
    p->last_a = a_d;
    if (pos) {
        *pos = ip;
    }
    if (vel) {
        *vel = v_d;
    }
    if (acc) {
        *acc = a_d;
    }
    return 1;
}
