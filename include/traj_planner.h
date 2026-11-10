#ifndef TRAJ_PLANNER_H
#define TRAJ_PLANNER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CSP 位置规划器：规划一次、周期内 O(1) 闭式采样。
   单位一律是编码器计数：位置 counts，速度 counts/s，加速度 counts/s²，
   加加速度 counts/s³。dt 为总线周期（秒）。
   从当前指令状态 (p0, v0, a0) 规划到 (target, 0, 0)，终末位置取整到目标计数。
   运动中再次 plan() 即中途重规划，必须从当前指令位置/速度/加速度接着走，不能跳变。

   偏好：AUTO 先试 S 曲线（含达不到 cruising 的短 S），失败再梯形，距离更短则三角。
   SCURVE 只允许 S 曲线（含短 S）；失败不移动，保持原指令位置。
   TRAP 视为无限加加速度，直接梯形，巡航插不进去则三角。 */
#define TRAJ_PREF_AUTO 0
#define TRAJ_PREF_SCURVE 1
#define TRAJ_PREF_TRAP 2

#define TRAJ_SHAPE_IDLE 0
#define TRAJ_SHAPE_SCURVE 1
#define TRAJ_SHAPE_TRAP 2
#define TRAJ_SHAPE_TRI 3
#define TRAJ_SHAPE_HOLD 4
#define TRAJ_SHAPE_FAILED 5

#define TRAJ_MAX_SEG 24

/* 一段恒定加加速度。采样公式：
   p(t)=p0+v0*t+0.5*a0*t²+(1/6)*j*t³，v(t)=v0+a0*t+0.5*j*t²，a(t)=a0+j*t。 */
typedef struct {
    double T;
    double j;
    double p0;
    double v0;
    double a0;
} traj_segment_t;

typedef struct {
    int nseg;
    int running;
    int shape;
    int monotonic;
    int32_t target;
    int32_t hold_pos;
    double dt;
    double t;
    double Ttot;
    double last_p;
    double last_v;
    double last_a;
    double t0[TRAJ_MAX_SEG];
    traj_segment_t seg[TRAJ_MAX_SEG];
    char reason[80];
} traj_planner_t;

void traj_planner_init(traj_planner_t *p);

/* 规划一次。成功（含「保持」）返回 1；仅当运动被拒绝（仅 S 曲线失败，
   或限制使运动不可能）时返回 0，此时指令位置保持在 plan 前的位置。 */
int traj_planner_plan(traj_planner_t *p,
                      double p0, double v0, double a0,
                      int32_t target,
                      double vmax, double amax, double jmax,
                      double dt, int pref);

/* 取消当前轮廓，指令停在 hold_pos，速度和加速度清零。 */
void traj_planner_cancel(traj_planner_t *p, int32_t hold_pos);

/* 推进一个周期，写出取整后的指令位置。按段起点做闭式采样，周期内是 O(1)。
   *vel、*acc 可为 NULL。轮廓仍在运行返回 1；结束后把位置钉在 target 并返回 0。 */
int traj_planner_sample(traj_planner_t *p, int32_t *pos, double *vel, double *acc);

#ifdef __cplusplus
}
#endif

#endif
