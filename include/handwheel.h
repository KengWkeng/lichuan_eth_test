#ifndef HANDWHEEL_H
#define HANDWHEEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CSP 虚拟手轮连续跟随器：每周期按当前 demand 重规划一步，O(1)，
   采样路径不得 malloc。单位与规划器一致：位置 counts，速度 counts/s，
   加速度 counts/s²。dt 为总线周期（秒）。

   这不是一次性 plan-to-target。demand 可以跑在指令前面（限速时允许滞后），
   停轮或放慢后再按同样的 vmax/amax 追上。梯形加减速：用
   v_allow = sign(e)*sqrt(2*amax*|e|) 再钳到 ±vmax，作为在 demand 处
   停稳所允许的最大速度，再用 amax*dt 限制 vel 趋近该值。

   停止并保持：忽略后续 demand 更新，只用 amax 把 vel 减到 0，
   停稳后 demand := cmd，放弃剩余滞后。 */
typedef struct {
    double cmd;       /* 下发 0x607A 的内部指令位置（未取整） */
    double vel;       /* 当前指令速度 */
    int64_t demand;   /* 手轮目标，可超前于 cmd */
    int stopping;     /* 1：正在执行停止并保持，忽略 demand 更新 */
} handwheel_t;

void handwheel_init(handwheel_t *h);

/* 使能上升沿或取消跟随时调用：demand 与 cmd 同步到 pos，vel=0，清除停止标志，不跳变。 */
void handwheel_sync(handwheel_t *h, double pos);

/* 更新手轮目标。停止并保持期间忽略，避免减速过程中又被增量拉走。 */
void handwheel_set_demand(handwheel_t *h, int64_t demand);

/* 边沿：开始停止并保持。已在停止过程中则保持该状态。 */
void handwheel_request_stop(handwheel_t *h);

/* 推进一个周期。vmax 或 amax <= 0，或 dt <= 0 时保持不动（位置和速度都不变，
   非正限制时把 vel 清零以免下一拍限制恢复时带着旧速度冲出）。
   *pos 写出钳位后的 int32 指令，保证不会越过 demand（允许 1 count 误差）。
   仍在跟随或正在减速返回 1；已停在 demand（或停止并保持完成）返回 0。 */
int handwheel_step(handwheel_t *h, double vmax, double amax, double dt, int32_t *pos);

/* 将内部 cmd 取整为 0x607A，不让整数指令越过 demand，并钳到 int32 范围。 */
int32_t handwheel_command(const handwheel_t *h);

#ifdef __cplusplus
}
#endif

#endif
