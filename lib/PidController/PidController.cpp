#include "PidController.h"
#include "Arduino.h"

// 构造函数，传入三个PID参数
PidController::PidController(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

float PidController::update(float current) // 提供当前值，返回下次输出值，也就是PID的结果
{
    error_ = target_ - current; // 计算error
    error_sum_ += error_; // 计算error_sum_，同时限制积分上下限
    if(error_sum_ > intergral_up_) error_sum_ = intergral_up_;
    if(error_sum_ < -1*intergral_up_) error_sum_ = -1*intergral_up_;

    derror_ = prev_eeror_ - error_; // 计算误差变化率
    prev_eeror_ = error_; // 做个更新，方便下次计算使用

    float output = kp_ * error_ + ki_ * error_sum_ + kd_ * derror_;

    if(output>out_max_) output = out_max_;
    if(output<out_min_) output = out_min_;

    return output;
}

void PidController::update_target(float target) // 更新目标值
{
    target_ = target;
}

void PidController::update_pid(float kp, float ki, float kd) // 更新PID参数
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PidController::reset() // 重置PID
{
    error_sum_ = 0;
    prev_eeror_ = 0;
    error_ = 0;
    derror_ = 0;
    kp_ = 0;
    ki_ = 0;
    kd_ = 0;
    intergral_up_ = 2500;
    out_min_ = 0;
    out_max_ = 0;
}
void PidController::out_limit(float min,float max) // 输出限幅
{
    out_min_ = min;
    out_max_ = max;
}