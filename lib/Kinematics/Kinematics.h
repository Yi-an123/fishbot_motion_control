#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include "Arduino.h"

typedef struct 
{
    float per_pulse_distance; // 每个脉冲的前进距离
    int16_t motor_speed; // 单位用mm/s
    int64_t last_encoder_ticks; // 上一次电机的编码器读数
}motor_param_t;

typedef struct{
    float x;
    float y;
    float angle; // 角度用弧度表示 
    float linear_speed; // 线速度
    float angular_speed; // 角速度
}odom_t;

/*
1、运动学正逆解（两个轮子的实时速度 -> 
当前实时的角速度和线速度 / 当前目标的角速度和线速度 -> 两个轮子的目标转速）
*/
class Kinematics
{
private:
    motor_param_t motor_param[2];
    int16_t delta_ticks[2] = {0, 0}; // 两个电机在两次读取之间的 tick 差值（即转速的原始表示）。差值越大 = 转得越快
    uint64_t last_update_time = 0; // 用于存储上一次电机更新的时间，计算速度的时候使用
    float wheel_distance = 0.0; // 两个轮子之间的距离
    odom_t odom; //用于存储里程计信息
public:
    Kinematics(/* args */) = default;
    ~Kinematics() = default;
    
    odom_t& get_odom(); // 获取里程计
    void update_odom(uint16_t dt); // 更新里程计
    void TransAngleInPI(float angle, float& out_angle); // 将角度转换到 -PI 到 PI 之间

    // 设置轮子的间距
    void set_wheel_distance(float distance); 
    // 设置电机的参数 ，包括编号和每个脉冲对应的轮子前近距离
    void set_motor_param(uint8_t id,float per_pulse_distance);
    // 运动学正解，将左右轮的速度转换成线速度和角速度
    void kinematics_forward(float left_speed,float right_speed,
        float* out_linear_speed,float* out_angular_speed);
    // 运动学逆解，将线速度和角速度转换成左右轮的速度
    void kinematics_inverse(float linear_speed,float angular_speed,
        float* out_left_speed,float* out_right_speed);
    // 更新电机速度和编码器数据
    void update_motor_speed(uint64_t current_time,int32_t left_tick,int32_t right_tick);
    // 获取电机速度，返回值是速度
    int16_t get_motor_speed(uint8_t id); 
};


#endif //__KINEMATICS_H__