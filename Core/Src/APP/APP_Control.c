#include "APP_Control.h"
#include "APP_PID.h"
#include "task.h"
#include "APP_MPU6050.h"
#include "qmath.h"
#include "APP_Encoder.h"
#include "APP_Motor_Control.h"

static PID_Typedef pid_velocity; //速度环的PID控制器
static PID_Typedef pid_theta; //Θ环的PID控制器
static PID_Typedef pid_theta_dot; //Θ'环的PID控制器

static APP_ControlTelemetry control_telemetry;
static float omega_ref = 0.0f; //平衡车轮胎转速,单位：rad/s
static uint64_t last_time = 0; //上一次执行时间,单位：微秒

static const float lp = 0.094f; //平衡车轮胎中心到MPU6050中心的距离,单位：m
static const float g = 9.8f; //重力加速度,单位：m/s^2
static const float rw = 0.024f; //平衡车轮胎半径,单位：m

static uint8_t ctrl_prev_en = 0;    

static float target_turn_diff = 0.0f;  //转弯：左右轮速差,单位：rad/s
static float target_move_pitch = 0.0f; //前进：平衡点前倾量,单位：度

void APP_Control_SetTurnDiff(float diff){
    target_turn_diff = diff;
}

void APP_Control_SetMovePitch(float deg){
    target_move_pitch = deg;
}

//
// @简介：初始化平衡车控制系统
// 
void APP_Control_Init(void){
    PID_Init(&pid_velocity, 10.0f, 0.0f, 0.0f);


    PID_Init(&pid_theta, 9.0f, 0.0f, 0.0f);
    PID_LimitConfig(&pid_theta, 12.57f, -12.57f); // Θ环的PID控制器输出范围为[-12.57, 12.57]

    PID_Init(&pid_theta_dot, 32.0f, 0.0f, 0.0f);
    PID_LimitConfig(&pid_theta_dot, 60.00f, -60.00f); // Θ'环的PID控制器输出范围为[-60, 60]
    last_time = micros();
}   

void APP_Control_SetAnglePID(float kp, float ki, float kd){
    pid_theta.kp = kp;
    pid_theta.ki = ki;
    pid_theta.kd = kd;
    PID_Reset(&pid_theta);
}

void APP_Control_SetRatePID(float kp, float ki, float kd){
    pid_theta_dot.kp = kp;
    pid_theta_dot.ki = ki;
    pid_theta_dot.kd = kd;
    PID_Reset(&pid_theta_dot);
}

void APP_Control_GetTelemetry(APP_ControlTelemetry *telemetry){
    if (telemetry != 0) {
        *telemetry = control_telemetry;
    }
}

//
// @简介：平衡车控制系统进程函数，用于运算，需要在while中调用
//
void APP_Control_Proc(void){
    PERIODIC(5);  //控制程序5ms执行一次

    // #0.传感器快照：与电机是否使能无关，永远更新。
    //    必须放在使能判断之前，否则熄火时 telemetry 一直保持上次的值，
    //    VOFA 上是一条死线，看起来就像"不使能就不回传数据"。
    float theta = APP_MPU6050_GetPitch() * 0.0174533f; //单位：弧度
    float theta_dot = (APP_MPU6050_GetGy() - APP_MPU6050_GetGyBias()) * 0.0174533f; //单位：弧度/秒

    control_telemetry.pitch_deg = theta * 57.29578f;
    control_telemetry.gyro_dps  = theta_dot * 57.29578f;

    uint8_t en = APP_Motor_IsEnabled();

    if (!en) {                       // 关机：清零，绝不累积 
        omega_ref = 0.0f;
        last_time = micros();
        PID_Reset(&pid_theta);
        PID_Reset(&pid_theta_dot);
        APP_Motor_SetOmega_L(0.0f);
        APP_Motor_SetOmega_R(0.0f);
        // 熄火时这几个量物理上就是 0，别让上位机看到上回跑车留下的残值
        control_telemetry.theta_dot_ref     = 0.0f;
        control_telemetry.theta_dot_dot_ref = 0.0f;
        control_telemetry.omega_ref         = 0.0f;
        ctrl_prev_en = 0;
        return;
    }
    if (!ctrl_prev_en) {             // 使能上升沿：再复位一次，这一拍只复位不输出
        omega_ref = 0.0f;
        last_time = micros();
        PID_Reset(&pid_theta);
        PID_Reset(&pid_theta_dot);
        control_telemetry.theta_dot_ref     = 0.0f;
        control_telemetry.theta_dot_dot_ref = 0.0f;
        control_telemetry.omega_ref         = 0.0f;
        ctrl_prev_en = 1;
        return;
    }

    uint64_t now = micros();
    float deltaT = (now - last_time) * 1e-6f; //单位：秒

    // #1.平衡点 = 机械零点(-3.8°) + 前进指令的前倾量，单位：弧度
    PID_ChangeSp(&pid_theta, (-3.8f + target_move_pitch) * 0.0174533f);

    // #2.倒下检测
    float temp = theta * 57.29578f; //转换为角度
    if (qcos(temp) < 0.5f ) {                // qcos(60°)=0.5，即 |θ| > 60°
    omega_ref = 0.0f;
    APP_Motor_Cmd(0);                               // 直接断电，别挣扎
    control_telemetry.theta_dot_ref     = 0.0f;
    control_telemetry.theta_dot_dot_ref = 0.0f;
    control_telemetry.omega_ref         = 0.0f;
    return;
    }

    // #3.计算外环PID输出
    float theta_dot_ref = PID_Compute(&pid_theta, theta);

    // #4.改变内环的设定值SP
    PID_ChangeSp(&pid_theta_dot, theta_dot_ref);

    // #5.计算内环PID输出
    float theta_dot_dot_ref = PID_Compute(&pid_theta_dot, theta_dot);

    // #6.倒立摆的逆解算
    float x_dot_dot_ref = (g * qsin(theta) - theta_dot_dot_ref * lp) / qcos(theta); //单位：m/s^2


    // #7.计算轮胎转速
    omega_ref += 1.0f / rw * x_dot_dot_ref * deltaT; //单位：rad/s
    

    // #9.设置电机转速（直立基准 ± 转向差速）
    //    差速是开环量：指令 0 时 target_turn_diff 就是 0，车不会自己转
    APP_Motor_SetOmega_L(omega_ref + target_turn_diff);
    APP_Motor_SetOmega_R(omega_ref - target_turn_diff);

    control_telemetry.theta_dot_ref = theta_dot_ref;
    control_telemetry.theta_dot_dot_ref = theta_dot_dot_ref;
    control_telemetry.omega_ref = omega_ref;

    last_time = now;
}


