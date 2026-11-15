#ifndef APP_CONTROL_H
#define APP_CONTROL_H

typedef struct {
    float pitch_deg;
    float gyro_dps;
    float theta_dot_ref;
    float theta_dot_dot_ref;
    float omega_ref;
} APP_ControlTelemetry;

void APP_Control_Init(void);
void APP_Control_Proc(void);
void APP_Control_SetAnglePID(float kp, float ki, float kd);
void APP_Control_SetRatePID(float kp, float ki, float kd);
void APP_Control_GetTelemetry(APP_ControlTelemetry *telemetry);

/* 转弯：直接给出左右轮速差，单位 rad/s。正数 → 左轮 +diff、右轮 −diff。
 * 这是开环量，不闭在陀螺 gz 上。闭环的稳态条件是"测到的 gz = 0"而不是
 * "车真的不转"，陀螺零点稍有误差，环就会持续输出差速去纠正一个并不存在的
 * 转动，把车真拧转，Kp 越大越明显。指令 0 在这里就是 0。 */
void APP_Control_SetTurnDiff(float diff);

/* 前进：把平衡点往前压多少度。正数 → 车头前倾 → 车往前走。
 * 只改外环设定值，不碰直立环的 Kp，也不参与任何闭环。
 * 注意这是"加速度指令"不是"速度指令"：给一个固定值车会一直加速，
 * 松杆（回到 0）才会停。要真正的定速前进，得加速度环。 */
void APP_Control_SetMovePitch(float deg);

#endif /* APP_CONTROL_H */
