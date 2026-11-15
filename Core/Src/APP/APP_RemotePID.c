#include "APP_RemotePID.h"

#include <stdio.h>      /* sscanf */
#include <strings.h>    /* strncasecmp */

#include "APP_Control.h"
#include "APP_Motor_Control.h"
#include "ESP01S.h"
#include "Vofa.h"

/* 遥控量的合法范围 */
#define CMD_MIN   (-100)
#define CMD_MAX   ( 100)

/* 满打时的物理量：turn=100 → ±8 rad/s 轮速差；move=100 → 平衡点前压 3° */
#define TURN_DIFF_MAX   8.0f
#define MOVE_PITCH_MAX  3.0f

void APP_RemotePID_Init(void)
{
  Vofa_Init();
  ESP01S_Init();
}

/*
 * 解析运动指令：move <turnSpeed> <moveSpeed>
 *   turnSpeed  转向 [-100, +100]，正数右转
 *   moveSpeed  移动 [-100, +100]，正数前进
 *
 * 参数个数不足或越界都直接丢掉整条指令、保持上一次的值。越界不截断 ——
 * 截断会让车悄悄跑到边界值，操作者会误以为是没收到指令。
 */
static void handle_move(const char *line)
{
  int turnSpeed = 0;
  int moveSpeed = 0;

  /* ★ 用 line + 4 跳过 "move"，不要把它写进格式串。
     sscanf 的格式串区分大小写，而上面的 strncasecmp 不区分 ——
     两者不一致会让 "MOVE 10 10" 被判成格式错误。 */
  if (sscanf(line + 4, "%d %d", &turnSpeed, &moveSpeed) != 2)
  {
    return;
  }

  if (turnSpeed < CMD_MIN || turnSpeed > CMD_MAX ||
      moveSpeed < CMD_MIN || moveSpeed > CMD_MAX)
  {
    return;
  }

  /* 转弯：开环差速，不经过陀螺闭环（理由见 APP_Control.h） */
  APP_Control_SetTurnDiff((float)turnSpeed * 0.01f * TURN_DIFF_MAX);

  /* 前进：直接压平衡点，不加速度环 */
  APP_Control_SetMovePitch((float)moveSpeed * 0.01f * MOVE_PITCH_MAX);
}

void APP_RemotePID_Proc(void)
{
  char line[80];
  float kp, ki, kd;
  char command;

  while (Vofa_GetLine(line, sizeof(line)) > 0U)
  {
    /* ---- 运动指令：move <turn> <move> ---- */
    if (strncasecmp(line, "move ", 5) == 0)
    {
      handle_move(line);
      continue;                 /* 不是调参指令，别往下走 */
    }

    /* ---- 调参指令：A/G/L/R kp=.. ki=.. kd=.. ---- */
    command = line[0];
    if ((command != 'A' && command != 'G' && command != 'L' && command != 'R') ||
        !Vofa_GetFloat(line, "kp", &kp) ||
        !Vofa_GetFloat(line, "ki", &ki) ||
        !Vofa_GetFloat(line, "kd", &kd))
    {
      continue;
    }

    if (kp < 0.0f || kp > 1000.0f || ki < 0.0f || ki > 1000.0f ||
        kd < 0.0f || kd > 1000.0f)
    {
      continue;
    }

    if (command == 'A')      APP_Control_SetAnglePID(kp, ki, kd);
    else if (command == 'G') APP_Control_SetRatePID(kp, ki, kd);
    else if (command == 'L') APP_PID_SetLeft(kp, ki, kd);
    else                     APP_PID_SetRight(kp, ki, kd);
  }
}
