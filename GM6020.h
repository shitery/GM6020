#ifndef GM6020_H
#define GM6020_H

/* ============================================================
 * GM6020 双电机按键控制配置区 —— 以后只改这里
 *   两个电机一起动：短按同时 +角度，长按同时连续转，松手各锁各位
 *   两电机共用一帧 0x1FF 发送，所以 ID 必须都在 1~4 范围内
 * ============================================================ */

/* ① 两个电机的 ID：必须一个 001、一个 010，不能相同（相同会 ID 冲突不转）
 *    A 电机拨码：ID1 = 001（SW1=ON，SW2/3=OFF）
 *    B 电机拨码：ID2 = 010（SW2=ON，SW1/3=OFF）
 *    两台的 ID 都要在 1~4 之间，第 4 位终端电阻按总线需要设置 */
#define MOTOR_A_ID 1
#define MOTOR_B_ID 2

/* ② 上电默认模式：1=位置模式（停在角度），2=速度模式（一直转） */
#define INIT_WORK_MODE 1

/* ③ 上电初始目标角度（count，一圈 8192）：2048=90°  4096=180°
 *    两台电机上电都朝这个角度转 */
#define INIT_ANGLE 2048

/* ④ 短按一次加多少角度：2048=90°，1024=45°（两台同时加） */
#define ANGLE_STEP 2048

/* ⑤ 长按判定时间（ms）：按住超过这个时长算长按，两台一起连续转 */
#define LONG_PRESS_MS 1000

/* ⑥ 按键消抖时间（ms） */
#define DEBOUNCE_MS 20

/* ⑦ 长按连续旋转的目标转速（rpm），正=正转 负=反转，GM6020 最高约 300 */
#define TARGET_RPM 200

/* ⑧ PID 参数：两台电机共用同一套（负载相近时够用，差异大再分别调） */
#define KP_POS 16.0f      /* 位置环比例 */
#define KI_POS 0.05f      /* 位置环积分 */
#define KP_SPD 30.0f      /* 速度环比例 */
#define KI_SPD 0.5f       /* 速度环积分 */

/* ⑨ 按键引脚：C 板板载 KEY = PA0，按下为低电平（板上已有 10K 上拉） */
#define KEY_GPIO_PORT GPIOA
#define KEY_GPIO_PIN  GPIO_PIN_0

/* ============ 函数声明（不用改）============ */
void GM6020_init(void);
void GM6020_tick(void);

#endif /* GM6020_H */
