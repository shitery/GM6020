#include "main.h"              /* CubeMX 生成，提供 HAL 库和 hcan1/htim6 */
#include "GM6020.h"            /* 本模块配置：ID、模式、目标、PID 参数 */

extern CAN_HandleTypeDef hcan1;   /* CAN1 句柄，实体在 main.c */
extern TIM_HandleTypeDef htim6;   /* TIM6 句柄，实体在 main.c */

/* ---------- 保护上限，不用改 ---------- */
#define VOLT_MAX 30000            /* 电压给定上限 ±30000 */
#define INTEG_MAX 60000           /* 积分累积上限，防饱和 */

/* ---------- 两台电机在 0x1FF 帧里的字节位置（ID1→字节0，ID2→字节2） ---------- */
#define BYTE_POS_A ((MOTOR_A_ID - 1) * 2)
#define BYTE_POS_B ((MOTOR_B_ID - 1) * 2)
#define CTRL_ID 0x1FF             /* ID1~4 共用的控制帧 */
#define FB_ID_A (0x204 + MOTOR_A_ID)   /* A 反馈帧：ID1→0x205 */
#define FB_ID_B (0x204 + MOTOR_B_ID)   /* B 反馈帧：ID2→0x206 */

/* ---------- 每台电机的独立状态：反馈、积分、目标角各一份 ---------- */
typedef struct {
    volatile uint16_t angle_now;   /* 当前机械角 0~8191，接收中断更新 */
    volatile int16_t  speed_now;   /* 当前转速 rpm，接收中断更新 */
    float integral;                /* 该电机的误差累计（积分项），各自独立 */
    uint16_t target_angle;         /* 该电机的位置目标，短按同时累加 */
} Motor_t;

static Motor_t motA = {0, 0, 0.0f, INIT_ANGLE};   /* A 电机状态 */
static Motor_t motB = {0, 0, 0.0f, INIT_ANGLE};   /* B 电机状态 */

/* ---------- 运行时模式：按键会改，所以是变量 ---------- */
static uint8_t g_work_mode = INIT_WORK_MODE;     /* 1=位置模式  2=速度模式 */

/* ---------- 按键状态机内部变量 ---------- */
static uint8_t  key_last_raw  = 1;   /* 上次读到的原始电平，1=松开 0=按下 */
static uint8_t  key_stable    = 1;   /* 消抖后的稳定电平 */
static uint16_t key_debounce  = 0;   /* 消抖计数器，单位 ms */
static uint8_t  key_pressed   = 0;   /* 当前是否处于按下状态 */
static uint16_t key_hold_ms   = 0;   /* 本次按下的持续时间，单位 ms */
static uint8_t  key_long_done = 0;   /* 长按是否已触发过 */

/* ---------- 诊断探针 ---------- */
volatile uint32_t g_tick_cnt = 0;         /* 每 1ms +1 */
volatile uint8_t  g_tx_result = 0xFF;     /* 最近一次发送返回值，0=成功 */
volatile uint32_t g_rx_cnt_A = 0;         /* 收到 A 反馈帧数 */
volatile uint32_t g_rx_cnt_B = 0;         /* 收到 B 反馈帧数 */

/* ------------------------------------------------------------
 * 函数 1：算某台电机的角度误差（解决 0/8191 跨越问题）
 * ------------------------------------------------------------ */
static int16_t get_angle_error(Motor_t *m)
{
    int16_t e = (int16_t)m->target_angle - (int16_t)m->angle_now;  /* 目标 - 当前 */
    if (e >  4095) e -= 8192;   /* 超过半圈：走正向近路 */
    if (e < -4096) e += 8192;   /* 低于负半圈：走反向近路 */
    return e;                   /* 误差压到 -4096 ~ +4095 */
}

/* ------------------------------------------------------------
 * 函数 2：按键扫描 —— 每 1ms 调用一次，同时操作两台电机
 *   短按松开：两台目标角各 += ANGLE_STEP
 *   长按按住：两台都切速度模式连续转
 *   长按松开：各把松手那一刻的角度设为自己的新目标 → 各锁各位
 * ------------------------------------------------------------ */
static void key_scan(void)
{
    uint8_t level = HAL_GPIO_ReadPin(KEY_GPIO_PORT, KEY_GPIO_PIN);  /* 读 PA0：0=按下 */

    /* --- ① 消抖：电平连续稳定 DEBOUNCE_MS 毫秒才算数 --- */
    if (level != key_last_raw) {          /* 电平刚刚变化 */
        key_last_raw = level;             /* 记下新电平 */
        key_debounce = 0;                 /* 消抖计时清零 */
        return;                           /* 本次不处理 */
    }
    if (key_debounce < DEBOUNCE_MS) {     /* 还没稳定够时间 */
        key_debounce++;                   /* 继续数毫秒 */
        return;                           /* 本次不处理 */
    }

    /* --- ② 电平已稳定，按按下/松开分别处理 --- */
    if (level == 0) {                     /* 稳定为低电平 = 按住 */
        if (key_pressed == 0) {           /* 刚刚按下 */
            key_pressed = 1;              /* 标记为按下中 */
            key_hold_ms = 0;              /* 按住时间清零 */
            key_long_done = 0;            /* 允许这次按触发长按 */
        } else {                          /* 一直按着 */
            key_hold_ms++;                /* 按住时间 +1ms */
            if ((key_hold_ms >= LONG_PRESS_MS) && (key_long_done == 0)) {
                key_long_done = 1;        /* 只触发一次，避免每拍重复切 */
                g_work_mode = 2;          /* 两台一起切速度模式 → 连续转 */
                motA.integral = 0.0f;     /* 切模式清积分，防瞬间猛冲 */
                motB.integral = 0.0f;
            }
        }
    } else {                              /* 稳定为高电平 = 松开 */
        if (key_pressed == 1) {           /* 刚刚松开 */
            key_pressed = 0;              /* 标记为已松开 */
            if (key_long_done == 1) {     /* 长按后的松开 */
                motA.target_angle = motA.angle_now;  /* A 锁在自己松手角度 */
                motB.target_angle = motB.angle_now;  /* B 锁在自己松手角度 */
            } else {                      /* 短按 */
                motA.target_angle += ANGLE_STEP;     /* 两台目标同时加 */
                motB.target_angle += ANGLE_STEP;
                if (motA.target_angle >= 8192) motA.target_angle -= 8192;  /* 取模 */
                if (motB.target_angle >= 8192) motB.target_angle -= 8192;
            }
            g_work_mode = 1;              /* 两台一起回位置模式 */
            motA.integral = 0.0f;         /* 清积分防冲击 */
            motB.integral = 0.0f;
        }
    }
}

/* ------------------------------------------------------------
 * 函数 3：对单台电机算 PID 电压（内部函数）
 * ------------------------------------------------------------ */
static int16_t calc_voltage(Motor_t *m)
{
    int16_t e;
    float kp, ki;

    if (g_work_mode == 1) {              /* 位置模式：误差是角度差 */
        e  = get_angle_error(m);         /* 用这台自己的目标角和当前角 */
        kp = KP_POS;
        ki = KI_POS;
    } else {                             /* 速度模式：误差是转速差 */
        e  = (int16_t)TARGET_RPM - m->speed_now;  /* 用这台自己的转速 */
        kp = KP_SPD;
        ki = KI_SPD;
    }

    m->integral += e;                    /* 各自的积分累加 */
    if (m->integral >  INTEG_MAX) m->integral =  INTEG_MAX;   /* 封顶防饱和 */
    if (m->integral < -INTEG_MAX) m->integral = -INTEG_MAX;   /* 封底防饱和 */

    float v = kp * e + ki * m->integral; /* PID 输出 = 电压给定值 */
    if (v >  VOLT_MAX) v =  VOLT_MAX;    /* 限幅 */
    if (v < -VOLT_MAX) v = -VOLT_MAX;

    return (int16_t)v;                   /* 返回整数电压 */
}

/* ------------------------------------------------------------
 * 函数 4：每 1ms 一次 —— 扫按键 → 两台各算 PID → 塞进同一帧发出
 * ------------------------------------------------------------ */
void GM6020_tick(void)
{
    g_tick_cnt++;                        /* 诊断：进一次中断 +1 */
    key_scan();                          /* 先读按键，模式/目标可能在这一拍被改 */

    int16_t voltA = calc_voltage(&motA); /* 算 A 电机电压 */
    int16_t voltB = calc_voltage(&motB); /* 算 B 电机电压 */

    uint8_t data[8] = {0};               /* 8 字节数据域，全部清零 */

    /* 把两台的电压各自放进属于自己的两个字节 */
    data[BYTE_POS_A]     = (voltA >> 8) & 0xFF;   /* A 高 8 位 → 字节0 */
    data[BYTE_POS_A + 1] =  voltA       & 0xFF;   /* A 低 8 位 → 字节1 */
    data[BYTE_POS_B]     = (voltB >> 8) & 0xFF;   /* B 高 8 位 → 字节2 */
    data[BYTE_POS_B + 1] =  voltB       & 0xFF;   /* B 低 8 位 → 字节3 */

    CAN_TxHeaderTypeDef tx = {0};        /* 发送报文头，清零 */
    uint32_t mailbox;                    /* 邮箱号，HAL 自动填 */

    tx.StdId = CTRL_ID;                  /* 控制帧 0x1FF，一帧带两台 */
    tx.IDE   = CAN_ID_STD;               /* 标准帧 */
    tx.RTR   = CAN_RTR_DATA;             /* 数据帧 */
    tx.DLC   = 8;                        /* 固定发 8 字节 */

    g_tx_result = HAL_CAN_AddTxMessage(&hcan1, &tx, data, &mailbox);  /* 发到总线 */
}

/* ------------------------------------------------------------
 * 函数 5：CAN 收到数据时自动调用 —— 按反馈 ID 分别更新两台电机
 * ------------------------------------------------------------ */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx;              /* 接收报文头，含 StdId */
    uint8_t data[8];                     /* 接收缓冲区 */

    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx, data);  /* 取一帧 */

    if (rx.StdId == FB_ID_A) {           /* A 电机的反馈帧（ID1→0x205） */
        g_rx_cnt_A++;                    /* 诊断 +1 */
        motA.angle_now = ((uint16_t)data[0] << 8) | data[1];   /* 字节0-1：机械角 */
        motA.speed_now = (int16_t)(((uint16_t)data[2] << 8) | data[3]); /* 字节2-3：转速 */
    } else if (rx.StdId == FB_ID_B) {    /* B 电机的反馈帧（ID2→0x206） */
        g_rx_cnt_B++;                    /* 诊断 +1 */
        motB.angle_now = ((uint16_t)data[0] << 8) | data[1];
        motB.speed_now = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    }
}

/* ------------------------------------------------------------
 * 函数 6：初始化 —— main() 里调用一次
 * ------------------------------------------------------------ */
void GM6020_init(void)
{
    /* --- ① 配置按键引脚 PA0 为输入 --- */
    __HAL_RCC_GPIOA_CLK_ENABLE();        /* 使能 GPIOA 时钟 */
    GPIO_InitTypeDef key_gpio = {0};     /* GPIO 配置结构体，清零 */
    key_gpio.Pin  = KEY_GPIO_PIN;        /* PA0 */
    key_gpio.Mode = GPIO_MODE_INPUT;     /* 输入模式 */
    key_gpio.Pull = GPIO_NOPULL;         /* 板上已有 10K 上拉 */
    HAL_GPIO_Init(KEY_GPIO_PORT, &key_gpio);

    /* --- ② 配置 CAN 过滤器：掩码全 0 = 收所有报文 --- */
    CAN_FilterTypeDef filter = {0};      /* 过滤器清零 */

    filter.FilterBank = 0;               /* 第 0 组过滤器 */
    filter.FilterMode = CAN_FILTERMODE_IDMASK;      /* 掩码模式 */
    filter.FilterScale = CAN_FILTERSCALE_32BIT;     /* 32 位 */
    filter.FilterIdHigh = 0;             /* ID 全 0 */
    filter.FilterIdLow = 0;
    filter.FilterMaskIdHigh = 0;         /* 掩码全 0 = 收所有报文 */
    filter.FilterMaskIdLow = 0;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;     /* 进 FIFO0 */
    filter.FilterActivation = ENABLE;    /* 使能 */

    HAL_CAN_ConfigFilter(&hcan1, &filter);          /* 写过滤器 */
    HAL_CAN_Start(&hcan1);                          /* 启动 CAN1 */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING); /* 开接收中断 */
    HAL_TIM_Base_Start_IT(&htim6);                  /* 启动 TIM6 1ms 中断 */
}

/* ------------------------------------------------------------
 * 函数 7：TIM6 1ms 中断回调
 * ------------------------------------------------------------ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {        /* 确认是 TIM6 */
        GM6020_tick();                   /* 每拍扫按键 + 算两台控制量 */
    }
}
