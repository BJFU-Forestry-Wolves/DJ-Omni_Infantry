/**
 * @file app_Debug.c
 * @brief 这个文件用来调试
 * @details 
 * @author Yuyuan
 * @version V1.0
 * @date 2026-01-02
 * @attention 要在CubeMX里面把优先级换成空闲
 */

#include "main.h"
#include "app_Debug.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "util_debug.h"
#include "sys_const.h"
#include "module_gimbal.h"
#include "app_ins.h"
#include "app_autoaim.h"
#include "app_remote.h"
#include "periph_DMmotor.h"
#include "periph_motor.h"
#include "protocol_common.h"
#include "module_chassis.h"   /* Chassis_StatusData：Chassis_Wz(CH4) 与四轮指令 */
#include "module_dm4310.h"




/*
 * ================= 在线调参用的「可变副本」 =================
 *
 * 机制：某一路 PID 只要在 Debug_Task 里调用了 PID_ChangePID(&xxxPIDParam)，
 *       之后 PID_CalcPID 用的就是【这里的全局量】，而不是 sys_const.c 的 Const_* 表。
 *       VOFA 发命令（见 util_debug.c 的 vofa_set_sram_data）改的就是这几个变量。
 *
 * ★ 致命陷阱（2026-12-01 已修）：
 *   这些初值以前和 sys_const.c 的实际值对不上（YAKd 0.12 vs 0.35、YSKp 12.0 vs 2.5），
 *   一旦有人把对应那一路的 PID_ChangePID 打开，就会【静默】把 PID 增益改成错值。
 *   现在两层保险：
 *     (a) 下面初值已手工对齐 sys_const.c；
 *     (b) Debug_InitPidTunables() 在启动时再从 Const_* 表强制同步一次。
 *   => 刚上电时 PID_ChangePID 是 no-op，只有 VOFA 真的发过命令后才会偏离。
 *
 * 命名：P=Pitch  Y=Yaw   A=角度环(Angle)  S=速度环(Speed)
 *       Kp/Kd/Ki/sum 四个量。括号里是对应的 sys_const.c 表项下标。
 */
float PAKp   = 1.1f;    /* Pitch 角度环 kp        Const_GimbalPitchAngParam[0][0] */
float PAKd   = -0.2f;   /* Pitch 角度环 kd        [0][2] */
float PAKi   = 0.1f;    /* Pitch 角度环 ki        [0][1] */
float PAKsum = 0.0f;    /* Pitch 角度环 sum_max   [0][3] */

float PSKp   = 0.03f;   /* Pitch 速度环 kp        Const_GimbalPitchSpdParam[0][0] */
float PSKd   = 0.0f;    /* Pitch 速度环 kd        [0][2] */
float PSKi   = 0.0f;    /* Pitch 速度环 ki        [0][1] */
float PSKsum = 0.0f;    /* Pitch 速度环 sum_max   [0][3] */

float YAKp   = 0.55f;   /* Yaw 角度环 kp          Const_GimbalYawAngParam[0][0] */
float YAKd   = 0.35f;   /* Yaw 角度环 kd          [0][2] */
float YAKi   = 0.01f;   /* Yaw 角度环 ki          [0][1] */
float YAKsum = 150.0f;  /* Yaw 角度环 sum_max     [0][3] 2026-12-01 整定：小权限积分处理摩擦死区，配合 SK=8 的阻尼，静止 sigma 0.056 */

float YSKp   = 8.0f;    /* Yaw 速度环 kp          Const_GimbalYawSpdParam[0][0] */
float YSKd   = 0.0f;    /* Yaw 速度环 kd          [0][2] */
float YSKi   = 0.02f;   /* Yaw 速度环 ki          [0][1] */
float YSKsum = 150.0f;  /* Yaw 速度环 sum_max     [0][3] 2026-12-01 新增：积分把陀螺速率压到 0，消除"跟不上"的缓慢漂移 */

/**
 * @brief  把上面 16 个可调量从 sys_const.c 的 Const_* 表同步一次。
 * @note   在 Init_InitAll() 里、Debug_Init() 之后调用。
 *         目的：让「启用 PID_ChangePID」这一动作在刚上电时是 no-op，
 *         避免在线调参把控制器改成一套没人验证过的增益。
 */
void Debug_InitPidTunables(void)
{
    PAKp = Const_GimbalPitchAngParam[0][0];
    PAKi = Const_GimbalPitchAngParam[0][1];
    PAKd = Const_GimbalPitchAngParam[0][2];
    PAKsum = Const_GimbalPitchAngParam[0][3];

    PSKp = Const_GimbalPitchSpdParam[0][0];
    PSKi = Const_GimbalPitchSpdParam[0][1];
    PSKd = Const_GimbalPitchSpdParam[0][2];
    PSKsum = Const_GimbalPitchSpdParam[0][3];

    YAKp = Const_GimbalYawAngParam[0][0];
    YAKi = Const_GimbalYawAngParam[0][1];
    YAKd = Const_GimbalYawAngParam[0][2];
    YAKsum = Const_GimbalYawAngParam[0][3];

    YSKp = Const_GimbalYawSpdParam[0][0];
    YSKi = Const_GimbalYawSpdParam[0][1];
    YSKd = Const_GimbalYawSpdParam[0][2];
    YSKsum = Const_GimbalYawSpdParam[0][3];
}

int Target = 100  ;



/**
  * @brief 这是一个Debug任务
  * @param argument: [输入/出] 
  * @return NULL
  * @retval NULL
  */
void Debug_Task(void const *argument)
{

    for(;;)
    {
        GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();
        GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

        INS_INSTypeDef *ins = INS_GetINSPtr();

		
        //PID_GimbalYawVision_SetAllParam(YAKp, YAKi, YAKd);
        /* 在线调参：四路 PID 全部接入 VOFA。Debug_InitPidTunables() 已把可调量
         * 同步成 Const_* 的现值，所以「没发过命令」时这里是 no-op，不改变控制行为。 */
        PID_ChangePID(&gimbalpitch->angPIDParam);
        PID_ChangePID(&gimbalpitch->spdPIDParam);
        PID_ChangePID(&gimbalyaw->angPIDParam);
        PID_ChangePID(&gimbalyaw->spdPIDParam);
        /* 2026-12-01：USART6 改为 VOFA 调试通道（裁判系统已停用）。
         * 周期 5 ms -> 200 Hz；12 通道 x 4 B + 4 B 帧尾 = 52 B，
         * 115200 8N1 下 52 B 需 4.51 ms < 5 ms，占线率约 90%，安全。
         * vofa_justfloat_send 内部用 g_dma_tx_busy 保护，来不及发会整帧丢弃，不会撕帧。
         * 原来按 g_uart6_print_flag(TIM3) 限到 50 Hz，现在不再依赖它。 */
        {
            Protocol_DataTypeDef *buscomm = Protocol_GetBusDataPtr();

            /* 2026-12-02 第三轮通道重排：改为 Pitch 专用 12 通道（★控制律依旧一行未改）
             *
             * 为什么先改遥测而不是先调参：
             *   之前的 12 通道里【没有任何 pitch 相关量】，晃动的频率/幅值/相位全都看不见，
             *   盲目加 kp/kd 只会踩到 MIT 打包的硬上限（kp<=500, kd<=5.0，超了会静默发错帧）。
             *
             * 安全准则（详见 Pitch调参总结.md §0）：
             *   pos_set 必须永远落在 [-0.68, +0.04] rad（用户标定的机械安全范围），
             *   三处钳位（SetPitchRef / GimbalPitch_Control / Init）任何一处都不能删。
             *
             * 看点：
             *   CH0/CH1  pos 与 pos_set 的偏差 = 静差或下垂（H4）
             *   CH3 × CH2 tor 与 vel 的相位：力矩不反向于速度 = 阻尼不足（H1）
             *   CH0 的主频锁在底盘自转频率(0.7 Hz) => 自转强迫(H2)；锁在 2 Hz 及谐波 => 轮系振动(H3)
             *   CH6/CH7/CH8 三个机体轴角速度用于确认「哪根轴才是真正的 pitch 轴」
             *
             * 帧长 12*4+4 = 52 B，200 Hz 刷新 / 线上 221 fps，与上一版相同。
             */
            float send_data[VOFA_JUSTFLOAT_CHANNEL_NUM] =
            {
                motor[Motor1].para.pos,                    /* CH0  ★pitch实测角(rad)              */
                motor[Motor1].ctrl.pos_set,                /* CH1  ★pitch目标角(rad) 安全范围内    */
                motor[Motor1].para.vel,                    /* CH2  ★pitch角速度(rad/s)            */
                motor[Motor1].para.tor,                    /* CH3  ★pitch力矩(N*m) ★判阻尼        */
                ins->Pitch,                                /* CH4  惯性pitch(deg)                 */
                ins->Roll,                                 /* CH5  惯性roll(deg) 确认pitch是哪根轴 */
                ins->Gyro[X_INS],                          /* CH6  机体系角速度X(rad/s)           */
                ins->Gyro[Y_INS],                          /* CH7  机体系角速度Y(rad/s)           */
                ins->Gyro[Z_INS],                          /* CH8  机体系角速度Z(rad/s) 自转参考  */
                Chassis_StatusData.Chassis_Wz,             /* CH9  ★模式判据(deg/s) 小陀螺=±120   */
                gimbalpitch->pitch_ref,                    /* CH10 软件累加目标(rad) 查累加器     */
                (float)GimbalPitch_SafetyFlags             /* CH11 ★安全标志 bit0夹住 bit1斜率 bit2IMU bit3实际越界 */
            };


            //		usart_printf("%d,%d,%d,%d,%d\r\n",param1,param2,param3,param4,param5);
            vofa_justfloat_send(send_data, VOFA_JUSTFLOAT_CHANNEL_NUM);
            g_uart6_print_flag = 0;
        }
        osDelay(5);
    }



}






/**
  * @brief  这个函数用于改变电机的PID
  * @param pparam: [输入/出] 
  * @return NULL
  * @retval NULL
  */
void PID_ChangePID(PID_PIDParamTypeDef *pparam)
{
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

  
    if (pparam == NULL)
    {
        return;
    }

   
    if (pparam == &gimbalpitch->spdPIDParam)
    {
        pparam->kp      = PSKp;
        pparam->kd      = PSKd;
        pparam->ki      = PSKi;
        pparam->sum_max = PSKsum;   /* 积分上限也能在线调 */
    }
  
    else if (pparam == &gimbalpitch->angPIDParam)
    {
        pparam->kp      = PAKp;
        pparam->kd      = PAKd;
        pparam->ki      = PAKi;
        pparam->sum_max = PAKsum;
    }
    else if (pparam == &gimbalyaw->spdPIDParam)
    {
        pparam->kp      = YSKp;
        pparam->kd      = YSKd;
        pparam->ki      = YSKi;
        pparam->sum_max = YSKsum;
    }
    else if (pparam == &gimbalyaw->angPIDParam)
    {
        pparam->kp      = YAKp;
        pparam->kd      = YAKd;
        pparam->ki      = YAKi;
        pparam->sum_max = YAKsum;
    }



}










/**
 * @brief  这个函数用于改变视觉发送的数据的增量式PID
 * @param new_kp: [输入/出] 
 *			 new_ki: [输入/出] 
 *			 new_kd: [输入/出] 
 * @return NULL
 * @retval NULL 
 */
//void PID_GimbalYawVision_SetAllParam(float new_kp, float new_ki, float new_kd)
//{
//    PID_GimbalYawVisionTypeDef *yaw_pid = GimbalYaw_GetGimbalYaw();
//    if(yaw_pid != NULL)
//    {
//        yaw_pid->kp = new_kp;
//        yaw_pid->ki = new_ki;
//        yaw_pid->kd = new_kd;
//    }
//}
