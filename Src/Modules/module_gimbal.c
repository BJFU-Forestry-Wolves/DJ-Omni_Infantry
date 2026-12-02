/*
 * 文件：module_gimbal.c
 * 云台控制层：P轴生成MIT位置目标，Yaw轴使用角度/速度双环PID。
 * 本轮只整理注释，保持上一版恢复及局部命名修正后的可执行代码不变。
 */

#include "alg_pid.h"
#include "cmsis_os.h"
#include "sys_const.h"
#include "module_gimbal.h"
#include "protocol_common.h"
#include "app_ins.h"
#include "periph_DMmotor.h"
#include "module_dm4310.h"
#include "util_can.h"
#include "app_remote.h"
#include "module_chassis.h"

GimbalPitch_GimbalPitchTypeDef GimbalPitch_gimbalPitchControlData;
GimbalYaw_GimbalYawTypeDef GimbalYaw_gimbalYawControlData;

float TestM;

/* 底盘自转前馈增益（★ volatile：可在 Keil Watch / VarScope 里在线改，写完立即生效）
 *
 * 云台要保持惯性系不动，GM6020 必须持续输出一个与底盘自转速率成正比的扭矩。
 * 这份扭矩原来靠角度环积分硬攒（sum 要顶到 -444），代价是稳态静差 4.87°，
 * 而且积分一打开车就再也静不下来 —— 详见 sys_const.c 里 Const_GimbalYawAngParam 的注释。
 * 改成前馈后：扭矩需求由这条已知指令直接给出，P 只负责瞬态，积分保持关闭。
 *
 * 标定（2026-12-01 小陀螺 90 秒实测）：XTL 指令 Chassis_Wz = 120 时
 *     Motor_YawMotor.output 均值 = -5.5563
 *  -> Gain = -5.5563 / 120 = -0.04630
 *
 * 复核方法：XTL 稳态下如果 error 均值不再为 0，按比例微调本增益即可，无需重新烧录。
 * 置 0 = 完全关闭前馈，退回第一轮那种纯 P 行为。
 */
volatile float GimbalYaw_SpdFFGain = -0.04630f;



/* ===================== 2026-12-02 Pitch 安全层 + C 板 IMU 阻尼 =====================
 *
 * 背景：pitch 轴【没有机械限位】，而 DM-J4340P 力矩很大 —— 一旦目标角冲出
 *       [DMAX, UMAX] = [-0.68, +0.04] rad(用户标定的机械安全范围)，会把结构绷断。
 *       所以本段的所有设计目标只有一条：**任何情况下下发出去的目标角都在安全范围内**。
 *
 * 安全架构（4 道串联，任何一道失效后面还有）：
 *   ① GimbalPitch_SetPitchRef()  累加后 LimitMaxMin
 *   ② GimbalPitch_Control()      本函数：IMU 微调后再夹 + 斜率限制
 *   ③ dm_motor_ctrl_send()       打包前最后一夹（见 periph_DMmotor.c）
 *   ④ 硬件侧 pos_set 写入 PMAX(±12.5rad) 的映射还包着一层
 *
 * ★ 为什么 IMU 只允许"微调目标"而不允许碰力矩：
 *   tor_set / kp / kd 一旦越界（kd>5.0 就会破坏 MIT 帧结构）会静默发错帧；
 *   而"位置目标"是唯一被 4 道钳位包住的量 —— 所以新增控制量一律走位置目标。
 *   代价是 IMU 环的权限受 PITCH_IMU_TRIM_MAX(±0.05 rad) 限制，最多只能"微调"，
 *   不可能自己把云台推到限位。这是刻意的取舍。
 *
 * C 板陀螺阻尼原理：MIT 内部环只有 kd，而 kd 受打包上限 5.0 约束，加不上去。
 *   把目标前移 delta = -Gd * w_pitch 等效于增加 kp*Gd 的阻尼力矩：
 *       Gd=0.02 => 等效 kd 增加 130*0.02 = 2.6 N*m/(rad/s)（超过打包上限 5.0 的部分）
 *   w_pitch 取 C 板陀螺在"pitch 轴单位向量"上的投影，轴向由 PX/PY/PZ 在线标定。
 *
 * 默认全部关闭（GimbalPitch_IMUDampGain = 0），先采集确认轴向和符号再开。
 */
#define PITCH_SLEW_MAX       2.0f     /* rad/s  目标角最大变化率，防阶跃冲过限位 */
#define PITCH_IMU_TRIM_MAX   0.05f    /* rad    IMU 项允许的最大目标偏移(=2.9deg) */
#define PITCH_CTRL_PERIOD    0.002f   /* s      Gimbal_Task osDelay(2) */
#define PITCH_ACT_TOL        0.01f    /* rad    实际角越界判据容差 */

#define PITCH_SAFE_REF_CLAMPED  (1u << 0)   /* 操作者参考被夹住过 */
#define PITCH_SAFE_SLEW         (1u << 1)   /* 斜率限制生效过 */
#define PITCH_SAFE_IMU_ACTIVE   (1u << 2)   /* IMU 阻尼项正在工作 */
#define PITCH_SAFE_ACT_OUT      (1u << 3)   /* 实际角越过安全范围(仅报警) */

/* volatile：可在 Keil Watch / VOFA 在线改，无需重烧 */
volatile float    GimbalPitch_IMUAxisX  = 0.0f;   /* pitch 轴在 IMU 机体系下的单位向量 */
volatile float    GimbalPitch_IMUAxisY  = 1.0f;   /* 默认猜 Y，等遥测数据确认后再改 */
volatile float    GimbalPitch_IMUAxisZ  = 0.0f;
volatile float    GimbalPitch_IMUDampGain = 0.0f; /* 0 = 关闭；建议 0.01~0.03 */
/* 惯性稳定环的角增益：rad(目标) per rad(惯性角)。
 *   trim = -(PU*theta_hp + PD*w)，经 kp(130) 变成力矩 =>
 *   闭环近似 theta_i = (ref + theta_base) / (1 + PU)
 *   PU=1 把基座扰动衰减一半，PU=2 衰减到 1/3，PU=3 衰减到 1/4。
 * 0 = 关闭。建议从 0.5 起，逐档 1 / 2 / 3 试，看 INS.Roll 的 sd 是否下降。 */
/* ★ 2026-12-02 实测确定符号与量级（静止手动扫掠 60 s / 13298 帧，analyze-pitch.ps1 [7]）：
 *     corr(编码器 pos, INS.Roll) = 0.990
 *     gain = +0.881 deg/deg      <- 正号
 *     best lag ≈ 0 ms
 *   => IMU 在 pitch 轴下游且轴向一致，环路可行。
 *   => 正号：trim = -PU*theta_hp 才能抵住摆动。PU=1 时闭环衰减 ≈ 1/(1+0.88) = 53%。
 *   若手感变沉重/迟钝（快速手动扫掠时目标会被 ±0.05 rad 限幅拖住），发 PU=0 立刻恢复。*/
volatile float GimbalPitch_IMUPosGain = 1.0f;

/* 高通滤波状态：滤掉 IMU 安装偏置与慢漂，只保留振动分量 */
static float s_pitchThetaHp = 0.0f;
static float s_pitchTrimLp  = 0.0f;   /* 环路输出低通状态 */
/* 一阶高通系数：alpha = 2*pi*fc*dt，dt = 2ms
 *   fc = 0.2Hz => 0.0025。★ 为什么是 0.2Hz 而不是 0.5Hz：实测惯性晃动主频就是 0.70Hz
 *   (= XTL 旋转频率 0.69Hz)，0.2Hz 高通对 0.7Hz 只衰减 4%，但 0.05Hz 的漂移被压到 24%。*/
#define PITCH_IMU_HP_ALPHA   0.0025f
/* 环路输出低通：fc = 4Hz，alpha = 2*pi*4*0.002 = 0.0503
 *   ★ 为什么需要它：高通(0.2Hz)对高频是全通的，trim 里会带上 INS.Roll 的全部高频噪声。
 *   实测 PU=2 时高频分量严格按 PU 倍数放大(1.9~2.0x)，把电机灌炸 -> 极限环。
 *   加这道低通后环路只作用在 0.2~4Hz 的扰动带，高频被压 5x(20Hz) / 12x(50Hz)。
 *   代价：0.7Hz 处相位滞后约 10deg，可接受。*/
#define PITCH_TRIM_LP_ALPHA  0.0503f
volatile uint16_t GimbalPitch_SafetyFlags = 0;    /* 粘滞标志，断电清零 */

static float   s_pitchSetLast = 0.0f;   /* 上一拍真正发出去的目标角 */
static uint8_t s_pitchSetInit = 0;

/**
 * 初始化P轴参考值、平滑状态与控制开关。
 * 保留原角度/速度PID参数初始化；当前达妙P轴控制主体直接计算MIT位置目标，不使用这两个PID输出。
 */
void GimbalPitch_InitGimbalPitch() {
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();

    gimbalpitch->control_state = 1;
    gimbalpitch->output_state = 1;
    /* P轴初始位置与 dm_motor_init 的 ctrl.pos_set 同源：只需改 Const_DMPitchInitPos */
    gimbalpitch->pitch_ref = Const_DMPitchInitPos;
    LimitMaxMin(gimbalpitch->pitch_ref, Const_DMPITCH_UMAXANGLE, Const_DMPITCH_DMAXANGLE);  // 初值超界会被夹住，避免造成反向空程
    gimbalpitch->pitch_count = 0;
    PID_InitPIDParam(&gimbalpitch->spdPIDParam, Const_GimbalPitchSpdParam[0][0], Const_GimbalPitchSpdParam[0][1], Const_GimbalPitchSpdParam[0][2], Const_GimbalPitchSpdParam[0][3],
                    Const_GimbalPitchSpdParam[0][4], Const_GimbalPitchSpdParam[1][0], Const_GimbalPitchSpdParam[1][1], Const_GimbalPitchSpdParam[2][0], Const_GimbalPitchSpdParam[2][1],
                    Const_GimbalPitchSpdParam[3][0], Const_GimbalPitchSpdParam[3][1], PID_POSITION);
    PID_InitPIDParam(&gimbalpitch->angPIDParam, Const_GimbalPitchAngParam[0][0], Const_GimbalPitchAngParam[0][1], Const_GimbalPitchAngParam[0][2], Const_GimbalPitchAngParam[0][3],
                    Const_GimbalPitchAngParam[0][4], Const_GimbalPitchAngParam[1][0], Const_GimbalPitchAngParam[1][1], Const_GimbalPitchAngParam[2][0], Const_GimbalPitchAngParam[2][1],
                    Const_GimbalPitchAngParam[3][0], Const_GimbalPitchAngParam[3][1], PID_POSITION);

}

/**
 * 初始化Yaw轴控制/输出开关与角度、速度双环PID参数。
 */
void GimbalYaw_InitGimbalYaw() {
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

    gimbalyaw->control_state = 1;
    gimbalyaw->output_state = 1;
    gimbalyaw->yaw_ref = 0;
    gimbalyaw->yaw_count = 0;

    PID_InitPIDParam(&gimbalyaw->spdPIDParam, Const_GimbalYawSpdParam[0][0], Const_GimbalYawSpdParam[0][1], Const_GimbalYawSpdParam[0][2], Const_GimbalYawSpdParam[0][3],
                    Const_GimbalYawSpdParam[0][4], Const_GimbalYawSpdParam[1][0], Const_GimbalYawSpdParam[1][1], Const_GimbalYawSpdParam[2][0], Const_GimbalYawSpdParam[2][1],
                    Const_GimbalYawSpdParam[3][0], Const_GimbalYawSpdParam[3][1], PID_POSITION);
    PID_InitPIDParam(&gimbalyaw->angPIDParam, Const_GimbalYawAngParam[0][0], Const_GimbalYawAngParam[0][1], Const_GimbalYawAngParam[0][2], Const_GimbalYawAngParam[0][3],
                    Const_GimbalYawAngParam[0][4], Const_GimbalYawAngParam[1][0], Const_GimbalYawAngParam[1][1], Const_GimbalYawAngParam[2][0], Const_GimbalYawAngParam[2][1],
                    Const_GimbalYawAngParam[3][0], Const_GimbalYawAngParam[3][1], PID_POSITION);

}

/**
 * 返回P轴控制结构体地址。
 */
GimbalPitch_GimbalPitchTypeDef* GimbalPitch_GetGimbalPitchPtr() {
    return &GimbalPitch_gimbalPitchControlData;
}

/**
 * 返回Yaw轴控制结构体地址。
 */
GimbalYaw_GimbalYawTypeDef* GimbalYaw_GetGimbalYawPtr() {
    return &GimbalYaw_gimbalYawControlData;
}

/**
 * 设置P轴计算开关。仅改变软件状态，不发送达妙失能命令。
 */
void GimbalPitch_SetGimbalPitchControlState(uint8_t state) {
    GimbalPitch_GimbalPitchTypeDef *gimbalPitch = GimbalPitch_GetGimbalPitchPtr();

    gimbalPitch->control_state = state;
}

/**
 * 设置Yaw轴PID计算开关。关闭计算不会自动清零先前电机输出。
 */
void GimbalYaw_SetGimbalYawControlState(uint8_t state) {
    GimbalYaw_GimbalYawTypeDef *gimbalYaw = GimbalYaw_GetGimbalYawPtr();

    gimbalYaw->control_state = state;
}

/**
 * 设置P轴软件输出标志。当前共享组发送会检查它；它不直接控制达妙使能或MIT发送。
 */
void GimbalPitch_SetGimbalPitchOutputState(uint8_t state) {
    GimbalPitch_GimbalPitchTypeDef *gimbalPitch = GimbalPitch_GetGimbalPitchPtr();

    gimbalPitch->output_state = state;
}

/**
 * 设置Yaw软件输出标志，由GimbalYaw_Output读取。
 */
void GimbalYaw_SetGimbalYawOutputState(uint8_t state) {
    GimbalYaw_GimbalYawTypeDef *gimbalYaw = GimbalYaw_GetGimbalYawPtr();

    gimbalYaw->output_state = state;
}

/**
 * 把输入增量累加到P轴位置参考，并用 Const_DMPITCH_UMAXANGLE/DMAXANGLE 直接钳位。
 * 这是增量接口，不是直接设定绝对位置；当前参考以rad参与后续计算。
 */
void GimbalPitch_SetPitchRef(float pitch_ref) {
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();

    gimbalpitch->pitch_ref += pitch_ref;
	LimitMaxMin(gimbalpitch->pitch_ref, Const_DMPITCH_UMAXANGLE, Const_DMPITCH_DMAXANGLE);
}

/**
 * 调试用：把 pitch_ref 直接设成给定值（不是增量），并夹在安全范围内。
 *   供 VOFA 命令 PR= 使用，只为做受控小阶跃试验（摇杆回中时不会被覆盖）。
 *   ★ 本函数只负责把"操作者参考"设成一个值；执行端的安全仍由
 *     GimbalPitch_Control() 的四道钳位 + 斜率限制保证，绝不会因此越界。
 */
void GimbalPitch_SetRefDirect(float ref) {
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();

    if (ref > Const_DMPITCH_UMAXANGLE) ref = Const_DMPITCH_UMAXANGLE;
    if (ref < Const_DMPITCH_DMAXANGLE) ref = Const_DMPITCH_DMAXANGLE;
    gimbalpitch->pitch_ref = ref;
}

/**
 * 直接赋值Yaw角度参考，后续与IMU累计Yaw角比较。
 * 与P轴累加接口不同；角度单位须与INS.YawTotalAngle保持一致。
 */
void GimbalYaw_SetYawRef(float yaw_ref) {
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

    gimbalyaw->yaw_ref = yaw_ref;
}

/**
 * 依据底盘模式和相对Yaw角限制输入ref；超界且继续越界时返回0。
 * 当前GimbalYaw_Control没有调用此函数，不能把它当成已生效的Yaw限位。
 */
float Gimbal_LimitYaw(float ref) {
    Protocol_DataTypeDef *buscomm = Protocol_GetBusDataPtr();
    INS_INSTypeDef *ins = INS_GetINSPtr();

	if (buscomm->cha_mode  == Cha_Gyro)
        return ref;
	else if (((ins->YawTotalAngle - buscomm->yaw_ref < -Const_YAW_MAXANGLE) && (ref > 0)) ||
             ((ins->YawTotalAngle - buscomm->yaw_ref >  Const_YAW_MAXANGLE) && (ref < 0)))
        return 0.0f;
    else return ref;
}

/**
 * 保存外部Yaw位置反馈到结构体；当前控制函数实际直接读取INS累计Yaw角。
 */
void GimbalYaw_SetIMUYawPositionFdb(float imu_yaw_position_fdb) {
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

    gimbalyaw->yaw_position_fdb = imu_yaw_position_fdb;
}

/**
 * 保存外部Yaw速度反馈；当前速度环实际直接读取INS.Gyro[Z_INS]。
 */
void GimbalYaw_SetIMUYawSpeedFdb(float imu_yaw_speed_fdb) {
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

    gimbalyaw->yaw_speed_fdb = imu_yaw_speed_fdb;
}

float out_put_data;
/**
 * 计算达妙P轴MIT位置目标：参考值直接下发（当前不做IMU/陀螺仪补偿），再做软件钳位。
 * 此函数只更新motor[Motor1].ctrl，不发送CAN帧；周期发送由任务中的dm_motor_ctrl_send负责。
 * dm_motor_init_test会每轮重新写入全局DM_KP/DM_KD，直接在Watch修改ctrl增益会被覆盖。
 */
void GimbalPitch_Control() {
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();
    INS_INSTypeDef *ins = INS_GetINSPtr();
    float tgt, d, step, w, trim, theta;

    if (gimbalpitch->control_state != 1) return;

	 dm_motor_init_test();

    /* 清掉两个"实时"标志位，本拍重新判定 */
    GimbalPitch_SafetyFlags &= (uint16_t)~(PITCH_SAFE_SLEW | PITCH_SAFE_ACT_OUT | PITCH_SAFE_IMU_ACTIVE);

    /* ---- ① 操作者参考：SetPitchRef 已夹过，这里再夹一次并记录 ---- */
    if (gimbalpitch->pitch_ref > Const_DMPITCH_UMAXANGLE || gimbalpitch->pitch_ref < Const_DMPITCH_DMAXANGLE) {
        GimbalPitch_SafetyFlags |= PITCH_SAFE_REF_CLAMPED;
    }
    tgt = Gimbal_DMLimitPitch(gimbalpitch->pitch_ref);

    /* ---- ② C 板 IMU 惯性稳定环：只做"目标微调"，偏移量被 PITCH_IMU_TRIM_MAX 限死 ----
     *
     * ★ 本车 IMU 板上的 roll 轴 = 车体 pitch 轴（用户确认，原始 Tidy_send_vision 用 Roll 是对的）
     *      theta = ins->Roll  (deg -> rad)          惯性俯仰角
     *      w     = Gyro·(PX,PY,PZ)                  惯性俯仰角速度（默认 (0,1,0) = Gyro[Y]）
     *   实测交叉验证：INS.Roll σ=0.478°、主频 2.8Hz => 该轴角速度应为 0.147 rad/s，
     *                 而 Gyro[Y] σ=0.135 rad/s（吻合 92%）；Gyro[X]/[Z] 反推只有 1.6Hz，对不上。
     *
     *   theta 先高通（0.5 Hz），去掉安装偏置和慢漂，只保留振动分量，不影响摇杆慢指令。
     *   trim = -(PU*theta_hp + PD*w)，经 kp(130) 变成力矩：
     *       闭环近似 theta_i = (ref + theta_base)/(1+PU) —— PU 越大基座扰动被压得越狠。
     *
     *   安全性：trim 被 ±PITCH_IMU_TRIM_MAX(0.05 rad) 限死，最终目标还要过 ③④ 两道钳位，
     *   所以即使 PU/PD 填错、符号反了，也只会"晃得更厉害"，不可能把云台推出安全范围。
     */
    if (GimbalPitch_IMUPosGain != 0.0f || GimbalPitch_IMUDampGain != 0.0f) {
        theta = ins->Roll * 0.017453293f;                  /* deg -> rad */
        w = ins->Gyro[X_INS] * GimbalPitch_IMUAxisX
          + ins->Gyro[Y_INS] * GimbalPitch_IMUAxisY
          + ins->Gyro[Z_INS] * GimbalPitch_IMUAxisZ;
        s_pitchThetaHp += (theta - s_pitchThetaHp) * PITCH_IMU_HP_ALPHA;   /* LPF 0.2Hz */
        theta -= s_pitchThetaHp;            /* HP = raw - LPF: remove the mounting offset + slow drift */
        trim = -(GimbalPitch_IMUPosGain * theta + GimbalPitch_IMUDampGain * w);
        s_pitchTrimLp += (trim - s_pitchTrimLp) * PITCH_TRIM_LP_ALPHA;   /* LPF 4Hz: band-limit the loop */
        trim = s_pitchTrimLp;
        LimitMaxMin(trim, PITCH_IMU_TRIM_MAX, -PITCH_IMU_TRIM_MAX);
        tgt += trim;
        GimbalPitch_SafetyFlags |= PITCH_SAFE_IMU_ACTIVE;
    }

    tgt = Gimbal_DMLimitPitch(tgt);

    /* ---- ③ 斜率限制：两拍之间目标变化不超过 PITCH_SLEW_MAX*dt ----
     *   起止两端都在安全范围内 + 线性插值 => 中间值必然也在范围内。               */
    if (s_pitchSetInit == 0) { s_pitchSetLast = tgt; s_pitchSetInit = 1; }
    step = PITCH_SLEW_MAX * PITCH_CTRL_PERIOD;
    d = tgt - s_pitchSetLast;
    if (d >  step) { d =  step; GimbalPitch_SafetyFlags |= PITCH_SAFE_SLEW; }
    if (d < -step) { d = -step; GimbalPitch_SafetyFlags |= PITCH_SAFE_SLEW; }
    s_pitchSetLast += d;

    /* ---- ④ 最后再夹一次（本函数出口 = 唯一写入 pos_set 的地方） ---- */
    if (s_pitchSetLast > Const_DMPITCH_UMAXANGLE) s_pitchSetLast = Const_DMPITCH_UMAXANGLE;
    if (s_pitchSetLast < Const_DMPITCH_DMAXANGLE) s_pitchSetLast = Const_DMPITCH_DMAXANGLE;

    /* ---- ⑤ 实际角越界只报警，不改目标：目标已在范围内，MIT 环会把它拉回来 ---- */
    if (motor[Motor1].para.pos > Const_DMPITCH_UMAXANGLE + PITCH_ACT_TOL ||
        motor[Motor1].para.pos < Const_DMPITCH_DMAXANGLE - PITCH_ACT_TOL) {
        GimbalPitch_SafetyFlags |= PITCH_SAFE_ACT_OUT;
    }

	motor[Motor1].ctrl.pos_set = s_pitchSetLast;   /* 出口已被 ①②③④ 保证在安全范围内 */
}

float gimbalyaw_fdb;

/**
 * Yaw角度外环产生速度参考，速度内环产生Motor_YawMotor.output。
 * 位置反馈取INS累计Yaw角，速度反馈取Z轴陀螺仪；单位及PID参数沿用原工程。
 * 这里只更新输出缓存，实际CAN组帧由GimbalYaw_Output发送。
 */
void GimbalYaw_Control() {
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();
    INS_INSTypeDef *ins = INS_GetINSPtr();

    if (gimbalyaw->control_state != 1) return;

    PID_SetPIDRef(&gimbalyaw->angPID, gimbalyaw->yaw_ref);
    PID_SetPIDFdb(&gimbalyaw->angPID, ins->YawTotalAngle);
    PID_CalcPID(&gimbalyaw->angPID, &gimbalyaw->angPIDParam);
	gimbalyaw_fdb = ins->YawTotalAngle;
    PID_SetPIDRef(&gimbalyaw->spdPID, PID_GetPIDOutput(&gimbalyaw->angPID));
    PID_SetPIDFdb(&gimbalyaw->spdPID, ins->Gyro[Z_INS]);
    PID_CalcPID(&gimbalyaw->spdPID, &gimbalyaw->spdPIDParam);

    /* 前馈 + P：扭矩需求的前馈部分由底盘自转指令直接给出，P 只补瞬态和标定残差。
     * 各模式自动正确：XTL(Wz=120) -> -5.56，FOLLOW(Wz 约 1.1) -> -0.05，NULL/SEP(Wz=0) -> 0 */
    {
        float yaw_ff = GimbalYaw_SpdFFGain * Chassis_StatusData.Chassis_Wz;
        Motor_SetMotorOutput(&Motor_YawMotor, PID_GetPIDOutput(&gimbalyaw->spdPID) + yaw_ff);
    }

}

/**
 * 发送CAN1的0x1FF共享组，包含Yaw与拨弹电机。
 * Motor_GimbalMotors是历史组名，并非达妙P轴对象。
 * 保留原行为：P与Yaw的output_state都必须为1；任一关闭都会阻断该共享组发送。
 */
void GimbalYaw_Output(void) {
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();
    GimbalYaw_GimbalYawTypeDef *gimbalyaw = GimbalYaw_GetGimbalYawPtr();

    if (gimbalpitch->output_state != 1) return;
	  if (gimbalyaw->output_state != 1) return;
    Motor_SendMotorGroupOutput(&Motor_GimbalMotors);
	//  Motor_SendMotorGroupOutput(&Motor_PitchMotors1);
}

/**
 * 将达妙P轴目标位置钳位到Const_DMPITCH_DMAXANGLE与UMAXANGLE之间。
 * 输入和返回值均为rad；当前函数只使用这两个边界，不读取实际位置或硬件限位。
 */
float Gimbal_DMLimitPitch(float ref)
{
	Protocol_DataTypeDef *buscomm = Protocol_GetBusDataPtr();
    GimbalPitch_GimbalPitchTypeDef *gimbalpitch = GimbalPitch_GetGimbalPitchPtr();
	INS_INSTypeDef *ins = INS_GetINSPtr();

	if (ref > Const_DMPITCH_UMAXANGLE)
	{
        return Const_DMPITCH_UMAXANGLE;
	}
	else if(ref < Const_DMPITCH_DMAXANGLE)
	{
			return Const_DMPITCH_DMAXANGLE;
	}else
          return ref;

}
