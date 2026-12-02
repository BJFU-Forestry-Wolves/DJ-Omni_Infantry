/*
 *  Project      : Polaris Robot 
 *  
 *  FilePath     : sys_const.c
 *  Description  : This file include all required constants
 *  LastEditors  : Polaris
 *  Date         : 2023-01-23 03:20:29
 *  LastEditTime : 2023-05-07 10:55:49
 */


#include "sys_const.h"

float Const_SERVO_INIT_OFFSET = 0.053f;


const float Const_Shooter22mpers        = 300.0f;


const float Const_ShooterLockedCurrent              = 9000.0f;//堵转电流
const float Const_ShooterLockedSpeed                = 10.0f;
const float Const_ShooterLockedTime                 = 20.0f;
const float Const_ShooterRelockedTime               = 80.0f;
const float Const_ShooterLockedReverseSpeed         = 0.0f;

const float Const_FeederSlowSpeed                   = -70.0f;
const float Const_FeederFastSpeed                   = -70.0f;
const float Const_FeederVeryFastSpeed               = -70.0f;
const float Const_FeederWaitSpeed                   = 10.0f;

const float Const_HeatCtrlFastLimit                 = 75;
const float Const_HeatCtrlSlowLimit                 = 40;
const float Const_HeatCtrlWaitLimit                 = 10;
const float Const_HeatCtrlSingleCount               = 10;
const float Const_HeatCtrlStopLimit                 = 10;

const float Const_ShooterSlowSpeed                  = 0.0f;
const float Const_ShooterFastSpeed                  = 0.0f;

const float MOUSE_PITCH_ANGLE_TO_FACT             = 0.0025f;
float MOUSE_YAW_ANGLE_TO_FACT               	  = 0.02f;      //0.0025
const float MOUSE_CHASSIS_TO_FACT                 = 0.00022;       
const float MOUSE_CHASSIS_ACCELERATE              = 0.02f;
float MOUSE_CHASSIS_MAX_SPEED               	  = 12;
const float MOUSE_LEG_LEN_DLEN                    = 0.00018;

const float Const_WHEELLEG_REMOTE_YAW_GAIN              = 0.00035;  //0.0003
const float Const_WHEELLEG_REMOTE_X_GAIN                = 0.000022;
const float Const_WHEELLEG_REMOTE_LEN_GAIN              = 0.00000028;

const float REMOTE_PITCH_ANGLE_TO_REF                   = 0.0005f;
const float REMOTE_DMPITCH_ANGLE                         = 0.0004f; //0.000018f

const float REMOTE_CHASSIS_VX_GAIN                  = 0.7f;               //0.75
const float REMOTE_CHASSIS_VY_GAIN									= -0.7f;
const float REMOTE_CHASSIS_SEP_WZ_GAIN							= -0.25f;
const float REMOTE_CHASSIS_FOLLOW_WZ_GAIN						= 4.5f;    //跟随响应速度    原定4.3
const float REMOTE_CHASSIS_FOLLOW_WZ_MAX						= 120.0f;
const float REMOTE_CHASSIS_XTL_WZ_GAIN							= 1.5f;      //小陀螺速度
const float CHASSIS_YAW_ANGLE_OFFSET							= 170.62f;    //269.62
const float CHASSIS_XTL_WZ										= 100.0f;     //180 跟随速度

float Const_PITCH_UMAXANGLE                       = 10.0f;   //10.4
float Const_PITCH_UMAXANGLE_GRYO                  = 10.0f;    //40.4
float Const_PITCH_DMAXANGLE                       = -10.0f;
float Const_YAW_MAXANGLE                          = 40.0f; 


/******************************************DMmotor***********************************************/
float KP_MIN                                                =0.0f  ;
float KP_MAX                                                =500.0f;
float KD_MIN                                                =0.0f  ;
float KD_MAX                                                =5.0f   ;
float Const_DMPITCH_UMAXANGLE                       = 0.04f;
float Const_DMPITCH_DMAXANGLE                       = -0.68f;
float Const_DMPitchInitPos                          = -0.4f;  // 达妙P轴上电初始位置(rad)：dm_motor_init 与 pitch_ref 初值共用，须落在[DMAX,UMAX]内
float Const_PITCH_MOTOR_INIT_OFFSETf              = 0.16f;     
float DM_KP                                        = 130  ;
float DM_KD	                                       = 1.5 ;
float VisionPitch                                  =0.005f;
/************************************************************************************************/
// pitch gimbal param
const float Const_GimbalPitchSpdParam[4][5] = {
   {0.03f, 0.0f, -0.00f, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

const float Const_GimbalPitchAngParam[4][5] = {
    {1.1f, 0.1f, -0.2f, 0, 15.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

//const float Const_GimbalPitchSpdParam1[4][5] = {
//    {0.5f, 0.001f, -0.0f, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

//const float Const_GimbalPitchAngParam1[4][5] = {
//   {1.1f, 0.1f, -0.2f, 5.0f, 15.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

// yaw gimbal param
/* 2026-12-01：Yaw 速度环 kp 2.5 -> 8.0，并**新增积分 ki=0.02 / sum_max=150**。
 *
 * (1) kp 提到 8.0 —— 抖动的根因修复
 *   原值 2.5 对 1.87 Hz 振荡的阻尼出力只有 2.5 x 0.12 = 0.30，而前馈是 5.56、静摩擦阈值约 2.7，
 *   等于完全没有阻尼 —— 这就是"小陀螺时 yaw 一直小幅抖"的原因。
 *   实测（XTL，误差 sigma）：2.5 -> 0.383°，4 -> 0.218°，6 -> 0.132°，8 -> 0.100°，12 -> 0.068°；
 *   但 12 档 gyro sigma 由 3.76 涨到 6.10 deg/s、电机 rpm sigma 由 2.54 涨到 4.21（开始放大噪声/啸叫），
 *   所以取 8 作为拐点。角度环 kp 也扫过（0.45/0.35/0.25/0.18），越高越好，说明它本来没有过增益。
 *
 * (2) 新增积分 —— 消除"跟不上、朝底盘转向缓慢漂移"的现象
 *   现象：底盘逆时针自转，云台要顺时针转保持瞄准；但随时间云台越来越跟不上，向逆时针缓慢移动。
 *   机理：保持扭矩 99.7% 来自前馈（固定增益 -0.04630）。纯 P 速度环要出力必须先有转速误差：
 *         output_pid = kp x (设定 - 陀螺)  =>  稳态必然存在 omega = (实际拖曳 - 前馈) / kp
 *         代入：前馈差 0.8%（0.044/5.56）就产生 omega = 0.044/8 = 0.0055 rad/s = 0.31 °/s = 19 °/min。
 *         电池电压下降、电机升温都会让实际拖曳偏离标定值，所以"时间越长越跟不上"。
 *   为什么角度环救不了：90 秒 XTL 实测 ∫Gyro dt = -1.45°，而 ΔYawTotalAngle 只有 -0.105°。
 *         YawTotalAngle 来自 EKF 四元数、带零偏校正，**它把缓慢的真实转动吃掉了**，
 *         角度环看到的误差始终是 0，它的积分无从修正 —— 漂移对控制器是"不可见"的。
 *   修法：把积分放进速度环，反馈用 INS.Gyro[Z]（物理真实、慢漂移看得见）。
 *         只要惯性角速度真被控到 0，物理上就不转，与前馈误差/电池电压/摩擦变化全都无关。
 *
 * 积分权限：ki x sum_max = 0.02 x 150 = 3.0 输出量（约占满量程 10%）。
 *   实际需要补偿的是"拖曳-前馈"的残差，全电到亏电大约 0.1~0.6 输出量，3.0 有 5 倍余量。
 *   建立时间：残差 0.56 时 sum 需 28，误差 0.0055 rad/s -> 2.75/s，约 10 秒收敛。
 *   ki 取 0.02 而非更大值，是为了不让陀螺噪声（sigma 0.087 rad/s）在积分里随机游走太快。
 *
 * 现场可在线调（无需重烧）：SI=速度环 ki、SM=速度环 sum_max、
 *   SK=速度环 kp、YP/YI/YM=角度环 kp/ki/sum_max。把 SI 置 0 即可退回纯 P 速度环。
 */
const float Const_GimbalYawSpdParam[4][5] = {
    {8.0f, 0.02f, 0, 150.0f, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

const float Const_GimbalYawAngParam[4][5] = {
    /* ★ 2026-12-02：角度环 kp 0.45 -> 0.55（小陀螺过冲实验）
     *
     * 依据（本轮实测，`实时采集手册.md` §8.14）：小陀螺稳态 61.7 s，其中 61.3 s 内出现
     *   56 次超过 2 sigma 的扰动，正向过冲比 1.36、负向 1.23（临界阻尼约 0.5）=> 欠阻尼；
     *   且顺时针(负向)峰值平均比逆时针大 30%，与操作者"顺时针有点过冲"的手感一致。
     *
     * 为什么往上调：归档扫过 0.45 / 0.35 / 0.25 / 0.18，结论是"越高越好"，但【从未越过 0.45】,
     *   说明增益本来不足，而不是过增益。kp 提高 = 同样的角度误差给出更大的速度指令 = 更硬。
     *
     * 判据与回退：用 analyze-xtl.ps1 看过冲比是否下降、error sd 是否变小；
     *   若抖动反而变大，VOFA 发 YP=0.45 立即退回，或把这行改回 0.45f 重烧。
     */

    /* 2026-12-01 最终整定（小陀螺下定轴、不偏移不抖动）：
     *   角度环 kp=0.45（不动）、ki=0.01、kd=0.35、sum_max=150、output_max=10
     *
     * 演变过程（实时采集手册.md §8.5~§8.10 有完整实测）：
     *   1) 纯 P：XTL 静差稳定 4.87°（不是漂移，是纯 P 为抵消 254 deg/s 自转拖曳必须付的代价）
     *   2) 外环大积分 (sum_max=600)：静差压到 0.0004°，但车再也静不下来（积分要背着 -444 来回走，
     *      且全频段 90 度相位滞后，闭环几乎零阻尼）-> 废弃
     *   3) 底盘自转前馈 GimbalYaw_SpdFFGain * Chassis_Wz 承担大扰动（实测精确到 0.0000），
     *      积分只留小权限 150 处理摩擦死区这类有界慢变残差。
     *   4) 关键的一步：速度环 kp 由 2.5 提到 8。原来速度环对 1.87 Hz 抖动的阻尼出力只有
     *      2.5 x 0.12 = 0.30（前馈是 5.56、静摩擦阈值约 2.7），等于没有阻尼。
     *
     * 实测收益（2026-12-01 扫参）：
     *   XTL  error sigma 0.383° -> 0.100°（3.8 倍），峰峰 2.910° -> 0.728°
     *   静止 error sigma 0.919°（1.28 Hz 极限环）-> 0.056°（极限环消失，16 倍）
     *   静差    -0.419°（YM=0 的死区偏移）-> -0.002°
     *
     * 为什么 sum_max 是 150 而不是 600：ki * sum_max = 1.5 rad/s 是积分项的最大贡献，
     * 刚好够穿越静摩擦（实测需要约 1.09 rad/s）又不至于把缠绕范围放大。
     * 实测 YM=300 反而更差（峰峰 0.812°）。
     *
     * 现场可在线调（无需重烧）：YM=sum_max、YI=ki、YP=kp、YD=kd、SK=速度环kp、YM=0 可关积分。
     */
    {0.55f, 0.01, 0.35f, 150.0f, 10.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

const float Const_GimbalYawVision[5] ={0.0033f, 0.0f, 0.0f, 0.5, 0.12f} ;

// shooter param
const float Const_ShootLeftParam[4][5] = {
    {0.04f, 0.01f, 0.04, 40, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ShootRightParam[4][5] = {
    {0.04f, 0.01f, 0.04, 40, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_FeedAngParam[4][5] = {
    {0.4f, 0.1f, 0, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_FeedSpdParam[4][5] = {
    {0.4f, 0.1f, 0, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

// Chassis param
const float Const_ChassisFontRightAngParam[4][5] = {
    {0.8f, 0, 0, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisFontRightSpdParam[4][5] = {
    {0.06f, 0.01f, 0.04, 40, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisFontRightAccelParam[4][5]={
    {0.002f,0.001,0.004,10,20},{0.1f,-1},{0,0},{0,0}
};
const float Const_ChassisFontLeftAngParam[4][5] = {
    {0.8f, 0, 0, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisFontLeftSpdParam[4][5] = {
    {0.06f, 0.01f, 0.04, 40, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisBackLeftAngParam[4][5] = {
    {0.8f, 0, 0, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisBackLeftSpdParam[4][5] = {
    {0.06f, 0.01f, 0.04, 40, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisBackRightAngParam[4][5] = {
    {0.8f, 0, 0, 0, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};
const float Const_ChassisBackRightSpdParam[4][5] = {
    {0.06f, 0.01f, 0.04, 40, 20.0f}, {0.1f, -1}, {0, 0}, {-1, -1}};

const float QuaternionEKF_F[36] = {1, 0, 0, 0, 0, 0,
                                   0, 1, 0, 0, 0, 0,
                                   0, 0, 1, 0, 0, 0,
                                   0, 0, 0, 1, 0, 0,
                                   0, 0, 0, 0, 1, 0,
                                   0, 0, 0, 0, 0, 1};

float QuaternionEKF_P[36] = {100000,    0.1,    0.1,    0.1,    0.1,    0.1,
                                0.1, 100000,    0.1,    0.1,    0.1,    0.1,
                                0.1,    0.1, 100000,    0.1,    0.1,    0.1,
                                0.1,    0.1,    0.1, 100000,    0.1,    0.1,
                                0.1,    0.1,    0.1,    0.1,    100,    0.1,
                                0.1,    0.1,    0.1,    0.1,    0.1,    100};
const float Power_Limit[4]={0,0,50,0.2};
