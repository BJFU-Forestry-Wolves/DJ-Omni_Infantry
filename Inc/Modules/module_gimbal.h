/*
 * 文件：module_gimbal.h
 * 云台控制数据与接口。P轴和Yaw轴的参考值来源、单位和开关含义不同。
 * 本轮只整理注释，保持上一版恢复及局部命名修正后的可执行代码不变。
 */

#ifndef MODULE_GIMBAL_H
#define MODULE_GIMBAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "periph_motor.h"
#include "alg_math.h"
#include "alg_pid.h"

typedef struct {
    float pitch_ref;                                     // P轴累加后的目标角，按rad参与控制。
    uint8_t pitch_ref_limit_status;
    uint8_t pitch_count;

    uint8_t control_state;
    uint8_t output_state;
    uint8_t pending_state;

    PID_PIDTypeDef spdPID;  // 速度环PID对象；P轴当前主控制路径不使用其输出。
    PID_PIDParamTypeDef spdPIDParam;
    PID_PIDTypeDef angPID;  // 角度环PID对象；Yaw外环使用，P轴当前保留但未用于MIT目标生成。
    PID_PIDParamTypeDef angPIDParam;

} GimbalPitch_GimbalPitchTypeDef;

typedef struct {
    float yaw_ref;                                     // Yaw角度环参考，与INS累计Yaw角使用同一单位。
    float yaw_position_fdb;
    float yaw_speed_fdb;
    uint8_t yaw_ref_limit_status;
    uint8_t yaw_count;

    uint8_t control_state;
    uint8_t output_state;
    uint8_t pending_state;

    PID_PIDTypeDef spdPID;  // 速度环PID对象；P轴当前主控制路径不使用其输出。
    PID_PIDParamTypeDef spdPIDParam;
    PID_PIDTypeDef angPID;  // 角度环PID对象；Yaw外环使用，P轴当前保留但未用于MIT目标生成。
    PID_PIDParamTypeDef angPIDParam;

} GimbalYaw_GimbalYawTypeDef;

extern GimbalPitch_GimbalPitchTypeDef GimbalPitch_gimbalPitchControlData;
extern GimbalYaw_GimbalYawTypeDef GimbalYaw_gimbalYawControlData;

void GimbalPitch_InitGimbalPitch(void);
GimbalPitch_GimbalPitchTypeDef* GimbalPitch_GetGimbalPitchPtr(void);
void GimbalPitch_SetGimbalPitchControlState(uint8_t state);
void GimbalPitch_SetGimbalPitchOutputState(uint8_t state);
void GimbalPitch_SetPitchRef(float pitch_ref);
void GimbalPitch_SetRefDirect(float ref);
float Gimbal_LimitYaw(float ref);
void GimbalPitch_Control(void);

void GimbalYaw_InitGimbalYaw(void);
GimbalYaw_GimbalYawTypeDef* GimbalYaw_GetGimbalYawPtr(void);
void GimbalYaw_SetGimbalYawControlState(uint8_t state);
void GimbalYaw_SetGimbalYawOutputState(uint8_t state);
void GimbalYaw_SetYawRef(float yaw_ref);
void GimbalYaw_SetIMUYawPositionFdb(float imu_yaw_position_fdb);
void GimbalYaw_SetIMUYawSpeedFdb(float imu_yaw_speed_fdb);
void GimbalYaw_Control(void);
void GimbalYaw_Output(void);
float Gimbal_DMLimitPitch(float ref);

/* 底盘自转前馈增益：定义在 module_gimbal.c，volatile，可在线改 */
extern volatile float GimbalYaw_SpdFFGain;


/* 2026-12-02 Pitch 安全层 + C 板 IMU 阻尼（定义在 module_gimbal.c，volatile 可在线改）
 *
 * 铁律：pitch 目标角必须永远落在 [Const_DMPITCH_DMAXANGLE, Const_DMPITCH_UMAXANGLE]
 *       = [-0.68, +0.04] rad。该轴【没有机械限位】，靠软件。
 * 在线标定命令：PD=（阻尼增益，0=关） PX=/PY=/PZ=（pitch 轴在 IMU 机体系下的单位向量）
 */
extern volatile float    GimbalPitch_IMUAxisX;
extern volatile float    GimbalPitch_IMUAxisY;
extern volatile float    GimbalPitch_IMUAxisZ;
extern volatile float    GimbalPitch_IMUDampGain;
extern volatile float    GimbalPitch_IMUPosGain;
extern volatile uint16_t GimbalPitch_SafetyFlags;   /* bit0 参考被夹 bit1 斜率限制 bit2 IMU生效 bit3 实际越界 */

#endif

#ifdef __cplusplus
}
#endif
