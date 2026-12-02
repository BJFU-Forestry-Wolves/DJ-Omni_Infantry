#include "cmsis_os.h"
#include "sys_const.h"
#include "module_chassis.h"
#include "alg_power_limting.h"
Chassis_ChassisTypeDef Chassis_ControlData[4];
Chassis_StatusTypeDef Chassis_StatusData;
/*
 * 小陀螺旋转中心补偿（参数纠正偏移）
 *
 * 物理模型：小陀螺时真实旋转中心相对几何中心偏移 c，底盘中心会残留一个
 *           恒定本体速度 v = -w x c，表现为中心画圆，半径 = |c|。
 *           补偿即在车体坐标系叠加反向平移 v_comp = w x e。
 *
 * 这里用「幅值 + 相位」两个参数，便于按方向系统扫描，而不是硬猜 Vx/Vy：
 *     comp_x = -Mag * cos(Phase)
 *     comp_y = -Mag * sin(Phase)
 * Mag 单位与轮速目标一致(rpm)。换算关系：
 *     绕圈半径[m] = Mag * (a+b) / Chassis_Wz
 *     已知半径 R 时      Mag = R * Chassis_Wz / (a+b)
 *     例：a+b=0.58m, Wz=120, R=8mm -> Mag=1.66
 *
 * 注意：只在小陀螺模式(Chassis_XTL)生效。
 */
volatile float Chassis_XtlCompMag   = 0.00f;  /* 幅值，单位同轮速目标 */
volatile float Chassis_XtlCompPhase = 0.00f;  /* 相位，度，0 = 车体 +x */

/* 兼容旧的常量补偿入口，默认 0，可与 Mag/Phase 叠加 */
volatile float Chassis_XtlCompVx = 0.00f;
volatile float Chassis_XtlCompVy = 0.00f;

/*
 * 每轮常值偏置（修四轮跟随差），单位同轮速目标
 *
 * 2026-12-02 重标定（新电池 + 温度变化后，12-01 的标定已经不匹配）：
 *   工况：小陀螺，Chassis_Wz=120，摇杆居中（已过 6 count 死区），连续 60 s / 13296 帧
 *   证据：四轮实测(中位) FR -120.842 / FL -119.842 / BL -118.842 / BR -120.737
 *         反解实际运动：Vx=+0.72 rpm(5.8 mm/s)、Vy=+0.29 rpm(2.3 mm/s)
 *         合漂移 6.2 mm/s = 37 cm/分钟（10 秒窗口 sd 仅 0.057 rpm，约 20 sigma，可信）
 *         实车现象「小陀螺时车边走边朝固定方向平移」量级完全吻合。
 *   修法：bias_i' = -Wz / ((实测_i/指令_i) * trim_i) + Wz
 *   => 旧 { -0.07, -0.82, -0.77, -0.06 }  新 { 0.77, -0.98, -1.95, 0.67 }
 *   轮序：{ 右前 FR, 左前 FL, 左后 BL, 右后 BR }
 *
 * 注意：本偏置在 -120 rpm 小陀螺工况下精确（现有设计就是单点标定）。
 *      换轮子/电机/电池后请重标；在线可用 VOFA 命令 B1= B2= B3= B4= 直接改，
 *      不需要重烧（Chassis_WheelBias 是 volatile）。
 */
volatile float Chassis_WheelBias[4] = { 0.77f, -0.98f, -1.95f, 0.67f };

/*
 * 四轮老化增益补偿（乘性，无量纲）
 *
 * 为什么用乘法而不是加法：老化导致同样轮速指令下实测转速【按比例】偏低，
 * 乘性增益在其它转速下也大致成立；而 Chassis_WheelBias 那种加常数只在标定点附近有效。
 *
 * 标定来源：2026-12-01 用命令行 OpenOCD 采集（方法见 MDK-ARM/varscope/实时采集手册.md）
 *   条件：小陀螺 Chassis_XTL，Wz 指令 +120，右摇杆居中，662 样本，全程 Vx=Vy=0.000
 *   轮子   目标均值     实测均值    跟踪比    需要的增益 = 120 / |实测|
 *   FR    -120.070    -116.877    0.9734    1.0267
 *   FL    -120.818    -115.005    0.9519    1.0434
 *   BL    -120.770    -115.062    0.9527    1.0429
 *   BR    -120.060    -118.532    0.9873    1.0124
 *   补偿前：四轮实测极差 3.53 rpm (2.94%)，实际转速只有 116.4 rpm（指令 120）
 *   左侧 FL/BL 电流比右侧高约 65% -> 左侧老化更重，所以增益也最大
 *
 * 复测结果（2026-12-01 22:xx 同一固件，XTL / 摇杆居中 / Wz=120，575 干净样本）：
 *   轮子   目标(含增益)   实测(补偿前)   实测(补偿后)   跟踪比(前->后)
 *   FR     -123.259      -116.877      -120.876      0.9734 -> 0.9807
 *   FL     -126.002      -115.005      -120.128      0.9519 -> 0.9534
 *   BL     -125.901      -115.062      -119.137      0.9527 -> 0.9463
 *   BR     -121.549      -118.532      -120.628      0.9873 -> 0.9924
 *   四轮均值(=实际Wz) 116.37 -> 120.19（目标 120，误差 0.16%）
 *   四轮静态极差 3.527 -> 1.740 rpm（改善 51%）
 *   轮速反解绕圈半径 0.449 -> 0.205 mm（改善 54%）
 *
 * 注意：跟踪比几乎没变（BL 甚至略降），说明被控对象【非线性】——
 *   目标放大 4% 实测只涨 0.2~1.6%，轮子/电机在 ~120rpm 已接近能力上限（饱和）。
 *   所以本补偿能把四轮拉到同一转速，但无法把跟踪比拉回 1.0。
 *
 * 现在的瓶颈已不是静态偏差：四轮静态极差 1.74 rpm，而四轮抖动(标准差)均值 2.67 rpm。
 *   再细化本数组收益递减；要更稳应从 PID(kd / 积分权限) 或机械层面下手。
 *
 * 1.0 = 不补偿，改这里不需要动其它代码。
 * volatile：可在 Keil Watch / VarScope 里在线调，不用重编译。
 * 换轮子/电机后请把四个值全部改回 1.0，否则会反向过冲。
 * 使用时会被 LimitMaxMin 钳在 [TRIM_MIN, TRIM_MAX]，误填不会把轮子顶飞。
 */
volatile float Chassis_WheelTrim[4] = { 1.0267f, 1.0434f, 1.0429f, 1.0124f };

#define Const_Chassis_TRIM_MAX  1.25f
#define Const_Chassis_TRIM_MIN  0.80f

void Chassis_InitChassis(){
		Chassis_ChassisTypeDef *chassis = Chassis_ChassisPtr();

	  for(int i = 0; i < 4 ; i++)
		{
    chassis[i].control_state = 1;
    chassis[i].output_state = 1;
    chassis[i].chassis_ref = 0;
    chassis[i].chassis_count = 0;		
		}
		
		PID_InitPIDParam(&chassis[0].spdPIDParam, Const_ChassisFontRightSpdParam[0][0], Const_ChassisFontRightSpdParam[0][1], Const_ChassisFontRightSpdParam[0][2], Const_ChassisFontRightSpdParam[0][3], 
                    Const_ChassisFontRightSpdParam[0][4], Const_ChassisFontRightSpdParam[1][0], Const_ChassisFontRightSpdParam[1][1], Const_ChassisFontRightSpdParam[2][0], Const_ChassisFontRightSpdParam[2][1], 
                    Const_ChassisFontRightSpdParam[3][0], Const_ChassisFontRightSpdParam[3][1], PID_POSITION);
    PID_InitPIDParam(&chassis[0].angPIDParam, Const_ChassisFontRightAngParam[0][0], Const_ChassisFontRightAngParam[0][1], Const_ChassisFontRightAngParam[0][2], Const_ChassisFontRightAngParam[0][3], 
                    Const_ChassisFontRightAngParam[0][4], Const_ChassisFontRightAngParam[1][0], Const_ChassisFontRightAngParam[1][1], Const_ChassisFontRightAngParam[2][0], Const_ChassisFontRightAngParam[2][1], 
                    Const_ChassisFontRightAngParam[3][0], Const_ChassisFontRightAngParam[3][1], PID_POSITION);
    PID_InitPIDParam(&chassis[0].AccelPIDParam,Const_ChassisFontRightAccelParam[0][0],Const_ChassisFontRightAccelParam[0][1],Const_ChassisFontRightAccelParam[0][2],Const_ChassisFontRightAccelParam[0][3],
		                Const_ChassisFontRightAccelParam[0][4],Const_ChassisFontRightAccelParam[1][0],Const_ChassisFontRightAccelParam[1][1],Const_ChassisFontRightAccelParam[2][0],Const_ChassisFontRightAccelParam[2][1],
		                Const_ChassisFontRightAccelParam[3][0],Const_ChassisFontRightAccelParam[3][1],PID_Accel);
		PID_InitPIDParam(&chassis[1].spdPIDParam, Const_ChassisFontLeftSpdParam[0][0], Const_ChassisFontLeftSpdParam[0][1], Const_ChassisFontLeftSpdParam[0][2], Const_ChassisFontLeftSpdParam[0][3], 
                    Const_ChassisFontLeftSpdParam[0][4], Const_ChassisFontLeftSpdParam[1][0], Const_ChassisFontLeftSpdParam[1][1], Const_ChassisFontLeftSpdParam[2][0], Const_ChassisFontLeftSpdParam[2][1], 
                    Const_ChassisFontLeftSpdParam[3][0], Const_ChassisFontLeftSpdParam[3][1], PID_POSITION);
    PID_InitPIDParam(&chassis[1].angPIDParam, Const_ChassisFontLeftAngParam[0][0], Const_ChassisFontLeftAngParam[0][1], Const_ChassisFontLeftAngParam[0][2], Const_ChassisFontLeftAngParam[0][3], 
                    Const_ChassisFontLeftAngParam[0][4], Const_ChassisFontLeftAngParam[1][0], Const_ChassisFontLeftAngParam[1][1], Const_ChassisFontLeftAngParam[2][0], Const_ChassisFontLeftAngParam[2][1], 
                    Const_ChassisFontLeftAngParam[3][0], Const_ChassisFontLeftAngParam[3][1], PID_POSITION); 
    PID_InitPIDParam(&chassis[1].AccelPIDParam,Const_ChassisFontRightAccelParam[0][0],Const_ChassisFontRightAccelParam[0][1],Const_ChassisFontRightAccelParam[0][2],Const_ChassisFontRightAccelParam[0][3],
		                Const_ChassisFontRightAccelParam[0][4],Const_ChassisFontRightAccelParam[1][0],Const_ChassisFontRightAccelParam[1][1],Const_ChassisFontRightAccelParam[2][0],Const_ChassisFontRightAccelParam[2][1],
		                Const_ChassisFontRightAccelParam[3][0],Const_ChassisFontRightAccelParam[3][1],PID_Accel);
		PID_InitPIDParam(&chassis[2].spdPIDParam, Const_ChassisBackLeftSpdParam[0][0], Const_ChassisBackLeftSpdParam[0][1], Const_ChassisBackLeftSpdParam[0][2], Const_ChassisBackLeftSpdParam[0][3], 
                    Const_ChassisBackLeftSpdParam[0][4], Const_ChassisBackLeftSpdParam[1][0], Const_ChassisBackLeftSpdParam[1][1], Const_ChassisBackLeftSpdParam[2][0], Const_ChassisBackLeftSpdParam[2][1], 
                    Const_ChassisBackLeftSpdParam[3][0], Const_ChassisBackLeftSpdParam[3][1], PID_POSITION);
    PID_InitPIDParam(&chassis[2].angPIDParam, Const_ChassisBackLeftAngParam[0][0], Const_ChassisBackLeftAngParam[0][1], Const_ChassisBackLeftAngParam[0][2], Const_ChassisBackLeftAngParam[0][3], 
                    Const_ChassisBackLeftAngParam[0][4], Const_ChassisBackLeftAngParam[1][0], Const_ChassisBackLeftAngParam[1][1], Const_ChassisBackLeftAngParam[2][0], Const_ChassisBackLeftAngParam[2][1], 
                    Const_ChassisBackLeftAngParam[3][0], Const_ChassisBackLeftAngParam[3][1], PID_POSITION); 
    PID_InitPIDParam(&chassis[2].AccelPIDParam,Const_ChassisFontRightAccelParam[0][0],Const_ChassisFontRightAccelParam[0][1],Const_ChassisFontRightAccelParam[0][2],Const_ChassisFontRightAccelParam[0][3],
		                Const_ChassisFontRightAccelParam[0][4],Const_ChassisFontRightAccelParam[1][0],Const_ChassisFontRightAccelParam[1][1],Const_ChassisFontRightAccelParam[2][0],Const_ChassisFontRightAccelParam[2][1],
		                Const_ChassisFontRightAccelParam[3][0],Const_ChassisFontRightAccelParam[3][1],PID_Accel);
		PID_InitPIDParam(&chassis[3].spdPIDParam, Const_ChassisBackRightSpdParam[0][0], Const_ChassisBackRightSpdParam[0][1], Const_ChassisBackRightSpdParam[0][2], Const_ChassisBackRightSpdParam[0][3], 
                    Const_ChassisBackRightSpdParam[0][4], Const_ChassisBackRightSpdParam[1][0], Const_ChassisBackRightSpdParam[1][1], Const_ChassisBackRightSpdParam[2][0], Const_ChassisBackRightSpdParam[2][1], 
                    Const_ChassisBackRightSpdParam[3][0], Const_ChassisBackRightSpdParam[3][1], PID_POSITION);
    PID_InitPIDParam(&chassis[3].angPIDParam, Const_ChassisBackRightAngParam[0][0], Const_ChassisBackRightAngParam[0][1], Const_ChassisBackRightAngParam[0][2], Const_ChassisBackRightAngParam[0][3], 
                    Const_ChassisBackRightAngParam[0][4], Const_ChassisBackRightAngParam[1][0], Const_ChassisBackRightAngParam[1][1], Const_ChassisBackRightAngParam[2][0], Const_ChassisBackRightAngParam[2][1], 
                    Const_ChassisBackRightAngParam[3][0], Const_ChassisBackRightAngParam[3][1], PID_POSITION); 
		PID_InitPIDParam(&chassis[3].AccelPIDParam,Const_ChassisFontRightAccelParam[0][0],Const_ChassisFontRightAccelParam[0][1],Const_ChassisFontRightAccelParam[0][2],Const_ChassisFontRightAccelParam[0][3],
		                Const_ChassisFontRightAccelParam[0][4],Const_ChassisFontRightAccelParam[1][0],Const_ChassisFontRightAccelParam[1][1],Const_ChassisFontRightAccelParam[2][0],Const_ChassisFontRightAccelParam[2][1],
		                Const_ChassisFontRightAccelParam[3][0],Const_ChassisFontRightAccelParam[3][1],PID_Accel);
};


Chassis_ChassisTypeDef* Chassis_ChassisPtr(){
    return Chassis_ControlData;
}

Chassis_StatusTypeDef* Chassis_StatusPtr(){
		return &Chassis_StatusData;
}

void Chassis_SetChassisControlState(uint8_t state)
{
		Chassis_ChassisTypeDef *chassis = Chassis_ChassisPtr();
	 	for(int i = 0; i < 4 ; i++)
		{
    chassis[i].control_state = state;
		}
}

void Chassis_SetChassisOutputState(uint8_t state)
{
		Chassis_ChassisTypeDef *chassis = Chassis_ChassisPtr();
	 	for(int i = 0; i < 4 ; i++)
		{
    chassis[i].output_state = state;
		}
}

void Chassis_SetChassisMode(Chassis_ModeEnum mode)
{
		Chassis_StatusTypeDef *chassis_status = Chassis_StatusPtr();
		chassis_status->chassis_mode = mode;
}

void Chassis_SetChassisYawAngle(float yaw_angle,float yaw_angle_offset){
		Chassis_StatusTypeDef *chassis_status = Chassis_StatusPtr();
		if( (yaw_angle >= 0.0f) && (yaw_angle <= yaw_angle_offset) )
		{
				chassis_status->Chassis_Yaw_Angle = yaw_angle - yaw_angle_offset + 360.0f;
		}
		else if( (yaw_angle > yaw_angle_offset) && (yaw_angle <= 360.0f) )
		{
				chassis_status->Chassis_Yaw_Angle = yaw_angle - yaw_angle_offset;
		}
		
		if( (chassis_status->Chassis_Yaw_Angle >= 180.0f) && (chassis_status->Chassis_Yaw_Angle <= 360.0f) )
		{
				chassis_status->Chassis_Yaw_Angle = chassis_status->Chassis_Yaw_Angle - 360.0f;
		}
		chassis_status->Chassis_Yaw_Rad = Math_Angle2Rad(chassis_status->Chassis_Yaw_Angle);
}
void Chassis_setAccel(float Forward_Accel){
    


}
void Chassis_SetChassisRef(float RC_Vx,float RC_Vy,float RC_Wz){
		Chassis_StatusTypeDef *chassis_status = Chassis_StatusPtr();
	
		switch(chassis_status->chassis_mode)
		{
      case Chassis_NULL:
					chassis_status->Chassis_Vx = 0.0f;
					chassis_status->Chassis_Vy = 0.0f;
					chassis_status->Chassis_Wz = 0.0f;
				  chassis_status->Chassis_FontRight_Speed = 0.0f;
				  chassis_status->Chassis_FontLeft_Speed  = 0.0f;
				  chassis_status->Chassis_BackLeft_Speed  = 0.0f;
				  chassis_status->Chassis_BackRight_Speed = 0.0f;	
          break;
			
      case Chassis_SEP:
	      	chassis_status->Chassis_Vx = RC_Vx * REMOTE_CHASSIS_VX_GAIN;
	      	chassis_status->Chassis_Vy = RC_Vy * REMOTE_CHASSIS_VY_GAIN;
					chassis_status->Chassis_Wz = RC_Wz * REMOTE_CHASSIS_SEP_WZ_GAIN;
				  chassis_status->Chassis_FontRight_Speed = -chassis_status->Chassis_Vx -chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_FontLeft_Speed  =  chassis_status->Chassis_Vx -chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_BackLeft_Speed  =  chassis_status->Chassis_Vx +chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_BackRight_Speed = -chassis_status->Chassis_Vx +chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;			
          break;
			
      case Chassis_FOLLOW:
	      	chassis_status->Chassis_Vx = RC_Vx * REMOTE_CHASSIS_VX_GAIN;
	      	chassis_status->Chassis_Vy = RC_Vy * REMOTE_CHASSIS_VY_GAIN;
					chassis_status->Chassis_Wz = RC_Wz * REMOTE_CHASSIS_FOLLOW_WZ_GAIN;
			    if(chassis_status->Chassis_Wz > REMOTE_CHASSIS_FOLLOW_WZ_MAX)
					{
						chassis_status->Chassis_Wz = REMOTE_CHASSIS_FOLLOW_WZ_MAX;
					}
					else if(chassis_status->Chassis_Wz < -REMOTE_CHASSIS_FOLLOW_WZ_MAX)
					{
						chassis_status->Chassis_Wz = -REMOTE_CHASSIS_FOLLOW_WZ_MAX;
					}
				  chassis_status->Chassis_FontRight_Speed = -chassis_status->Chassis_Vx -chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_FontLeft_Speed  =  chassis_status->Chassis_Vx -chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_BackLeft_Speed  =  chassis_status->Chassis_Vx +chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_BackRight_Speed = -chassis_status->Chassis_Vx +chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;			
          break;
			
      case Chassis_XTL:
	      	chassis_status->Chassis_Vx = RC_Vx * REMOTE_CHASSIS_VX_GAIN;
	      	chassis_status->Chassis_Vy = RC_Vy * REMOTE_CHASSIS_VY_GAIN;
					chassis_status->Chassis_Wz = RC_Wz * REMOTE_CHASSIS_XTL_WZ_GAIN;
          chassis_status->Chassis_FontRight_Speed = -chassis_status->Chassis_Vx * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad + PI/2) 
																										-chassis_status->Chassis_Vy * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad)
																									  -chassis_status->Chassis_Vy * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad)
																										-chassis_status->Chassis_Vx * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)			
																										-chassis_status->Chassis_Wz;
			   chassis_status->Chassis_FontLeft_Speed   = -chassis_status->Chassis_Vx * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)
			                                              +chassis_status->Chassis_Vy * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad)
			                                              -chassis_status->Chassis_Vy * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad)
			                                              +chassis_status->Chassis_Vx * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)
																										-chassis_status->Chassis_Wz;
			   chassis_status->Chassis_BackLeft_Speed   = +chassis_status->Chassis_Vx * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)
			                                              +chassis_status->Chassis_Vy * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad)
			                                              +chassis_status->Chassis_Vy * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad)
			                                              +chassis_status->Chassis_Vx * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)
																										-chassis_status->Chassis_Wz;
			   chassis_status->Chassis_BackRight_Speed  = +chassis_status->Chassis_Vx * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)
			                                              -chassis_status->Chassis_Vy * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad)
			                                              +chassis_status->Chassis_Vy * arm_cos_f32(-chassis_status->Chassis_Yaw_Rad)
			                                              -chassis_status->Chassis_Vx * arm_sin_f32(-chassis_status->Chassis_Yaw_Rad + PI/2)
																										-chassis_status->Chassis_Wz;		
          /*
           * 小陀螺旋转中心补偿：车体坐标系微小平移
           *   comp_x = -Mag*cos(Phase) + CompVx
           *   comp_y = -Mag*sin(Phase) + CompVy
           */
          {
            float comp_ph = Chassis_XtlCompPhase * (PI / 180.0f);
            float comp_vx = -Chassis_XtlCompMag * arm_cos_f32(comp_ph) + Chassis_XtlCompVx;
            float comp_vy = -Chassis_XtlCompMag * arm_sin_f32(comp_ph) + Chassis_XtlCompVy;

            chassis_status->Chassis_FontRight_Speed += -comp_vx - comp_vy;
            chassis_status->Chassis_FontLeft_Speed  +=  comp_vx - comp_vy;
            chassis_status->Chassis_BackLeft_Speed  +=  comp_vx + comp_vy;
            chassis_status->Chassis_BackRight_Speed += -comp_vx + comp_vy;
          }
          break;
      
			case Chassis_Fp:
				  chassis_status->Chassis_Vx = RC_Vx * REMOTE_CHASSIS_VX_GAIN;
	      	chassis_status->Chassis_Vy = RC_Vy * REMOTE_CHASSIS_VY_GAIN;
					chassis_status->Chassis_Wz = RC_Wz * REMOTE_CHASSIS_SEP_WZ_GAIN;
				  chassis_status->Chassis_FontRight_Speed = -chassis_status->Chassis_Vx -chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_FontLeft_Speed  =  chassis_status->Chassis_Vx -chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_BackLeft_Speed  =  chassis_status->Chassis_Vx +chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
				  chassis_status->Chassis_BackRight_Speed = -chassis_status->Chassis_Vx +chassis_status->Chassis_Vy -chassis_status->Chassis_Wz;
			default:
          break;
		}

	


		/* 每轮常值偏置：修四轮跟随差，避免实测速度不一致带来额外平移 */
		if (chassis_status->chassis_mode != Chassis_NULL)
		{
			chassis_status->Chassis_FontRight_Speed += Chassis_WheelBias[0];
			chassis_status->Chassis_FontLeft_Speed  += Chassis_WheelBias[1];
			chassis_status->Chassis_BackLeft_Speed  += Chassis_WheelBias[2];
			chassis_status->Chassis_BackRight_Speed += Chassis_WheelBias[3];

		/* 四轮老化增益补偿：乘性，取值的依据见 Chassis_WheelTrim 定义处注释。
		 * 顺序很重要：先加常值偏置再乘增益 —— 标定时测得的正是
		 * 「(解算值 + 偏置) -> 实测转速」这条线性关系。 */
		{
			float trim[4];
			for (int i = 0; i < 4; i++) {
				trim[i] = Chassis_WheelTrim[i];
				LimitMaxMin(trim[i], Const_Chassis_TRIM_MAX, Const_Chassis_TRIM_MIN);
			}
			chassis_status->Chassis_FontRight_Speed *= trim[0];
			chassis_status->Chassis_FontLeft_Speed  *= trim[1];
			chassis_status->Chassis_BackLeft_Speed  *= trim[2];
			chassis_status->Chassis_BackRight_Speed *= trim[3];
		}
		}
}


void Chassis_Control()
{
		Chassis_ChassisTypeDef *chassis = Chassis_ChassisPtr();
		Chassis_StatusTypeDef *chassis_status = Chassis_StatusPtr();
	
		for(int i = 0 ; i < 4 ; i++ )
    {
			if(chassis[i].control_state != 1) return;
    }
		//FontRight
//    PID_SetPIDRef(&chassis[0].angPID, chassis[0].chassis_ref);
//    PID_SetPIDFdb(&chassis[0].angPID, Motor_ChassisFontRightMotor.encoder.consequent_angle);
//    PID_CalcPID(&chassis[0].angPID, &chassis[0].angPIDParam);
//    PID_SetPIDRef(&chassis[0].AccelPID,chassis_status->Chassis_FontRight_Speed);
//		PID_SetPIDRef(&chassis[0].AccelPID,Motor_ChassisFontRightMotor.encoder.speed-Motor_ChassisFontRightMotor.encoder.last_speed);
 //   PID_CalcPID(&chassis[0].AccelPID,&chassis[0].AccelPIDParam);
		PID_SetPIDRef(&chassis[0].spdPID, chassis_status->Chassis_FontRight_Speed);
    PID_SetPIDFdb(&chassis[0].spdPID, Motor_ChassisFontRightMotor.encoder.speed);
    PID_CalcPID(&chassis[0].spdPID, &chassis[0].spdPIDParam);   
		
    Motor_SetMotorOutputChassic(&Motor_ChassisFontRightMotor, PID_GetPIDOutput(&chassis[0].spdPID));
		//FontLeft
//	PID_SetPIDRef(&chassis[1].angPID, chassis[1].chassis_ref);
 //   PID_SetPIDFdb(&chassis[1].angPID, Motor_ChassisFontLeftMotor.encoder.consequent_angle);
//    PID_CalcPID(&chassis[1].angPID, &chassis[1].angPIDParam);

    PID_SetPIDRef(&chassis[1].spdPID, chassis_status->Chassis_FontLeft_Speed);
    PID_SetPIDFdb(&chassis[1].spdPID, Motor_ChassisFontLeftMotor.encoder.speed);
    PID_CalcPID(&chassis[1].spdPID, &chassis[1].spdPIDParam);   

    Motor_SetMotorOutputChassic(&Motor_ChassisFontLeftMotor, PID_GetPIDOutput(&chassis[1].spdPID));
		//BackLeft
//	PID_SetPIDRef(&chassis[2].angPID, chassis[2].chassis_ref);
//    PID_SetPIDFdb(&chassis[2].angPID, Motor_ChassisBackLeftMotor.encoder.consequent_angle);
//    PID_CalcPID(&chassis[2].angPID, &chassis[2].angPIDParam);

    PID_SetPIDRef(&chassis[2].spdPID, chassis_status->Chassis_BackLeft_Speed);
    PID_SetPIDFdb(&chassis[2].spdPID, Motor_ChassisBackLeftMotor.encoder.speed);
    PID_CalcPID(&chassis[2].spdPID, &chassis[2].spdPIDParam);   

    Motor_SetMotorOutputChassic(&Motor_ChassisBackLeftMotor, PID_GetPIDOutput(&chassis[2].spdPID));
		//BackRight		
//	PID_SetPIDRef(&chassis[3].angPID, chassis[3].chassis_ref);
 //   PID_SetPIDFdb(&chassis[3].angPID, Motor_ChassisBackRightMotor.encoder.consequent_angle);
//    PID_CalcPID(&chassis[3].angPID, &chassis[3].angPIDParam);

    PID_SetPIDRef(&chassis[3].spdPID, chassis_status->Chassis_BackRight_Speed);
    PID_SetPIDFdb(&chassis[3].spdPID, Motor_ChassisBackRightMotor.encoder.speed);
    PID_CalcPID(&chassis[3].spdPID, &chassis[3].spdPIDParam);   

    Motor_SetMotorOutputChassic(&Motor_ChassisBackRightMotor, PID_GetPIDOutput(&chassis[3].spdPID));
	
}


void Chassis_Output()
{
		Chassis_ChassisTypeDef *chassis = Chassis_ChassisPtr();

		for(int i = 0 ; i < 4 ; i++ )
    { 
			//Motor_ChassisMotors.motor_handle[i]->output=Chassic_pl.K*Motor_ChassisMotors.motor_handle[i]->output;
			if(chassis[i].output_state != 1) return;
    }
    Motor_SendMotorGroupOutput(&Motor_ChassisMotors);
}
