/*
 *  Project      : 此文件第一代作者是宪哥
 *
 *  FilePath     : util_debug.c
 *  Description  :
 *  LastEditors  : Mr.Lee
 *  Date         : 2024年10月3日23:18:23
 *  LastEditTime :
 */


/**
* @file util_debug.c
* @brief 第二代作者是Yuyuan，
* @details 此文件用于VOFA调试
* @author Yuyuan
* @version V1.0
* @date 2026-01-02  15：55
* @attention  函数在app_Debug.c里面调用，不用修改直接可以使用，内置了FireWater，JustFloat两种协议，还有命令解析
*             也就是说，你不仅可以打印出想要的数据在VOFA上面形成波形图（可视化PID），而且你还能用VOFA的命令实时改变PID，根据波形图迅速调整
*              你的KP,KD,KI。还不快TMD谢谢YUYUAN
*/
#include "util_debug.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>
#include "app_Debug.h"
#include "app_remote.h"
#include "app_autoaim.h"
#include "module_gimbal.h"    /* GimbalYaw_SpdFFGain：FF= 在线命令用它 */
#include "module_chassis.h"   /* Chassis_WheelBias / Chassis_WheelTrim for B1..B4 and K1..K4 */


#define Const_Debug_RX_BUFF_LEN             	54
#define 			Debug_Uart				huart6
#define PRINT_TX_BUF_SIZE 256              // 发送缓冲区大小
#define VOFA_JUSTFLOAT_TX_BUF_SIZE  64  // 足够容纳8个通道+帧尾

UART_HandleTypeDef *Const_Debug_UART_HANDLER       = &huart6;
uint8_t Debug_RxData[54];


static uint8_t g_print_tx_buf[PRINT_TX_BUF_SIZE];
static volatile uint8_t g_dma_tx_busy = 0; // DMA发送忙标记：0-空闲，1-忙碌
volatile uint8_t g_uart6_print_flag = 0; // 10ms打印标志位：0-未到时机，1-可打印


uint8_t g_ucVofaBuf[VOFA_DATAPACK_MAXLEN];
static float vofa_get_data(uint8_t, uint8_t);
static void vofa_set_sram_data(uint8_t, float);
static uint8_t g_vofa_justfloat_tx_buf[VOFA_JUSTFLOAT_TX_BUF_SIZE];



/**
  * @brief 用于VOFA的FireWater协议，但是会大量占用CPU资源，而且freertos会被卡住
  *         不过YUYUAN还是舍不得删掉，就保留了这个函数
  * @param fmt
  * @return NULL
  * @retval NULL
  */
//使用方法：usart_printf("%d,%d,%d,%d,%d\r\n",param1,param2,param3,param4,param5);      \r\n不可以删掉
void usart_printf(const char *fmt, ...)
{
    va_list ap;
    uint16_t len;

    // 若DMA正在发送，直接返回
    if (g_dma_tx_busy == 1)
    {
        return;
    }

    // 1. 格式化数据到发送缓冲区（使用vsnprintf避免缓冲区溢出）
    va_start(ap, fmt);
    len = vsnprintf((char *)g_print_tx_buf, PRINT_TX_BUF_SIZE - 1, fmt, ap);
    va_end(ap);
    g_print_tx_buf[len] = '\0'; // 确保字符串结束

    // 2. 标记DMA发送忙，启动DMA非阻塞发送
    g_dma_tx_busy = 1;
    HAL_UART_Transmit_DMA(&Debug_Uart, g_print_tx_buf, len);
}





/**
  * @brief 适配VOFA的JustFloat协议，发送速度快，不会影响freertos
  * @param  
  * @return NULL
  * @retval NULL
  */
void vofa_justfloat_send(float *data_buf, uint8_t channel_num)
{
    // 1. 合法性校验
    if (data_buf == NULL || channel_num == 0 || g_dma_tx_busy == 1)
    {
        return; // 空指针/无通道/DMA忙碌时直接返回
    }

    // 2. 计算总长度（通道数据+帧尾）
    uint16_t total_len = channel_num * 4 + 4;
    if (total_len > VOFA_JUSTFLOAT_TX_BUF_SIZE)
    {
        return; // 缓冲区不足，避免溢出
    }

    // 3. 组装float数据（二进制拷贝，小端序直接映射）
    uint8_t *tx_ptr = g_vofa_justfloat_tx_buf;
    for (uint8_t i = 0; i < channel_num; i++)
    {
        // 将float强制转换为uint8_t指针，逐字节拷贝
        memcpy(tx_ptr, &data_buf[i], 4);
        tx_ptr += 4; // 指针偏移4字节，指向下一个通道
    }

    // 4. 拼接帧尾
    memcpy(tx_ptr, VOFA_JUSTFLOAT_TAIL, 4);

    // 5. 启动DMA发送
    g_dma_tx_busy = 1;
    HAL_UART_Transmit_DMA(&Debug_Uart, g_vofa_justfloat_tx_buf, total_len);
}



 //vofa发送给单片机的数据 ，这些函数你不需要动
void vofa_set_data(uint8_t _rx_byte)     
{
    static uint8_t end_pos = 0;
    static uint8_t head_pos = 0;


    g_ucVofaBuf[end_pos] = _rx_byte;

    if (_rx_byte == VOFA_DATAPACK_HEAD)
    {
        head_pos = end_pos;
    }
    else if(_rx_byte == VOFA_DATAPACK_END && g_ucVofaBuf[head_pos] == VOFA_DATAPACK_HEAD)
    {

        float VofaData = vofa_get_data(head_pos, end_pos);


        vofa_set_sram_data(head_pos, VofaData);


        end_pos = 0;
        head_pos = 0;
        memset(g_ucVofaBuf, 0x00, VOFA_DATAPACK_MAXLEN);
    }


    if(++end_pos > VOFA_DATAPACK_MAXLEN)
    {
        end_pos = 0;
        memset(g_ucVofaBuf, 0x00, VOFA_DATAPACK_MAXLEN);
    }
}



static float vofa_get_data(uint8_t _head, uint8_t _end)
{
    /* 2026-12-01 修（原实现有栈溢出）：
     *   原: char _VofaData[_end-(_head+1)];   然后 for(i=0;i<_end;i++) 写入
     *       -> 分配 len 字节，却写 _end 字节，越界覆盖 ISR 栈；
     *          而且没有 '\0' 结尾，atof 会读到栈上的垃圾。
     *   现: 固定小缓冲 + 按实际数字段长度拷贝 + 显式补 '\0'。
     * 数字段 = '=' 之后到 '\n' 之前，即 [_head+1, _end-1]，长度 _end-(_head+1)。 */
    char    numbuf[32];
    uint8_t numlen = (uint8_t)((_end > (_head + 1u)) ? (_end - (_head + 1u)) : 0u);

    if (numlen >= (uint8_t)sizeof(numbuf)) return 0.0f;   /* 长度异常，丢弃 */
    if (numlen > 0u) memcpy(numbuf, &g_ucVofaBuf[_head + 1u], numlen);
    numbuf[numlen] = '\0';

    return (float)atof(numbuf);
}



/**
  * @brief  按照此格式,YP=%.2f\n，发送这个命令YP识别，\n结束，中间是VOFA发送的数据，会自动替换成需要改变的数据
  * @param 
  * @return NULL
  * @retval NULL
  */
static void vofa_set_sram_data(uint8_t _head, float _data)
{
    uint8_t _id_pos1;
    uint8_t _id_pos2;

    /* 防 uint8_t 下溢：ID 在 = 前面，至少要有 2 个字符 */
    if (_head < 2u) return;

    _id_pos1 = _head - 2;   /* ID 第 1 位 - Y/S/P/A/M */
    _id_pos2 = _head - 1;   /* ID 第 2 位 - P/S/I/M/A/D/K/T */

    /* P1 - g_tAnglePID.kp */
    if (g_ucVofaBuf[_id_pos1] == 'Y' && g_ucVofaBuf[_id_pos2] == 'P')
    {
        YAKp = _data;
    }
    /* D1 - g_tAnglePID.kd */
    else if (g_ucVofaBuf[_id_pos1] == 'Y' && g_ucVofaBuf[_id_pos2] == 'D')
    {
        YAKd = _data;
    }

    /* ---- 2026-12-01 新增：补齐 Yaw 两环的 ki / sum_max（原来根本没有入口） ----
     *   命令格式与原来完全一致：  <ID>=<值>\n      例如  YM=60\n
     *   YP / YD / YI / YM   Yaw 角度环 kp / kd / ki / sum_max
     *   SK / SD / SI / SM   Yaw 速度环 kp / kd / ki / sum_max
     *   PA / AP / PS / SP   Pitch 角度环 kp/kd、速度环 kp/kd（原有，未改）
     *   MT                  视觉 yaw_predict 注入（原有，未改）
     * 注意：Pitch 的 ki / sum_max 没加 —— Pitch 两路 PID 当前不参与控制（死代码）。
     *
     * ★ 验证「打开积分」的完整顺序（这是 Yaw 跟不上/越走越偏的头号怀疑）：
     *   1) 先发 YM=60   让角度环积分有权限
     *   2) 再发 SM=200  让速度环积分有权限
     *   3) 观察波形 CH2（角度误差）是否停止累积
     *   不想要了就发 YM=0 / SM=0 立刻退回原状态。
     */
    else if (g_ucVofaBuf[_id_pos1] == 'Y' && g_ucVofaBuf[_id_pos2] == 'I')
    {
        YAKi = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'Y' && g_ucVofaBuf[_id_pos2] == 'M')
    {
        YAKsum = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'S' && g_ucVofaBuf[_id_pos2] == 'K')
    {
        YSKp = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'S' && g_ucVofaBuf[_id_pos2] == 'D')
    {
        YSKd = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'S' && g_ucVofaBuf[_id_pos2] == 'I')
    {
        YSKi = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'S' && g_ucVofaBuf[_id_pos2] == 'M')
    {
        YSKsum = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'A' && g_ucVofaBuf[_id_pos2] == 'P')
    {
        PAKd = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'S' && g_ucVofaBuf[_id_pos2] == 'P')
    {
        PSKd = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'S')
    {
        PSKp = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'A')
    {
        PAKp = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'M' && g_ucVofaBuf[_id_pos2] == 'T')
    {
        visionDataGet.yaw_angle.yaw_predict = _data;
    }
    /* 2026-12-02 新增：FF = 底盘自转前馈增益 GimbalYaw_SpdFFGain
     *   格式与其它命令完全一致：  FF=-0.0463\n
     *   为什么加这个入口：跟随模式下 Chassis_Wz = 4.5*(limited_angle - 170.62)，
     *   所以 ff = -0.0463*Wz = -0.2084*(相对角 - 170.62)，它已经不是前馈，
     *   而是一根 0.21 输出/度的直通比例线。若底盘跟随环被静摩擦卡住不转，
     *   这个 ff 会变成一个挂在那里的常值预压（偏 9 度就是 1.9 输出）。
     *   判定用：跟随模式静止时发 FF=0
     *     -> 若「长期顶住 ~2.0 输出 + 周期性小幅度震荡」一起消失 = 假前馈；
     *     -> 若完全没变化 = 速度环积分(k=0.02,sum_max=150)在泵。
     *   默认值不变（-0.04630），不发命令就等于没改任何控制律。 */
    else if (g_ucVofaBuf[_id_pos1] == 'F' && g_ucVofaBuf[_id_pos2] == 'F')
    {
        GimbalYaw_SpdFFGain = _data;
    }
    /* 2026-12-02 新增：底盘四轮在线标定（不需要重烧就能重标小陀螺平移）
     *
     *   B1=..B4=  写 Chassis_WheelBias[0..3]   （加性偏置，修「四轮转速不一致」）
     *   K1=..K4=  写 Chassis_WheelTrim[0..3]   （乘性增益，修「老化后整体变慢」）
     *   下标顺序：1=右前 FR  2=左前 FL  3=左后 BL  4=右后 BR
     *
     * 用法：小陀螺静止采一份 12 通道数据 -> analyze-wheels.ps1 会直接打印
     *       "proposed Chassis_WheelBias"，把四个值用 B1..B4 发进去即可现场验证。
     * 注意：trim 会被 LimitMaxMin 钳在 [0.80, 1.25]；bias 无钳位，别填错数量级。
     */
    else if (g_ucVofaBuf[_id_pos1] == 'B')
    {
        switch (g_ucVofaBuf[_id_pos2])
        {
            case '1': Chassis_WheelBias[0] = _data; break;
            case '2': Chassis_WheelBias[1] = _data; break;
            case '3': Chassis_WheelBias[2] = _data; break;
            case '4': Chassis_WheelBias[3] = _data; break;
            default: break;
        }
    }
    else if (g_ucVofaBuf[_id_pos1] == 'K')
    {
        switch (g_ucVofaBuf[_id_pos2])
        {
            case '1': Chassis_WheelTrim[0] = _data; break;
            case '2': Chassis_WheelTrim[1] = _data; break;
            case '3': Chassis_WheelTrim[2] = _data; break;
            case '4': Chassis_WheelTrim[3] = _data; break;
            default: break;
        }
    }
    /* 2026-12-02 新增：Pitch C 板 IMU 阻尼在线标定（不需要重烧）
     *
     *   PD=     阻尼增益 Gd（rad per rad/s）。**0 = 关闭**，建议 0.01~0.03。
     *           等效阻尼力矩 = kp(130) * Gd：Gd=0.02 约等于额外加 2.6 N*m/(rad/s)，
     *           这部分是绕开 MIT 打包 kd<=5.0 上限拿到的。
     *   PX= PY= PZ=   pitch 轴在 IMU 机体系下的单位向量分量（默认 0/1/0，待实测确认）
     *
     * ★ 安全性：这套命令只能改「位置目标的微调量」，偏移被常量
     *   PITCH_IMU_TRIM_MAX(0.05 rad) 限死，且最终目标还要过 4 道钳位，
     *   所以即使轴向/符号填错，也不可能把云台推出 [-0.68, +0.04] rad。
     */
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'D')
    {
        GimbalPitch_IMUDampGain = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'X')
    {
        GimbalPitch_IMUAxisX = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'Y')
    {
        GimbalPitch_IMUAxisY = _data;
    }
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'Z')
    {
        GimbalPitch_IMUAxisZ = _data;
    }
    /* PU= 惯性稳定环角增益 (rad 目标 / rad 惯性角)
     *   trim = -(PU*theta_hp + PD*w)，theta=INS.Roll 高通后的惯性俯仰角
     *   闭环近似 theta_i = (ref + theta_base)/(1+PU)：PU=1 衰减一半，PU=3 衰减到 1/4
     *   0 = 关闭（默认）。建议 0.5 -> 1 -> 2 -> 3 逐档试，看 INS.Roll 的 sd 是否下降。
     *   ★ 若发现晃动反而变大，说明 para.pos 与 Roll 的符号关系相反，把 PU 取负号再试。 */
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'U')
    {
        GimbalPitch_IMUPosGain = _data;
    }
    /* PR= 把 pitch_ref 直接设成该值(rad)，用于受控阶跃试验
     *     例：当前 -0.3286，发 PR=-0.3086 就是抬高 0.02 rad (1.15 deg)
     *     会被夹在 [-0.68, +0.04] 内；摇杆回中时不会被覆盖。 */
    else if (g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == 'R')
    {
        GimbalPitch_SetRefDirect(_data);
    }



}

/**
  * @brief   利用UART6的空闲中断DMA，这个函数用于使能DMA
  * @param : [输入/出]
  * @return NULL
  * @retval NULL
  */
void Debug_Init(void)
{

    /*	初始化DMA通道	*/    //其实这是空闲中断的配置
    __HAL_UART_CLEAR_IDLEFLAG(Const_Debug_UART_HANDLER);
    __HAL_UART_ENABLE_IT(Const_Debug_UART_HANDLER, UART_IT_IDLE);



    uint32_t tmp1 = 0;


    tmp1 = Const_Debug_UART_HANDLER->RxState;
    if(tmp1 == HAL_UART_STATE_READY)
    {

        Const_Debug_UART_HANDLER->pRxBuffPtr = Debug_RxData;
        Const_Debug_UART_HANDLER->RxXferSize = 54;
        Const_Debug_UART_HANDLER->ErrorCode  = HAL_UART_ERROR_NONE;
        /* 打开DMA接收通道 */
        HAL_DMA_Start(Const_Debug_UART_HANDLER->hdmarx, (uint32_t)&Const_Debug_UART_HANDLER->Instance->DR, (uint32_t)Debug_RxData, 54);
        /*
         * 启动 DMA 控制器，使其将 UART 接收到的数据自动存储到 Debug_RxData 缓冲区
         * USART_CR3_DMAR 是 UART 控制寄存器 3 (CR3) 中的一个标志位，用来启用 DMA 接收请求。
         */
        SET_BIT(Const_Debug_UART_HANDLER->Instance->CR3, USART_CR3_DMAR);

    }
}

/**
  * @brief      Debug接收回调函数
  * @param      你可以自己ctrl+F查找在哪里调用的
  * @retval     当UART6接收到VOFA发来的数据，就会执行这个函数
  */
int test_lens;
void Debug_RXCallback(UART_HandleTypeDef *huart)
{
    /* 关闭DMA */
    __HAL_DMA_DISABLE(huart->hdmarx);

    /* 处理DMA中传输回来的数据 */
    int rxdatalen = Const_Debug_RX_BUFF_LEN - DMACurrentDataCounter(huart->hdmarx->Instance);
    test_lens = rxdatalen;
    if (test_lens > 0)   // 避免长度为0时无效循环
    {
        for (int i = 0; i < test_lens; i++)
        {
            vofa_set_data(Debug_RxData[i]); // 逐个字节传入VOFA解析函数
        }
        //    }
        /* 重新打开DMA */
        __HAL_DMA_SET_COUNTER(huart->hdmarx, Const_Debug_RX_BUFF_LEN);
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
}


/**
  * @brief      获取当前DMAy Streamx传输中剩余的数据单元数
  * @param      dma_stream: 指向 `DMA_Stream_TypeDef` 结构的指针，
  *             其中y可以是1或2，表示选择的DMA控制器，
  *             x可以是0到7，表示选择的DMA Stream。
  * @retval     当前DMAy Streamx传输中剩余的数据单元数。
  * @note       该函数通过读取DMA流结构体的NDTR寄存器值，获取当前DMA传输中尚未传输的数据单元数。
  *             NDTR寄存器（Number of Data to Transfer Register）存储了DMA传输剩余的数据单元数，
  *             该寄存器的值会在每次数据传输后自动递减。
  */
uint16_t DMACurrentDataCounter(DMA_Stream_TypeDef *dma_stream)
{
    /* 返回当前DMAy Streamx传输中剩余的数据单元数 */
    return ((uint16_t)(dma_stream->NDTR));
}





/**
  * @brief  用于UART6的TX的回调，重置DMA状态，让DMA继续搬运数据
  * @param huart: [输入/出]
  * @return NULL
  * @retval NULL
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    // 仅处理USART6的发送完成回调
    if (huart->Instance == Debug_Uart.Instance)
    {
        g_dma_tx_busy = 0; // 重置DMA发送状态，允许下一次打印
    }
}

