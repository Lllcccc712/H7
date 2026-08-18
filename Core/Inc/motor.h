#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32h7xx_hal_conf.h"
#include "stm32h7xx_hal.h"
#include "fdcan.h"
#include <stdint.h>
#include <stdbool.h>
#include "stm32h7xx_hal_fdcan.h"

#define M2006_RATIO 36.0f
#define M3508_RATIO 19.0f
#define USE_DJ 1
#define M2006_NUM 4
#define M3508_NUM 4
#define USE_DJNUM (M2006_NUM + M3508_NUM)
#define Zero_Distance   100

#define PIDPOS  0   // 位置式 PID
#define PIDINC  1   // 增量式 PID

typedef enum
{
    DJ_Disable = 0,  /* 关:transmit 0current */
    DJ_RPM = 1,      /*速度mode*/
    DJ_Position = 2, /*位置mode*/
    DJ_Zero = 3,     /*寻零mode*/
    DJ_Current = 4,  /*电流/扭矩*/
} DJmotor_mode_t;

typedef struct
{
    volatile int16_t current_raw;  // 直接设置电流
    volatile float angle_deg;      // 输出角度，degree
    volatile int16_t speed_rpm;    // valSet：输出轴rpm;vaLNow：转子rpm（原始反馈）
    volatile float current_A;      // 反馈电流，A
    volatile int16_t PulseRead;    // rawencoder pulse
    volatile int16_t PulseGap;     // pulse delta
    volatile int32_t PulseTotal;   // accumulated pulse
    volatile int8_t temperature_C; //
} DJmotorVal;

typedef struct
{
    uint16_t PulsePerRound;   // 8191
    float Gear_ratio;         // mechanism ratio
    float Reduction_ratio;    // motor reducer ratio
    uint32_t ParamID;         // CAN receive ID base
    int16_t CurrentLimit_raw; // output current limit，raw
} DJmotorParam;

typedef struct
{
    int32_t pulseLock;
    int32_t zeroCnt;
    int32_t GapCnt;
} DJmotorArgum;

typedef struct 
{   uint32_t lastRxTime;
    uint32_t stuckCount;
    uint32_t timeoutCount;
}DJmotorError;

typedef struct
{
    bool RPMLimitFlag;
    bool PosAngleLimitFlag;
    bool PosRPMFlag;
    bool CurrentLimitFlag;        // degree
    float MaxAngle_deg;           // degree
    float MinAngle_deg;           // rmp
    int16_t SpeedRPMLimit;        // rpm
    int32_t PosRPMLimit;          // rpm
    int16_t ZeroRPMLimit;         // rpm
    int16_t ZeroCurrentLimit_raw; // raw
    bool IsLooseStuck;
} DJmotorLimit;

typedef struct
{
    bool IsSetZero;    // 是否已设置零点（是否处于寻零状态）
    bool Overtimeflag; // 通信超时标志
    bool StuckFlag;    // 堵转标志
    bool ZeroFlag;     // 寻零完成标志
} DJmotorStatus;

typedef struct
{
    float Kp;            // 比例系数
    float Ki;            // 积分系数
    float Kd;            // 微分系数

    float SetVal;       // 目标值（设定值）
    float CurVal;       // 当前值（反馈值）

    float integral;      // 积分累加值（位置式用）
    float prevError;     // 上一次误差（微分项/增量式用）
    float output;        // 当前输出值（可选）
} PIDType;

typedef struct
{
    float posKp; // 位置环 Kp
    float posKi; // 位置环 Ki
    float posKd; // 位置环 Kd

    float velKp; // 速度环 Kp
    float velKi; // 速度环 Ki
    float velKd; // 速度环 Kd
} DJmotorPID;

typedef struct
{
    uint8_t ID;
    volatile bool Begin;              // true运行MoDE：false失能
    volatile DJmotor_mode_t MODE_Set;  // DJDisable即失能（发O电流
    volatile DJmotor_mode_t MODE_Cur; // 实际运行模式，任务层可读

    DJmotorParam param;
    DJmotorVal valSet;
    DJmotorVal valNow;
    DJmotorVal valPre;
    DJmotorStatus statusFlag;
    DJmotorLimit limit;
    DJmotorArgum argum;
    DJmotorError error;
    PIDType posPID;
    PIDType velPID;
} DJMotor, *DJMotorPointer;

#if USE_DJ
extern DJMotor DJmotor[USE_DJNUM];

void DJmotor_Init(void);
void DJmotor_Func(void);
void DJmotor_Receive(FDCAN_RxHeaderTypeDef Rxheader, uint8_t *Rx_data);
void DJmotor_PID_Relogd(DJMotorPointer motor, DJmotorPID pid_reload);

#endif
#endif /*__MOTOR_H*/