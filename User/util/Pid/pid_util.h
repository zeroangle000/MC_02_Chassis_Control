#ifndef __PID_H
#define __PID_H

#include <stdint.h>
#include "main.h"

/* PID 优化功能位掩码 */
typedef enum {
	PID_NONE           = 0x0000u,  // 无优化
	PID_DEADBAND       = 0x0001u,  // 死区
	PID_INTEGRAL_LIMIT = 0x0002u,  // 积分限幅
	PID_DERIV_MEAS     = 0x0004u,  // 微分先行
	PID_INTEGRAL_SEP   = 0x0008u,  // 积分分离
	PID_INTEGRAL_RESET = 0x0010u,  // 从有值归零并保持一定时间后清积分（含反向清积分）
	PID_ANTI_WINDUP    = 0x0020u,  // 输出饱和时冻结同向积分（抗饱和）
} PID_Improve_t;

/* PID 参数：多个 PID 实例可共用一份，改一处全部生效 */
typedef struct {
	float Kp;
	float Ki;
	float Kd;

	float OutMax;
	float OutMin;
	float IntegralLimit;       // 积分累计限幅（绝对值；<=0 时按 OutMax*0.4/Ki 自动推导）
	float IntegralZeroBand;    // 归零判定死区（<=0 时用 1e-6f）
	float IntegralSepThresh;   // 积分分离误差阈值（<=0 时不触发）
	float DeadBand;            // 误差死区（<=0 时不触发）

	uint16_t Improve;
	uint16_t IntegralZeroHold; // 归零后需保持的调用次数（如 1kHz 下 50 = 50ms；0=立即清零）
} PID_Conf_t;

/* PID 运行状态：每个被控对象一份，Conf 指向共用参数 */
typedef struct {
	const PID_Conf_t *Conf;

	float Target;
	float LastTarget;          // 上次目标值（用于检测反向清积分）
	float Actual;
	float Out;

	float Error;
	float LastError;
	float Integral;
	float LastMeasure;

	uint16_t ZeroHoldCount;    // 当前已在零区保持的计数
	uint8_t  ZeroResetArmed;   // 1=曾出现过非零值，归零后启动计时
	uint8_t  Started;          // 0=首帧（同步历史值防微分尖峰），1=正常运行
} PID_t;

void PID_Init (PID_t *p, const PID_Conf_t *conf);
void PID_Clear_Integral (PID_t *p);
void PID_Update (PID_t *p);

#endif
