#include "main.h"
#include "pid_util.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/**
- 复位 PID 运行状态（不修改 Kp/Ki/Kd 与限幅配置）
 */
void PID_Init (PID_t *p, const PID_Conf_t *conf)
{
	if (p == NULL) { return; }

	p -> Conf           = conf;

	p -> Target         = 0.0f;
	p -> LastTarget     = 0.0f;
	p -> Actual         = 0.0f;
	p -> Out            = 0.0f;
	p -> Error          = 0.0f;
	p -> LastError      = 0.0f;
	p -> Integral       = 0.0f;
	p -> LastMeasure    = 0.0f;
	p -> ZeroHoldCount  = 0u;
	p -> ZeroResetArmed = 0u;
	p -> Started        = 0u;
}

/**
- 手动清零积分项（停机、急停、切模式时调用）
 */
void PID_Clear_Integral (PID_t *p)
{
	if (p == NULL) { return; }

	p -> Integral = 0.0f;
}

/**
- 执行一次 PID 位置式更新
 */
void PID_Update (PID_t *p)
{
	if (p == NULL || p -> Conf == NULL || !isfinite (p -> Target) || !isfinite (p -> Actual)) { return; }

	const PID_Conf_t *conf = p -> Conf;

	const uint16_t imp = conf -> Improve;   // 缓存到局部寄存器，减少结构体重复访存
	float error        = p -> Target - p -> Actual;
	float err_pd       = error;
	float d_term       = 0.0f;
	uint8_t in_deadband = 0u;
	uint8_t skip_int    = 0u;

	/* 首帧同步历史值，防止上电或复位第一拍产生微分冲击 */
	if (p -> Started == 0u)
	{
		p -> Error       = error;
		p -> LastError   = error;
		p -> LastMeasure = p -> Actual;
		p -> LastTarget  = p -> Target;
		p -> Started     = 1u;
	}
	else
	{
		p -> LastError = p -> Error;
		p -> Error     = error;
	}

	/* 死区：只杀 P 和 D，不动积分 */
	if ((imp & PID_DEADBAND) != 0u && conf -> DeadBand > 0.0f)
	{
		if (fabsf (error) < conf -> DeadBand)
		{
			err_pd      = 0.0f;
			in_deadband = 1u;
		}
	}

	/* 微分项：支持微分先行与标准误差微分 */
	if (in_deadband == 0u)
	{
		if ((imp & PID_DERIV_MEAS) != 0u)
		{
			d_term = conf -> Kd * (p -> LastMeasure - p -> Actual);
		}
		else
		{
			d_term = conf -> Kd * (p -> Error - p -> LastError);
		}
	}

	/* 积分清零、抗饱和与限幅 */
	if (conf -> Ki <= 0.0f)
	{
		p -> Integral = 0.0f;
	}
	else
	{
		/* 从有值变为 0 并保持 IntegralZeroHold 拍后清零积分；目标反向立即清零 */
		if ((imp & PID_INTEGRAL_RESET) != 0u)
		{
			float zero_band = (conf -> IntegralZeroBand > 0.0f) ? conf -> IntegralZeroBand : 1e-6f;
			if (fabsf (p -> Target) <= zero_band)
			{
				if (p -> ZeroResetArmed != 0u)
				{
					if (p -> ZeroHoldCount < conf -> IntegralZeroHold)
					{
						p -> ZeroHoldCount++;
					}
					if (p -> ZeroHoldCount >= conf -> IntegralZeroHold)
					{
						p -> Integral = 0.0f;
						skip_int      = 1u;
					}
				}
			}
			else
			{
				if ((p -> LastTarget * p -> Target) < 0.0f)
				{
					p -> Integral = 0.0f;
				}
				p -> ZeroResetArmed = 1u;
				p -> ZeroHoldCount  = 0u;
			}
		}

		if (skip_int == 0u)
		{
			/* 积分分离：大误差时清零积分，防过冲 */
			if ((imp & PID_INTEGRAL_SEP) != 0u &&
			    conf -> IntegralSepThresh > 0.0f &&
			    fabsf (p -> Error) > conf -> IntegralSepThresh)
			{
				p -> Integral = 0.0f;
			}
			else
			{
				float cand_int = p -> Integral + p -> Error;

				/* 条件积分抗饱和：输出已超限且积分同向时冻结积分 */
				if ((imp & PID_ANTI_WINDUP) != 0u && (conf -> OutMax > conf -> OutMin))
				{
					float cand_out  = conf -> Kp * err_pd + conf -> Ki * cand_int + d_term;
					uint8_t sat_pos = (uint8_t)((cand_out > conf -> OutMax) && (p -> Error > 0.0f));
					uint8_t sat_neg = (uint8_t)((cand_out < conf -> OutMin) && (p -> Error < 0.0f));

					if (sat_pos == 0u && sat_neg == 0u)
					{
						p -> Integral = cand_int;
					}
				}
				else
				{
					p -> Integral = cand_int;
				}

				/* 积分限幅（自动限幅仅在超限时才做浮点除法，正常运行时零除法开销） */
				if ((imp & PID_INTEGRAL_LIMIT) != 0u)
				{
					if (conf -> IntegralLimit > 0.0f)
					{
						if (p -> Integral >  conf -> IntegralLimit) { p -> Integral =  conf -> IntegralLimit; }
						if (p -> Integral < -conf -> IntegralLimit) { p -> Integral = -conf -> IntegralLimit; }
					}
					else if (conf -> OutMax > conf -> OutMin)
					{
						float max_i_out = fmaxf (fabsf (conf -> OutMax), fabsf (conf -> OutMin)) * 0.40f;
						float i_out     = conf -> Ki * p -> Integral;
						if (i_out >  max_i_out) { p -> Integral =  max_i_out / conf -> Ki; }
						if (i_out < -max_i_out) { p -> Integral = -max_i_out / conf -> Ki; }
					}
				}
			}
		}
	}

	p -> Out = conf -> Kp * err_pd
	         + conf -> Ki * p -> Integral
	         + d_term;

	/* 输出限幅 */
	if (conf -> OutMax > conf -> OutMin)
	{
		if (p -> Out > conf -> OutMax) { p -> Out = conf -> OutMax; }
		if (p -> Out < conf -> OutMin) { p -> Out = conf -> OutMin; }
	}

	/* 末尾再更新历史测量值与历史目标值 */
	p -> LastMeasure = p -> Actual;
	p -> LastTarget  = p -> Target;
}