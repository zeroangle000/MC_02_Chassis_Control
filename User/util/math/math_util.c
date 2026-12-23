#include "math_util.h"
#include <stdint.h>
#include <math.h>

/**
 * 该函数可以将uint转换成float形，兼容1，2，4字节，以及一些其他情况如12位
 * 其中x_in代表输入的原始数据
 * x_max代表设定输出范围的上限
 * x_min代表设定输出范围下限
 * bits代表输入数值的位数
 */

float Math_Uint_to_Float (uint32_t x_in, float x_max, float x_min, uint8_t bits)
{
    /*判断条件，不满足返回下限值*/
    if (bits == 0u || bits > 32u || x_max <= x_min)
    {
        return x_min;
    }

    /*计算相应转换的位数，对应的整数是多少，如16位65535*/
    uint32_t max_in = (bits == 32u) ? 0xFFFFFFFFu : ((1u << bits) - 1u);

    //防止输入超过范围
    if (x_in > max_in)   
    {
        x_in = max_in;
    }

    float x_out = ((float)x_in * (x_max - x_min) / (float)max_in) + x_min;    //将输入位的无符号整型范围，映射在设定好的浮点型范围

    return x_out;
}

/**
 * 该函数可以将浮点型转化为16位无符号整型
 * 这里与上面函数不同的是，这里规定的是输入float的范围
 */

uint16_t Math_Float_to_Uint (float x_in, float x_min, float x_max, uint8_t bits)
{
    if (bits == 0u || bits > 16u || x_max <= x_min) { return 0u; }

    if (x_in < x_min) { x_in = x_min; }
    else if (x_in > x_max) { x_in = x_max; }

    uint32_t max_int = (1u << bits) - 1u;

    return (uint16_t)((x_in - x_min) * (float)max_int / (x_max - x_min));
}

/**
 * 该函数是将角度范围转换在-pi到pi之间
 */

float Math_Angle_to_pi (float angle)
{
    const float two_pi = 2.0f * Pi;

    angle = fmodf (angle, two_pi);                   //将角度映射到0-2pi之间

    /*再次映射到-pi到pi*/
    
    if (angle >  Pi)  { angle -= two_pi; }
    if (angle <= -Pi) { angle += two_pi; }

    return angle;

}