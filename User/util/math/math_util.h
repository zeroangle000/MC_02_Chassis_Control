#ifndef MATH_H_
#define MATH_H_

#include "main.h"

#define Pi         3.1415926535f

float Math_Uint_to_Float (uint32_t x_in, float x_max, float x_min, uint8_t bits);

uint16_t Math_Float_to_Uint (float x_in, float x_min, float x_max, uint8_t bits);

float Math_Angle_to_pi (float angle);

#endif