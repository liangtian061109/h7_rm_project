#include "power_limit.h"
#include <stdint.h>
#include <stddef.h>
#include <math.h>

#define pi 3.1415926f
#define Power_Limit_I (20.0f / 16384.0f) /* 电流换算系数：20A 对应 1.0 原始值 */
#define Power_Limit_W (2*pi/ 60.0f) /* 转速换算系数：2000rpm 对应 1.0 原始值 */
float Power_Limit_Apply(const Power_Limit_s *power, float out_raw[4],
                        const float rpm_out[4], float *p_out) {
    if(power == NULL || out_raw == NULL || rpm_out == NULL)
    {
        return 1.0f;
    }

         /* 1. 一次循环累加四轮的 I²、I·ω、ω² */
         
        float sum_i2 = 0.0f;
        float sum_w2 = 0.0f;
        float sum_wi = 0.0f;

        for(uint8_t j=0;j<4;j++)
        {
           const float current = out_raw[j] * Power_Limit_I;
           const float speed = rpm_out[j] * Power_Limit_W;

            sum_i2 += current * current;
            sum_w2 += speed * speed;
            sum_wi += current * speed;

        }

         /* 2. 计算二次方程系数与预测总功率 */
        const float a = power->K2 * sum_i2;
        const float b = power->K0 * sum_wi;
        const float p_i = power->K1 * sum_w2 + power->p_static;
        const float p = a + b + p_i;

        
        if(p_out != NULL)
        {
            *p_out = p;
        }

         /* 没超功率上限，或电流接近 0，直接不缩放 */
        if(p <= power->p_limit || a < 1e-6f)
        {
            return 1.0f;
        }

          /* 3. 解 a·s² + b·s + c = 0 求统一缩放系数 s ∈ [0, 1] */
        const float c = p_i -power->p_limit;
        const float disc = (b * b) - (4.0f * a * c);

        float s = 0.0f;
        if(disc >= 0.0f)
        {
            s = (-b + sqrtf(disc)) / (2.0f * a);
            if(s <0.0f)
            {
                s =0.0f;
            }
            else if(s > 1.0f)
            {
                s = 1.0f;
            }
        }
        /* 4. 四轮统一乘以同一个缩放系数 s */
            for (uint8_t i = 0; i < 4; i++)
             {
                out_raw[i] *= s;
                }

                return s;
        
    
}