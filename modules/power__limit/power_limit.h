#ifndef POWER_LIMIT_H
#define POWER_LIMIT_H

typedef struct {
  float K0;
  float K1;
  float K2;
  float p_static;
  float p_limit;
} Power_Limit_s;

float Power_Limit_Apply(const Power_Limit_s *power, float out_raw[4],
                        const float rpm_out[4], float *p_out);

#endif /* POWER_LIMIT_H */
