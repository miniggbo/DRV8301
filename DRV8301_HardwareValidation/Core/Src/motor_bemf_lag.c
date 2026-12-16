#include "motor_bemf_lag_impl.h"
bool motor_bemf_lag_nominal(const motor_bemf_pll_output_t *in,float cutoff,
 uint32_t clock,uint32_t period,motor_bemf_lag_output_t *out)
{
 return motor_bemf_lag_nominal_inline(in,cutoff,clock,period,out);
}
