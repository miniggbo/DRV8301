#include "foc_math.h"
#include <math.h>
void foc_clarke_transform(float a, float b, float c, AlphaBeta *out)
{
  (void)c;
  out->alpha = a;
  out->beta = (a + 2.0f * b) / sqrtf(3.0f);
}
void foc_park_transform(float alpha, float beta, float angle, DQ *out)
{
  const float sine = sinf(angle), cosine = cosf(angle);
  foc_park_transform_sincos(alpha, beta, sine, cosine, out);
}
void foc_park_transform_sincos(float alpha, float beta, float sine, float cosine, DQ *out)
{
  out->d = alpha * cosine + beta * sine;
  out->q = -alpha * sine + beta * cosine;
}
void foc_inv_park_transform(float d, float q, float angle, AlphaBeta *out)
{
  const float sine = sinf(angle), cosine = cosf(angle);
  foc_inv_park_transform_sincos(d, q, sine, cosine, out);
}
void foc_inv_park_transform_sincos(float d, float q, float sine, float cosine, AlphaBeta *out)
{
  out->alpha = d * cosine - q * sine;
  out->beta = d * sine + q * cosine;
}
void foc_inv_clarke_transform(float alpha, float beta, ThreePhase *out)
{
  out->a = alpha;
  out->b = (-alpha + sqrtf(3.0f) * beta) / 2.0f;
  out->c = (-alpha - sqrtf(3.0f) * beta) / 2.0f;
}
