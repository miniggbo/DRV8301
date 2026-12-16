#ifndef FOC_MATH_H
#define FOC_MATH_H
typedef struct { float alpha, beta; } AlphaBeta;
typedef struct { float d, q; } DQ;
typedef struct { float a, b, c; } ThreePhase;
void foc_clarke_transform(float a, float b, float c, AlphaBeta *out);
void foc_park_transform(float alpha, float beta, float angle, DQ *out);
void foc_inv_park_transform(float d, float q, float angle, AlphaBeta *out);
void foc_inv_clarke_transform(float alpha, float beta, ThreePhase *out);
void foc_park_transform_sincos(float alpha, float beta, float sine, float cosine, DQ *out);
void foc_inv_park_transform_sincos(float d, float q, float sine, float cosine, AlphaBeta *out);
#endif
