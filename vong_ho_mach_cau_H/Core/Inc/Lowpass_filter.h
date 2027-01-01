/*
 * Lowpass_filter.h
 *
 * Bo loc thong thap bac 1 dang IIR roi rac:
 *   Heso_out = 1 / (1 + 2*pi*fc*Ts), Heso_in = 1 - Heso_out
 */

#ifndef INC_LOWPASS_FILTER_H_
#define INC_LOWPASS_FILTER_H_

#define LPF_PI 3.14159265358979323846f

#if defined(__GNUC__)
  #define LPF_INLINE static inline __attribute__((always_inline))
#else
  #define LPF_INLINE static inline
#endif

typedef struct
{
    float Heso_in;
    float Heso_out;
    float Vout_k1;
    float Vout;
} LOWPASSFILTER;

static inline void LOWPASSFILTER_Init(LOWPASSFILTER *v)
{
    v->Heso_in  = 1.0f;
    v->Heso_out = 0.0f;
    v->Vout_k1  = 0.0f;
    v->Vout     = 0.0f;
}

static inline void LOWPASSFILTER_SetCutoffFreq(LOWPASSFILTER *v,
                                               float sampleTime,
                                               float cutoffFreq)
{
    v->Heso_out = 1.0f / (1.0f + sampleTime * 2.0f * LPF_PI * cutoffFreq);
    v->Heso_in  = 1.0f - v->Heso_out;
}

LPF_INLINE float LOWPASSFILTER_Run(LOWPASSFILTER *v, float input)
{
    v->Vout    = v->Heso_in * input + v->Heso_out * v->Vout_k1;
    v->Vout_k1 = v->Vout;
    return v->Vout;
}

#endif /* INC_LOWPASS_FILTER_H_ */
