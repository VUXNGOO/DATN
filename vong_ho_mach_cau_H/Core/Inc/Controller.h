/*
 * Controller.h
 *
 * Tang thuat toan vong kin doc lap phan cung cho he thong 1-MCU Cau H + Boost:
 *   - PI roi rac chong bao hoa tich phan (Conditional Clamping Anti-Windup)
 *   - Mo hinh Turbine Savonius + Bang tra 2D K(w, Te) bu ton hao co
 *   - Nhanh 1 Cau H: 1 kHz toc do/Turbine -> 10 kHz dong i_a (duty 10%-50% 1 chieu)
 *   - Nhanh 2 Boost: 20 Hz MPPT P&O + 4 kHz tran CV -> 40 kHz dong iL (duty <= 85%)
 *   - May trang thai SOFT_START -> RUN -> FAULT lien dong
 */

#ifndef INC_CONTROLLER_H_
#define INC_CONTROLLER_H_

#include "Config_setting.h"

/* ---------------- Bo dieu khien co so ---------------- */
typedef struct
{
    float Kp;
    float Ki;       /* Ki lien tuc [don vi dau ra / (don vi vao * s)] */
    float Ts;       /* Chu ky lay mau [s]                             */
    float I;        /* Thanh phan tich phan                           */
    float U_min;
    float U_max;
    float err_lim;
} PI_AW_Ctrl;

typedef struct
{
    float ramp_inc;
    float ramp_dec;
    float output_val;
} RAMP_Obj;

/* ---------------- Nhanh 1: Cau H (Dong co DC I) ---------------- */
typedef struct
{
    PI_AW_Ctrl     pi_speed;        /* 1 kHz: rad/s -> Ia_ref [A]             */
    PI_AW_Ctrl     pi_curr;         /* 10 kHz: A -> V_cmd [V]                 */
    RAMP_Obj       ramp_duty;       /* Ramp duty vong ho / soft-start         */

    float          turbine_w_ref;   /* Toc do dat tu khau 1/(J*s + B) [rad/s] */
    volatile float ia_ref_A;        /* Tham chieu dong (TIM3 -> TIM4)         */
    float          v_cmd_V;         /* Dien ap lenh tu PI dong [V]            */
    float          duty_cmd;        /* Duty ap dung cho TIM1 (10%-50%)        */
} HBridge_Ctrl_t;

/* ---------------- Nhanh 2: Mach Boost (May phat DC II -> Tai/Pin) ---------------- */
typedef struct
{
    PI_AW_Ctrl     pi_volt;         /* 4 kHz: tran giu ap CV -> iL_cv [A]     */
    PI_AW_Ctrl     pi_curr;         /* 40 kHz: iL -> duty_cmd (0..0.85)       */
    RAMP_Obj       ramp_iL;         /* Ramp dong cuon cam iL* [A]             */
    RAMP_Obj       ramp_duty;       /* Ramp duty vong ho / soft-start         */

    volatile float iL_ref_A;        /* Dong dat cuon cam sau CV (TIM5 -> TIM3)*/
    volatile float iL_mppt_A;       /* Dong dat tu MPPT P&O (TIM3 -> TIM5)    */
    float          duty_cmd;        /* Duty ap dung cho TIM5 (0..0.85)        */

    float          mppt_prev_power_W;
    float          mppt_dir;        /* +1.0f hoac -1.0f                       */
    uint8_t        mppt_init;
    uint8_t        mppt_use_pout;
} Boost_Ctrl_t;

/* ---------------- Bo phoi hop trang thai & bao ve lien dong ---------------- */
typedef struct
{
    uint32_t state;                 /* SYS_STATE_SOFT_START / RUN / FAULT     */
    uint32_t soft_start_ticks;
    uint32_t fault_flags;           /* Bitmask FAULT_BIT_*                    */
    uint16_t cnt_ia_oc;
    uint16_t cnt_iL_oc;
    uint16_t cnt_vout_ovp;
    uint16_t cnt_iout_oc;
    uint16_t cnt_overspeed;
} Sys_Coord_t;

/* ---------------- Ham tien ich, PI & Ramp ---------------- */
float    Ctrl_ClampFinite(float val, float lo, float hi, float fallback);
void     PI_AW_Init(PI_AW_Ctrl *p, float kp, float ki, float ts,
                    float u_min, float u_max, float err_lim);
void     PI_AW_Reset(PI_AW_Ctrl *p);
float    PI_AW_Run(PI_AW_Ctrl *p, float sp, float fb);

void     RAMP_Init(RAMP_Obj *r, float inc, float dec, float init_val);
float    RAMP_Run(RAMP_Obj *r, float target);
uint16_t Ctrl_DutyToCCR(float duty, uint16_t period_counts);

/* ---------------- Mo hinh Turbine & Bang tra 2D ---------------- */
float Turbine_LookupK(float w_rad_s, float Te_Nm);
float Turbine_Step1kHz(float *w_ref_rad_s, float vw_mps, float w_motor_rad_s,
                       float ia_fb_A, float ts);

/* ---------------- Dieu khien Cau H ---------------- */
void  HBridge_Init(HBridge_Ctrl_t *h);
void  HBridge_RunSpeed1kHz(HBridge_Ctrl_t *h, uint32_t close_loop, uint32_t sys_state,
                           float vw_mps, float w_fb_rad_s, float ia_fb_A);
float HBridge_RunCurrent10kHz(HBridge_Ctrl_t *h, uint32_t close_loop, uint32_t sys_state,
                              float duty_open_sp, float ia_fb_A, float vbus_V);

/* ---------------- Dieu khien Mach Boost ---------------- */
void  Boost_Init(Boost_Ctrl_t *b);
void  Boost_RunVoltage4kHz(Boost_Ctrl_t *b, uint32_t close_loop, uint32_t sys_state,
                           float vout_sp_V, float vout_fb_V, float iL_fb_A);
void  Boost_RunMppt20Hz(Boost_Ctrl_t *b, uint32_t close_loop, uint32_t sys_state,
                        float vrec_V, float iL_A, float vout_V, float iout_A,
                        float vout_ceil_V);
float Boost_RunCurrent40kHz(Boost_Ctrl_t *b, uint32_t close_loop, uint32_t sys_state,
                            float duty_open_sp, float iL_fb_A);

/* ---------------- Bo phoi hop trang thai ---------------- */
void SysCoord_Init(Sys_Coord_t *s);
void SysCoord_Step1kHz(Sys_Coord_t *s, uint32_t close_loop,
                       uint32_t ext_fault_flags, uint32_t fast_fault_flags,
                       uint32_t ocp_enable, float w_fb_rad_s, float ia_A,
                       float iL_A, float vout_V, float iout_A);

#endif /* INC_CONTROLLER_H_ */
