/*
 * Controller.c
 *
 * Thuat toan vong kin hop nhat 1-MCU (Cau H + Boost) doc lap thanh ghi HAL:
 *   - Savonius Turbine Cp(lambda) + Bang tra 2D K(w, Te)
 *   - Cascade PI Conditional Clamping Anti-Windup cho Cau H (10%-50% 1 chieu) & Boost (<= 85%)
 *   - Khoi dong mem 0.7 s (duty khac 0) -> ban giao em (bumpless) sang vong kin RUN
 *   - MPPT P&O tren iL* co tran CV bumpless (mac dinh 54 V sac pin 48 V)
 *   - May trang thai SOFT_START -> RUN -> FAULT lien dong
 */

#include "Controller.h"
#include <math.h>

/* ===== Bang tra 2D K(w, Te) bu ton hao co (12x8) ===== */
static const float kWbp[12] = {
    200.0f, 300.0f, 400.0f, 500.0f, 600.0f, 700.0f,
    800.0f, 900.0f, 1000.0f, 1100.0f, 1200.0f, 1300.0f
};

static const float kTeBp[8] = {
    0.02f, 0.04f, 0.06f, 0.08f, 0.10f, 0.12f, 0.14f, 0.16f
};

static const float kTableK[12][8] = {
    {1.1899f, 1.0874f, 1.0549f, 1.0416f, 1.0336f, 1.0287f, 1.0237f, 1.0187f},
    {1.2662f, 1.1168f, 1.0766f, 1.0583f, 1.0460f, 1.0390f, 1.0326f, 1.0262f},
    {1.3650f, 1.1491f, 1.0991f, 1.0754f, 1.0606f, 1.0505f, 1.0414f, 1.0323f},
    {1.4880f, 1.1884f, 1.1278f, 1.0945f, 1.0739f, 1.0617f, 1.0503f, 1.0389f},
    {1.6267f, 1.2407f, 1.1578f, 1.1171f, 1.0899f, 1.0751f, 1.0592f, 1.0433f},
    {1.7946f, 1.3090f, 1.1970f, 1.1396f, 1.1077f, 1.0906f, 1.0700f, 1.0494f},
    {1.9056f, 1.3486f, 1.2227f, 1.1593f, 1.1259f, 1.1042f, 1.0818f, 1.0594f},
    {2.0166f, 1.3882f, 1.2484f, 1.1790f, 1.1441f, 1.1178f, 1.0936f, 1.0694f},
    {2.1276f, 1.4278f, 1.2741f, 1.1987f, 1.1623f, 1.1314f, 1.1054f, 1.0794f},
    {2.2386f, 1.4674f, 1.2998f, 1.2184f, 1.1805f, 1.1450f, 1.1172f, 1.0894f},
    {2.3496f, 1.5070f, 1.3255f, 1.2381f, 1.1987f, 1.1586f, 1.1290f, 1.0994f},
    {2.4606f, 1.5466f, 1.3512f, 1.2578f, 1.2169f, 1.1722f, 1.1408f, 1.1094f}
};

static CTRL_HOT_FN float absf_fast(float v)
{
    return (v >= 0.0f) ? v : -v;
}

static CTRL_HOT_FN int is_finite_f(float v)
{
    return (v >= -1.0e20f) && (v <= 1.0e20f);
}

CTRL_HOT_FN float Ctrl_ClampFinite(float val, float lo, float hi, float fallback)
{
    if (!is_finite_f(val)) return fallback;
    if (val > hi) return hi;
    if (val < lo) return lo;
    return val;
}

CTRL_HOT_FN uint16_t Ctrl_DutyToCCR(float duty, uint16_t period_counts)
{
    if (!is_finite_f(duty) || (duty <= 0.0f)) return 0u;
    if (duty >= 1.0f) return period_counts;
    return (uint16_t)((duty * (float)period_counts) + 0.5f);
}

/* ==================== PI Conditional Clamping Anti-Windup ================== */
void PI_AW_Init(PI_AW_Ctrl *p, float kp, float ki, float ts,
                float u_min, float u_max, float err_lim)
{
    p->Kp      = kp;
    p->Ki      = ki;
    p->Ts      = ts;
    p->U_min   = u_min;
    p->U_max   = u_max;
    p->err_lim = err_lim;
    p->I       = 0.0f;
}

void PI_AW_Reset(PI_AW_Ctrl *p)
{
    p->I = 0.0f;
}

CTRL_HOT_FN float PI_AW_Run(PI_AW_Ctrl *p, float sp, float fb)
{
    float err;
    float u_raw;

    if (!is_finite_f(sp) || !is_finite_f(fb))
    {
        return Ctrl_ClampFinite(p->I, p->U_min, p->U_max, 0.0f);
    }

    err   = Ctrl_ClampFinite(sp - fb, -p->err_lim, p->err_lim, 0.0f);
    u_raw = (p->Kp * err) + p->I;

    /* Chi tich phan khi chua bao hoa hoac sai so dang keo ra khoi bien bao hoa */
    if (((u_raw < p->U_max) || (err < 0.0f)) &&
        ((u_raw > p->U_min) || (err > 0.0f)))
    {
        p->I  = Ctrl_ClampFinite(p->I + (p->Ki * p->Ts * err), p->U_min, p->U_max, 0.0f);
        u_raw = (p->Kp * err) + p->I;
    }

    return Ctrl_ClampFinite(u_raw, p->U_min, p->U_max, 0.0f);
}

/* ================================ Ramp ===================================== */
void RAMP_Init(RAMP_Obj *r, float inc, float dec, float init_val)
{
    r->ramp_inc   = (inc > 0.0f) ? inc : 0.0f;
    r->ramp_dec   = (dec > 0.0f) ? dec : 0.0f;
    r->output_val = init_val;
}

CTRL_HOT_FN float RAMP_Run(RAMP_Obj *r, float target)
{
    if (!is_finite_f(target)) return r->output_val;

    if (target > r->output_val)
    {
        r->output_val += r->ramp_inc;
        if (r->output_val > target) r->output_val = target;
    }
    else if (target < r->output_val)
    {
        r->output_val -= r->ramp_dec;
        if (r->output_val < target) r->output_val = target;
    }
    return r->output_val;
}

/* ================= Mo hinh Savonius Turbine + Bang tra 2D ================== */
float Turbine_LookupK(float w_rad_s, float Te_Nm)
{
    int i;
    int j;
    float w  = Ctrl_ClampFinite(w_rad_s, kWbp[0], kWbp[11], kWbp[0]);
    float te = Ctrl_ClampFinite(Te_Nm,   kTeBp[0], kTeBp[7], kTeBp[0]);

    for (i = 0; i < 10; i++)
    {
        if (w <= kWbp[i + 1]) break;
    }
    for (j = 0; j < 6; j++)
    {
        if (te <= kTeBp[j + 1]) break;
    }

    float w1 = kWbp[i];
    float w2 = kWbp[i + 1];
    float t1 = kTeBp[j];
    float t2 = kTeBp[j + 1];

    float denom = (w2 - w1) * (t2 - t1);
    float num   = (kTableK[i][j]         * (w2 - w) * (t2 - te)) +
                  (kTableK[i + 1][j]     * (w - w1) * (t2 - te)) +
                  (kTableK[i][j + 1]     * (w2 - w) * (te - t1)) +
                  (kTableK[i + 1][j + 1] * (w - w1) * (te - t1));

    return (denom > 1.0e-9f) ? (num / denom) : 1.0f;
}

float Turbine_Step1kHz(float *w_ref_rad_s, float vw_mps, float w_motor_rad_s,
                       float ia_fb_A, float ts)
{
    float vw      = Ctrl_ClampFinite(vw_mps, 0.0f, TURBINE_VW_MAX_MPS, TURBINE_VW_INIT_MPS);
    float wm      = Ctrl_ClampFinite(w_motor_rad_s, 0.0f, MOTOR_W_MAX_RAD_S, 0.0f);
    float w_v     = wm / TURBINE_GEAR_VIRTUAL;
    float t_tur_v = 0.0f;

    if (vw >= TURBINE_VW_MIN_MPS)
    {
        float lam      = (w_v * TURBINE_RADIUS_M) / vw;
        float lam_eval = (lam < 0.05f) ? 0.05f : lam;
        float inv_li   = (1.0f / lam_eval) - 0.035f;
        float cp       = (TURBINE_C1 * ((TURBINE_C2 * inv_li) - TURBINE_C4) *
                          expf(TURBINE_C5 * inv_li)) + (TURBINE_C6 * lam);
        float p_m      = 0.5f * TURBINE_RHO_AIR * TURBINE_AREA_M2 * vw * vw * vw *
                         Ctrl_ClampFinite(cp, 0.0f, 0.35f, 0.0f);
        /* Giu mo-men khoi dong tinh trong vung lam < 0.4 de tranh ket rotor o ~200 rpm */
        float t_start  = 0.5f * TURBINE_RHO_AIR * TURBINE_AREA_M2 * TURBINE_RADIUS_M * vw * vw * 0.15f;
        float t_tur    = (w_v > 1.0f) ? (p_m / w_v) : t_start;

        if ((lam < 0.4f) && (t_tur < t_start))
        {
            t_tur = t_start;
        }
        t_tur_v = t_tur / TURBINE_GEAR_VIRTUAL;
    }

    /* Bu ton hao co hoc: Te = Kt * |Ia| -> tra bang 2D -> T_m = Te / K */
    {
        float te_Nm = MOTOR_KT_NM_PER_A * absf_fast(ia_fb_A);
        float k_val = Turbine_LookupK(wm, te_Nm);
        float t_m   = (k_val > 0.5f) ? (te_Nm / k_val) : te_Nm;
        float dw    = (ts / MOTOR_J_KGM2) * (t_tur_v - t_m - (MOTOR_B_NMS * (*w_ref_rad_s)));

        *w_ref_rad_s = Ctrl_ClampFinite((*w_ref_rad_s) + dw, 0.0f, MOTOR_W_MAX_RAD_S, 0.0f);
    }

    return *w_ref_rad_s;
}

/* ============================= Nhanh 1: Cau H ============================== */
void HBridge_Init(HBridge_Ctrl_t *h)
{
    float v_max = (1.0f - (2.0f * HBRIDGE_DUTY_MIN_F)) * HBRIDGE_VBUS_INIT_V;

    PI_AW_Init(&h->pi_speed, PI_HBRIDGE_SPD_KP, PI_HBRIDGE_SPD_KI, SPEED_TS,
               0.0f, MOTOR_IA_MAX_A, MOTOR_W_MAX_RAD_S);
    PI_AW_Init(&h->pi_curr, PI_HBRIDGE_CURR_KP, PI_HBRIDGE_CURR_KI, HBRIDGE_CURR_TS,
               0.0f, v_max, MOTOR_IA_MAX_A);
    RAMP_Init(&h->ramp_duty, HBRIDGE_OPENLOOP_RAMP_STEP, HBRIDGE_OPENLOOP_RAMP_STEP, HBRIDGE_DUTY_IDLE_F);

    h->turbine_w_ref = 0.0f;
    h->ia_ref_A      = 0.0f;
    h->v_cmd_V       = 0.0f;
    h->duty_cmd      = HBRIDGE_DUTY_IDLE_F;
}

void HBridge_RunSpeed1kHz(HBridge_Ctrl_t *h, uint32_t close_loop, uint32_t sys_state,
                          float vw_mps, float w_fb_rad_s, float ia_fb_A)
{
    if (sys_state == SYS_STATE_FAULT)
    {
        PI_AW_Reset(&h->pi_speed);
        h->turbine_w_ref = 0.0f;
        h->ia_ref_A      = 0.0f;
        return;
    }

    /* Vong ho hoac SOFT_START: bam em trang thai thuc de chuyen 0 -> 1 khong sut dong */
    if ((sys_state == SYS_STATE_SOFT_START) || (close_loop == 0u))
    {
        float ia_track   = Ctrl_ClampFinite(ia_fb_A, 0.0f, MOTOR_IA_MAX_A, 0.0f);
        h->turbine_w_ref = Ctrl_ClampFinite(w_fb_rad_s, 0.0f, MOTOR_W_MAX_RAD_S, 0.0f);
        h->pi_speed.I    = ia_track;
        h->ia_ref_A      = ia_track;
        return;
    }

    {
        float w_target = Turbine_Step1kHz(&h->turbine_w_ref, vw_mps, w_fb_rad_s, ia_fb_A, SPEED_TS);
        h->ia_ref_A    = PI_AW_Run(&h->pi_speed, w_target, w_fb_rad_s);
    }
}

CTRL_HOT_FN float HBridge_RunCurrent10kHz(HBridge_Ctrl_t *h, uint32_t close_loop, uint32_t sys_state,
                                          float duty_open_sp, float ia_fb_A, float vbus_V)
{
    float vbus  = Ctrl_ClampFinite(vbus_V, 5.0f, 100.0f, HBRIDGE_VBUS_INIT_V);
    float v_max = (1.0f - (2.0f * HBRIDGE_DUTY_MIN_F)) * vbus;
    float duty;

    if (sys_state == SYS_STATE_FAULT)
    {
        PI_AW_Reset(&h->pi_curr);
        h->ramp_duty.output_val = HBRIDGE_DUTY_IDLE_F;
        h->v_cmd_V              = 0.0f;
        h->duty_cmd             = HBRIDGE_DUTY_IDLE_F;
        return HBRIDGE_DUTY_IDLE_F;
    }

    h->pi_curr.U_max = v_max;
    h->pi_curr.U_min = 0.0f;

    if ((sys_state == SYS_STATE_SOFT_START) || (close_loop == 0u))
    {
        float target = (close_loop != 0u) ? HBRIDGE_DUTY_INIT_F : duty_open_sp;
        float cmd    = Ctrl_ClampFinite(target, HBRIDGE_DUTY_MIN_F, HBRIDGE_DUTY_MAX_F, HBRIDGE_DUTY_INIT_F);
        float v_open;

        if ((sys_state == SYS_STATE_SOFT_START) && (ia_fb_A > (MOTOR_IA_MAX_A - 1.0f)))
        {
            cmd = HBRIDGE_DUTY_IDLE_F; /* Han dong mem <= 15 A luc khoi dong */
        }

        duty   = Ctrl_ClampFinite(RAMP_Run(&h->ramp_duty, cmd),
                                  HBRIDGE_DUTY_MIN_F, HBRIDGE_DUTY_MAX_F, HBRIDGE_DUTY_IDLE_F);
        v_open = Ctrl_ClampFinite((1.0f - (2.0f * duty)) * vbus, 0.0f, v_max, 0.0f);

        h->pi_curr.I = v_open;
        h->v_cmd_V   = v_open;
        h->duty_cmd  = duty;
        return duty;
    }

    /* Vong kin RUN: PI dong -> dien ap V_cmd -> duty bu 1 chieu [10%, 50%] */
    h->v_cmd_V  = PI_AW_Run(&h->pi_curr, h->ia_ref_A, ia_fb_A);
    duty        = 0.5f - (h->v_cmd_V / (2.0f * vbus));
    duty        = Ctrl_ClampFinite(duty, HBRIDGE_DUTY_MIN_F, HBRIDGE_DUTY_MAX_F, HBRIDGE_DUTY_IDLE_F);
    h->duty_cmd = duty;
    return duty;
}

/* ============================= Nhanh 2: Boost ============================== */
void Boost_Init(Boost_Ctrl_t *b)
{
    PI_AW_Init(&b->pi_volt, PI_BOOST_VOLT_KP, PI_BOOST_VOLT_KI, BOOST_VOLT_TS,
               0.0f, BOOST_IL_MAX_A, 30.0f);
    PI_AW_Init(&b->pi_curr, PI_BOOST_CURR_KP, PI_BOOST_CURR_KI, BOOST_CURR_TS,
               BOOST_DUTY_MIN_F, BOOST_DUTY_MAX_F, BOOST_IL_MAX_A);
    RAMP_Init(&b->ramp_iL, BOOST_IL_RAMP_INC_40KHZ, BOOST_IL_RAMP_DEC_40KHZ, 0.0f);
    RAMP_Init(&b->ramp_duty, BOOST_OPENLOOP_RAMP_STEP, BOOST_OPENLOOP_RAMP_STEP, 0.0f);

    b->iL_ref_A          = 0.0f;
    b->iL_mppt_A         = 0.0f;
    b->duty_cmd          = 0.0f;
    b->mppt_prev_power_W = 0.0f;
    b->mppt_dir          = 1.0f;
    b->mppt_init         = 0u;
    b->mppt_use_pout     = 0u;
}

CTRL_HOT_FN void Boost_RunVoltage4kHz(Boost_Ctrl_t *b, uint32_t close_loop, uint32_t sys_state,
                                      float vout_sp_V, float vout_fb_V, float iL_fb_A)
{
    float sp = Ctrl_ClampFinite(vout_sp_V, 0.0f, BOOST_VOUT_MAX_SET_V, BOOST_VOUT_SET_INIT_V);

    if (sys_state == SYS_STATE_FAULT)
    {
        PI_AW_Reset(&b->pi_volt);
        b->iL_ref_A = 0.0f;
        return;
    }

    if ((sys_state == SYS_STATE_SOFT_START) || (close_loop == 0u))
    {
        float iL_track = Ctrl_ClampFinite(iL_fb_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
        b->pi_volt.I   = iL_track;
        b->iL_ref_A    = iL_track;
        return;
    }

    /* MPPT P&O kem tran CV bumpless: chong windup PI ap khi i_mppt < i_cv */
    {
        float i_mppt = Ctrl_ClampFinite(b->iL_mppt_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
        if (vout_fb_V >= (sp - 0.5f))
        {
            float i_cv = PI_AW_Run(&b->pi_volt, sp, vout_fb_V);
            if (i_mppt < i_cv)
            {
                b->iL_ref_A  = i_mppt;
                b->pi_volt.I = i_mppt;
            }
            else
            {
                b->iL_ref_A = i_cv;
            }
        }
        else
        {
            b->pi_volt.I = i_mppt;
            b->iL_ref_A  = i_mppt;
        }
    }
}

void Boost_RunMppt20Hz(Boost_Ctrl_t *b, uint32_t close_loop, uint32_t sys_state,
                       float vrec_V, float iL_A, float vout_V, float iout_A,
                       float vout_ceil_V)
{
    uint8_t use_pout;
    float   p_now;
    float   iL_ref_now;
    float   iL_act;
    float   i_cap;

    if ((sys_state != SYS_STATE_RUN) || (close_loop == 0u))
    {
        b->mppt_init         = 0u;
        b->mppt_dir          = 1.0f;
        b->mppt_prev_power_W = 0.0f;
        b->iL_mppt_A         = Ctrl_ClampFinite(iL_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
        return;
    }

    /* Khoa duoi ap (va NaN): may phat chua len ap -> giu 0 A, khong bam 85% ham rotor */
    if (!(vrec_V >= BOOST_MPPT_VREC_MIN_V))
    {
        b->mppt_init         = 0u;
        b->mppt_dir          = 1.0f;
        b->mppt_prev_power_W = 0.0f;
        b->iL_mppt_A         = 0.0f;
        return;
    }

    iL_ref_now = Ctrl_ClampFinite(b->iL_ref_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
    iL_act     = Ctrl_ClampFinite(iL_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
    i_cap      = ((iL_ref_now < iL_act) ? iL_ref_now : iL_act) + 0.5f;
    if (i_cap > BOOST_IL_MAX_A) i_cap = BOOST_IL_MAX_A;

    use_pout = (iout_A > 0.02f) ? 1u : 0u;
    p_now    = (use_pout != 0u) ? (vout_V * iout_A) : (vrec_V * iL_act);
    p_now    = Ctrl_ClampFinite(p_now, 0.0f, 5000.0f, 0.0f);

    if (b->mppt_init == 0u)
    {
        float i_start        = (iL_act > 0.3f) ? iL_act : 0.3f;
        b->mppt_prev_power_W = p_now;
        b->mppt_dir          = 1.0f;
        b->mppt_use_pout     = use_pout;
        b->iL_mppt_A         = Ctrl_ClampFinite(i_start + BOOST_MPPT_STEP_A, 0.0f, i_cap, 0.3f);
        b->mppt_init         = 1u;
        return;
    }

    /* Dong bo nguong CV [sp - 0.5 V, sp]: chi chan MPPT khi cham tran hoac CV dang kep dong */
    if ((vout_V >= vout_ceil_V) ||
        ((vout_V >= (vout_ceil_V - 0.5f)) && (iL_ref_now < (b->iL_mppt_A - 0.01f))))
    {
        float i_next = (b->iL_mppt_A < iL_ref_now) ? b->iL_mppt_A : iL_ref_now;
        if (vout_V >= vout_ceil_V)
        {
            i_next -= BOOST_MPPT_STEP_A;
        }
        b->iL_mppt_A         = Ctrl_ClampFinite(i_next, 0.0f, i_cap, 0.0f);
        b->mppt_dir          = -1.0f;
        b->mppt_prev_power_W = p_now;
        b->mppt_use_pout     = use_pout;
        return;
    }

    /* Chi cap nhat moc mppt_prev_power_W khi |dP| > deadband de cong don do giam cham */
    if (use_pout != b->mppt_use_pout)
    {
        b->mppt_use_pout     = use_pout;
        b->mppt_prev_power_W = p_now;
    }
    else
    {
        float dP = p_now - b->mppt_prev_power_W;
        if (dP < -BOOST_MPPT_DEADBAND_W)
        {
            b->mppt_dir          = -b->mppt_dir;
            b->mppt_prev_power_W = p_now;
        }
        else if (dP > BOOST_MPPT_DEADBAND_W)
        {
            b->mppt_prev_power_W = p_now;
        }
    }

    b->iL_mppt_A = Ctrl_ClampFinite(b->iL_mppt_A + (b->mppt_dir * BOOST_MPPT_STEP_A),
                                    0.0f, i_cap, 0.0f);
    if (b->iL_mppt_A <= 0.0f)
    {
        b->mppt_dir = 1.0f; /* Khong treo o 0 A khi gio quay tro lai */
    }
}

CTRL_HOT_FN float Boost_RunCurrent40kHz(Boost_Ctrl_t *b, uint32_t close_loop, uint32_t sys_state,
                                        float duty_open_sp, float iL_fb_A)
{
    float duty;

    if (sys_state == SYS_STATE_FAULT)
    {
        PI_AW_Reset(&b->pi_curr);
        PI_AW_Reset(&b->pi_volt);
        b->ramp_iL.output_val   = 0.0f;
        b->ramp_duty.output_val = 0.0f;
        b->duty_cmd             = 0.0f;
        return 0.0f;
    }

    if ((sys_state == SYS_STATE_SOFT_START) || (close_loop == 0u))
    {
        float target = (close_loop != 0u) ? BOOST_DUTY_INIT_F : duty_open_sp;
        float cmd    = Ctrl_ClampFinite(target, BOOST_DUTY_MIN_F, BOOST_DUTY_MAX_F, BOOST_DUTY_INIT_F);

        if ((sys_state == SYS_STATE_SOFT_START) && (iL_fb_A > BOOST_IL_MAX_A))
        {
            cmd = 0.0f;
        }

        duty = Ctrl_ClampFinite(RAMP_Run(&b->ramp_duty, cmd),
                                BOOST_DUTY_MIN_F, BOOST_DUTY_MAX_F, 0.0f);

        b->ramp_iL.output_val = Ctrl_ClampFinite(iL_fb_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
        b->pi_curr.I          = duty;
        b->duty_cmd           = duty;
        return duty;
    }

    {
        float iL_ref = Ctrl_ClampFinite(b->iL_ref_A, 0.0f, BOOST_IL_MAX_A, 0.0f);
        float iL_cmd = RAMP_Run(&b->ramp_iL, iL_ref);
        if ((iL_cmd <= 0.0f) && (iL_ref <= 0.0f))
        {
            PI_AW_Reset(&b->pi_curr);
            b->duty_cmd = 0.0f;
            return 0.0f;
        }
        duty        = Ctrl_ClampFinite(PI_AW_Run(&b->pi_curr, iL_cmd, iL_fb_A),
                                       BOOST_DUTY_MIN_F, BOOST_DUTY_MAX_F, 0.0f);
        b->duty_cmd = duty;
    }
    return duty;
}

/* ==================== Bo phoi hop & bao ve lien dong ======================= */
void SysCoord_Init(Sys_Coord_t *s)
{
    s->state            = SYS_STATE_SOFT_START;
    s->soft_start_ticks = 0u;
    s->fault_flags      = 0u;
    s->cnt_ia_oc        = 0u;
    s->cnt_iL_oc        = 0u;
    s->cnt_vout_ovp     = 0u;
    s->cnt_iout_oc      = 0u;
    s->cnt_overspeed    = 0u;
}

static uint32_t check_trip(uint16_t *cnt, int cond, uint32_t bit)
{
    if (cond != 0)
    {
        if (++(*cnt) >= FAULT_TRIP_COUNT)
        {
            *cnt = FAULT_TRIP_COUNT;
            return bit;
        }
    }
    else
    {
        *cnt = 0u;
    }
    return 0u;
}

void SysCoord_Step1kHz(Sys_Coord_t *s, uint32_t close_loop,
                       uint32_t ext_fault_flags, uint32_t fast_fault_flags,
                       uint32_t ocp_enable, float w_fb_rad_s, float ia_A,
                       float iL_A, float vout_V, float iout_A)
{
    uint32_t new_faults = fast_fault_flags;

    new_faults |= check_trip(&s->cnt_overspeed, (absf_fast(w_fb_rad_s) > FAULT_W_MAX_RAD_S), FAULT_BIT_OVERSPEED);

    if ((close_loop != 0u) || (ocp_enable != 0u))
    {
        new_faults |= check_trip(&s->cnt_vout_ovp, (vout_V > FAULT_VOUT_MAX_V), FAULT_BIT_BOOST_OVP);
    }
    else
    {
        s->cnt_vout_ovp = 0u;
    }

    if (ocp_enable != 0u)
    {
        new_faults |= check_trip(&s->cnt_ia_oc,   (absf_fast(ia_A) > FAULT_IA_MAX_A), FAULT_BIT_HBRIDGE_OC);
        new_faults |= check_trip(&s->cnt_iL_oc,   (iL_A > FAULT_IL_MAX_A),            FAULT_BIT_BOOST_IL_OC);
        new_faults |= check_trip(&s->cnt_iout_oc, (iout_A > FAULT_IOUT_MAX_A),        FAULT_BIT_BOOST_IOUT_OC);
    }
    else
    {
        s->cnt_ia_oc   = 0u;
        s->cnt_iL_oc   = 0u;
        s->cnt_iout_oc = 0u;
    }

    if ((ext_fault_flags == 0u) && (s->state == SYS_STATE_FAULT) && (new_faults == 0u))
    {
        s->fault_flags      = 0u;
        s->soft_start_ticks = 0u;
        s->state            = SYS_STATE_SOFT_START;
        return;
    }

    s->fault_flags = ext_fault_flags | new_faults;
    if (s->fault_flags != 0u)
    {
        s->state            = SYS_STATE_FAULT;
        s->soft_start_ticks = 0u;
        return;
    }

    if (s->state == SYS_STATE_SOFT_START)
    {
        if (++s->soft_start_ticks >= SOFT_START_TICKS_1KHZ)
        {
            s->state = SYS_STATE_RUN;
        }
    }
}
