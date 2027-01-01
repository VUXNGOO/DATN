/*
 * Include Files
 */
#if defined(MATLAB_MEX_FILE)
#include "tmwtypes.h"
#include "simstruc_types.h"
#else
#define SIMPLIFIED_RTWTYPES_COMPATIBILITY
#include "rtwtypes.h"
#undef SIMPLIFIED_RTWTYPES_COMPATIBILITY
#endif

/* %%%-SFUNWIZ_wrapper_includes_Changes_BEGIN --- EDIT HERE TO _END */
#include <math.h>
/* %%%-SFUNWIZ_wrapper_includes_Changes_END --- EDIT HERE TO _BEGIN */
#define u_width 1
#define u_1_width 1
#define y_width 1

/* %%%-SFUNWIZ_wrapper_externs_Changes_BEGIN --- EDIT HERE TO _END */
static double D_prev;
static double P_prev;
static double U_prev;
static double step_size;
static double step_dir;
static double dP_thresh_pct;

static int counter;
static int start_counter;
static int N_update;
static int N_start;
static int first_step;
/* %%%-SFUNWIZ_wrapper_externs_Changes_END --- EDIT HERE TO _BEGIN */

/*
 * Start function
 */
void MPPT_Start_wrapper(void)
{
/* %%%-SFUNWIZ_wrapper_Start_Changes_BEGIN --- EDIT HERE TO _END */
D_prev        = 0.5;
P_prev        = 0.0;
U_prev        = 0.0;
step_size     = 0.025;
step_dir      = 1.0;
dP_thresh_pct = 1.0;

counter       = 0;
start_counter = 0;
N_update      = 2500;   /* 0.25 s at Ts = 1e-4 s (>= mech settling time) */
N_start       = 10000;  /* 1.00 s at Ts = 1e-4 s (aligned with Switch Step1) */
first_step    = 1;
/* %%%-SFUNWIZ_wrapper_Start_Changes_END --- EDIT HERE TO _BEGIN */
}

/*
 * Output function -- Hill-Climbing P&O with bumpless handoff & div-by-zero guard
 */
void MPPT_Outputs_wrapper(const real_T *V_in,
                          const real_T *P_in,
                          real_T *D)
{
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_BEGIN --- EDIT HERE TO _END */
double V = V_in[0];
double P = P_in[0];

start_counter++;

if (start_counter <= N_start) {
    *D         = 0.5;
    D_prev     = 0.5;
    P_prev     = P;
    U_prev     = V;
    step_dir   = 1.0;
    counter    = 0;
    first_step = 1;
    return;
}

counter++;
if (counter >= N_update) {
    double dP = P - P_prev;
    double denom = (fabs(P_prev) > 1e-6) ? fabs(P_prev) : 1e-6;
    double dP_pct = 100.0 * fabs(dP) / denom;

    if (first_step || (dP_pct > dP_thresh_pct)) {
        if (!first_step && (dP < 0.0)) {
            step_dir = -step_dir;
        }
        first_step = 0;

        double D_new = D_prev + step_dir * step_size;
        if (D_new > 0.85) {
            D_new = 0.85;
            if (fabs(D_new - D_prev) < 1e-12) {
                step_dir = -1.0;
            }
        } else if (D_new < 0.10) {
            D_new = 0.10;
            if (fabs(D_new - D_prev) < 1e-12) {
                step_dir = 1.0;
            }
        }

        *D     = D_new;
        D_prev = D_new;
        P_prev = P;
        U_prev = V;
    } else {
        *D = D_prev;
    }
    counter = 0;
} else {
    *D = D_prev;
}
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_END --- EDIT HERE TO _BEGIN */
}
