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
#define y_1_width 1

/* %%%-SFUNWIZ_wrapper_externs_Changes_BEGIN --- EDIT HERE TO _END */
static const double w_bp[12] =
{200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300};

static const double Te_bp[8] =
{0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.14, 0.16};

static const double K_table[12][8] =
{
    {1.1899, 1.0874, 1.0549, 1.0416, 1.0336, 1.0287, 1.0237, 1.0187},
    {1.2662, 1.1168, 1.0766, 1.0583, 1.0460, 1.0390, 1.0326, 1.0262},
    {1.3650, 1.1491, 1.0991, 1.0754, 1.0606, 1.0505, 1.0414, 1.0323},
    {1.4880, 1.1884, 1.1278, 1.0945, 1.0739, 1.0617, 1.0503, 1.0389},
    {1.6267, 1.2407, 1.1578, 1.1171, 1.0899, 1.0751, 1.0592, 1.0433},
    {1.7946, 1.3090, 1.1970, 1.1396, 1.1077, 1.0906, 1.0700, 1.0494},
    {1.9056, 1.3486, 1.2227, 1.1593, 1.1259, 1.1042, 1.0818, 1.0594},
    {2.0166, 1.3882, 1.2484, 1.1790, 1.1441, 1.1178, 1.0936, 1.0694},
    {2.1276, 1.4278, 1.2741, 1.1987, 1.1623, 1.1314, 1.1054, 1.0794},
    {2.2386, 1.4674, 1.2998, 1.2184, 1.1805, 1.1450, 1.1172, 1.0894},
    {2.3496, 1.5070, 1.3255, 1.2381, 1.1987, 1.1586, 1.1290, 1.0994},
    {2.4606, 1.5466, 1.3512, 1.2578, 1.2169, 1.1722, 1.1408, 1.1094}
};

/* Clamped bilinear interpolation -- prevents out-of-bounds memory access */
static double lookup2D_linear(double w, double Te)
{
    int i, j;

    if (w < w_bp[0])   w  = w_bp[0];
    if (w > w_bp[11])  w  = w_bp[11];
    if (Te < Te_bp[0]) Te = Te_bp[0];
    if (Te > Te_bp[7]) Te = Te_bp[7];

    for (i = 0; i < 10; i++) {
        if (w <= w_bp[i + 1]) {
            break;
        }
    }
    for (j = 0; j < 6; j++) {
        if (Te <= Te_bp[j + 1]) {
            break;
        }
    }

    double w1 = w_bp[i];
    double w2 = w_bp[i + 1];
    double t1 = Te_bp[j];
    double t2 = Te_bp[j + 1];

    double Kw1 = K_table[i][j]     + (K_table[i + 1][j]     - K_table[i][j])     * (w - w1) / (w2 - w1);
    double Kw2 = K_table[i][j + 1] + (K_table[i + 1][j + 1] - K_table[i][j + 1]) * (w - w1) / (w2 - w1);
    double K   = Kw1 + (Kw2 - Kw1) * (Te - t1) / (t2 - t1);

    return K;
}
/* %%%-SFUNWIZ_wrapper_externs_Changes_END --- EDIT HERE TO _BEGIN */

/*
 * Output function
 */
void Torque_loss_compensation_Outputs_wrapper(const real_T *Te,
                                              const real_T *speed_elec,
                                              real_T *T_L,
                                              real_T *K)
{
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_BEGIN --- EDIT HERE TO _END */
double K_val = lookup2D_linear(fabs(*speed_elec), fabs(*Te));
*T_L = (*Te) / K_val;
*K   = K_val;
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_END --- EDIT HERE TO _BEGIN */
}