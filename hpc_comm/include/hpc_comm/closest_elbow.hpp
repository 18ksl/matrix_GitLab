#pragma once

/*
 * closest_elbow.hpp — reusable helper to choose the Panda elbow-configuration
 *
 * Given the current 7-DoF joint vector (q_now) and the current end-effector pose
 * (position in cm and quaternion orientation), analytic_ikin is evaluated for
 * every elbow variation (0 … ELBOW_POSITIONS-1).  The index whose solution is
 * closest in L1 joint-space distance to q_now is returned.  If all variations
 * fail, 0 is returned.
 *
 * The function keeps its scratch buffers in static storage so that successive
 * calls incur no heap churn; therefore it is cheap to invoke at every send to
 * the cluster.
 */

#include <cmath>
#include <cstdlib>
#include <cstring>
#include "constants.hpp"
// extern "C" {
#include "libcomm/util/analytic_ikin.h"   // provides get_ikin & kinematic types
// }


// #ifndef ELBOW_POSITIONS
// #define ELBOW_POSITIONS 8U
// #endif

// -------------------------------------------------------------------------------------------------
static inline int find_closest_elbow(const double q_now[7],   // current joint state
                                     vector_t    ee_pos_cm,  // EE position in centimetres
                                     quaternion_t ee_quat)   // EE orientation (w,x,y,z)
{
    /* Allocate scratch buffers only once to avoid heap churn */
    static ickin_t  ickin  = {0};
    static fs_nbt_t fs_nbt = {0};
    static double  *u_vals   = nullptr,
                    *v_vals   = nullptr,
                    *v_vals0  = nullptr,
                    *v_vals1  = nullptr;
    static unsigned int allocated_variations = 0;

    if (allocated_variations != ELBOW_POSITIONS) {
        /* (Re)allocate on first call or when ELBOW_POSITIONS changes */
        if (allocated_variations) {
            free(ickin.ikin.J1); free(ickin.ikin.J2); free(ickin.ikin.J3);
            free(ickin.ikin.J4); free(ickin.ikin.J5); free(ickin.ikin.J6); free(ickin.ikin.J7);

            /* free CKIN / fs_nbt memory */
            free(ickin.ckin.P2); free(ickin.ckin.P3); free(ickin.ckin.P4); free(ickin.ckin.P5);
            free(fs_nbt.NT); free(fs_nbt.NS); free(fs_nbt.T); free(fs_nbt.BS); free(fs_nbt.BT);

            free(u_vals); free(v_vals); free(v_vals0); free(v_vals1);
        }

        ickin.ikin.J1 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J2 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J3 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J4 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J5 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J6 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J7 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));

        /* CKIN arrays (joint positions for each variation) */
        ickin.ckin.P2 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        ickin.ckin.P3 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        ickin.ckin.P4 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        ickin.ckin.P5 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));

        /* fs_nbt basis vectors */
        fs_nbt.NT = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.NS = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.T  = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.BS = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.BT = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));

        u_vals   = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        v_vals   = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        v_vals0  = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        v_vals1  = (double*)malloc(ELBOW_POSITIONS * sizeof(double));

        allocated_variations = ELBOW_POSITIONS;
    }

    double best_err = 1e9;
    int    best_idx = 0;

    for (unsigned int v = 0; v < ELBOW_POSITIONS; ++v) {
        /* get_ikin returns FALSE when the solution is valid */
        if ( get_ikin(ee_pos_cm, ee_quat,
                       &ickin, &fs_nbt,
                       u_vals, v_vals, v_vals0, v_vals1,
                       v, ELBOW_POSITIONS) ) {
            printf("[closest_elbow] Variation %u: IK failed\n", v);
            continue;   // IK failed for this variation
        }

        if (std::isnan(ickin.ikin.J1[v])) {
            printf("[closest_elbow] Variation %u: IK result is NaN\n", v);
            continue;   // Marked invalid inside get_ikin
        }

        double err = 0.0;
        err += std::fabs(q_now[0] - ickin.ikin.J1[v]);
        err += std::fabs(q_now[1] - ickin.ikin.J2[v]);
        err += std::fabs(q_now[2] - ickin.ikin.J3[v]);
        err += std::fabs(q_now[3] - ickin.ikin.J4[v]);
        err += std::fabs(q_now[4] - ickin.ikin.J5[v]);
        err += std::fabs(q_now[5] - ickin.ikin.J6[v]);
        err += std::fabs(q_now[6] - ickin.ikin.J7[v]);

        // printf("[closest_elbow] Variation %u: error = %f\n", v, err);

        if (err < best_err) {
            best_err = err;
            best_idx = static_cast<int>(v);
            // printf("[closest_elbow] Variation %u is new best (err = %f)\n", v, err);
        }
    }

    printf("[closest_elbow] Selected best_idx = %d with error = %f\n", best_idx, best_err);
    return best_idx;   // 0 if every variation failed
} 