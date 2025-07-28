#ifndef ANALYTIC_IKIN_H
#define ANALYTIC_IKIN_H
#ifndef __cplusplus
#include "main.h"
#endif
#define _GNU_SOURCE
#include<stdio.h>
#include<stdlib.h>
#include<string.h>
#include<math.h>
#include<complex.h>
#include<time.h>
#include<omp.h>
#include "libcomm/defs/coordinates.h"
#include "libcomm/util/linalg.h"
#include <float.h>
#pragma omp simd

// Define Constants =============================================================================
// //#define DEBUG
// DH Parameters | units of cm
#define LSH 33.3 // 0.333     // Shoulder                       | d1
#define LS 31.6  // 0.316     // ls                             | d3
#define LW 38.4  // 0.384     // lw                             | d5
#define LF 10.7  // 0.107     // End-Effector to tip (flange)   | d7
#define LE 8.25  // 0.0825    // de                             | a5
#define LEW 8.80 // 0.088     // End-Effector to wrist          | a7

#define LOS 32.6591 //8706887849 // sqrt((LS * LS) + (LE * LE)) // | d3_off
#define LOW 39.2762 //3327153458 // sqrt((LW * LW) + (LE * LE)) // | d5_off

#define SEA 0.25537 //561488738186 // fatan2(LE, LS)
#define WEA 0.21162 //680876562978 // fatan2(LE, LW)

#define SIN_SEA 0.25260 //88595714487
#define COS_SEA 0.96756 //84803
#define SIN_WEA 0.21005 //069256422768
#define COS_WEA 0.97769 //04962989506

// Joint angle limits | units of radians --------------------------------------------------------
#define J1_LIM 2.8973 // +/- | 132.0 degrees
#define J2_LIM 1.7628 // +/- | 86.7 degrees
#define J3_LIM 2.8973 // +/- | 143.1 degrees

#define J4_MIN -3.0718 // -157.6 degrees
#define J4_MAX -0.0698 // -3.80 degrees
#define J5_LIM 2.8973 // +/- | 142.9 degrees

#define J6_MIN -0.0175 // 48.8 degrees
#define J6_MAX 3.7525 // 241.2 degrees

#define J7_LIM 2.8973 // +/- | 154.2 degrees

// Define the granularity for the joint angles and positions
#define EPS_CKIN 1e-6 // CKIN granularity
#define EPS_IKIN 1e-3 // IKIN granularity

#define M_2PI 6.28318530    //717958647693

#define Z_MIN (LS * sin(SEA + M_PI_2 - J2_LIM))
#define R_SC sqrt((LOS * LOS) - (Z_MIN * Z_MIN)) // Radius of the Sliced Circle in the slicing plane

#define N_GIMBALS 6

// GLOBAL VARIABLES ------------------------------------------------------------------------------

// unsigned int ELBOW_POINTS = 100;
// unsigned int REAL_EP; //= ELBOW_POINTS/2U; // We only really need to calculate half due to the symmetry

// double *v_vals0; //[REAL_EP];
// double *v_vals1; //[REAL_EP];
// double *u_vals; //[ELBOW_POINTS];
// double *v_vals; //[ELBOW_POINTS];

// AUXILIARY STRUCTS -----------------------------------------------------------------------------

// NBT Frame
typedef struct {
    vector_t *NT;
    vector_t *NS;
    vector_t *T;
    vector_t *BS;
    vector_t *BT;
} fs_nbt_t;

// Joint Positions
typedef struct {
    vector_t P1;
    vector_t *P2;
    vector_t *P3;//P3 is the elbow
    vector_t *P4;
    vector_t *P5; //P5 is the wrist
    vector_t P6;
    vector_t P7;
} ckin_t;

// Joint Angles
typedef struct {
    double *J1;
    double *J2;
    double *J3;
    double *J4;
    double *J5;
    double *J6;
    double *J7;
} ikin_t;

// Main Struct
typedef struct {
    ckin_t ckin;
    ikin_t ikin;
} ickin_t;

// Global Variables
// ckin_t ckin;
// ikin_t ikin;
// fs_nbt_t fs_nbt;

// MAKE TRIG LUTS -------------------------------------------------------------------------------

#define DEG_TO_INDEX(x) ((int)(x * (TABLE_SIZE / M_2PI)) % TABLE_SIZE)

// #define TABLE_SIZE 2000
// static double sin_table[TABLE_SIZE];
// static double cos_table[TABLE_SIZE];
// static double atan_table[TABLE_SIZE];

// static inline double fsin(double angle) 
// {
//     return sin_table[DEG_TO_INDEX(angle)];
// }

// static inline double fcos(double angle) 
// {
//     return cos_table[DEG_TO_INDEX(angle)];
// }

// MATH FUNCTIONS ==============================================================================
/* Portable sign function ----------------------------------------------------------- */
#ifdef __cplusplus
template<typename T>
static inline int sgn(T x) { return (x < 0) ? -1 : 1; }
#else  /* C (C11) */
static inline int sgn_int(int x)       { return (x < 0) ? -1 : 1; }
static inline int sgn_double(double x) { return (x < 0) ? -1 : 1; }
#define sgn(x) _Generic((x), \
        int: sgn_int, \
        double: sgn_double\
    )(x)
#endif

static inline int compare(const void *a, const void *b) 
{
    return (*(double *)a > *(double *)b) - (*(double *)a < *(double *)b);
}

// Function to clip a value between a minimum and maximum
static inline double clip(double x, int min, int max) 
{
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

// Function to truncate the vector components to the min desired granularity
static inline vector_t vec_well(vector_t v) 
{
    if (fabs(v.x) <= EPS_CKIN) v.x = 0.0;
    if (fabs(v.y) <= EPS_CKIN) v.y = 0.0;
    if (fabs(v.z) <= EPS_CKIN) v.z = 0.0;
    return v;
}

// Function to check if a number is inside a range
static inline double in_range(double x, double min, double max) 
{
    /*
    *  Summary:
    *  Checks if a number is within a specified range.
    * 
    * Parameters:
    * - x: The number to check.
    * - min: The minimum value of the range.
    * - max: The maximum value of the range.
    * 
    * Returns:
    * - The number itself if it is within the range [min, max].
    * - NaN if the number is outside the range.
    */
    return ((x > min) && (x < max)) ? x : NAN;
}

// Function to compute the floor modulus
static inline double  mod_floor(double a, double b) 
{
    return (a - (b * floor(a / b)));
}
static inline double get_poloidal_angle(vector_t v)
{
    return atan2(v.z, sqrt((v.x * v.x) + (v.y * v.y)) - LEW);
    // return atan2(sqrt((v.x * v.x) + (v.y * v.y)) - LEW, v.z);
}
// Implementation of the quatric equation
static inline void quatric_solver(double C0, double C1, double C2, double C3, double C4, double *roots) 
{
    /*
    *  Summary:
    *  Solves a cubic equation of the form C0 + C1*x + C2*x^2 + C3*x^3 = 0.
    * 
    * Parameters:
    * - C0: Constant term.
    * - C1: Coefficient of x.
    * - C2: Coefficient of x^2.
    * - C3: Coefficient of x^3.
    * - C4: Coefficient of x^4.
    * - roots: Array to store the roots of the equation.
    */
    
    if (fabs(C4) < EPS_CKIN)  // OJO : Might need to rethink this tolerance in the future
    {
        fprintf(stderr, "C4 cannot be zero for a quartic equation.\n");
        exit(1);
    }
    
    // Normalize Coefficients
    double p = C3 / C4;
    double q = C2 / C4;
    double r = C1 / C4;
    double s = C0 / C4;

    double sq_root_6 = sqrt(6.0);
    double sq_root_6_24 = sq_root_6 / 24.0;

    double x0 = -p / 4.0;
    double x1 = p * p;
    double x2 = (3.0 * x1) - (8.0 * q);
    double x3 = (x1 * p) - (4.0 * p * q) + (8.0 * r);
    double x4 = ((108.0 * x3 * x3)
                 - (x2 * x2 * x2)
                 - (9.0 * x2 
                    * (
                        (3.0 * x1 * x1) 
                        - (16.0 * q * x1) 
                        - (256.0 * s) 
                        + (64.0 * p * r)
                       )
                    )
                );
    double x5 = (6.0 * x1) - (16.0 * q);
    double x6 = (12.0 * s) + (q * q) - (3.0 * p * r);

    _Complex double x7, x8, x9, x10, x11, root;
    x7 = cpow(x4 + csqrt((x4 * x4) - (262144.0 * x6 * x6 * x6)), 1.0 / 3.0);
    x8 = (64.0 * x6 / x7) + x7;
    x9 = csqrt(x5 + x8);
    x10 = (12.0 * sq_root_6 * x3) / x9;
    x11 = (2.0 * x5) - x8;
            
    // We only care about real roots for the IKIN algorithm, so we can ignore complex roots
    // If you need complex roots then you can modify the code to handle complex numbers accordingly

    root = x0 - (sq_root_6_24 * csqrt(x11 + x10)) - (sq_root_6_24 * x9);
    roots[0] = (cimag(root) <= EPS_CKIN) ? creal(root) : NAN; // Validate real root

    root = x0 + (sq_root_6_24 * csqrt(x11 + x10)) - (sq_root_6_24 * x9);
    roots[1] = (cimag(root) <= EPS_CKIN) ? creal(root) : NAN; // Validate real root

    root = x0 - (sq_root_6_24 * csqrt(x11 - x10)) + (sq_root_6_24 * x9);
    roots[2] = (cimag(root) <= EPS_CKIN) ? creal(root) : NAN; // Validate real root

    root = x0 + (sq_root_6_24 * csqrt(x11 - x10)) + (sq_root_6_24 * x9);
    roots[3] = (cimag(root) <= EPS_CKIN) ? creal(root) : NAN; // Validate real root

}

// Function to compute the eigenvectors of a symmetric 2x2 matrix
static inline matrix_t stable_sym_eig2x2(double A, double B, double C)
{
    /*
    *  Summary:
    *  Computes the eigenvalues and eigenvectors of a symmetric 2x2 matrix.
    *  
    *  | A  B |
    *  | B  C |
    * 
    * Parameters:
    * - A: The (0,0) element of the matrix.
    * - B: The (0,1) and (1,0) elements of the matrix (off-diagonal).
    * - C: The (1,1) element of the matrix.
    * 
    * Returns:
    * - A matrix_t containing the eigenvectors as columns.
    * - The returned matrix has 0-padding to make it a 3x3 matrix.
    * - We don't return the eigenvalues because we only need the eigenvectors for the IKIN algorithm.
    * - If you need the eigenvalues I suggest passing them by reference through the function parameters.
    */
    
    // Initialize the eigenvectors matrix
    matrix_t eigvecs;
    eigvecs.x_prime = (vector_t){0.0, 0.0, 0.0};
    eigvecs.y_prime = (vector_t){0.0, 0.0, 0.0};
    eigvecs.z_prime = (vector_t){0.0, 0.0, 0.0};

    vector_t vec = {0.0, 0.0, 0.0}; // Temporary vector for eigenvector calculations
    double norm, sgn_det;

    // Compute trace and discriminant
    double trace = (A + C);
    // OJO : Discriminant (always >= 0 for symmetric real matrix)
    double discrim = sqrt(((A - C) * (A - C)) + (4.0 * B * B));

    // Eigenvalues
    double lambda1 = (trace - discrim) / 2.0;
    double lambda2 = (trace + discrim) / 2.0;

    // Special case: A == C and B == 0, eigenvectors are arbitrary
    if ((fabs(A - C) <= EPS_CKIN) && (fabs(B) <= EPS_CKIN)) {
        eigvecs.x_prime = (vector_t){0.0, 1.0, 0.0};
        eigvecs.y_prime = (vector_t){1.0, 0.0, 0.0};
        eigvecs.z_prime = (vector_t){0.0, 0.0, 0.0}; // just to keep the structure 3x3
        return eigvecs;
    }

    // Compute eigenvectors
    // Compute the eigenvectors
    if (fabs(B) > EPS_CKIN)
    {
        // eigenvector corresponding to lambda1 |e1>
        norm = sqrt((B * B) + ((lambda1 - A) * (lambda1 - A)));
        eigvecs.x_prime.x = B / norm;
        eigvecs.x_prime.y = (lambda1 - A) / norm;

        // eigenvector corresponding to lambda2 |e2>
        norm = sqrt((B * B) + ((lambda2 - A) * (lambda2 - A)));
        eigvecs.y_prime.x = B / norm;
        eigvecs.y_prime.y = (lambda2 - A) / norm;
    }
    else if (fabs(A - lambda1) > fabs(C - lambda1)) 
    {
        eigvecs.x_prime.x = 1.0;
        eigvecs.x_prime.y = 0.0;

        eigvecs.y_prime.x = 0.0;
        eigvecs.y_prime.y = 1.0;
    } 
    else 
    {
        eigvecs.x_prime.x = 0.0;
        eigvecs.x_prime.y = 1.0;

        eigvecs.y_prime.x = 1.0;
        eigvecs.y_prime.y = 0.0;
    }

    // Ensure that the handedness of the eigenvectors is correct
    // This isn't strictly necessary for the IKIN algorithm, but it's nice
    // We can do this by checking the determinant of the matrix formed by the eigenvectors
    sgn_det = (eigvecs.x_prime.x * eigvecs.y_prime.y) - (eigvecs.x_prime.y * eigvecs.y_prime.x);
    eigvecs.y_prime.x *= sgn_det;
    eigvecs.y_prime.y *= sgn_det;

    return eigvecs;

}

// Function to compute a linear space array
static inline void linspace(double *arr, double start, double end, int num_points, int endpoint) 
{

    if (num_points == 1) 
    {
        arr[0] = start;
        return;
    }

    double step = (endpoint) ? (end - start) / (num_points - 1) : (end - start) / num_points;
    for (int i = 0; i < num_points; i++) 
    {
        arr[i] = start + (step * i);
    }

    return;
}

// Function to compute the parametric equation of a torus
static inline vector_t torus(double u, double v) {
    return (vector_t){
        (LEW + LOW * cos(v)) * cos(u),
        (LEW + LOW * cos(v)) * sin(u),
        LOW * sin(v),
    };
}

// Function for wrist curve
static inline vector_t wrist_curve_fun(double u) 
{
    return (vector_t){
        LEW * cos(u),
        LEW * sin(u),
        0
    };
}

static inline void _init_mem_(ickin_t *ickin, double *v_vals0, double *v_vals1, double *u_vals, double *v_vals, fs_nbt_t *fs_nbt, int ELBOW_POINTS)
{
    int REAL_EP = ELBOW_POINTS/2U;
    // Allocate memory for the global variables
    v_vals0 = (double *)malloc(REAL_EP * sizeof(double));
    v_vals1 = (double *)malloc(REAL_EP * sizeof(double));
    u_vals = (double *)malloc(ELBOW_POINTS * sizeof(double));
    v_vals = (double *)malloc(ELBOW_POINTS * sizeof(double));

    // Allocate memory for the CKIN struct
    ickin->ckin.P2 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    ickin->ckin.P3 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    ickin->ckin.P4 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    ickin->ckin.P5 = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));

    // Allocate memory for the IKIN struct
    ickin->ikin.J1 = (double *)malloc(ELBOW_POINTS * sizeof(double));
    ickin->ikin.J2 = (double *)malloc(ELBOW_POINTS * sizeof(double));
    ickin->ikin.J3 = (double *)malloc(ELBOW_POINTS * sizeof(double));
    ickin->ikin.J4 = (double *)malloc(ELBOW_POINTS * sizeof(double));
    ickin->ikin.J5 = (double *)malloc(ELBOW_POINTS * sizeof(double));
    ickin->ikin.J6 = (double *)malloc(ELBOW_POINTS * sizeof(double));
    ickin->ikin.J7 = (double *)malloc(ELBOW_POINTS * sizeof(double));

    // Allocate memory for the NBT Frame struct
    fs_nbt->NT = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    fs_nbt->NS = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    fs_nbt->T = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    fs_nbt->BS = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));
    fs_nbt->BT = (vector_t *)malloc(ELBOW_POINTS * sizeof(vector_t));

    return;
}

static inline void _free_mem_(ickin_t *ickin, double *v_vals0, double *v_vals1, double *u_vals, double *v_vals, fs_nbt_t *fs_nbt)
{
    // Free memory for the global variables
    free(v_vals0);
    free(v_vals1);
    free(u_vals);
    free(v_vals);

    // Free memory for the CKIN struct
    free(ickin->ckin.P2);
    free(ickin->ckin.P3);
    free(ickin->ckin.P4);
    free(ickin->ckin.P5);

    // Free memory for the IKIN struct
    free(ickin->ikin.J1);
    free(ickin->ikin.J2);
    free(ickin->ikin.J3);
    free(ickin->ikin.J4);
    free(ickin->ikin.J5);
    free(ickin->ikin.J6);
    free(ickin->ikin.J7);

    // Free memory for the NBT Frame struct
    free(fs_nbt->NT);
    free(fs_nbt->NS);
    free(fs_nbt->T);
    free(fs_nbt->BS);
    free(fs_nbt->BT);

    return;
}

#ifdef __cplusplus
extern "C" {
#endif

bool get_ikin(vector_t endf, quaternion_t q, ickin_t *ickin, fs_nbt_t *fs_nbt, double *u_vals, double *v_vals, double *v_vals0, double *v_vals1, int variation, int ELBOW_POINTS);

#ifdef __cplusplus
} // extern "C"
#endif
#endif


