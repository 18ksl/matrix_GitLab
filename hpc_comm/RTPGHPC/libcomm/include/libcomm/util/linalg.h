/**
 * @file linalg.h
 * @author
 * @brief Vector operations header file
 * @version 0.1
 * @date 2024-06-24
 *
 * @copyright Copyright (c) 2024
 *
 * Set of basic operations for vector matrix manipulation
 *
 */

#ifndef _VECTORS_H_
#define _VECTORS_H_
#define _GNU_SOURCE
#include "libcomm/defs/coordinates.h"
#include <math.h>
#include <complex.h>
#include <immintrin.h> // For AVX/SSE intrinsics (SIMD operations)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define M_2PI 6.28318530

// Performance optimization macros
#define ALIGN32 __attribute__((aligned(32)))                      // Align data to 32-byte boundary for AVX
#define FORCE_INLINE __attribute__((always_inline)) static inline // Force function inlining
#define LIKELY(x) __builtin_expect(!!(x), 1)                      // Branch prediction hint for likely case
#define UNLIKELY(x) __builtin_expect(!!(x), 0)                    // Branch prediction hint for unlikely case

typedef union ALIGN32
{
    __m256d avx[2][2];
    double data[4][4];
} Matrix4d;

typedef union ALIGN32
{
    __m256d avx[2][2];
    double data[6][6];
} Matrix6d;


typedef double mat3x3_t[3][3];
typedef double mat4x4_t[4][4];
typedef double vec7d_t[7];

/**
 * @brief Get the norm of a vector
 *
 * @param vec vector to normalize
 * @return double norm of vector
 */
static inline double vec_norm(vector_t vec)
{
    return sqrt(vec.x * vec.x + vec.y * vec.y + vec.z * vec.z);
}

/**
 * @brief Normalize a vector
 *
 * @param vec position vector to normalize
 * @return normalized position vector
 */
static inline vector_t vec_normalize(vector_t v) 
{
    double norm = vec_norm(v);
    if (norm == 0) return v;
    return (vector_t){v.x / norm, v.y / norm, v.z / norm};
}

static inline vector_t vec_mult(double scalar, vector_t v)
{
    return (vector_t){v.x * scalar, v.y * scalar, v.z * scalar};
}
static inline vector_t vec_add(vector_t v1, vector_t v2)
{
    return (vector_t){v1.x + v2.x, v1.y + v2.y, v1.z + v2.z};
}
static inline vector_t vec_sub(vector_t v1, vector_t v2)
{
    return (vector_t){v1.x - v2.x, v1.y - v2.y, v1.z - v2.z};
}
static inline vector_t vec_negate(vector_t v)
{
    return (vector_t){-v.x, -v.y, -v.z};
}

/**
 * @brief Calculate cross product of two position vectors
 *
 * @param vec1 First Vector
 * @param vec2 Second Vector
 * @return positional cross product
 */
static inline vector_t vec_cross(vector_t vec1, vector_t vec2)
{
    return (vector_t){(vec1.y * vec2.z) - (vec1.z * vec2.y),
                      (vec1.z * vec2.x) - (vec1.x * vec2.z),
                      (vec1.x * vec2.y) - (vec1.y * vec2.x)};
}

/**
 * @brief Dot product of two position vectors
 *
 * @param vec1 First Vector
 * @param vec2 Second Vector
 * @return Double representing the dot product of the vectors
 */
static inline double vec_dot(vector_t vec1, vector_t vec2)
{
    return (vec1.x * vec2.x) + (vec1.y * vec2.y) + (vec1.z * vec2.z);
}

/**
 * @brief Dot product between a 3x3 matrix and a position vector
 *
 * @param matrix 3x3 matrix
 * @param vec postition vector
 * @return matrix . vector as vector_t
 */
static inline vector_t matrix_dot(mat3x3_t *matrix, vector_t *vec)
{
    return (vector_t){(*matrix[0][0] * vec->x) + (*matrix[0][1] * vec->y) + (*matrix[0][2] * vec->z),
                      (*matrix[1][0] * vec->x) + (*matrix[1][1] * vec->y) + (*matrix[1][2] * vec->z),
                      (*matrix[2][0] * vec->x) + (*matrix[2][1] * vec->y) + (*matrix[2][2] * vec->z)};
}

/**
 * @brief Checks if a vector is colinear with the x-axis
 *
 * @param vec vector to check
 * @return 1 if the vector is colinear
 */
static inline unsigned int vec_colinear(vector_t vec)
{
    return (vec.y == 0 && vec.z == 0) ? 1 : 0;
}

static inline int isCollinear_z(vector_t v)
{
    return ((v.x == 0) && (v.y == 0)) ? 1 : 0;
}

static inline int isCollinear_z_threshold(vector_t v, double threshold) {
    return (fabs(v.x) <= threshold && fabs(v.y) <= threshold) ? 1 : 0;
}

static inline vector_t get_orientation(quaternion_t q)
{
    double q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return (vector_t){(2 / q_norm) * (q.x * q.z - q.w * q.y), (2 / q_norm) * (q.y * q.z + q.w * q.x), 1 - (2 / q_norm) * (q.x * q.x + q.y * q.y)};
}

static inline double vec_angle(vector_t *a, vector_t *b)
{
    return acosf(vec_dot(*a, *b) / (vec_norm(*a) * vec_norm(*b)));
}

// Quaternion multiplication: qout = q1 * q2
static inline void qconcat(const double q1[4], const double q2[4], double qout[4]) {
    qout[0] = q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3];
    qout[1] = q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2];
    qout[2] = q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1];
    qout[3] = q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0];
}

// Quaternion inverse: qinv = [w, -x, -y, -z]
static inline void qinv(const double q[4], double qinv_out[4]) {
    qinv_out[0] = q[0];
    qinv_out[1] = -q[1];
    qinv_out[2] = -q[2];
    qinv_out[3] = -q[3];
}

// Quaternion inverse: qinv = [w, -x, -y, -z]
static inline quaternion_t q_inv(const quaternion_t q) {
    return (quaternion_t){q.w, -q.x, -q.y, -q.z};
}

// Rotate vector v (length 3) by quaternion q (length 4), result in vout (length 3)
static inline void qv(const double q[4], const double v[3], double vout[3]) {
    // Convert v to quaternion [0, v]
    double vq[4] = {0, v[0], v[1], v[2]};
    double qinv_q[4];
    qinv(q, qinv_q);

    double temp[4], result[4];
    qconcat(q, vq, temp);
    qconcat(temp, qinv_q, result);

    vout[0] = result[1];
    vout[1] = result[2];
    vout[2] = result[3];
}

// The qerr function
static inline void qerr(const double q1[4], const double q2[4], double e[3]) {
    // Compute qe = qconcat(qinv(q2), q1)
    double q2inv[4], qe[4];
    qinv(q2, q2inv);
    qconcat(q2inv, q1, qe);

    // e = 2.0 * qe[0] * qe[1:3]
    double e_temp[3] = {2.0 * qe[0] * qe[1], 2.0 * qe[0] * qe[2], 2.0 * qe[0] * qe[3]};

    // Rotate back into the original (world) frame: e = qv(q2, e_temp)
    qv(q2, e_temp, e);
}

static inline double qang(const double q1[4], const double q2[4]) {
    double q2inv[4], qe[4];
    qinv(q2, q2inv);
    qconcat(q2inv, q1, qe);
    // Clamp value to [-1, 1] to avoid NaN due to floating point errors
    double w = fabs(qe[0]);
    if (w > 1.0) w = 1.0;
    return 2.0 * acos(w);
}

// ---------------- Quaternion helpers ----------------
static inline double wrap_pm_pi(double a)
{
    while (a >  M_PI) a -= 2*M_PI;
    while (a < -M_PI) a += 2*M_PI;
    return a;
}

// Convert 3x3 rotation matrix to quaternion [w,x,y,z]
static inline void rotm_to_quat(const double R[3][3], double q[4])
{
    double trace = R[0][0] + R[1][1] + R[2][2];
    if (trace > 0.0)
    {
        double s = 0.5 / sqrt(trace + 1.0);
        q[0] = 0.25 / s;
        q[1] = (R[2][1] - R[1][2]) * s;
        q[2] = (R[0][2] - R[2][0]) * s;
        q[3] = (R[1][0] - R[0][1]) * s;
    }
    else
    {
        if (R[0][0] > R[1][1] && R[0][0] > R[2][2])
        {
            double s = 2.0 * sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]);
            q[0] = (R[2][1] - R[1][2]) / s;
            q[1] = 0.25 * s;
            q[2] = (R[0][1] + R[1][0]) / s;
            q[3] = (R[0][2] + R[2][0]) / s;
        }
        else if (R[1][1] > R[2][2])
        {
            double s = 2.0 * sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]);
            q[0] = (R[0][2] - R[2][0]) / s;
            q[1] = (R[0][1] + R[1][0]) / s;
            q[2] = 0.25 * s;
            q[3] = (R[1][2] + R[2][1]) / s;
        }
        else
        {
            double s = 2.0 * sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]);
            q[0] = (R[1][0] - R[0][1]) / s;
            q[1] = (R[0][2] + R[2][0]) / s;
            q[2] = (R[1][2] + R[2][1]) / s;
            q[3] = 0.25 * s;
        }
    }
}
static inline double fatan2(double y, double x) 
{
    return atan2(y, x);
}
// Function to convert a cartesian vector to spherical coordinates
static inline vector_t to_spherical(vector_t v) 
{
    double r = vec_norm(v);
    double theta = acos(v.z / r);
    double phi = fatan2(v.y, v.x);
    return (vector_t){r, theta, phi};
}

// Function to convert a spherical vector to cartesian coordinates
static inline vector_t to_cartesian(vector_t v) 
{
    double x = v.x * 
        sin(v.z) * cos(v.y);
    double y = v.x * 
        sin(v.z) * sin(v.y);
    double z = v.x * 
        cos(v.z);
    return (vector_t){x, y, z};
}

// Function to project a vector onto the XY plane
static inline vector_t proj_xy(vector_t v) 
{
    return (vector_t){v.x, v.y, 0};
}

// Function to compute the rotated projection onto XY
static inline vector_t rot_proj_xy(vector_t v) 
{
    return (vector_t){-v.y, v.x, 0};
}

// Function to compute matrix-vector dot product
static inline vector_t mat_dot(matrix_t m, vector_t v) 
{
    return (vector_t){
        vec_dot((vector_t){m.x_prime.x, m.x_prime.y, m.x_prime.z}, v),
        vec_dot((vector_t){m.y_prime.x, m.y_prime.y, m.y_prime.z}, v),
        vec_dot((vector_t){m.z_prime.x, m.z_prime.y, m.z_prime.z}, v)
    };
}

// Function to compute the transpose of a matrix
static inline matrix_t mat_transpose(matrix_t m) 
{
    return (matrix_t){
        (vector_t){m.x_prime.x, m.y_prime.x, m.z_prime.x},
        (vector_t){m.x_prime.y, m.y_prime.y, m.z_prime.y},
        (vector_t){m.x_prime.z, m.y_prime.z, m.z_prime.z}
    };
}
static inline matrix_t get_rotation_matrix(quaternion_t q) 
{
    double q_norm_inv = 1.0 / sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    q.x *= q_norm_inv;
    q.y *= q_norm_inv;
    q.z *= q_norm_inv;
    q.w *= q_norm_inv;
    
    matrix_t Q;

    // First row becomes first column
    Q.x_prime.x =  (q.w * q.w) + (q.x * q.x) - (q.y * q.y) - (q.z * q.z);
    Q.x_prime.y =  2 * (q.x * q.y + q.z * q.w);
    Q.x_prime.z =  2 * (q.x * q.z - q.y * q.w);

    // Second row becomes second column
    Q.y_prime.x =  2 * (q.x * q.y - q.z * q.w);
    Q.y_prime.y =  (q.w * q.w) - (q.x * q.x) + (q.y * q.y) - (q.z * q.z);
    Q.y_prime.z =  2 * (q.y * q.z + q.x * q.w);

    // Third row becomes third column
    Q.z_prime.x =  2 * (q.x * q.z + q.y * q.w);
    Q.z_prime.y =  2 * (q.y * q.z - q.x * q.w);
    Q.z_prime.z =  (q.w * q.w) - (q.x * q.x) - (q.y * q.y) + (q.z * q.z);

    return Q;
}
static inline int compare_phase(const void *a, const void *b, void *phase)
{
    double da = *(const double *)a;
    double db = *(const double *)b;
    double theta = *(const double *)phase;

    int da_nan = isnan(da);
    int db_nan = isnan(db);

    // If da is NaN and db is not, da comes first
    if (da_nan && !db_nan) return -1;
    // If db is NaN and da is not, db comes first
    if (!da_nan && db_nan) return 1;
    // If both are NaN, consider them equal
    if (da_nan && db_nan) return 0;

    // Ascending order comparison with phase adjustment
    return (cos(da - theta) > cos(db - theta)) - (cos(da - theta) < cos(db - theta));
}
static void *g_qsort_arg = NULL;
static int (*g_qsort_user_compar)(const void *, const void *, void *) = NULL;
// Trampoline comparator matching qsort's signature
static int qsort_trampoline(const void *a, const void *b) {
    return g_qsort_user_compar(a, b, g_qsort_arg);
}
// Custom qsort_r-like wrapper using standard qsort
static void my_qsort_r(void *base, size_t nmemb, size_t size,
                int (*compar)(const void *, const void *, void *), void *arg)
{
    g_qsort_user_compar = compar;
    g_qsort_arg = arg;
    qsort(base, nmemb, size, qsort_trampoline);
}

#endif
