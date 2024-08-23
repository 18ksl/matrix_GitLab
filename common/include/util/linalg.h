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
#include "coordinates.h"
#include "math.h"

typedef double mat3x3_t[3][3];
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
static inline vector_t vec_normalize(vector_t vec)
{
    float norm = vec_norm(vec);
    return (norm == 0) ? vec : (vector_t){vec.x / norm, vec.y / norm, vec.z / norm};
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

static inline vector_t get_orientation(quaternion_t q)
{
    double q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return (vector_t){(2 / q_norm) * (q.x * q.z - q.w * q.y), (2 / q_norm) * (q.y * q.z + q.w * q.x), 1 - (2 / q_norm) * (q.x * q.x + q.y * q.y)};
}

static inline double vec_angle(vector_t *a, vector_t *b)
{
    return acosf(vec_dot(*a, *b) / (vec_norm(*a) * vec_norm(*b)));
}
#endif
