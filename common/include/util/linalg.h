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
static inline float vec_norm(position_t vec){
    return sqrt(vec.x * vec.x + vec.y * vec.y + vec.z * vec.z);
}

/**
 * @brief Normalize a vector
 *
 * @param vec position vector to normalize
 * @return normalized position vector
 */
static inline position_t vec_normalize(position_t vec){
    float norm = vec_norm(vec);
    return (norm == 0) ? vec : (position_t){vec.x / norm, vec.y / norm, vec.z / norm};
}


/**
 * @brief Calculate cross product of two position vectors
 *
 * @param vec1 First Vector
 * @param vec2 Second Vector
 * @return positional cross product
 */
static inline position_t vec_cross_product(position_t vec1, position_t vec2){
    return (position_t){(vec1.y * vec2.z) - (vec1.z * vec2.y),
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
static inline double vec_dot(position_t vec1, position_t vec2){
    return (vec1.x * vec2.x) + (vec1.y * vec2.y) + (vec1.z * vec2.z);
}


/**
 * @brief Dot product between a 3x3 matrix and a position vector
 *
 * @param matrix 3x3 matrix
 * @param vec postition vector
 * @return matrix . vector as position_t
 */
static inline position_t matrix_dot(mat3x3_t *matrix, position_t *vec)
{
    return (position_t){(*matrix[0][0] * vec->x) + (*matrix[0][1] * vec->y) + (*matrix[0][2] * vec->z),
                      (*matrix[1][0] * vec->x) + (*matrix[1][1] * vec->y) + (*matrix[1][2] * vec->z),
                      (*matrix[2][0] * vec->x) + (*matrix[2][1] * vec->y) + (*matrix[2][2] * vec->z)};
}

/**
 * @brief Checks if a vector is colinear with the x-axis
 *
 * @param vec vector to check
 * @return 1 if the vector is colinear
 */
static inline unsigned int vec_colinear(position_t vec){
    return (vec.y == 0 && vec.z == 0) ? 1 : 0;
}

static inline void q2R(quaternion_t q, mat3x3_t *R){
    double n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;

    (*R)[0][0] = 1 + (2 / n2) * (-q.y * q.y - q.z * q.z);
    (*R)[0][1] = (2 / n2) * (q.x * q.y - q.w * q.z);
    (*R)[0][2] = (2 / n2) * (q.x * q.z + q.w * q.y);
    (*R)[1][0] = (2 / n2) * (q.x * q.y + q.w * q.z);
    (*R)[1][1] = 1 + (2 / n2) * (-q.x * q.x - q.z * q.z);
    (*R)[1][2] = (2 / n2) * (q.y * q.z - q.w * q.x);
    (*R)[2][0] = (2 / n2) * (q.x * q.z - q.w * q.y);
    (*R)[2][1] = (2 / n2) * (q.y * q.z + q.w * q.x);
    (*R)[2][2] = 1 + (2 / n2) * (-q.x * q.x - q.y * q.y);

}

static inline double vec_angle(position_t *a, position_t *b){
    return acosf(vec_dot(*a, *b) / (vec_norm(*a) * vec_norm(*b)));
}
#endif

