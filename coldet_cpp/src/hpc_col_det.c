/**
 * @file collisiondetectionfns.c
 * @author Kieran Lachmansingh
 * @brief
 * @version 0.1
 * @date 2024-06-25
 *
 * @copyright Copyright (c) 2024
 *
 */

#include "hpc_col_det.h"

vector3_t hpc_cross(vector3_t a, vector3_t b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

float hpc_dot(vector3_t a, vector3_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

float hpc_dot(vector3_t a)
{
    return a.x * a.x + a.y * a.y + a.z * a.z;
}

vector3_t sub(vector3_t a, vector3_t b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

vector3_t add(vector3_t a, vector3_t b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

vector3_t times(vector3_t a, float b)
{
    return {a.x * b, a.y * b, a.z * b};
}

float determinant(vector3_t n, vector3_t a, vector3_t b, float r)
{
    return hpc_dot(hpc_cross(n, a)) * r * r - hpc_dot(a) * hpc_dot(b, hpc_cross(n, a)) * hpc_dot(b, hpc_cross(n, a));
}

int check_capsule(vector3_t cb, vector3_t a, float r, float h, vector3_t o, vector3_t n)
{
    // The following function was developed based on the logic provided by:
    // https://en.wikipedia.org/wiki/Line-cylinder_intersection
    // Let cb be the cylinder base,
    // Let a be the cylinder axis,
    // Let r be the cylinder radius,
    // Let h be the cylinder height

    // Let n be the unit vector (direction) of the line
    // Let d be the distance from the origin
    // Let o be a point that the line passes through (use location of blaster)

    vector3_t b;
    b = sub(cb, o);

    float disc = determinant(n, a, b, r);
    if (disc < 0)
        return 0;

    float dist1, dist2;
    // Possible solutions for solving quadratic equation

    dist1 = (hpc_dot(hpc_cross(n, a), hpc_cross(b, a)) + sqrt(disc)) / hpc_dot(hpc_cross(n, a));
    dist2 = (hpc_dot(hpc_cross(n, a), hpc_cross(b, a)) - sqrt(disc)) / hpc_dot(hpc_cross(n, a));
    // Solve for t to see if it is within the height

    float t1, t2;
    t1 = hpc_dot(a, sub(times(n, dist1), b));
    t2 = hpc_dot(a, sub(times(n, dist2), b));

    if ((0 <= t1) && (t1 <= h))
    {
        return 1;
    }
    else if ((0 <= t2) && (t2 <= h))
    {
        return 1;
    }

    // If these statements return true, the line passes through the side of the cylinder
    // Need to check the end caps, which are modeled as flat planes
    // Let c1 and c2 be the planar surfaces at the end of the cylinder

    vector3_t c1, c2;
    c1 = b;
    c2 = add(b + times(a, h));

    float d1, d2;

    d1 = hpc_dot(a, c1) / hpc_dot(a, n);
    d2 = hpc_dot(a, c2) / hpc_dot(a, n);

    if (hpc_dot(sub(times(n, d1), c1)) < r * r)
    {
        return 1;
    }
    else if (hpc_dot(sub(times(n, d2), c2)) < r * r)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}