// #include <Eigen/Eigen>
#include "hpc_comm/amanatidesWooAlgorithm.h"
#include <numeric>
#include <iostream>
#include "constants.hpp"
// Macro defined to avoid unnecessary checks with NaNs when using std::max
#define MAX(a, b) ((a > b ? a : b))

// Uses the improved version of Smit's algorithm to determine if the given ray will intersect
// the grid between tMin and tMax. This version causes an additional efficiency penalty,
// but takes into account the negative zero case.
// tMin and tMax are then updated to incorporate the new intersection values.
// Returns true if the ray intersects the grid, and false otherwise.
// See: http://www.cs.utah.edu/~awilliam/box/box.pdf
bool rayBoxIntersection(const Ray &ray, const Grid3D &grid, float &tMin, float &tMax,
                        float t0, float t1) noexcept
{
    float tYMin, tYMax, tZMin, tZMax;
    const float x_inv_dir = 1 / ray.direction().x();
    printf("x inv_ %f", x_inv_dir);
    if (x_inv_dir >= 0)
    {
        tMin = (grid.minBound().x() - ray.origin().x()) * x_inv_dir;
        tMax = (grid.maxBound().x() - ray.origin().x()) * x_inv_dir;
    }
    else
    {
        tMin = (grid.maxBound().x() - ray.origin().x()) * x_inv_dir;
        tMax = (grid.minBound().x() - ray.origin().x()) * x_inv_dir;
    }

    const float y_inv_dir = 1 / ray.direction().y();
    printf("y inv_ %f", x_inv_dir);

    if (y_inv_dir >= 0)
    {
        tYMin = (grid.minBound().y() - ray.origin().y()) * y_inv_dir;
        tYMax = (grid.maxBound().y() - ray.origin().y()) * y_inv_dir;
    }
    else
    {
        tYMin = (grid.maxBound().y() - ray.origin().y()) * y_inv_dir;
        tYMax = (grid.minBound().y() - ray.origin().y()) * y_inv_dir;
    }

    if (tMin > tYMax || tYMin > tMax)
        return false;
    if (tYMin > tMin)
        tMin = tYMin;
    if (tYMax < tMax)
        tMax = tYMax;

    const float z_inv_dir = 1 / ray.direction().z();
    printf("z inv_ %f", x_inv_dir);

    if (z_inv_dir >= 0)
    {
        tZMin = (grid.minBound().z() - ray.origin().z()) * z_inv_dir;
        tZMax = (grid.maxBound().z() - ray.origin().z()) * z_inv_dir;
    }
    else
    {
        tZMin = (grid.maxBound().z() - ray.origin().z()) * z_inv_dir;
        tZMax = (grid.minBound().z() - ray.origin().z()) * z_inv_dir;
    }

    if (tMin > tZMax || tZMin > tMax)
        return false;
    if (tZMin > tMin)
        tMin = tZMin;
    if (tZMax < tMax)
        tMax = tZMax;
    return (tMin < t1 && tMax > t0);
}

void amanatidesWooAlgorithm(const Ray &ray, const Grid3D &grid, float t0, float t1, unsigned int *accessed) noexcept
{

    float tMin;
    float tMax;
    const bool ray_intersects_grid = rayBoxIntersection(ray, grid, tMin, tMax, t0, t1);
    // printf("BEFORE");
    memset(accessed, 1, sizeof(&accessed));
    // printf("AFTER");
    if (!ray_intersects_grid)
    {
        printf("returned?");
        return;
    }

    tMin = MAX(tMin, t0);
    tMax = MAX(tMax, t1);
    const Eigen::Vector3f ray_start = ray.origin() + ray.direction() * tMin;
    const Eigen::Vector3f ray_end = ray.origin() + ray.direction() * tMax;

    size_t current_X_index = MAX(1, std::ceil(ray_start.x() - grid.minBound().x() / grid.voxelSizeX()));
    const size_t end_X_index = MAX(1, std::ceil(ray_end.x() - grid.minBound().x() / grid.voxelSizeX()));
    int stepX;
    float tDeltaX;
    float tMaxX;

    if (ray.direction().x() > 0.0)
    {
        stepX = 1;
        tDeltaX = grid.voxelSizeX() / ray.direction().x();
        tMaxX = tMin + (grid.minBound().x() + current_X_index * grid.voxelSizeX() - ray_start.x()) / ray.direction().x();
    }
    else if (ray.direction().x() < 0.0)
    {
        stepX = -1;
        tDeltaX = grid.voxelSizeX() / -ray.direction().x();
        const size_t previous_X_index = current_X_index - 1;
        tMaxX = tMin + (grid.minBound().x() + previous_X_index * grid.voxelSizeX() - ray_start.x()) / ray.direction().x();
    }
    else
    {
        stepX = 0;
        tDeltaX = tMax;
        tMaxX = tMax;
    }

    size_t current_Y_index = MAX(1, std::ceil(ray_start.y() - grid.minBound().y() / grid.voxelSizeY()));
    const size_t end_Y_index = MAX(1, std::ceil(ray_end.y() - grid.minBound().y() / grid.voxelSizeY()));
    int stepY;
    float tDeltaY;
    float tMaxY;

    if (ray.direction().y() > 0.0)
    {
        stepY = 1;
        tDeltaY = grid.voxelSizeY() / ray.direction().y();
        tMaxY = tMin + (grid.minBound().y() + current_Y_index * grid.voxelSizeY() - ray_start.y()) / ray.direction().y();
    }
    else if (ray.direction().y() < 0.0)
    {
        stepY = -1;
        tDeltaY = grid.voxelSizeY() / -ray.direction().y();
        const size_t previous_Y_index = current_Y_index - 1;
        tMaxY = tMin + (grid.minBound().y() + previous_Y_index * grid.voxelSizeY() - ray_start.y()) / ray.direction().y();
    }
    else
    {
        stepY = 0;
        tDeltaY = tMax;
        tMaxY = tMax;
    }

    size_t current_Z_index = MAX(1, std::ceil(ray_start.z() - grid.minBound().z() / grid.voxelSizeZ()));
    const size_t end_Z_index = MAX(1, std::ceil(ray_end.z() - grid.minBound().z() / grid.voxelSizeZ()));
    int stepZ;
    float tDeltaZ;
    float tMaxZ;

    if (ray.direction().z() > 0.0)
    {
        stepZ = 1;
        tDeltaZ = grid.voxelSizeZ() / ray.direction().z();
        tMaxZ = tMin + (grid.minBound().z() + current_Z_index * grid.voxelSizeZ() - ray_start.z()) / ray.direction().z();
    }
    else if (ray.direction().z() < 0.0)
    {
        stepZ = -1;
        tDeltaZ = grid.voxelSizeZ() / -ray.direction().z();
        const size_t previous_Z_index = current_Z_index - 1;
        tMaxZ = tMin + (grid.minBound().z() + previous_Z_index * grid.voxelSizeZ() - ray_start.z()) / ray.direction().z();
    }
    else
    {
        stepZ = 0;
        tDeltaZ = tMax;
        tMaxZ = tMax;
    }
    int count = 0;

    while (current_X_index != end_X_index || current_Y_index != end_Y_index || current_Z_index != end_Z_index)
    {
        if (tMaxX < tMaxY && tMaxX < tMaxZ)
        {
            // X-axis traversal.
            current_X_index += stepX;
            tMaxX += tDeltaX;

            accessed[to1D(current_X_index, current_Y_index, current_Z_index)] = 0;
            count++;
        }
        else if (tMaxY < tMaxZ)
        {
            // Y-axis traversal.
            current_Y_index += stepY;
            tMaxY += tDeltaY;

            accessed[to1D(current_X_index, current_Y_index, current_Z_index)] = 0;
            count++;
        }
        else
        {
            // Z-axis traversal.
            current_Z_index += stepZ;
            tMaxZ += tDeltaZ;

            accessed[to1D(current_X_index, current_Y_index, current_Z_index)] = 0;
            count++;
        }
    }
}
const Eigen::Vector3i to3D(int idx)
{
    int x, y, z;
    z = idx / (SIZE_X * SIZE_Y);
    idx -= (z * SIZE_X * SIZE_Y);
    y = idx / SIZE_X;
    x = idx % SIZE_X;
    Eigen::Vector3i res;
    res << x, y, z;
    return res;
}
int to1D(const Eigen::Vector3i &pos)
{
    return (pos(2) * SIZE_X * SIZE_Y) + (pos(1) * SIZE_X) + pos(0);
}
int to1D(int x, int y, int z)
{
    return (z * SIZE_X * SIZE_Y) + (y * SIZE_X) + x;
}