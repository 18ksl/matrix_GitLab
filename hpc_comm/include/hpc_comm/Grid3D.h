#ifndef FAST_VOXEL_TRAVERSAL_ALGORITHM_GRID3D_H
#define FAST_VOXEL_TRAVERSAL_ALGORITHM_GRID3D_H

#include <cstddef>
#include <Eigen/Eigen>

// Represents a 3 dimensional grid sub-divided with voxels. Provides necessary information to perform
// traversal over the grid system.
//
// Requires:
//   min_bound < max_bound
//   num_x_voxels > 0
//   num_y_voxels > 0
//   num_z_voxels > 0
struct Grid3D {
public:
    [[nodiscard]] Grid3D(const Eigen::Vector3f &min_bound, const Eigen::Vector3f &max_bound, size_t num_x_voxels,
            size_t num_y_voxels, size_t num_z_voxels) :
            min_bound_{min_bound},
            max_bound_{max_bound},
            grid_size_{max_bound - min_bound},
            num_x_voxels_{num_x_voxels},
            num_y_voxels_{num_y_voxels},
            num_z_voxels_{num_z_voxels},
            voxel_size_x_{grid_size_.x() / num_x_voxels},
            voxel_size_y_{grid_size_.y() / num_y_voxels},
            voxel_size_z_{grid_size_.z() / num_z_voxels} {}

    [[nodiscard]] inline size_t numberOfXVoxels() const { return num_x_voxels_; }
    [[nodiscard]] inline size_t numberOfYVoxels() const { return num_y_voxels_; }
    [[nodiscard]] inline size_t numberOfZVoxels() const { return num_z_voxels_; }
    [[nodiscard]] inline Eigen::Vector3f minBound() const { return min_bound_; }
    [[nodiscard]] inline Eigen::Vector3f maxBound() const { return max_bound_; }
    [[nodiscard]] inline Eigen::Vector3f gridSize() const { return grid_size_; }
    [[nodiscard]] inline float voxelSizeX() const { return voxel_size_x_; }
    [[nodiscard]] inline float voxelSizeY() const { return voxel_size_y_; }
    [[nodiscard]] inline float voxelSizeZ() const { return voxel_size_z_; }

private:
    // The minimum bound vector of the voxel grid.
    const Eigen::Vector3f min_bound_;
    // The maximum bound vector of the voxel grid.
    const Eigen::Vector3f max_bound_;
    // The grid size, determined by (max_bound_ - min_bound_).
    const Eigen::Vector3f grid_size_;
    // The number of voxels in each of the x, y, z directions.
    const size_t num_x_voxels_, num_y_voxels_, num_z_voxels_;
    // The size of the voxel's x dimension.
    const float voxel_size_x_;
    // The size of the voxel's y dimension.
    const float voxel_size_y_;
    // The size of the voxel's z dimension.
    const float voxel_size_z_;
};

#endif //FAST_VOXEL_TRAVERSAL_ALGORITHM_GRID3D_H