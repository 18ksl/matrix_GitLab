#ifndef FAST_VOXEL_TRAVERSAL_ALGORITHM_RAY_H
#define FAST_VOXEL_TRAVERSAL_ALGORITHM_RAY_H

#include "Eigen/Eigen"

// Encapsulates the functionality of a ray.
// This consists of two components, the origin of the ray,
// and the direction of the ray.
struct Ray final
{
    [[nodiscard]] Ray(const Eigen::Vector3f &origin, const Eigen::Vector3f &direction)
        : origin_{origin}, direction_{direction} {}

    // Represents the function p(t) = origin + t * direction,
    // where p is a 3-dimensional position, and t is a scalar.
    [[nodiscard]] inline  Eigen::Vector3f point_at_parameter(const float t) const
    {
        return this->origin_ + (this->direction_ * t);
    }

    [[nodiscard]] inline Eigen::Vector3f origin() const { return this->origin_; }
    [[nodiscard]] inline Eigen::Vector3f direction() const { return this->direction_; }

private:
    // The origin of the ray.
    const Eigen::Vector3f origin_;
    // The normalized direction of the ray.
    const Eigen::Vector3f direction_;
};

#endif // FAST_VOXEL_TRAVERSAL_ALGORITHM_RAY_H