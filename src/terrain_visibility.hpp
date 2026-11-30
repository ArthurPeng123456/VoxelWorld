#pragma once

#include "terrain.hpp"

namespace voxel {

// Conservative occlusion by a sphere contained entirely inside the terrain.
// A bounding sphere must fit inside its occlusion cone and lie beyond every
// possible near intersection. Large/global pages intentionally remain visible.
inline bool occludedByPlanet(Box box, Vec eye, double innerRadius) {
    const double distance = length(eye);
    if (distance <= innerRadius + 1) return false;
    const Vec offset = box.center() - eye;
    const double radius = length((box.hi - box.lo) * 0.5) + 2;
    const double range = length(offset), axial = dot(offset, eye * (-1 / distance));
    const double radial = std::sqrt(std::max(0.0, range * range - axial * axial));
    const double sine = innerRadius / distance, cosine = std::sqrt(1 - sine * sine);
    return axial * sine - radial * cosine > radius &&
           range - radius > std::sqrt(distance * distance - innerRadius * innerRadius);
}

} // namespace voxel
