#pragma once

#include "raylib.h"
#include "toy_physics/common/math.hpp"

namespace pbd_examples {

inline ::Vector3 ToRay(const toy_physics::Vector3& v) {
    return ::Vector3{static_cast<float>(v.x()), static_cast<float>(v.y()),
                     static_cast<float>(v.z())};
}

}  // namespace pbd_examples
