#pragma once
#include "toy_physics/common/math.hpp"

namespace toy_physics::pbd {

struct Particle final {
    Vector3 m_position{Vector3::Zero()};
    Vector3 m_velocity{Vector3::Zero()};
    Vector3 m_prev_position{Vector3::Zero()};
    real m_inv_mass{0};
};

}  // namespace toy_physics::pbd
