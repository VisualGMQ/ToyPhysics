#pragma once
#include "toy_physics/geometry/geometry.hpp"

namespace toy_physics {

class BoxGeometry : public Geometry {
public:
    static constexpr real kDefaultCornerRadius{0.05};

    BoxGeometry();
    explicit BoxGeometry(Vector3 half_extent,
                         real corner_radius = kDefaultCornerRadius);
    [[nodiscard]] bool IsValid() const;

    Vector3 m_half_extent{Vector3::Zero()};
    real m_corner_radius{kDefaultCornerRadius};
    std::array<Vector3, 3> m_axis{Vector3::UnitX(), Vector3::UnitY(),
                                  Vector3::UnitZ()};
};

}  // namespace toy_physics
