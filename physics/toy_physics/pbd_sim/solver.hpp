#pragma once
#include "constraint.hpp"
#include "toy_physics/pbd_sim/particle.hpp"

#include <cstdint>
#include <span>

namespace toy_physics::pbd {

class Solver {
public:
    struct Settings {
        uint32_t m_substep_num{20};
        uint32_t m_iteration_num{1};
    };

    /// `accelerations` is optional. When non-empty it must have one entry per
    /// particle; it is added to `gravity` during the prediction step.
    void Solve(std::span<Particle>, std::span<Constraint*>, real dt,
               Vector3 gravity,
               std::span<const Vector3> accelerations = {});

    void ChangeSettings(const Settings& settings) { m_settings = settings; }

    [[nodiscard]] const Settings& GetSettings() const { return m_settings; }

private:
    Settings m_settings;
};

}  // namespace toy_physics::pbd
