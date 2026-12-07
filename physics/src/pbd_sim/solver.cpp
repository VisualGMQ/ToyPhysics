#include "toy_physics/pbd_sim/solver.hpp"

#include "toy_physics/common/check.hpp"

namespace toy_physics::pbd {

void Solver::Solve(std::span<Particle> particles,
                   std::span<Constraint*> constraints, real dt,
                   Vector3 gravity,
                   std::span<const Vector3> accelerations) {
    TOY_ASSERT(m_settings.m_iteration_num > 0);
    TOY_ASSERT(m_settings.m_substep_num > 0);
    TOY_ASSERT(dt > 0);
    TOY_ASSERT(accelerations.empty() ||
               accelerations.size() == particles.size());

    const real sdt = dt / static_cast<real>(m_settings.m_substep_num);

    for (uint32_t step = 0; step < m_settings.m_substep_num; ++step) {
        for (size_t i = 0; i < particles.size(); ++i) {
            auto& p = particles[i];

            // w == 0 means the particle is fixed: do not integrate it at all,
            // otherwise gravity would move the anchor during the prediction.
            if (p.m_inv_mass == 0) {
                p.m_velocity = Vector3::Zero();
                p.m_prev_position = p.m_position;
                continue;
            }

            Vector3 accel = gravity;
            if (!accelerations.empty()) {
                accel += accelerations[i];
            }

            p.m_velocity += accel * sdt;
            p.m_prev_position = p.m_position;
            p.m_position += p.m_velocity * sdt;
        }

        // Reset accumulated multipliers once per substep, before iterating.
        for (auto* c : constraints) {
            c->Reset();
        }

        for (uint32_t iter = 0; iter < m_settings.m_iteration_num; ++iter) {
            for (auto* c : constraints) {
                c->Solve(particles, sdt);
            }
        }

        for (auto& p : particles) {
            p.m_velocity = (p.m_position - p.m_prev_position) / sdt;
        }
    }
}

}  // namespace toy_physics::pbd
