#pragma once

#include "../../context.hpp"

#include "pbd_util.hpp"
#include "toy_physics/pbd_sim/solver.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace pbd_examples {

}  // namespace pbd_examples

/**
 * A chain of point masses connected by distance constraints, with the first
 * particle pinned. This is the smallest scene that exercises the whole PBD
 * loop: predict, project, derive velocities.
 */
class PBDPendulumExample : public IExample {
public:
    PBDPendulumExample(Context& ctx, const std::string& name)
        : IExample{ctx, name} {
        Build();
    }

    void OnUpdate(float delta_time) override {
        if (m_paused) {
            return;
        }

        constexpr float kFixedDt = 1.f / 60.f;
        m_accumulator += delta_time;

        int steps = 0;
        while (m_accumulator >= kFixedDt && steps < 4) {
            Step(kFixedDt);
            m_accumulator -= kFixedDt;
            ++steps;
        }

        if (steps == 4) {
            // Avoid a spiral of death after a long stall.
            m_accumulator = 0.f;
        }
    }

    void OnRender3D(float /*delta_time*/) override {
        for (const auto& c : m_constraint_storage) {
            const auto& p1 = m_particles[c.m_p1_index];
            const auto& p2 = m_particles[c.m_p2_index];
            ::DrawLine3D(pbd_examples::ToRay(p1.m_position),
                         pbd_examples::ToRay(p2.m_position),
                         Color{200, 200, 210, 255});
        }

        for (size_t i = 0; i < m_particles.size(); ++i) {
            const auto& p = m_particles[i];
            if (i == 0) {
                ::DrawSphereWires(pbd_examples::ToRay(p.m_position),
                                  kParticleRadius * 1.35f, 12, 12, GOLD);
                ::DrawSphere(pbd_examples::ToRay(p.m_position),
                             kParticleRadius, ORANGE);
            } else {
                ::DrawSphere(pbd_examples::ToRay(p.m_position),
                             kParticleRadius, SKYBLUE);
            }
        }
    }

    void OnRender2D(float /*delta_time*/) override {
        constexpr float kPanelX = 10.f;
        constexpr float kPanelW = 260.f;
        float y = 10.f;

        DrawText("PBD Pendulum", static_cast<int>(kPanelX),
                 static_cast<int>(y), 20, RAYWHITE);
        y += 26.f;

        const auto settings = m_solver.GetSettings();

        DrawText(TextFormat("Substeps: %u", settings.m_substep_num),
                 static_cast<int>(kPanelX), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 22.f;

        float substeps = static_cast<float>(settings.m_substep_num);
        GuiSliderBar({kPanelX, y, kPanelW, 20.f}, nullptr, nullptr, &substeps,
                     1.f, 40.f);
        y += 26.f;

        DrawText(TextFormat("Iterations: %u", settings.m_iteration_num),
                 static_cast<int>(kPanelX), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 22.f;

        float iterations = static_cast<float>(settings.m_iteration_num);
        GuiSliderBar({kPanelX, y, kPanelW, 20.f}, nullptr, nullptr, &iterations,
                     1.f, 40.f);
        y += 30.f;

        auto new_settings = settings;
        new_settings.m_substep_num =
            static_cast<uint32_t>(std::lround(substeps));
        new_settings.m_iteration_num =
            static_cast<uint32_t>(std::lround(iterations));
        if (new_settings.m_substep_num != settings.m_substep_num ||
            new_settings.m_iteration_num != settings.m_iteration_num) {
            m_solver.ChangeSettings(new_settings);
        }

        if (GuiButton({kPanelX, y, kPanelW, 28.f},
                      m_paused ? "Resume" : "Pause")) {
            m_paused = !m_paused;
        }
        y += 34.f;

        if (GuiButton({kPanelX, y, kPanelW, 28.f}, "Reset")) {
            Reset();
        }
        y += 34.f;

        DrawText(TextFormat("Particles: %i", static_cast<int>(m_particles.size())),
                 static_cast<int>(kPanelX), static_cast<int>(y), 18,
                 LIGHTGRAY);
    }

private:
    static constexpr int kSegmentCount = 5;
    static constexpr float kParticleRadius = 0.045f;

    void Build() {
        m_particles.clear();
        m_constraint_storage.clear();
        m_constraints.clear();

        const auto segment_length = static_cast<toy_physics::real>(0.5);
        const toy_physics::Vector3 anchor{0, 3, 0};

        m_particles.reserve(kSegmentCount + 1);
        for (int i = 0; i <= kSegmentCount; ++i) {
            toy_physics::pbd::Particle p;
            p.m_position = anchor;
            p.m_position.x() +=
                static_cast<toy_physics::real>(i) * segment_length;
            p.m_inv_mass = (i == 0) ? toy_physics::real{0}
                                    : toy_physics::real{1};
            m_particles.push_back(p);
        }

        m_constraint_storage.reserve(kSegmentCount);
        for (int i = 0; i < kSegmentCount; ++i) {
            toy_physics::pbd::DistanceConstraint c;
            c.m_p1_index = static_cast<uint32_t>(i);
            c.m_p2_index = static_cast<uint32_t>(i + 1);
            c.m_dist = segment_length;
            m_constraint_storage.push_back(c);
        }

        m_constraints.reserve(m_constraint_storage.size());
        for (auto& c : m_constraint_storage) {
            m_constraints.push_back(&c);
        }
    }

    void Reset() {
        Build();
        m_accumulator = 0.f;
        m_paused = false;
    }

    void Step(float dt) {
        m_solver.Solve(m_particles, m_constraints,
                       static_cast<toy_physics::real>(dt), m_gravity);
    }

    std::vector<toy_physics::pbd::Particle> m_particles;
    std::vector<toy_physics::pbd::DistanceConstraint> m_constraint_storage;
    std::vector<toy_physics::pbd::Constraint*> m_constraints;
    toy_physics::pbd::Solver m_solver;
    toy_physics::Vector3 m_gravity{0, -9.81, 0};

    float m_accumulator{0.f};
    bool m_paused{false};
};
