#pragma once
#include "toy_physics/common/math.hpp"
#include "toy_physics/pbd_sim/particle.hpp"

#include <cstdint>
#include <span>

namespace toy_physics::pbd {

class Constraint {
public:
    virtual ~Constraint() = default;

    virtual void Reset() = 0;

    virtual void Solve(std::span<Particle> particles, real h) = 0;
};

struct DistanceConstraint : public Constraint {
    uint32_t m_p1_index{0};
    uint32_t m_p2_index{0};
    real m_dist{1};

    // Compliance alpha (m/N for a distance constraint). 0 = inextensible.
    real m_compliance{0};

    // Accumulated Lagrange multiplier, reset at the beginning of each substep.
    real m_lambda{0};

    void Reset() override { m_lambda = 0; }

    void Solve(std::span<Particle> particles, real h) override;
};

// C = acos(n1 . n2) - phi0
struct DihedralConstraint : public Constraint {
    uint32_t m_p1_index{0};
    uint32_t m_p2_index{0};
    uint32_t m_p3_index{0};
    uint32_t m_p4_index{0};

    real m_phi0{0};
    real m_compliance{0};
    real m_lambda{0};

    void Reset() override { m_lambda = 0; }

    void Solve(std::span<Particle> particles, real h) override;
};

// Static sphere collision for a single particle. The radius already includes
// the cloth thickness
struct SphereCollisionConstraint : public Constraint {
    uint32_t m_particle_index{0};
    Vector3 m_center{Vector3::Zero()};
    real m_radius{0};

    void Reset() override {}

    void Solve(std::span<Particle> particles, real h) override;
};

// Tetrahedral volume constraint. Compliance is in m^6 / J.
struct VolumeConstraint : public Constraint {
    uint32_t m_p1_index{0};
    uint32_t m_p2_index{0};
    uint32_t m_p3_index{0};
    uint32_t m_p4_index{0};

    real m_rest_volume{0};
    real m_compliance{0};
    real m_lambda{0};

    void Reset() override { m_lambda = 0; }

    void Solve(std::span<Particle> particles, real h) override;
};

// Static half-space collision for a single particle: n . p >= offset.
struct PlaneCollisionConstraint : public Constraint {
    uint32_t m_particle_index{0};
    Vector3 m_normal{0, 1, 0};
    real m_offset{0};

    void Reset() override {}

    void Solve(std::span<Particle> particles, real h) override;
};

}  // namespace toy_physics::pbd
