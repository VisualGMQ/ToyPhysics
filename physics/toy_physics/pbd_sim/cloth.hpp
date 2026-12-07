#pragma once
#include "toy_physics/pbd_sim/constraint.hpp"
#include "toy_physics/pbd_sim/particle.hpp"
#include "toy_physics/pbd_sim/solver.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace toy_physics::pbd {

struct ClothSettings {
    uint32_t m_nx{32};
    uint32_t m_ny{32};
    real m_density{0.2f};           // kg / m^2
    real m_stretch_compliance{0};   // m / N
    real m_shear_compliance{0};     // m / N
    real m_bend_compliance{1e-3f};  // rad^2 / J
    real m_collision_thickness{0.02f};
    uint32_t m_substep_num{20};
    uint32_t m_iteration_num{1};
    Vector3 m_gravity{0, -9.81f, 0};
};

class Cloth {
public:
    Cloth(real width, real height, const ClothSettings& settings = {});

    Cloth(const Cloth&) = delete;
    Cloth& operator=(const Cloth&) = delete;
    Cloth(Cloth&&) = delete;
    Cloth& operator=(Cloth&&) = delete;

    void Step(real dt, Vector3 wind);

    // for demo
    void Rebuild();

    // Adds a static sphere collider for every particle. Radius has the cloth
    // thickness added internally.
    void AddSphere(const Vector3& center, real radius);

    [[nodiscard]] std::span<Particle> Particles() { return m_particles; }
    [[nodiscard]] std::span<const Particle> Particles() const {
        return m_particles;
    }

    [[nodiscard]] uint32_t Nx() const;
    [[nodiscard]] uint32_t Ny() const;
    [[nodiscard]] real Width() const;
    [[nodiscard]] real Height() const;
    [[nodiscard]] real TotalMass() const;

    [[nodiscard]] const std::vector<uint32_t>& Triangles() const;

    [[nodiscard]] std::span<const DistanceConstraint> StretchConstraints() const;
    [[nodiscard]] std::span<const DistanceConstraint> ShearConstraints() const;
    [[nodiscard]] std::span<const DihedralConstraint> BendingConstraints() const;

private:
    void Build(real width, real height);
    void AddDistance(std::vector<DistanceConstraint>& out, uint32_t a,
                     uint32_t b, real compliance);
    void RebuildConstraintPointers();

    std::vector<Particle> m_particles;
    std::vector<DistanceConstraint> m_stretch;
    std::vector<DistanceConstraint> m_shear;
    std::vector<DihedralConstraint> m_bending;
    std::vector<SphereCollisionConstraint> m_sphere_collisions;
    std::vector<Constraint*> m_constraints;
    std::vector<uint32_t> m_triangles;
    std::vector<Vector3> m_accelerations;

    Solver m_solver;
    ClothSettings m_settings;
    real m_width{0};
    real m_height{0};
    real m_total_mass{0};
    real m_time{0};
};

}  // namespace toy_physics::pbd
