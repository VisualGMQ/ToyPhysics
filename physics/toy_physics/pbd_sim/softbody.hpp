#pragma once
#include "toy_physics/pbd_sim/constraint.hpp"
#include "toy_physics/pbd_sim/particle.hpp"
#include "toy_physics/pbd_sim/solver.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace toy_physics::pbd {

struct SoftBodySettings {
    uint32_t m_nx{6};
    uint32_t m_ny{6};
    uint32_t m_nz{6};

    real m_size{1.5f};
    real m_density{500.0f};
    real m_edge_compliance{1e-5f};    // m / N
    real m_volume_compliance{1e-8f};  // m^6 / J
    real m_collision_thickness{0.01f};

    // Velocity damping (1/s) and the distance from a contact at which normal
    // velocity is removed (inelastic contact).
    real m_damping{0.8f};
    real m_contact_slop{0.005f};

    uint32_t m_substep_num{20};
    uint32_t m_iteration_num{1};

    Vector3 m_gravity{0, -9.81f, 0};
    Vector3 m_center{0, 0, 0};
};

struct Tet {
    std::array<uint32_t, 4> m_v{};
    real m_rest_volume{0};
};

/**
 * A soft body made of a regular tetrahedral lattice.
 *
 * Constraints:
 *  - distance constraints on all unique tetrahedron edges
 *  - one volume constraint per tetrahedron
 *  - optional static ground plane per particle
 *
 * The surface triangles are extracted from the tetrahedral mesh and used for
 * rendering.
 */
class SoftBody {
public:
    explicit SoftBody(const SoftBodySettings& settings = {});

    SoftBody(const SoftBody&) = delete;
    SoftBody& operator=(const SoftBody&) = delete;
    SoftBody(SoftBody&&) = delete;
    SoftBody& operator=(SoftBody&&) = delete;

    void Step(real dt);

    // Rebuilds the body in place, keeping the same settings.
    void Rebuild();

    // Adds a static half-space collider for every particle.
    void AddGround(real y);

    [[nodiscard]] std::span<Particle> Particles() { return m_particles; }
    [[nodiscard]] std::span<const Particle> Particles() const {
        return m_particles;
    }

    [[nodiscard]] const std::vector<Tet>& Tets() const { return m_tets; }
    [[nodiscard]] const std::vector<uint32_t>& SurfaceTriangles() const {
        return m_surface_triangles;
    }

    [[nodiscard]] std::span<const DistanceConstraint> EdgeConstraints() const {
        return m_edges;
    }
    [[nodiscard]] std::span<const VolumeConstraint> VolumeConstraints() const {
        return m_volumes;
    }

    [[nodiscard]] uint32_t VertexCount() const {
        return static_cast<uint32_t>(m_particles.size());
    }
    [[nodiscard]] uint32_t TetCount() const {
        return static_cast<uint32_t>(m_tets.size());
    }
    [[nodiscard]] real TotalMass() const { return m_total_mass; }

private:
    void Build();
    void BuildTetrahedra(std::vector<real>& mass);
    void BuildConstraints();
    void BuildSurfaceTriangles();
    void RebuildConstraintPointers();
    void AddEdge(uint32_t a, uint32_t b);

    SoftBodySettings m_settings;
    std::vector<Particle> m_particles;
    std::vector<Tet> m_tets;
    std::vector<real> m_mass;

    std::vector<DistanceConstraint> m_edges;
    std::vector<VolumeConstraint> m_volumes;
    std::vector<PlaneCollisionConstraint> m_plane_collisions;
    std::vector<Constraint*> m_constraints;

    std::vector<uint32_t> m_surface_triangles;

    Solver m_solver;
    real m_total_mass{0};
};

}  // namespace toy_physics::pbd
