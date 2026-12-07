#include "toy_physics/pbd_sim/cloth.hpp"

#include "toy_physics/common/check.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_map>

namespace toy_physics::pbd {

Cloth::Cloth(real width, real height, const ClothSettings& settings)
    : m_settings{settings}, m_width{width}, m_height{height} {
    TOY_ASSERT(m_settings.m_nx >= 2);
    TOY_ASSERT(m_settings.m_ny >= 2);
    TOY_ASSERT(m_settings.m_substep_num > 0);
    TOY_ASSERT(m_settings.m_iteration_num > 0);

    Solver::Settings solver_settings;
    solver_settings.m_substep_num = m_settings.m_substep_num;
    solver_settings.m_iteration_num = m_settings.m_iteration_num;
    m_solver.ChangeSettings(solver_settings);

    Build(width, height);
}

void Cloth::Rebuild() {
    Build(m_width, m_height);
}

uint32_t Cloth::Nx() const {
    return m_settings.m_nx;
}

uint32_t Cloth::Ny() const {
    return m_settings.m_ny;
}

real Cloth::Width() const {
    return m_width;
}

real Cloth::Height() const {
    return m_height;
}

real Cloth::TotalMass() const {
    return m_total_mass;
}

const std::vector<uint32_t>& Cloth::Triangles() const {
    return m_triangles;
}

std::span<const DistanceConstraint> Cloth::StretchConstraints() const {
    return m_stretch;
}

std::span<const DistanceConstraint> Cloth::ShearConstraints() const {
    return m_shear;
}

std::span<const DihedralConstraint> Cloth::BendingConstraints() const {
    return m_bending;
}

void Cloth::AddDistance(std::vector<DistanceConstraint>& out, uint32_t a,
                        uint32_t b, real compliance) {
    DistanceConstraint c;
    c.m_p1_index = a;
    c.m_p2_index = b;
    c.m_dist = (m_particles[a].m_position - m_particles[b].m_position).norm();
    c.m_compliance = compliance;
    out.push_back(c);
}

void Cloth::AddSphere(const Vector3& center, real radius) {
    const real effective_radius =
        radius + m_settings.m_collision_thickness;
    const uint32_t count = m_settings.m_nx * m_settings.m_ny;

    m_sphere_collisions.reserve(m_sphere_collisions.size() + count);
    for (uint32_t i = 0; i < count; ++i) {
        SphereCollisionConstraint c;
        c.m_particle_index = i;
        c.m_center = center;
        c.m_radius = effective_radius;
        m_sphere_collisions.push_back(c);
    }

    RebuildConstraintPointers();
}

void Cloth::RebuildConstraintPointers() {
    m_constraints.clear();
    m_constraints.reserve(m_stretch.size() + m_shear.size() +
                          m_bending.size() +
                          m_sphere_collisions.size());

    for (auto& c : m_stretch) {
        m_constraints.push_back(&c);
    }
    for (auto& c : m_shear) {
        m_constraints.push_back(&c);
    }
    for (auto& c : m_bending) {
        m_constraints.push_back(&c);
    }
    for (auto& c : m_sphere_collisions) {
        m_constraints.push_back(&c);
    }
}

void Cloth::Build(real width, real height) {
    const uint32_t nx = m_settings.m_nx;
    const uint32_t ny = m_settings.m_ny;
    const uint32_t n = nx * ny;

    m_particles.assign(n, Particle{});
    for (uint32_t y = 0; y < ny; ++y) {
        for (uint32_t x = 0; x < nx; ++x) {
            const real u = static_cast<real>(x) / static_cast<real>(nx - 1);
            const real v = static_cast<real>(y) / static_cast<real>(ny - 1);
            const real px = (u - real{0.5}) * width;
            const real py = (real{1} - v) * height;
            const real pz = real{0.03} * std::sin(real{2} * std::numbers::pi_v<real> * u) * std::sin(real{2} * std::numbers::pi_v<real> * v);
            m_particles[y * nx + x].m_position = Vector3{px, py, pz};
            m_particles[y * nx + x].m_inv_mass = real{1};
        }
    }

    // Build triangles and accumulate vertex masses from triangle areas.
    std::vector<real> mass(n, real{0});
    m_triangles.clear();
    m_triangles.reserve(2 * (nx - 1) * (ny - 1) * 3);

    auto add_triangle = [&](uint32_t a, uint32_t b, uint32_t c) {
        m_triangles.push_back(a);
        m_triangles.push_back(b);
        m_triangles.push_back(c);

        const Vector3& p0 = m_particles[a].m_position;
        const Vector3& p1 = m_particles[b].m_position;
        const Vector3& p2 = m_particles[c].m_position;
        const real area =
            real{0.5} * (p1 - p0).cross(p2 - p0).norm();
        const real m = m_settings.m_density * area / real{3};

        mass[a] += m;
        mass[b] += m;
        mass[c] += m;
    };

    for (uint32_t y = 0; y + 1 < ny; ++y) {
        for (uint32_t x = 0; x + 1 < nx; ++x) {
            const uint32_t i0 = y * nx + x;
            const uint32_t i1 = i0 + 1;
            const uint32_t i2 = i0 + nx;
            const uint32_t i3 = i2 + 1;
            add_triangle(i0, i2, i3);
            add_triangle(i0, i3, i1);
        }
    }

    m_total_mass = real{0};
    for (uint32_t i = 0; i < n; ++i) {
        m_total_mass += mass[i];
        m_particles[i].m_inv_mass =
            mass[i] > real{0} ? real{1} / mass[i] : real{0};
    }

    // Pin the top row.
    for (uint32_t x = 0; x < nx; ++x) {
        m_particles[x].m_inv_mass = 0;
    }

    const uint32_t stretch_count = (nx - 1) * ny + nx * (ny - 1);
    const uint32_t shear_count = 2 * (nx - 1) * (ny - 1);

    m_stretch.clear();
    m_shear.clear();
    m_bending.clear();
    m_sphere_collisions.clear();
    m_stretch.reserve(stretch_count);
    m_shear.reserve(shear_count);
    m_bending.reserve(m_triangles.size());

    // Stretch: horizontal and vertical edges.
    for (uint32_t y = 0; y < ny; ++y) {
        for (uint32_t x = 0; x < nx; ++x) {
            const uint32_t i = y * nx + x;
            if (x + 1 < nx) {
                AddDistance(m_stretch, i, i + 1, m_settings.m_stretch_compliance);
            }
            if (y + 1 < ny) {
                AddDistance(m_stretch, i, i + nx, m_settings.m_stretch_compliance);
            }
        }
    }

    // Shear: both diagonals of every quad.
    for (uint32_t y = 0; y + 1 < ny; ++y) {
        for (uint32_t x = 0; x + 1 < nx; ++x) {
            const uint32_t i0 = y * nx + x;
            const uint32_t i1 = i0 + 1;
            const uint32_t i2 = i0 + nx;
            const uint32_t i3 = i2 + 1;
            AddDistance(m_shear, i0, i3, m_settings.m_shear_compliance);
            AddDistance(m_shear, i1, i2, m_settings.m_shear_compliance);
        }
    }

    // Bending: one dihedral constraint per interior edge, i.e. per edge that
    // is shared by exactly two triangles. Build an edge map first.
    struct EdgeRecord {
        uint32_t m_v0{0};
        uint32_t m_v1{0};
        uint32_t m_third0{0};
        uint32_t m_third1{0};
        uint32_t m_tri0{std::numeric_limits<uint32_t>::max()};
        uint32_t m_tri1{std::numeric_limits<uint32_t>::max()};
    };

    std::unordered_map<uint64_t, EdgeRecord> edges;
    edges.reserve(m_triangles.size());

    auto add_edge = [&](uint32_t a, uint32_t b, uint32_t third,
                        uint32_t tri) {
        const uint32_t v0 = std::min(a, b);
        const uint32_t v1 = std::max(a, b);
        const uint64_t key = (static_cast<uint64_t>(v0) << 32) | v1;
        auto [it, inserted] = edges.try_emplace(key);
        EdgeRecord& record = it->second;
        if (inserted) {
            record.m_v0 = v0;
            record.m_v1 = v1;
            record.m_third0 = third;
            record.m_tri0 = tri;
        } else if (record.m_tri1 == std::numeric_limits<uint32_t>::max()) {
            record.m_third1 = third;
            record.m_tri1 = tri;
        }
    };

    for (uint32_t t = 0; t + 2 < m_triangles.size(); t += 3) {
        const uint32_t a = m_triangles[t];
        const uint32_t b = m_triangles[t + 1];
        const uint32_t c = m_triangles[t + 2];
        const uint32_t tri = t / 3;
        add_edge(a, b, c, tri);
        add_edge(b, c, a, tri);
        add_edge(c, a, b, tri);
    }

    constexpr real kDihedralEps = real{1e-6};
    constexpr uint32_t kInvalid = std::numeric_limits<uint32_t>::max();

    for (const auto& [key, record] : edges) {
        (void)key;
        if (record.m_tri1 == kInvalid ||
            record.m_third0 == record.m_third1) {
            continue;
        }

        DihedralConstraint dc;
        dc.m_p1_index = record.m_v0;
        dc.m_p2_index = record.m_v1;
        dc.m_p3_index = record.m_third0;
        dc.m_p4_index = record.m_third1;
        dc.m_compliance = m_settings.m_bend_compliance;

        const Vector3& p1 = m_particles[dc.m_p1_index].m_position;
        const Vector3& p2 = m_particles[dc.m_p2_index].m_position;
        const Vector3& p3 = m_particles[dc.m_p3_index].m_position;
        const Vector3& p4 = m_particles[dc.m_p4_index].m_position;

        const Vector3 r2 = p2 - p1;
        const Vector3 r3 = p3 - p1;
        const Vector3 r4 = p4 - p1;
        const Vector3 c1 = r2.cross(r3);
        const Vector3 c2 = r2.cross(r4);
        const real len1 = c1.norm();
        const real len2 = c2.norm();
        if (len1 < kREAL_EPSILON || len2 < kREAL_EPSILON) {
            continue;
        }

        const Vector3 n1 = c1 / len1;
        const Vector3 n2 = c2 / len2;
        const real d = std::clamp(n1.dot(n2), -real{1} + kDihedralEps,
                                  real{1} - kDihedralEps);
        dc.m_phi0 = std::acos(d);

        m_bending.push_back(dc);
    }

    // Constraint pointer list. Build after all storage is final: resizing the
    // vectors afterwards would invalidate these pointers.
    RebuildConstraintPointers();

    m_accelerations.assign(n, Vector3::Zero());
    m_time = real{0};
}

void Cloth::Step(real dt, Vector3 wind) {
    if (dt <= real{0}) {
        return;
    }

    const uint32_t nx = m_settings.m_nx;
    const uint32_t ny = m_settings.m_ny;

    // Travelling wave so the wind is not perfectly uniform; otherwise the
    // sheet just leans over instead of rippling.
    for (uint32_t y = 0; y < ny; ++y) {
        for (uint32_t x = 0; x < nx; ++x) {
            const real wave =
                real{0.7} +
                real{0.3} * std::sin(real{2.2} * static_cast<real>(x) +
                                     real{0.8} * static_cast<real>(y) +
                                     real{2.5} * m_time);
            m_accelerations[y * nx + x] = wind * wave;
        }
    }

    m_solver.Solve(m_particles, m_constraints, dt, m_settings.m_gravity,
                   m_accelerations);
    m_time += dt;
}

}  // namespace toy_physics::pbd
