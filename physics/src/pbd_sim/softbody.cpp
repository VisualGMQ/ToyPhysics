#include "toy_physics/pbd_sim/softbody.hpp"

#include "toy_physics/common/check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace toy_physics::pbd {

SoftBody::SoftBody(const SoftBodySettings& settings) : m_settings{settings} {
    TOY_ASSERT(m_settings.m_nx >= 2);
    TOY_ASSERT(m_settings.m_ny >= 2);
    TOY_ASSERT(m_settings.m_nz >= 2);
    TOY_ASSERT(m_settings.m_substep_num > 0);
    TOY_ASSERT(m_settings.m_iteration_num > 0);

    Solver::Settings solver_settings;
    solver_settings.m_substep_num = m_settings.m_substep_num;
    solver_settings.m_iteration_num = m_settings.m_iteration_num;
    m_solver.ChangeSettings(solver_settings);

    Build();
}

void SoftBody::Rebuild() {
    Build();
}

void SoftBody::Build() {
    const uint32_t nx = m_settings.m_nx;
    const uint32_t ny = m_settings.m_ny;
    const uint32_t nz = m_settings.m_nz;
    const uint32_t count = nx * ny * nz;

    m_particles.assign(count, Particle{});
    for (uint32_t z = 0; z < nz; ++z) {
        for (uint32_t y = 0; y < ny; ++y) {
            for (uint32_t x = 0; x < nx; ++x) {
                const real u =
                    static_cast<real>(x) / static_cast<real>(nx - 1) -
                    real{0.5};
                const real v =
                    static_cast<real>(y) / static_cast<real>(ny - 1) -
                    real{0.5};
                const real w =
                    static_cast<real>(z) / static_cast<real>(nz - 1) -
                    real{0.5};

                const uint32_t index = x + nx * (y + ny * z);
                m_particles[index].m_position =
                    m_settings.m_center +
                    Vector3{u, v, w} * m_settings.m_size;
                m_particles[index].m_inv_mass = real{1};
            }
        }
    }

    m_mass.assign(count, real{0});
    m_tets.clear();
    BuildTetrahedra(m_mass);

    m_total_mass = real{0};
    for (uint32_t i = 0; i < count; ++i) {
        m_total_mass += m_mass[i];
        m_particles[i].m_inv_mass =
            m_mass[i] > real{0} ? real{1} / m_mass[i] : real{0};
    }

    m_plane_collisions.clear();
    BuildConstraints();
    BuildSurfaceTriangles();
    RebuildConstraintPointers();
}

void SoftBody::BuildTetrahedra(std::vector<real>& mass) {
    const uint32_t nx = m_settings.m_nx;
    const uint32_t ny = m_settings.m_ny;
    const uint32_t nz = m_settings.m_nz;

    // Cube corner positions as local coordinates (x, y, z) in {0,1}.
    constexpr int kCorner[8][3] = {
        {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0},
        {0, 0, 1}, {1, 0, 1}, {0, 1, 1}, {1, 1, 1},
    };

    // Six tetrahedra sharing the (0,0,0)-(1,1,1) diagonal.
    constexpr int kLocalTet[6][4] = {
        {0, 1, 3, 7}, {0, 1, 5, 7}, {0, 2, 3, 7},
        {0, 2, 6, 7}, {0, 4, 5, 7}, {0, 4, 6, 7},
    };

    auto vertexIndex = [&](uint32_t x, uint32_t y, uint32_t z) {
        return x + nx * (y + ny * z);
    };

    for (uint32_t z = 0; z + 1 < nz; ++z) {
        for (uint32_t y = 0; y + 1 < ny; ++y) {
            for (uint32_t x = 0; x + 1 < nx; ++x) {
                uint32_t cube[8];
                for (int c = 0; c < 8; ++c) {
                    cube[c] = vertexIndex(
                        x + static_cast<uint32_t>(kCorner[c][0]),
                        y + static_cast<uint32_t>(kCorner[c][1]),
                        z + static_cast<uint32_t>(kCorner[c][2]));
                }

                for (int t = 0; t < 6; ++t) {
                    uint32_t v[4];
                    for (int k = 0; k < 4; ++k) {
                        v[k] = cube[kLocalTet[t][k]];
                    }

                    const Vector3& p0 = m_particles[v[0]].m_position;
                    const Vector3& p1 = m_particles[v[1]].m_position;
                    const Vector3& p2 = m_particles[v[2]].m_position;
                    const Vector3& p3 = m_particles[v[3]].m_position;

                    real volume = (real{1} / real{6}) *
                                  (p1 - p0).cross(p2 - p0).dot(p3 - p0);
                    if (volume < real{0}) {
                        std::swap(v[1], v[2]);
                        volume = -volume;
                    }
                    if (volume < real{1e-12}) {
                        continue;
                    }

                    Tet tet;
                    tet.m_v = {v[0], v[1], v[2], v[3]};
                    tet.m_rest_volume = volume;
                    m_tets.push_back(tet);

                    const real vertex_mass =
                        m_settings.m_density * volume / real{4};
                    for (int k = 0; k < 4; ++k) {
                        mass[v[k]] += vertex_mass;
                    }
                }
            }
        }
    }
}

void SoftBody::AddEdge(uint32_t a, uint32_t b) {
    DistanceConstraint c;
    c.m_p1_index = a;
    c.m_p2_index = b;
    c.m_dist =
        (m_particles[a].m_position - m_particles[b].m_position).norm();
    c.m_compliance = m_settings.m_edge_compliance;
    m_edges.push_back(c);
}

void SoftBody::BuildConstraints() {
    constexpr int kEdge[6][2] = {
        {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3},
    };

    m_edges.clear();
    m_volumes.clear();

    std::unordered_set<uint64_t> edge_keys;
    edge_keys.reserve(m_tets.size() * 6);

    for (const Tet& tet : m_tets) {
        for (const auto& e : kEdge) {
            uint32_t a = tet.m_v[static_cast<size_t>(e[0])];
            uint32_t b = tet.m_v[static_cast<size_t>(e[1])];
            if (a > b) {
                std::swap(a, b);
            }
            const uint64_t key = (static_cast<uint64_t>(a) << 32) | b;
            if (edge_keys.insert(key).second) {
                AddEdge(a, b);
            }
        }

        VolumeConstraint volume;
        volume.m_p1_index = tet.m_v[0];
        volume.m_p2_index = tet.m_v[1];
        volume.m_p3_index = tet.m_v[2];
        volume.m_p4_index = tet.m_v[3];
        volume.m_rest_volume = tet.m_rest_volume;
        volume.m_compliance = m_settings.m_volume_compliance;
        m_volumes.push_back(volume);
    }

    m_plane_collisions.clear();
}

void SoftBody::BuildSurfaceTriangles() {
    struct FaceRecord {
        uint32_t m_count{0};
        uint32_t m_a{0};
        uint32_t m_b{0};
        uint32_t m_c{0};
    };

    constexpr int kFace[4][3] = {
        {1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1},
    };

    std::unordered_map<uint64_t, FaceRecord> faces;
    faces.reserve(m_tets.size() * 4);

    auto makeKey = [](uint32_t a, uint32_t b, uint32_t c) {
        uint32_t sorted[3] = {a, b, c};
        std::sort(sorted, sorted + 3);
        return (static_cast<uint64_t>(sorted[0]) << 42) |
               (static_cast<uint64_t>(sorted[1]) << 21) | sorted[2];
    };

    for (const Tet& tet : m_tets) {
        const Vector3 centroid =
            (m_particles[tet.m_v[0]].m_position +
             m_particles[tet.m_v[1]].m_position +
             m_particles[tet.m_v[2]].m_position +
             m_particles[tet.m_v[3]].m_position) /
            real{4};

        for (const auto& face : kFace) {
            uint32_t a = tet.m_v[static_cast<size_t>(face[0])];
            uint32_t b = tet.m_v[static_cast<size_t>(face[1])];
            uint32_t c = tet.m_v[static_cast<size_t>(face[2])];

            const Vector3& pa = m_particles[a].m_position;
            const Vector3& pb = m_particles[b].m_position;
            const Vector3& pc = m_particles[c].m_position;
            const Vector3 normal = (pb - pa).cross(pc - pa);
            const Vector3 face_centroid = (pa + pb + pc) / real{3};
            if (normal.dot(face_centroid - centroid) < real{0}) {
                std::swap(b, c);
            }

            const uint64_t key = makeKey(a, b, c);
            FaceRecord& record = faces[key];
            if (record.m_count == 0) {
                record.m_a = a;
                record.m_b = b;
                record.m_c = c;
            }
            ++record.m_count;
        }
    }

    m_surface_triangles.clear();
    for (const auto& [key, record] : faces) {
        (void)key;
        if (record.m_count == 1) {
            m_surface_triangles.push_back(record.m_a);
            m_surface_triangles.push_back(record.m_b);
            m_surface_triangles.push_back(record.m_c);
        }
    }
}

void SoftBody::RebuildConstraintPointers() {
    m_constraints.clear();
    m_constraints.reserve(m_edges.size() + m_volumes.size() +
                          m_plane_collisions.size());

    for (auto& c : m_edges) {
        m_constraints.push_back(&c);
    }
    for (auto& c : m_volumes) {
        m_constraints.push_back(&c);
    }
    for (auto& c : m_plane_collisions) {
        m_constraints.push_back(&c);
    }
}

void SoftBody::AddGround(real y) {
    m_plane_collisions.clear();

    const uint32_t count = static_cast<uint32_t>(m_particles.size());
    m_plane_collisions.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        PlaneCollisionConstraint c;
        c.m_particle_index = i;
        c.m_normal = Vector3{0, 1, 0};
        c.m_offset = y + m_settings.m_collision_thickness;
        m_plane_collisions.push_back(c);
    }

    RebuildConstraintPointers();
}

void SoftBody::Step(real dt) {
    if (dt <= real{0}) {
        return;
    }

    m_solver.Solve(m_particles, m_constraints, dt, m_settings.m_gravity);

    // Global velocity damping helps the body settle instead of bouncing.
    if (m_settings.m_damping > real{0}) {
        const real scale = std::exp(-m_settings.m_damping * dt);
        for (auto& p : m_particles) {
            p.m_velocity *= scale;
        }
    }

    // Inelastic contacts: remove the normal velocity of particles that are at
    // the ground, including the outward velocity produced by the projection.
    for (const auto& c : m_plane_collisions) {
        Particle& p = m_particles[c.m_particle_index];
        const real distance =
            c.m_normal.dot(p.m_position) - c.m_offset;
        if (distance <= m_settings.m_contact_slop) {
            const real vn = c.m_normal.dot(p.m_velocity);
            p.m_velocity -= vn * c.m_normal;
        }
    }
}

}  // namespace toy_physics::pbd
