#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "toy_physics/pbd_sim/cloth.hpp"

#include <cmath>
#include <vector>

using namespace toy_physics;

namespace {

pbd::ClothSettings MakeSettings(uint32_t nx = 8, uint32_t ny = 8) {
    pbd::ClothSettings settings;
    settings.m_nx = nx;
    settings.m_ny = ny;
    settings.m_density = 0.2f;
    settings.m_bend_compliance = 1e-3f;
    settings.m_substep_num = 20;
    settings.m_iteration_num = 1;
    return settings;
}

real MaxRelativeStretch(std::span<const pbd::Particle> particles,
                        std::span<const pbd::DistanceConstraint> constraints) {
    real max_error = 0;
    for (const auto& c : constraints) {
        const real len =
            (particles[c.m_p1_index].m_position -
             particles[c.m_p2_index].m_position)
                .norm();
        if (c.m_dist > real{0}) {
            max_error = std::max(
                max_error, std::abs(len - c.m_dist) / c.m_dist);
        }
    }
    return max_error;
}

real MaxDihedralError(std::span<const pbd::Particle> particles,
                      std::span<const pbd::DihedralConstraint> constraints) {
    real max_error = 0;
    for (const auto& c : constraints) {
        const Vector3& p1 = particles[c.m_p1_index].m_position;
        const Vector3& p2 = particles[c.m_p2_index].m_position;
        const Vector3& p3 = particles[c.m_p3_index].m_position;
        const Vector3& p4 = particles[c.m_p4_index].m_position;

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
        const real d = std::clamp((c1 / len1).dot(c2 / len2),
                                  real{-1} + real{1e-6},
                                  real{1} - real{1e-6});
        max_error = std::max(max_error, std::abs(std::acos(d) - c.m_phi0));
    }
    return max_error;
}

}  // namespace

TEST_CASE("Cloth mass matches density times area") {
    pbd::Cloth cloth{2, 2, MakeSettings()};

    // 0.2 kg/m^2 over 2m x 2m.
    CHECK(cloth.TotalMass() == Catch::Approx(0.8f).margin(0.01f));
}

TEST_CASE("Cloth constraints start satisfied") {
    pbd::Cloth cloth{2, 2, MakeSettings()};

    const auto particles = cloth.Particles();
    CHECK(MaxRelativeStretch(particles, cloth.StretchConstraints()) < 1e-5f);
    CHECK(MaxRelativeStretch(particles, cloth.ShearConstraints()) < 1e-5f);
    CHECK(MaxDihedralError(particles, cloth.BendingConstraints()) < 1e-5f);
}

TEST_CASE("The top row of the cloth stays pinned") {
    pbd::Cloth cloth{2, 2, MakeSettings()};
    const auto particles = cloth.Particles();

    std::vector<Vector3> pinned;
    for (uint32_t x = 0; x < cloth.Nx(); ++x) {
        pinned.push_back(particles[x].m_position);
    }

    for (int frame = 0; frame < 120; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, 0});
    }

    for (uint32_t x = 0; x < cloth.Nx(); ++x) {
        CHECK(cloth.Particles()[x].m_position.isApprox(pinned[x], 1e-6f));
    }
}

TEST_CASE("A hanging cloth does not overstretch") {
    pbd::Cloth cloth{2, 2, MakeSettings()};

    for (int frame = 0; frame < 300; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, 0});
    }

    const real error =
        MaxRelativeStretch(cloth.Particles(), cloth.StretchConstraints());
    CHECK(error < real{0.02});
}

TEST_CASE("Wind pushes the cloth out of plane") {
    pbd::Cloth cloth{2, 2, MakeSettings()};

    for (int frame = 0; frame < 120; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, real{8}});
    }

    real max_z = 0;
    for (const auto& p : cloth.Particles()) {
        max_z = std::max(max_z, std::abs(p.m_position.z()));
    }
    CHECK(max_z > real{0.01});
}

TEST_CASE("Soft cloth flutters under wind") {
    auto settings = MakeSettings();
    settings.m_stretch_compliance = 1e-5f;
    settings.m_shear_compliance = 1e-5f;
    settings.m_bend_compliance = 0.1f;

    pbd::Cloth cloth{4, 4, settings};

    for (int frame = 0; frame < 120; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, real{30}});
    }

    real max_z = 0;
    for (const auto& p : cloth.Particles()) {
        max_z = std::max(max_z, std::abs(p.m_position.z()));
    }
    CHECK(max_z > real{0.5});
}

TEST_CASE("Dihedral projection reduces the bending error") {
    auto settings = MakeSettings(6, 6);
    settings.m_gravity = Vector3{0, 0, 0};
    pbd::Cloth cloth{4, 4, settings};

    // Push an interior vertex out of plane to create a fold.
    auto particles = cloth.Particles();
    const uint32_t index = 2 * cloth.Nx() + 2;
    particles[index].m_position.z() += real{0.4};

    const real before =
        MaxDihedralError(cloth.Particles(), cloth.BendingConstraints());
    REQUIRE(before > real{0.05});

    for (int frame = 0; frame < 120; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, 0});
    }

    const real after =
        MaxDihedralError(cloth.Particles(), cloth.BendingConstraints());
    CHECK(after < before * real{0.5});
}

TEST_CASE("A sphere collision pushes a particle to the surface") {
    std::vector<pbd::Particle> particles(1);
    particles[0].m_position = Vector3{0.1f, 0, 0};
    particles[0].m_inv_mass = 1;

    pbd::SphereCollisionConstraint constraint;
    constraint.m_particle_index = 0;
    constraint.m_center = Vector3{0, 0, 0};
    constraint.m_radius = 1;

    constraint.Solve(particles, real{1} / real{60});

    CHECK(particles[0].m_position.norm() ==
          Catch::Approx(1.0f).margin(1e-5f));
}

TEST_CASE("Cloth does not penetrate a static sphere") {
    auto settings = MakeSettings(8, 8);
    settings.m_stretch_compliance = 1e-5f;
    settings.m_shear_compliance = 1e-5f;
    settings.m_bend_compliance = 0.1f;
    settings.m_collision_thickness = 0.02f;

    pbd::Cloth cloth{2, 2, settings};
    const Vector3 center{0, 1, 0.5f};
    const real radius = 0.3f;
    cloth.AddSphere(center, radius);

    for (int frame = 0; frame < 180; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, real{20}});
    }

    const real min_distance = radius + settings.m_collision_thickness;
    for (const auto& p : cloth.Particles()) {
        CHECK((p.m_position - center).norm() > min_distance - 5e-3f);
        CHECK(std::isfinite(p.m_position.x()));
        CHECK(std::isfinite(p.m_position.y()));
        CHECK(std::isfinite(p.m_position.z()));
    }
}

TEST_CASE("Wind keeps the cloth finite") {
    pbd::Cloth cloth{2, 2, MakeSettings()};

    for (int frame = 0; frame < 300; ++frame) {
        cloth.Step(real{1} / real{60}, Vector3{0, 0, real{8}});
    }

    for (const auto& p : cloth.Particles()) {
        CHECK(std::isfinite(p.m_position.x()));
        CHECK(std::isfinite(p.m_position.y()));
        CHECK(std::isfinite(p.m_position.z()));
    }
}
