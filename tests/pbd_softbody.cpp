#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "toy_physics/pbd_sim/softbody.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

using namespace toy_physics;

namespace {

pbd::SoftBodySettings MakeSettings(uint32_t n = 4) {
    pbd::SoftBodySettings settings;
    settings.m_nx = n;
    settings.m_ny = n;
    settings.m_nz = n;
    settings.m_size = 1.0f;
    settings.m_density = 400.0f;
    settings.m_edge_compliance = 2e-4f;
    settings.m_volume_compliance = 1e-8f;
    settings.m_collision_thickness = 0.01f;
    settings.m_substep_num = 20;
    settings.m_iteration_num = 1;
    settings.m_center = Vector3{0, 2, 0};
    return settings;
}

real CurrentVolume(const pbd::SoftBody& body) {
    const auto particles = body.Particles();
    real volume = 0;
    for (const auto& tet : body.Tets()) {
        const Vector3& p0 = particles[tet.m_v[0]].m_position;
        const Vector3& p1 = particles[tet.m_v[1]].m_position;
        const Vector3& p2 = particles[tet.m_v[2]].m_position;
        const Vector3& p3 = particles[tet.m_v[3]].m_position;
        volume += (real{1} / real{6}) *
                  (p1 - p0).cross(p2 - p0).dot(p3 - p0);
    }
    return volume;
}

}  // namespace

TEST_CASE("Soft body mass equals density times volume") {
    const auto settings = MakeSettings();
    pbd::SoftBody body{settings};

    const real expected = settings.m_density * settings.m_size *
                          settings.m_size * settings.m_size;
    CHECK(body.TotalMass() ==
          Catch::Approx(static_cast<float>(expected)).margin(0.01f));
    CHECK(body.VertexCount() == 64);
    CHECK(body.TetCount() == 27 * 6);
}

TEST_CASE("Soft body constraints start satisfied") {
    pbd::SoftBody body{MakeSettings()};
    const auto particles = body.Particles();

    real max_edge_error = 0;
    for (const auto& c : body.EdgeConstraints()) {
        const real len =
            (particles[c.m_p1_index].m_position -
             particles[c.m_p2_index].m_position)
                .norm();
        max_edge_error =
            std::max(max_edge_error, std::abs(len - c.m_dist));
    }
    CHECK(max_edge_error < 1e-5f);

    real max_volume_error = 0;
    for (const auto& c : body.VolumeConstraints()) {
        const Vector3& p0 = particles[c.m_p1_index].m_position;
        const Vector3& p1 = particles[c.m_p2_index].m_position;
        const Vector3& p2 = particles[c.m_p3_index].m_position;
        const Vector3& p3 = particles[c.m_p4_index].m_position;
        const real volume =
            (real{1} / real{6}) * (p1 - p0).cross(p2 - p0).dot(p3 - p0);
        max_volume_error =
            std::max(max_volume_error, std::abs(volume - c.m_rest_volume));
    }
    CHECK(max_volume_error < 1e-6f);
}

TEST_CASE("Soft body falls onto the ground without penetrating") {
    auto settings = MakeSettings();
    pbd::SoftBody body{settings};
    body.AddGround(0);

    const real initial_volume = CurrentVolume(body);

    for (int frame = 0; frame < 240; ++frame) {
        body.Step(real{1} / real{60});
    }

    real min_y = std::numeric_limits<real>::max();
    real max_speed = 0;
    for (const auto& p : body.Particles()) {
        min_y = std::min(min_y, p.m_position.y());
        max_speed = std::max(max_speed, p.m_velocity.norm());
        CHECK(std::isfinite(p.m_position.x()));
        CHECK(std::isfinite(p.m_position.y()));
        CHECK(std::isfinite(p.m_position.z()));
    }
    CHECK(min_y > -5e-3f);
    CHECK(max_speed < real{0.5});

    const real volume = CurrentVolume(body);
    CHECK(volume > initial_volume * real{0.9});
    CHECK(volume < initial_volume * real{1.1});
}
