#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "toy_physics/pbd_sim/solver.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace toy_physics;

namespace {

pbd::Solver MakeSolver(uint32_t substeps, uint32_t iterations) {
    pbd::Solver solver;
    pbd::Solver::Settings settings;
    settings.m_substep_num = substeps;
    settings.m_iteration_num = iterations;
    solver.ChangeSettings(settings);
    return solver;
}

std::vector<pbd::Constraint*> MakeConstraintPtrs(
    std::vector<pbd::DistanceConstraint>& storage) {
    std::vector<pbd::Constraint*> ptrs;
    ptrs.reserve(storage.size());
    for (auto& c : storage) {
        ptrs.push_back(&c);
    }
    return ptrs;
}

}  // namespace

TEST_CASE("A distance constraint projects to its rest length") {
    std::vector<pbd::Particle> particles(2);
    particles[0].m_position = Vector3{0, 0, 0};
    particles[0].m_inv_mass = 0;
    particles[1].m_position = Vector3{1.2f, 0, 0};
    particles[1].m_inv_mass = 1;

    std::vector<pbd::DistanceConstraint> storage(1);
    storage[0].m_p1_index = 0;
    storage[0].m_p2_index = 1;
    storage[0].m_dist = 1;

    auto constraints = MakeConstraintPtrs(storage);

    auto solver = MakeSolver(1, 1);
    solver.Solve(particles, constraints, real{1} / real{60},
                 Vector3{0, 0, 0});

    REQUIRE((particles[1].m_position - particles[0].m_position).norm() ==
            Catch::Approx(1.0f).margin(1e-5f));
}

TEST_CASE("A pinned particle stays fixed under gravity") {
    constexpr int kSegments = 5;
    constexpr real kLength = real{0.5};
    const Vector3 anchor{0, 3, 0};

    std::vector<pbd::Particle> particles(kSegments + 1);
    for (int i = 0; i <= kSegments; ++i) {
        particles[i].m_position = anchor;
        particles[i].m_position.x() += static_cast<real>(i) * kLength;
        particles[i].m_inv_mass = (i == 0) ? real{0} : real{1};
    }

    std::vector<pbd::DistanceConstraint> storage(kSegments);
    for (int i = 0; i < kSegments; ++i) {
        storage[i].m_p1_index = static_cast<uint32_t>(i);
        storage[i].m_p2_index = static_cast<uint32_t>(i + 1);
        storage[i].m_dist = kLength;
    }

    auto constraints = MakeConstraintPtrs(storage);

    auto solver = MakeSolver(20, 1);
    for (int frame = 0; frame < 600; ++frame) {
        solver.Solve(particles, constraints, real{1} / real{60},
                     Vector3{0, -real{9.81}, 0});
    }

    for (int i = 0; i < 3; ++i) {
        CHECK(particles[0].m_position[i] ==
              Catch::Approx(anchor[i]).margin(1e-6f));
    }

    real max_stretch = 0;
    for (const auto& c : storage) {
        const real len =
            (particles[c.m_p1_index].m_position -
             particles[c.m_p2_index].m_position)
                .norm();
        max_stretch = std::max(max_stretch, std::abs(len - c.m_dist));
    }
    CHECK(max_stretch < real{0.05});
}

TEST_CASE("Compliance leaves a residual stretch") {
    std::vector<pbd::Particle> particles(2);
    particles[0].m_position = Vector3{0, 0, 0};
    particles[0].m_inv_mass = 0;
    particles[1].m_position = Vector3{1.2f, 0, 0};
    particles[1].m_inv_mass = 1;

    std::vector<pbd::DistanceConstraint> storage(1);
    storage[0].m_p1_index = 0;
    storage[0].m_p2_index = 1;
    storage[0].m_dist = 1;
    storage[0].m_compliance = 1e-3f;

    auto constraints = MakeConstraintPtrs(storage);

    auto solver = MakeSolver(1, 1);
    solver.Solve(particles, constraints, real{1} / real{60},
                 Vector3{0, 0, 0});

    const real len =
        (particles[1].m_position - particles[0].m_position).norm();

    CHECK(len > real{1.0});
    CHECK(len < real{1.2});
}

TEST_CASE("Per-particle accelerations are applied") {
    std::vector<pbd::Particle> particles(1);
    particles[0].m_position = Vector3{0, 0, 0};
    particles[0].m_inv_mass = 1;

    std::vector<pbd::Constraint*> constraints;
    std::vector<Vector3> accelerations(1, Vector3{0, 0, 8});

    auto solver = MakeSolver(60, 1);
    solver.Solve(particles, constraints, real{1}, Vector3{0, 0, 0},
                 accelerations);

    CHECK(particles[0].m_position.z() > real{3.9});
}

TEST_CASE("Wind deflects a pendulum") {
    std::vector<pbd::Particle> particles(2);
    particles[0].m_position = Vector3{0, 2, 0};
    particles[0].m_inv_mass = 0;
    particles[1].m_position = Vector3{0, 0, 0};
    particles[1].m_inv_mass = 1;

    std::vector<pbd::DistanceConstraint> storage(1);
    storage[0].m_p1_index = 0;
    storage[0].m_p2_index = 1;
    storage[0].m_dist = 2;

    auto constraints = MakeConstraintPtrs(storage);
    std::vector<Vector3> accelerations(2, Vector3{0, 0, 8});

    auto solver = MakeSolver(20, 1);
    for (int frame = 0; frame < 120; ++frame) {
        solver.Solve(particles, constraints, real{1} / real{60},
                     Vector3{0, -real{9.81}, 0}, accelerations);
    }

    CHECK(std::abs(particles[1].m_position.z()) > real{0.5});
}

TEST_CASE("Wind deflects a multi-segment chain") {
    constexpr int kCount = 4;
    std::vector<pbd::Particle> particles(kCount);
    for (int i = 0; i < kCount; ++i) {
        particles[i].m_position = Vector3{0, static_cast<real>(kCount - 1 - i), 0};
        particles[i].m_inv_mass = (i == 0) ? real{0} : real{1};
    }

    std::vector<pbd::DistanceConstraint> storage(kCount - 1);
    for (int i = 0; i < kCount - 1; ++i) {
        storage[i].m_p1_index = static_cast<uint32_t>(i);
        storage[i].m_p2_index = static_cast<uint32_t>(i + 1);
        storage[i].m_dist = 1;
    }

    auto constraints = MakeConstraintPtrs(storage);
    std::vector<Vector3> accelerations(kCount, Vector3{0, 0, 8});

    auto solver = MakeSolver(20, 1);
    for (int frame = 0; frame < 120; ++frame) {
        solver.Solve(particles, constraints, real{1} / real{60},
                     Vector3{0, -real{9.81}, 0}, accelerations);
    }

    CHECK(std::abs(particles[kCount - 1].m_position.z()) > real{0.5});
}

TEST_CASE("Wind deflects a two-column ladder") {
    constexpr int kRows = 3;
    constexpr int kCols = 2;
    std::vector<pbd::Particle> particles(kRows * kCols);
    for (int row = 0; row < kRows; ++row) {
        for (int col = 0; col < kCols; ++col) {
            auto& p = particles[row * kCols + col];
            p.m_position = Vector3{static_cast<real>(col * 2 - 1),
                                   static_cast<real>(kRows - 1 - row), 0};
            p.m_inv_mass = (row == 0) ? real{0} : real{1};
        }
    }

    std::vector<pbd::DistanceConstraint> storage;
    auto add = [&](uint32_t a, uint32_t b, real rest) {
        pbd::DistanceConstraint c;
        c.m_p1_index = a;
        c.m_p2_index = b;
        c.m_dist = rest;
        storage.push_back(c);
    };
    for (int row = 0; row < kRows; ++row) {
        add(static_cast<uint32_t>(row * kCols),
            static_cast<uint32_t>(row * kCols + 1), 2);
    }
    for (int row = 0; row + 1 < kRows; ++row) {
        for (int col = 0; col < kCols; ++col) {
            add(static_cast<uint32_t>(row * kCols + col),
                static_cast<uint32_t>((row + 1) * kCols + col), 1);
        }
    }

    auto constraints = MakeConstraintPtrs(storage);
    std::vector<Vector3> accelerations(kRows * kCols, Vector3{0, 0, 8});

    auto solver = MakeSolver(20, 1);
    for (int frame = 0; frame < 120; ++frame) {
        solver.Solve(particles, constraints, real{1} / real{60},
                     Vector3{0, -real{9.81}, 0}, accelerations);
    }

    CHECK(std::abs(particles[(kRows - 1) * kCols].m_position.z()) >
          real{0.5});
}

TEST_CASE("Free particles follow gravity") {
    std::vector<pbd::Particle> particles(1);
    particles[0].m_position = Vector3{0, 1, 0};
    particles[0].m_inv_mass = 1;

    std::vector<pbd::Constraint*> constraints;

    auto solver = MakeSolver(1, 1);
    const real dt = real{1} / real{60};
    solver.Solve(particles, constraints, dt, Vector3{0, -real{9.81}, 0});

    CHECK(particles[0].m_velocity.y() ==
          Catch::Approx(-real{9.81} * dt).margin(1e-5f));
}
