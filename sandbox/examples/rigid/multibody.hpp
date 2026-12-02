#pragma once

#include "sim_context.hpp"

#include <array>
#include <random>
#include <span>
#include <vector>

namespace rigid_multibody {

inline const std::array<toy_physics::Vector3, 6>& WedgeVertices() {
    static const std::array<toy_physics::Vector3, 6> kVertices = {
        toy_physics::Vector3{-0.8f, -0.5f, -0.5f},
        toy_physics::Vector3{ 0.8f, -0.5f, -0.5f},
        toy_physics::Vector3{ 0.0f, -0.5f,  0.6f},
        toy_physics::Vector3{-0.8f,  0.5f, -0.5f},
        toy_physics::Vector3{ 0.8f,  0.5f, -0.5f},
        toy_physics::Vector3{ 0.0f,  0.5f,  0.6f},
    };
    return kVertices;
}

inline void DrawWedge(const toy_physics::Transform& transform,
                      std::span<const toy_physics::Vector3> vertices,
                      ::Color fill, ::Color wire) {
    if (vertices.size() < 6) {
        return;
    }

    static constexpr int kTriangles[8][3] = {
        {0, 1, 2},
        {3, 4, 5},
        {0, 3, 4},
        {0, 4, 1},
        {1, 4, 5},
        {1, 5, 2},
        {2, 5, 3},
        {2, 3, 0},
    };

    static constexpr int kEdges[9][2] = {
        {0, 1},
        {1, 2},
        {2, 0},
        {3, 4},
        {4, 5},
        {5, 3},
        {0, 3},
        {1, 4},
        {2, 5},
    };

    std::array<::Vector3, 6> world;
    for (size_t i = 0; i < 6; ++i) {
        world[i] = rigid_examples::ToRay(transform.TransformBy(vertices[i]));
    }

    rlDisableBackfaceCulling();
    for (const auto& triangle : kTriangles) {
        DrawTriangle3D(world[triangle[0]], world[triangle[1]],
                       world[triangle[2]], fill);
    }
    rlEnableBackfaceCulling();

    for (const auto& edge : kEdges) {
        DrawLine3D(world[edge[0]], world[edge[1]], wire);
    }
}

}  // namespace rigid_multibody

class RigidMultiBodyExample : public rigid_examples::SimContext {
public:
    RigidMultiBodyExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        settings.m_solver_settings.m_iter_num = 20;
        CreateWorld(settings);

        constexpr toy_physics::real kDeg =
            static_cast<toy_physics::real>(3.14159265358979323846 / 180.0);

        auto add_static_box = [&](const toy_physics::Vector3& half_extent,
                                  const toy_physics::Vector3& position,
                                  const toy_physics::Quaternion& rotation,
                                  toy_physics::real friction, ::Color color) {
            AddStaticBox(half_extent, position, rotation, color, friction);
        };

        add_static_box(toy_physics::Vector3{7.f, 0.5f, 7.f},
                       toy_physics::Vector3{0.f, -0.5f, 0.f},
                       toy_physics::Quaternion::Identity(), 0.8f,
                       ::Color{85, 85, 95, 255});

        add_static_box(toy_physics::Vector3{7.f, 0.6f, 0.25f},
                       toy_physics::Vector3{0.f, 0.6f, -7.f},
                       toy_physics::Quaternion::Identity(), 0.5f,
                       ::Color{70, 70, 80, 255});
        add_static_box(toy_physics::Vector3{7.f, 0.6f, 0.25f},
                       toy_physics::Vector3{0.f, 0.6f, 7.f},
                       toy_physics::Quaternion::Identity(), 0.5f,
                       ::Color{70, 70, 80, 255});
        add_static_box(toy_physics::Vector3{0.25f, 0.6f, 7.f},
                       toy_physics::Vector3{-7.f, 0.6f, 0.f},
                       toy_physics::Quaternion::Identity(), 0.5f,
                       ::Color{70, 70, 80, 255});
        add_static_box(toy_physics::Vector3{0.25f, 0.6f, 7.f},
                       toy_physics::Vector3{7.f, 0.6f, 0.f},
                       toy_physics::Quaternion::Identity(), 0.5f,
                       ::Color{70, 70, 80, 255});

        add_static_box(toy_physics::Vector3{2.f, 0.2f, 2.f},
                       toy_physics::Vector3{0.f, 0.6f, 0.f},
                       toy_physics::Quaternion::Identity(), 0.7f,
                       ::Color{105, 105, 115, 255});

        const toy_physics::Quaternion left_ramp(
            Eigen::AngleAxis<toy_physics::real>(-20.f * kDeg,
                                                toy_physics::Vector3::UnitZ()));
        const toy_physics::Quaternion right_ramp(
            Eigen::AngleAxis<toy_physics::real>(20.f * kDeg,
                                                toy_physics::Vector3::UnitZ()));

        add_static_box(toy_physics::Vector3{2.6f, 0.2f, 1.6f},
                       toy_physics::Vector3{-4.2f, 1.3f, 0.f}, left_ramp, 0.5f,
                       ::Color{115, 110, 100, 255});
        add_static_box(toy_physics::Vector3{2.6f, 0.2f, 1.6f},
                       toy_physics::Vector3{4.2f, 1.3f, 0.f}, right_ramp, 0.5f,
                       ::Color{115, 110, 100, 255});

        std::mt19937 rng{20261125};
        std::uniform_real_distribution<float> uniform{-1.f, 1.f};

        auto random_rotation = [&](float angle_scale) {
            const toy_physics::Vector3 axis =
                toy_physics::Vector3{uniform(rng), uniform(rng), uniform(rng)}
                    .normalized();
            return toy_physics::Quaternion(Eigen::AngleAxis<toy_physics::real>(
                angle_scale * uniform(rng), axis));
        };

        for (int i = 0; i < 3; ++i) {
            const float x = -2.6f + 2.6f * static_cast<float>(i % 2);
            const float z = -1.6f + 1.6f * static_cast<float>(i / 2);
            const float y = 4.5f + 0.9f * static_cast<float>(i);

            AddDynamicBox(toy_physics::Vector3{0.45f, 0.45f, 0.45f},
                          toy_physics::Vector3{x, y, z}, random_rotation(0.4f),
                          ::Color{220, 90, 90, 255});
        }

        for (int i = 0; i < 2; ++i) {
            AddDynamicCapsule(
                0.35f, 0.55f,
                toy_physics::Vector3{-2.2f + 4.4f * static_cast<float>(i),
                                     6.2f + 0.8f * static_cast<float>(i), 1.4f},
                random_rotation(0.6f), ::Color{90, 180, 120, 255});
        }

        for (int i = 0; i < 2; ++i) {
            AddDynamicCylinder(0.45f, 0.55f,
                               toy_physics::Vector3{
                                   -1.4f + 2.8f * static_cast<float>(i),
                                   7.4f + 0.6f * static_cast<float>(i), -1.4f},
                               random_rotation(0.6f),
                               ::Color{90, 130, 220, 255});
        }

        const auto& wedge = rigid_multibody::WedgeVertices();
        const std::vector<toy_physics::Vector3> wedge_vertices(wedge.begin(),
                                                               wedge.end());

        for (int i = 0; i < 3; ++i) {
            AddDynamicConvex(
                wedge_vertices,
                toy_physics::Vector3{-1.8f + 1.8f * static_cast<float>(i),
                                     8.6f + 0.7f * static_cast<float>(i),
                                     0.6f * static_cast<float>(i - 1)},
                random_rotation(0.8f), ::Color{210, 160, 80, 255}, 0.6f, 1.f,
                [wedge_vertices](Context& ctx,
                                 const toy_physics::Transform& transform,
                                 ::Color color) {
                    rigid_multibody::DrawWedge(transform, wedge_vertices, color,
                                               ::Color{120, 85, 35, 255});
                    (void)ctx;
                });
        }
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Box / Capsule / Cylinder / ConvexHull",
                 static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
        y += 22.f;
    }
};
