#pragma once

#include "sim_context.hpp"

namespace rigid_examples {

class RigidJengaStackExample : public SimContext {
public:
    RigidJengaStackExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        CreateWorld(settings);

        AddGround(60.f);

        constexpr int kLayers = 40;
        const toy_physics::Vector3 half_extent{2.5f, 0.25f, 0.25f};

        for (int i = 0; i < kLayers; ++i) {
            const bool along_z = (i & 1) == 0;
            const float alpha = along_z ? 3.14159265358979323846f * 0.5f : 0.f;

            const float x = along_z ? 1.75f : 0.f;
            const float z = along_z ? 0.f : 1.75f;
            const float y = 0.5f * static_cast<float>(i) + 0.25f;

            const toy_physics::Quaternion rotation(
                Eigen::AngleAxis<toy_physics::real>(
                    alpha, toy_physics::Vector3::UnitY()));

            const float t =
                static_cast<float>(i) / static_cast<float>(kLayers - 1);
            const ::Color color{static_cast<unsigned char>(180.f - 60.f * t),
                                static_cast<unsigned char>(130.f + 40.f * t),
                                static_cast<unsigned char>(90.f + 70.f * t),
                                255};

            AddDynamicBox(half_extent, toy_physics::Vector3{x, y, z}, rotation,
                          color, 0.6f, 1.f);
            AddDynamicBox(half_extent, toy_physics::Vector3{-x, y, -z},
                          rotation, color, 0.6f, 1.f);
        }
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Jenga stack: 40 layers", static_cast<int>(x) + 10,
                 static_cast<int>(y), 20, WHITE);
        y += 22.f;
    }
};

}  // namespace rigid_examples
