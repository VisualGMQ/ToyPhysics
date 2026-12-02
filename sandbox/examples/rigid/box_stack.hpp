#pragma once

#include "sim_context.hpp"

namespace rigid_examples {

class RigidBoxStackExample : public SimContext {
public:
    RigidBoxStackExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        m_solver_substeps = 4;

        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        CreateWorld(settings);

        AddGround(40.f);

        constexpr int kCount = 40;
        constexpr float kHalf = 0.5f;
        constexpr float kSpacing = 2.5f * kHalf;

        for (int i = 0; i < kCount; ++i) {
            const float t =
                static_cast<float>(i) / static_cast<float>(kCount - 1);
            const ::Color color{static_cast<unsigned char>(90.f + 120.f * t),
                                static_cast<unsigned char>(140.f - 50.f * t),
                                static_cast<unsigned char>(220.f - 100.f * t),
                                255};

            const float y = 1.5f * kHalf + kSpacing * i;
            AddDynamicBox(toy_physics::Vector3{kHalf, kHalf, kHalf},
                          toy_physics::Vector3{0.f, y, 0.f},
                          toy_physics::Quaternion::Identity(), color);
        }
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Box stack: 40 boxes", static_cast<int>(x) + 10,
                 static_cast<int>(y), 20, WHITE);
        y += 22.f;
    }
};

}  // namespace rigid_examples
