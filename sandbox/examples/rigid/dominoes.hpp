#pragma once

#include "sim_context.hpp"

namespace rigid_examples {

class RigidDominoesExample : public SimContext {
public:
    RigidDominoesExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        CreateWorld(settings);

        AddGround(80.f);

        constexpr int kRings = 3;
        constexpr float kStepDeg = 3.f;
        const toy_physics::Vector3 half_extent{0.2f, 0.8f, 0.05f};

        for (int ring = 0; ring < kRings; ++ring) {
            const float radius = 7.f + 1.1f * static_cast<float>(ring);
            bool first = true;

            for (float alpha = 0.f; alpha <= 360.f; alpha += kStepDeg) {
                const float rad = alpha * 3.14159265358979323846f / 180.f;
                const float cosine = std::cos(rad);
                const float sine = std::sin(rad);

                const toy_physics::Vector3 normal{cosine, 0.f, sine};
                toy_physics::Vector3 position{radius * cosine, 0.8f,
                                              radius * sine};
                position -= normal * (alpha / 630.f);

                const toy_physics::Quaternion rotation(
                    Eigen::AngleAxis<toy_physics::real>(
                        -rad, toy_physics::Vector3::UnitY()));

                const float t = alpha / 360.f;
                const ::Color color{
                    static_cast<unsigned char>(170.f + 60.f * t),
                    static_cast<unsigned char>(90.f + 80.f * t),
                    static_cast<unsigned char>(90.f + 70.f * t), 255};

                toy_physics::DynamicRigidBody* body = AddDynamicBox(
                    half_extent, position, rotation, color, 0.6f, 1.f);

                if (first) {
                    first = false;
                    body->ApplyImpulse(
                        toy_physics::Vector3{0.f, 0.f, 0.025f},
                        position + toy_physics::Vector3{0.f, 0.8f, 0.f} -
                            body->GetCenterOfMassPosition());
                }
            }
        }
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Dominoes: 3 rings, 120 each", static_cast<int>(x) + 10,
                 static_cast<int>(y), 16, WHITE);
        y += 22.f;
    }
};

}  // namespace rigid_examples
