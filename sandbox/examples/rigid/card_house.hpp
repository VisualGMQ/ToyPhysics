#pragma once

#include "sim_context.hpp"

namespace rigid_examples {

class RigidCardHouseExample : public SimContext {
public:
    RigidCardHouseExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        m_solver_substeps = 4;

        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        CreateWorld(settings);

        AddGround(10.f);

        constexpr float kAlpha = 25.f * 3.14159265358979323846f / 180.f;
        constexpr float kWidth = 0.38f;
        constexpr float kHeight = 0.98f;
        constexpr float kDepth = 0.08f;

        const float offset_x = 0.5f * kHeight * std::sin(kAlpha) + 0.045f;
        const float offset_y = 0.5f * kHeight * std::cos(kAlpha) + 0.035f;

        m_half_extent =
            toy_physics::Vector3{0.5f * kDepth, 0.5f * kHeight, 0.5f * kWidth};
        m_alpha = kAlpha;

        AddVerticalRow(4, -6.f * offset_x, offset_x, offset_y);
        AddHorizontalRow(3, -4.f * offset_x, 4.f * offset_x,
                         2.f * offset_y + 0.04f);
        AddVerticalRow(3, -4.f * offset_x, offset_x, 3.f * offset_y + 0.08f);
        AddHorizontalRow(2, -2.f * offset_x, 4.f * offset_x,
                         4.f * offset_y + 0.12f);
        AddVerticalRow(2, -2.f * offset_x, offset_x, 5.f * offset_y + 0.16f);
        AddHorizontalRow(1, 0.f, 4.f * offset_x, 6.f * offset_y + 0.20f);
        AddVerticalRow(1, 0.f, offset_x, 7.f * offset_y + 0.24f);
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Card house: thick cards", static_cast<int>(x) + 10,
                 static_cast<int>(y), 20, WHITE);
        y += 22.f;
    }

private:
    void AddVerticalRow(int count, float start_x, float offset_x,
                        float start_y) {
        for (int i = 0; i < count; ++i) {
            const float x = start_x + 4.f * offset_x * i;
            const ::Color color = (i & 1) ? ::Color{220, 190, 120, 255}
                                          : ::Color{200, 160, 100, 255};

            AddDynamicBox(
                m_half_extent, toy_physics::Vector3{x - offset_x, start_y, 0.f},
                toy_physics::Quaternion(Eigen::AngleAxis<toy_physics::real>(
                    -m_alpha, toy_physics::Vector3::UnitZ())),
                color, 0.6f, 1.f, 0.f);
            AddDynamicBox(
                m_half_extent, toy_physics::Vector3{x + offset_x, start_y, 0.f},
                toy_physics::Quaternion(Eigen::AngleAxis<toy_physics::real>(
                    m_alpha, toy_physics::Vector3::UnitZ())),
                color, 0.6f, 1.f, 0.f);
        }
    }

    void AddHorizontalRow(int count, float start_x, float offset_x,
                          float start_y) {
        const toy_physics::Quaternion rotation(
            Eigen::AngleAxis<toy_physics::real>(3.14159265358979323846f * 0.5f,
                                                toy_physics::Vector3::UnitZ()));

        for (int i = 0; i < count; ++i) {
            const float x = start_x + offset_x * i;
            AddDynamicBox(m_half_extent, toy_physics::Vector3{x, start_y, 0.f},
                          rotation, ::Color{210, 170, 110, 255}, 0.6f, 1.f,
                          0.f);
        }
    }

    toy_physics::Vector3 m_half_extent{toy_physics::Vector3::Ones()};
    float m_alpha{0.f};
};

}  // namespace rigid_examples
