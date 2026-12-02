#pragma once

#include "rigid_scene_registration.hpp"
#include "sim_context.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace rigid_boxes {

inline ::Color BodyColor(int index) {
    return ::Color{static_cast<unsigned char>(110 + index * 9),
                   static_cast<unsigned char>(90 + index * 6),
                   static_cast<unsigned char>(210 - index * 7), 255};
}

}  // namespace rigid_boxes

class RigidBoxesExample : public rigid_examples::SimContext {
public:
    RigidBoxesExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
        rigid_examples::RegisterRigidScenes(ctx);
    }

protected:
    void BuildScene() override {
        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        settings.m_solver_settings.m_iter_num = 20;
        settings.m_solver_settings.m_use_warm_start = m_warm_start;
        CreateWorld(settings);

        const float base_half_width =
            0.5f * static_cast<float>(m_layers - 1) * kSpacingX + kBoxHalfSize;
        const float ground_half = std::max(12.f, base_half_width + 4.f);
        AddGround(ground_half);

        std::mt19937 rng{1337};
        std::uniform_real_distribution<float> uniform{-1.f, 1.f};

        int index = 0;
        auto add_box = [&](toy_physics::Vector3 position,
                           toy_physics::Quaternion rotation) {
            const toy_physics::Vector3 half_extent{kBoxHalfSize, kBoxHalfSize,
                                                   kBoxHalfSize};
            AddDynamicBox(half_extent, position, rotation,
                          rigid_boxes::BodyColor(index), 0.6f, 1.f);
            ++index;
        };

        for (int layer = 0; layer < m_layers; ++layer) {
            const int count = m_layers - layer;
            const float y =
                kBoxHalfSize + kSpacingY * static_cast<float>(layer);

            for (int k = 0; k < count; ++k) {
                const float x = (static_cast<float>(k) -
                                 0.5f * static_cast<float>(count - 1)) *
                                kSpacingX;

                const toy_physics::Vector3 axis =
                    toy_physics::Vector3{uniform(rng), uniform(rng),
                                         uniform(rng)}
                        .normalized();
                const toy_physics::Quaternion rotation(
                    Eigen::AngleAxis<toy_physics::real>(0.03f * uniform(rng),
                                                        axis));

                add_box(toy_physics::Vector3{x, y, 0.f}, rotation);
            }
        }

        add_box(toy_physics::Vector3{-3.5f, 0.6f, 2.f},
                toy_physics::Quaternion::Identity());
        add_box(toy_physics::Vector3{3.5f, 0.8f, -2.f},
                toy_physics::Quaternion::Identity());
    }

    void OnSceneUI(float x, float& y) override {
        DrawText(TextFormat("Layers: %d", m_layers), static_cast<int>(x) + 10,
                 static_cast<int>(y), 16, WHITE);
        y += 22.f;

        GuiSliderBar({x + 10.f, y, 320.f - 20.f, 22.f}, nullptr, nullptr,
                     &m_layers_slider, static_cast<float>(kMinLayers),
                     static_cast<float>(kMaxLayers));
        y += 30.f;

        const int wanted_layers =
            static_cast<int>(std::lround(m_layers_slider));
        if (wanted_layers != m_layers) {
            m_layers = wanted_layers;
            m_layers_slider = static_cast<float>(m_layers);
            ResetScene();
        }

        bool warm_start = m_warm_start;
        GuiCheckBox({x + 10.f, y, 20.f, 20.f}, "Warm start", &warm_start);
        if (warm_start != m_warm_start) {
            m_warm_start = warm_start;

            toy_physics::RigidSolver::Settings solver_settings =
                m_world->GetSolverSettings();
            solver_settings.m_use_warm_start = m_warm_start;
            m_world->ChangeSolverSettings(solver_settings);
        }
        y += 30.f;

        if (m_layers >= 40) {
            DrawText("Large scenes: prefer a Release build",
                     static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
        } else {
            DrawText(TextFormat("Slide to change layers (%d-%d)", kMinLayers,
                                kMaxLayers),
                     static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
        }
        y += 22.f;
    }

private:
    static constexpr int kMinLayers = 2;
    static constexpr int kMaxLayers = 100;

    static constexpr float kBoxHalfSize = 0.5f;
    static constexpr float kSpacingX = 1.03f;
    static constexpr float kSpacingY = 1.01f;

    int m_layers{7};
    float m_layers_slider{7.f};
    bool m_warm_start{true};
};
