#pragma once

#include "sim_context.hpp"

namespace rigid_examples {

class RigidWasherExample : public SimContext {
public:
    RigidWasherExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        CreateWorld(settings);

        AddGround(30.f);

        constexpr float kPi = 3.14159265358979323846f;
        constexpr int kWallCount = 36;
        constexpr float kRadius = 6.f;
        constexpr float kBodyY = 7.f;
        constexpr float kHalfLength = 4.f;
        constexpr float kHalfThickness = 0.15f;
        constexpr float kHalfWidth = 0.55f;

        // The drum axis is body Z, pointing straight at the default camera, so
        // the inside is visible as soon as the scene loads.
        //
        // Each plank is laid out with local X tangential, local Y radial and
        // local Z along the axis, so its body-space rotation is a pure yaw.
        // That matters because the sandbox draws with Euler angles: a 90
        // degree pitch lands exactly on the gimbal lock singularity.
        const toy_physics::Vector3 wall_half{kHalfWidth, kHalfThickness,
                                             kHalfLength};

        toy_physics::StaticRigidBody* anchor =
            AddStaticActor(toy_physics::Vector3{0.f, kBodyY, 0.f});

        toy_physics::DynamicRigidBody* drum = CreateDynamicBody();

        std::vector<toy_physics::Transform> wall_transforms;
        wall_transforms.reserve(kWallCount);

        for (int i = 0; i < kWallCount; ++i) {
            const float angle = 2.f * kPi * static_cast<float>(i) /
                                static_cast<float>(kWallCount);
            const float cosine = std::cos(angle);
            const float sine = std::sin(angle);

            // local X runs tangentially, local Y points radially outward and
            // local Z is the drum axis.
            toy_physics::Transform local;
            local.m_position = toy_physics::Vector3{-kRadius * sine,
                                                    kRadius * cosine, 0.f};
            local.m_rotation =
                toy_physics::Quaternion(Eigen::AngleAxis<toy_physics::real>(
                    angle, toy_physics::Vector3::UnitZ()));

            wall_transforms.push_back(local);
            AttachBoxShape(*drum, wall_half, local, 0.5f, 1.f);
        }

        FinishCustomBody(
            *drum,
            toy_physics::Transform{
                toy_physics::Vector3{0.f, kBodyY, 0.f},
                toy_physics::Quaternion::Identity()
        },
            ::Color{110, 130, 160, 255},
            [wall_transforms, wall_half](Context& ctx,
                                         const toy_physics::Transform& body,
                                         ::Color color) {
                for (const toy_physics::Transform& local : wall_transforms) {
                    const toy_physics::Transform world =
                        body.TransformBy(local);
                    ctx.DrawBoxQuat(ToRay(world.m_position),
                                    ToRay(world.m_rotation),
                                    ToRay(wall_half), color);
                }
            });

        // The D6Joint twist axis is the frame's local X, so rotate the frame to
        // point it along the drum axis (body Z).
        const toy_physics::Transform frame{
            toy_physics::Vector3{0.f, kBodyY, 0.f},
            toy_physics::Quaternion(Eigen::AngleAxis<toy_physics::real>(
                -kPi * 0.5f, toy_physics::Vector3::UnitY()))
        };

        toy_physics::D6Joint* joint = AddJoint(*anchor, *drum, frame);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                         toy_physics::D6Joint::Motion::Free);
        constexpr float kMotorSpeed = 25.f * kPi / 180.f;
        joint->SetMotor(toy_physics::D6Joint::Axis::Twist, kMotorSpeed, 1e4f);

        constexpr int kGrid = 6;
        constexpr float kHalf = 0.2f;
        constexpr float kSpacing = 4.f * kHalf;

        for (int i = 0; i < kGrid; ++i) {
            const float x =
                (static_cast<float>(i) - 0.5f * static_cast<float>(kGrid - 1)) *
                kSpacing;

            for (int j = 0; j < kGrid; ++j) {
                const float y =
                    kBodyY + (static_cast<float>(j) -
                              0.5f * static_cast<float>(kGrid - 1)) *
                                 kSpacing;

                for (int k = 0; k < kGrid; ++k) {
                    const float z = (static_cast<float>(k) -
                                     0.5f * static_cast<float>(kGrid - 1)) *
                                    kSpacing;

                    const float t = static_cast<float>((i + j + k) % kGrid) /
                                    static_cast<float>(kGrid - 1);
                    const ::Color color{
                        static_cast<unsigned char>(120.f + 100.f * t),
                        static_cast<unsigned char>(180.f - 60.f * t),
                        static_cast<unsigned char>(100.f + 100.f * t), 255};

                    AddDynamicBox(toy_physics::Vector3{kHalf, kHalf, kHalf},
                                  toy_physics::Vector3{x, y, z},
                                  toy_physics::Quaternion::Identity(), color,
                                  0.5f, 1.f);
                }
            }
        }
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Washer: X-axis drum + 6^3 cubes", static_cast<int>(x) + 10,
                 static_cast<int>(y), 20, WHITE);
        y += 22.f;
    }
};

}  // namespace rigid_examples
