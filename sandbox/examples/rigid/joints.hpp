#pragma once

#include "sim_context.hpp"

namespace rigid_joints {

inline constexpr toy_physics::real kPi = 3.14159265358979323846;
inline constexpr toy_physics::real kDeg = kPi / 180.0;

inline toy_physics::Quaternion Tilt(const toy_physics::Vector3& axis,
                                    toy_physics::real degrees) {
    return toy_physics::Quaternion(
        Eigen::AngleAxis<toy_physics::real>(degrees * kDeg, axis));
}

}  // namespace rigid_joints

class RigidJointsExample : public rigid_examples::SimContext {
public:
    RigidJointsExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        settings.m_solver_settings.m_iter_num = 20;
        CreateWorld(settings);

        AddStaticBox(toy_physics::Vector3{9.f, 0.5f, 6.f},
                     toy_physics::Vector3{0.f, -0.5f, 1.5f},
                     toy_physics::Quaternion::Identity(),
                     ::Color{85, 85, 95, 255}, 0.7f);

        // ---- 1. weld：两个方块刚接，整体球铰挂在锚点 ----
        {
            const toy_physics::Vector3 anchor_position{-4.f, 4.f, 0.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            toy_physics::DynamicRigidBody* base = AddBox(
                toy_physics::Vector3{0.3f, 0.3f, 0.3f},
                anchor_position + toy_physics::Vector3{0.f, -0.7f, 0.f},
                toy_physics::Quaternion::Identity(), ::Color{170, 70, 70, 255});

            toy_physics::D6Joint* ball =
                AddJoint(*anchor, *base, anchor_position);
            ball->SetAllMotion(toy_physics::D6Joint::Motion::Free);
            ball->SetMotion(toy_physics::D6Joint::Axis::LinearX,
                            toy_physics::D6Joint::Motion::Locked);
            ball->SetMotion(toy_physics::D6Joint::Axis::LinearY,
                            toy_physics::D6Joint::Motion::Locked);
            ball->SetMotion(toy_physics::D6Joint::Axis::LinearZ,
                            toy_physics::D6Joint::Motion::Locked);

            toy_physics::DynamicRigidBody* welded =
                AddBox(toy_physics::Vector3{0.18f, 0.18f, 0.18f},
                       anchor_position + toy_physics::Vector3{0.f, -1.3f, 0.f},
                       toy_physics::Quaternion::Identity(),
                       ::Color{230, 110, 110, 255});

            toy_physics::D6Joint* weld = AddJoint(
                *base, *welded,
                anchor_position + toy_physics::Vector3{0.f, -1.f, 0.f});
            weld->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        }

        // ---- 2. ball socket ----
        {
            const toy_physics::Vector3 anchor_position{0.f, 4.f, 0.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            const toy_physics::Quaternion tilt =
                rigid_joints::Tilt(toy_physics::Vector3::UnitZ(), 50.f);
            constexpr toy_physics::real kHalfLength = 0.5f;
            const toy_physics::Vector3 local_anchor{0.f, kHalfLength, 0.f};

            toy_physics::DynamicRigidBody* rod =
                AddBox(toy_physics::Vector3{0.1f, kHalfLength, 0.1f},
                       anchor_position - tilt * local_anchor, tilt,
                       ::Color{90, 180, 120, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *rod, anchor_position);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Free);
            joint->SetMotion(toy_physics::D6Joint::Axis::LinearX,
                             toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::LinearY,
                             toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::LinearZ,
                             toy_physics::D6Joint::Motion::Locked);
        }

        // ---- 3. hinge ----
        {
            const toy_physics::Vector3 anchor_position{4.f, 4.f, 0.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            const toy_physics::Quaternion tilt =
                rigid_joints::Tilt(toy_physics::Vector3::UnitX(), 60.f);
            constexpr toy_physics::real kHalfLength = 0.5f;
            const toy_physics::Vector3 local_anchor{0.f, kHalfLength, 0.f};

            toy_physics::DynamicRigidBody* rod =
                AddBox(toy_physics::Vector3{0.1f, kHalfLength, 0.1f},
                       anchor_position - tilt * local_anchor, tilt,
                       ::Color{90, 130, 220, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *rod, anchor_position);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                             toy_physics::D6Joint::Motion::Free);
        }

        // ---- 4. slider ----
        {
            const toy_physics::Vector3 anchor_position{-4.f, 4.f, 3.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            toy_physics::DynamicRigidBody* box =
                AddBox(toy_physics::Vector3{0.3f, 0.3f, 0.3f}, anchor_position,
                       toy_physics::Quaternion::Identity(),
                       ::Color{210, 160, 80, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *box, anchor_position);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetLimit(toy_physics::D6Joint::Axis::LinearY, -0.9f, 0.f);
        }

        // ---- 5. limited 6DOF ----
        {
            const toy_physics::Vector3 anchor_position{0.f, 4.f, 3.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            toy_physics::DynamicRigidBody* box =
                AddBox(toy_physics::Vector3{0.28f, 0.28f, 0.28f},
                       anchor_position, toy_physics::Quaternion::Identity(),
                       ::Color{200, 110, 200, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *box, anchor_position);
            joint->SetLimit(toy_physics::D6Joint::Axis::LinearX, -0.15f, 0.15f);
            joint->SetLimit(toy_physics::D6Joint::Axis::LinearY, -0.15f, 0.15f);
            joint->SetLimit(toy_physics::D6Joint::Axis::LinearZ, -0.15f, 0.15f);
            joint->SetLimit(toy_physics::D6Joint::Axis::Twist,
                            -30.f * rigid_joints::kDeg,
                            30.f * rigid_joints::kDeg);
            joint->SetLimit(toy_physics::D6Joint::Axis::Swing1,
                            -25.f * rigid_joints::kDeg,
                            25.f * rigid_joints::kDeg);
            joint->SetLimit(toy_physics::D6Joint::Axis::Swing2,
                            -25.f * rigid_joints::kDeg,
                            25.f * rigid_joints::kDeg);
        }

        // ---- 6. chain ----
        {
            const toy_physics::Vector3 anchor_position{4.f, 5.5f, 3.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            constexpr int kLinks = 4;
            constexpr toy_physics::real kHalfHeight = 0.35f;
            toy_physics::RigidActor* previous = anchor;

            for (int i = 0; i < kLinks; ++i) {
                const toy_physics::Vector3 link_position{
                    anchor_position.x(),
                    anchor_position.y() -
                        2.f * kHalfHeight * static_cast<float>(i + 1),
                    anchor_position.z()};

                toy_physics::DynamicRigidBody* link =
                    AddBox(toy_physics::Vector3{0.09f, kHalfHeight, 0.09f},
                           link_position, toy_physics::Quaternion::Identity(),
                           ::Color{90, 180, 180, 255});

                const toy_physics::Vector3 joint_anchor{
                    anchor_position.x(),
                    anchor_position.y() -
                        2.f * kHalfHeight * static_cast<float>(i),
                    anchor_position.z()};

                toy_physics::D6Joint* joint =
                    AddJoint(*previous, *link, joint_anchor);
                joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
                joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                                 toy_physics::D6Joint::Motion::Free);
                previous = link;
            }
        }

        // ---- 7. joint friction ----
        {
            const toy_physics::Vector3 anchor_position{0.f, 4.f, -3.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            toy_physics::DynamicRigidBody* rotor =
                AddBox(toy_physics::Vector3{0.08f, 0.08f, 0.5f},
                       anchor_position, toy_physics::Quaternion::Identity(),
                       ::Color{240, 180, 70, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *rotor, anchor_position);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                             toy_physics::D6Joint::Motion::Free);
            joint->SetFriction(toy_physics::D6Joint::Axis::Twist, 0.01f);

            rotor->SetAngularVelocity(toy_physics::Vector3{6.f, 0.f, 0.f});
        }

        // ---- 8. motor ----
        {
            const toy_physics::Vector3 anchor_position{-4.f, 4.f, -3.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            toy_physics::DynamicRigidBody* rotor =
                AddBox(toy_physics::Vector3{0.08f, 0.08f, 0.5f},
                       anchor_position, toy_physics::Quaternion::Identity(),
                       ::Color{120, 200, 240, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *rotor, anchor_position);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                             toy_physics::D6Joint::Motion::Free);
            joint->SetMotor(toy_physics::D6Joint::Axis::Twist, 3.f, 2.f);
        }

        // ---- 9. motor + limit ----
        {
            const toy_physics::Vector3 anchor_position{4.f, 4.f, -3.f};
            toy_physics::StaticRigidBody* anchor =
                AddStaticActor(anchor_position);

            toy_physics::DynamicRigidBody* rotor =
                AddBox(toy_physics::Vector3{0.08f, 0.08f, 0.5f},
                       anchor_position, toy_physics::Quaternion::Identity(),
                       ::Color{180, 120, 240, 255});

            toy_physics::D6Joint* joint =
                AddJoint(*anchor, *rotor, anchor_position);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                             toy_physics::D6Joint::Motion::Free);
            joint->SetLimit(toy_physics::D6Joint::Axis::Twist,
                            -60.f * rigid_joints::kDeg,
                            60.f * rigid_joints::kDeg);
            joint->SetMotor(toy_physics::D6Joint::Axis::Twist, 3.f, 1.f);
        }

        Kick();
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("weld / ball / hinge / slider / limited / chain",
                 static_cast<int>(x) + 10, static_cast<int>(y), 20, WHITE);
        y += 20.f;
        DrawText("friction / motor / motor + limit", static_cast<int>(x) + 10,
                 static_cast<int>(y), 20, WHITE);
        y += 24.f;

        if (GuiButton({x + 10.f, y, 320.f - 20.f, 30.f}, "Kick")) {
            Kick();
        }
        y += 38.f;
    }

private:
    toy_physics::DynamicRigidBody* AddBox(
        const toy_physics::Vector3& half_extent,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color) {
        return AddDynamicBox(half_extent, position, rotation, color, 0.6f, 1.f);
    }

    void Kick() {
        for (const rigid_examples::SimBody& record : GetBodyRecords()) {
            if (record.m_actor == nullptr) {
                continue;
            }

            toy_physics::DynamicRigidBody* dynamic =
                record.m_actor->AsDynamic();
            if (dynamic == nullptr) {
                continue;
            }

            const toy_physics::real inv_mass =
                dynamic->GetMassProperties().m_inv_mass;
            if (inv_mass <= 0) {
                continue;
            }

            const toy_physics::Vector3 delta_velocity{2.5f, 2.5f, 2.0f};
            const toy_physics::Vector3 delta_angular{2.f, 2.f, 1.5f};

            dynamic->ApplyImpulse(delta_velocity / inv_mass,
                                  toy_physics::Vector3::Zero());
            dynamic->SetAngularVelocity(dynamic->GetAngularVelocity() +
                                        delta_angular);
        }
    }
};
