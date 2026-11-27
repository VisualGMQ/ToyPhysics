#pragma once

#include "example.hpp"

#include "toy_physics/foundation.hpp"
#include "toy_physics/geometry/box.hpp"
#include "toy_physics/rigid_sim/joint.hpp"
#include "toy_physics/rigid_sim/rigidbody.hpp"
#include "toy_physics/rigid_sim/shape.hpp"
#include "toy_physics/world.hpp"

#include "raylib.h"
#include "raymath.h"

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

namespace rigid_joints {

inline ::Vector3 ToRay(const toy_physics::Vector3& v) {
    return ::Vector3{v.x(), v.y(), v.z()};
}

inline ::Vector3 ToEulerDegrees(const toy_physics::Quaternion& q) {
    const ::Quaternion rq{q.x(), q.y(), q.z(), q.w()};
    const ::Vector3 euler = QuaternionToEuler(rq);

    return ::Vector3{euler.x * RAD2DEG, euler.y * RAD2DEG, euler.z * RAD2DEG};
}

}  // namespace rigid_joints

/**
 * D6Joint 的六个通道每种配置各来一个：
 *
 *   weld     六个通道全 Locked
 *   ball     线性 Locked，角 Free（球铰）
 *   hinge    线性 Locked，Twist Free，Swing Locked（铰链）
 *   slider   线性 Y Limited，其余 Locked（悬挂滑块）
 *   limited  六个通道全 Limited
 *   chain    4 段铰链串联
 *   friction 关节摩擦（转子被摩擦力慢慢刹停）
 *   motor    速度马达（恒定转速）
 *   motor+limit 马达顶到角度限位后堵转
 */
class RigidJointsExample : public IExample {
public:
    RigidJointsExample(Context& ctx, const std::string& name)
        : IExample{ctx, name} {
        BuildScene();
    }

    ~RigidJointsExample() override { DestroyScene(); }

    void OnUpdate(float delta_time) override;
    void OnRender3D(float delta_time) override;
    void OnRender2D(float delta_time) override;

private:
    struct Body {
        toy_physics::RigidActor* m_actor{};
        toy_physics::Vector3 m_half_extent{toy_physics::Vector3::Ones()};
        ::Color m_color{WHITE};
    };

    void BuildScene();
    void DestroyScene();
    void ResetScene();
    void Kick();

    toy_physics::DynamicRigidBody* addBox(
        const toy_physics::Vector3& half_extent,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color);

    toy_physics::StaticRigidBody* addGround();

    toy_physics::D6Joint* addJoint(toy_physics::RigidActor& body1,
                                   toy_physics::RigidActor& body2,
                                   const toy_physics::Vector3& anchor);

    toy_physics::Foundation m_foundation;
    toy_physics::World* m_world{};

    std::vector<Body> m_bodies;
    std::vector<toy_physics::StaticRigidBody*> m_statics;
    std::vector<toy_physics::D6Joint*> m_joints;
    std::vector<std::unique_ptr<toy_physics::D6Joint>> m_owned_joints;
    std::vector<toy_physics::Vector3> m_anchors;

    float m_accumulator{0.f};
    bool m_paused{false};

    float m_physics_ms{0.f};

    static constexpr float kFixedDt = 1.f / 60.f;
    static constexpr int kMaxSubSteps = 4;
};

inline toy_physics::DynamicRigidBody* RigidJointsExample::addBox(
    const toy_physics::Vector3& half_extent,
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color) {
    toy_physics::DynamicRigidBody* body = m_foundation.CreateDynamic();

    toy_physics::Shape* shape =
        m_foundation.CreateShape(toy_physics::BoxGeometry{half_extent});
    shape->SetDensity(1.f);
    shape->SetFriction(0.6f);

    body->AttachShape(*shape);
    body->Teleport(toy_physics::Transform{position, rotation});
    m_world->AddRigidActor(*body);

    m_bodies.push_back(Body{body, half_extent, color});
    return body;
}

inline toy_physics::StaticRigidBody* RigidJointsExample::addGround() {
    toy_physics::StaticRigidBody* body = m_foundation.CreateStatic();

    toy_physics::Shape* shape =
        m_foundation.CreateShape(toy_physics::BoxGeometry{
            toy_physics::Vector3{9.f, 0.5f, 6.f}
    });
    shape->SetFriction(0.7f);

    body->AttachShape(*shape);
    body->Teleport(toy_physics::Transform{
        toy_physics::Vector3{0.f, -0.5f, 1.5f},
        toy_physics::Quaternion::Identity()
    });
    m_world->AddRigidActor(*body);

    m_statics.push_back(body);
    return body;
}

inline toy_physics::D6Joint* RigidJointsExample::addJoint(
    toy_physics::RigidActor& body1, toy_physics::RigidActor& body2,
    const toy_physics::Vector3& anchor) {
    const toy_physics::Transform world_frame{
        anchor, toy_physics::Quaternion::Identity()};

    auto joint = std::make_unique<toy_physics::D6Joint>(
        body1, body2,
        toy_physics::D6Joint::LocalFrameFromWorld(body1, world_frame),
        toy_physics::D6Joint::LocalFrameFromWorld(body2, world_frame));

    toy_physics::D6Joint* raw = joint.get();
    m_owned_joints.push_back(std::move(joint));

    m_world->AddJoint(*raw);
    m_joints.push_back(raw);
    m_anchors.push_back(anchor);

    return raw;
}

inline void RigidJointsExample::BuildScene() {
    toy_physics::World::Settings settings;
    settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
    settings.m_solver_settings.m_iter_num = 20;

    m_world = m_foundation.CreateWorld(settings);

    addGround();

    constexpr toy_physics::real kDeg =
        static_cast<toy_physics::real>(3.14159265358979323846 / 180.0);

    // ---- 静态锚点（没有 Shape，只提供位姿）----
    auto addAnchor = [&](const toy_physics::Vector3& position) {
        toy_physics::StaticRigidBody* body = m_foundation.CreateStatic();
        body->Teleport(toy_physics::Transform{
            position, toy_physics::Quaternion::Identity()});
        m_world->AddRigidActor(*body);
        m_statics.push_back(body);
        return body;
    };

    // ---- 1. weld：两个方块刚性焊在一起，整体用球铰挂在锚点上 ----
    {
        const toy_physics::Vector3 anchor_position{-4.f, 4.f, 0.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        // 摆锤本体：球铰，可以自由转
        toy_physics::DynamicRigidBody* base = addBox(
            toy_physics::Vector3{0.3f, 0.3f, 0.3f},
            anchor_position + toy_physics::Vector3{0.f, -0.7f, 0.f},
            toy_physics::Quaternion::Identity(),
            ::Color{170, 70, 70, 255});

        toy_physics::D6Joint* ball = addJoint(*anchor, *base, anchor_position);
        ball->SetAllMotion(toy_physics::D6Joint::Motion::Free);
        ball->SetMotion(toy_physics::D6Joint::Axis::LinearX,
                        toy_physics::D6Joint::Motion::Locked);
        ball->SetMotion(toy_physics::D6Joint::Axis::LinearY,
                        toy_physics::D6Joint::Motion::Locked);
        ball->SetMotion(toy_physics::D6Joint::Axis::LinearZ,
                        toy_physics::D6Joint::Motion::Locked);

        // 焊在摆锤下面：六个通道全 Locked，两者的相对位姿完全固定
        toy_physics::DynamicRigidBody* welded = addBox(
            toy_physics::Vector3{0.18f, 0.18f, 0.18f},
            anchor_position + toy_physics::Vector3{0.f, -1.3f, 0.f},
            toy_physics::Quaternion::Identity(),
            ::Color{230, 110, 110, 255});

        toy_physics::D6Joint* weld = addJoint(
            *base, *welded,
            anchor_position + toy_physics::Vector3{0.f, -1.f, 0.f});
        weld->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
    }

    // ---- 2. ball socket：线性 Locked，角 Free ----
    {
        const toy_physics::Vector3 anchor_position{0.f, 4.f, 0.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        const toy_physics::Quaternion tilt(Eigen::AngleAxis<toy_physics::real>(
            50 * kDeg, toy_physics::Vector3::UnitZ()));
        constexpr toy_physics::real kHalfLength = 0.5f;
        const toy_physics::Vector3 local_anchor{0.f, kHalfLength, 0.f};

        toy_physics::DynamicRigidBody* rod =
            addBox(toy_physics::Vector3{0.1f, kHalfLength, 0.1f},
                   anchor_position - tilt * local_anchor, tilt,
                   ::Color{90, 180, 120, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *rod, anchor_position);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Free);
        joint->SetMotion(toy_physics::D6Joint::Axis::LinearX,
                         toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::LinearY,
                         toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::LinearZ,
                         toy_physics::D6Joint::Motion::Locked);
    }

    // ---- 3. hinge：线性 Locked，Twist Free，Swing Locked ----
    {
        const toy_physics::Vector3 anchor_position{4.f, 4.f, 0.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        const toy_physics::Quaternion tilt(Eigen::AngleAxis<toy_physics::real>(
            60 * kDeg, toy_physics::Vector3::UnitX()));
        constexpr toy_physics::real kHalfLength = 0.5f;
        const toy_physics::Vector3 local_anchor{0.f, kHalfLength, 0.f};

        toy_physics::DynamicRigidBody* rod =
            addBox(toy_physics::Vector3{0.1f, kHalfLength, 0.1f},
                   anchor_position - tilt * local_anchor, tilt,
                   ::Color{90, 130, 220, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *rod, anchor_position);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                         toy_physics::D6Joint::Motion::Free);
    }

    // ---- 4. slider：线性 Y Limited，其余 Locked ----
    {
        const toy_physics::Vector3 anchor_position{-4.f, 4.f, 3.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        toy_physics::DynamicRigidBody* box = addBox(
            toy_physics::Vector3{0.3f, 0.3f, 0.3f}, anchor_position,
            toy_physics::Quaternion::Identity(), ::Color{210, 160, 80, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *box, anchor_position);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        joint->SetLimit(toy_physics::D6Joint::Axis::LinearY, -0.9f, 0.f);
    }

    // ---- 5. limited 6DOF：六个通道全 Limited ----
    {
        const toy_physics::Vector3 anchor_position{0.f, 4.f, 3.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        toy_physics::DynamicRigidBody* box = addBox(
            toy_physics::Vector3{0.28f, 0.28f, 0.28f}, anchor_position,
            toy_physics::Quaternion::Identity(), ::Color{200, 110, 200, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *box, anchor_position);
        joint->SetLimit(toy_physics::D6Joint::Axis::LinearX, -0.15f, 0.15f);
        joint->SetLimit(toy_physics::D6Joint::Axis::LinearY, -0.15f, 0.15f);
        joint->SetLimit(toy_physics::D6Joint::Axis::LinearZ, -0.15f, 0.15f);
        joint->SetLimit(toy_physics::D6Joint::Axis::Twist, -30 * kDeg,
                        30 * kDeg);
        joint->SetLimit(toy_physics::D6Joint::Axis::Swing1, -25 * kDeg,
                        25 * kDeg);
        joint->SetLimit(toy_physics::D6Joint::Axis::Swing2, -25 * kDeg,
                        25 * kDeg);
    }

    // ---- 6. chain：4 段铰链 ----
    {
        const toy_physics::Vector3 anchor_position{4.f, 5.5f, 3.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        constexpr int kLinks = 4;
        constexpr toy_physics::real kHalfHeight = 0.35f;

        toy_physics::RigidActor* previous = anchor;

        for (int i = 0; i < kLinks; ++i) {
            const toy_physics::Vector3 link_position{
                anchor_position.x(),
                anchor_position.y() - 2 * kHalfHeight * (i + 1),
                anchor_position.z()};

            toy_physics::DynamicRigidBody* link =
                addBox(toy_physics::Vector3{0.09f, kHalfHeight, 0.09f},
                       link_position, toy_physics::Quaternion::Identity(),
                       ::Color{90, 180, 180, 255});

            const toy_physics::Vector3 joint_anchor{
                anchor_position.x(), anchor_position.y() - 2 * kHalfHeight * i,
                anchor_position.z()};

            toy_physics::D6Joint* joint =
                addJoint(*previous, *link, joint_anchor);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                             toy_physics::D6Joint::Motion::Free);

            previous = link;
        }
    }

    // ---- 7. friction：关节摩擦（转子会慢慢停下）----
    {
        const toy_physics::Vector3 anchor_position{0.f, 4.f, -3.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        // 水平杆，质心就在锚点上：重力不产生绕 X 的力矩，只看摩擦
        toy_physics::DynamicRigidBody* rotor = addBox(
            toy_physics::Vector3{0.08f, 0.08f, 0.5f}, anchor_position,
            toy_physics::Quaternion::Identity(),
            ::Color{240, 180, 70, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *rotor, anchor_position);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                         toy_physics::D6Joint::Motion::Free);

        // 最大摩擦力矩 0.01 N·m
        joint->SetFriction(toy_physics::D6Joint::Axis::Twist, 0.01f);

        rotor->SetAngularVelocity(toy_physics::Vector3{6.f, 0.f, 0.f});
    }

    // ---- 8. motor：速度马达（恒定转速，永不停止）----
    {
        const toy_physics::Vector3 anchor_position{-4.f, 4.f, -3.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        toy_physics::DynamicRigidBody* rotor = addBox(
            toy_physics::Vector3{0.08f, 0.08f, 0.5f}, anchor_position,
            toy_physics::Quaternion::Identity(),
            ::Color{120, 200, 240, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *rotor, anchor_position);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                         toy_physics::D6Joint::Motion::Free);

        // 目标 3 rad/s，力矩上限 2 N·m：一直匀速转
        joint->SetMotor(toy_physics::D6Joint::Axis::Twist, 3.f, 2.f);
    }

    // ---- 9. motor + limit：马达把转子顶到限位后堵转 ----
    {
        const toy_physics::Vector3 anchor_position{4.f, 4.f, -3.f};
        toy_physics::StaticRigidBody* anchor = addAnchor(anchor_position);

        toy_physics::DynamicRigidBody* rotor = addBox(
            toy_physics::Vector3{0.08f, 0.08f, 0.5f}, anchor_position,
            toy_physics::Quaternion::Identity(),
            ::Color{180, 120, 240, 255});

        toy_physics::D6Joint* joint = addJoint(*anchor, *rotor, anchor_position);
        joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
        joint->SetMotion(toy_physics::D6Joint::Axis::Twist,
                         toy_physics::D6Joint::Motion::Free);

        joint->SetLimit(toy_physics::D6Joint::Axis::Twist, -60 * kDeg,
                        60 * kDeg);
        joint->SetMotor(toy_physics::D6Joint::Axis::Twist, 3.f, 1.f);
    }

    Kick();
}

inline void RigidJointsExample::DestroyScene() {
    // 关节引用 actor，必须先删关节
    m_joints.clear();
    m_owned_joints.clear();

    for (Body& body : m_bodies) {
        m_foundation.DestroyRigidActor(*body.m_actor);
    }
    m_bodies.clear();

    for (toy_physics::StaticRigidBody* body : m_statics) {
        m_foundation.DestroyRigidActor(*body);
    }
    m_statics.clear();

    m_anchors.clear();

    if (m_world != nullptr) {
        m_foundation.DestroyWorld(*m_world);
        m_world = nullptr;
    }
}

inline void RigidJointsExample::ResetScene() {
    DestroyScene();
    BuildScene();
    m_accumulator = 0.f;
}

inline void RigidJointsExample::Kick() {
    for (Body& body : m_bodies) {
        toy_physics::DynamicRigidBody* dynamic = body.m_actor->AsDynamic();
        if (dynamic == nullptr) {
            continue;
        }

        const toy_physics::real inv_mass =
            dynamic->GetMassProperties().m_inv_mass;
        if (inv_mass <= 0) {
            continue;
        }

        // 统一给一个速度增量，质量不同就换算成冲量。
        // 幅度要够大：limited / slider 本来就在极限位置，冲量太小会看不出动。
        const toy_physics::Vector3 delta_velocity{2.5f, 2.5f, 2.0f};
        const toy_physics::Vector3 delta_angular{2.f, 2.f, 1.5f};

        dynamic->ApplyImpulse(delta_velocity / inv_mass,
                              toy_physics::Vector3::Zero());
        dynamic->SetAngularVelocity(dynamic->GetAngularVelocity() +
                                    delta_angular);
    }
}

inline void RigidJointsExample::OnUpdate(float delta_time) {
    if (m_world == nullptr || m_paused) {
        return;
    }

    m_accumulator += delta_time;

    int sub_steps = 0;
    float physics_ms = 0.f;

    while (m_accumulator >= kFixedDt && sub_steps < kMaxSubSteps) {
        const auto begin = std::chrono::steady_clock::now();
        m_world->Simulate(kFixedDt);
        const auto end = std::chrono::steady_clock::now();

        physics_ms +=
            std::chrono::duration<double, std::milli>(end - begin).count();
        m_accumulator -= kFixedDt;
        ++sub_steps;
    }

    m_physics_ms = m_physics_ms * 0.8f + physics_ms * 0.2f;

    if (m_accumulator > kFixedDt * 8.f) {
        m_accumulator = 0.f;
    }
}

inline void RigidJointsExample::OnRender3D(float delta_time) {
    (void)delta_time;

    for (const Body& body : m_bodies) {
        const toy_physics::Transform& transform = body.m_actor->GetTransform();
        m_ctx.DrawBox(rigid_joints::ToRay(transform.m_position),
                      rigid_joints::ToEulerDegrees(transform.m_rotation),
                      rigid_joints::ToRay(body.m_half_extent), body.m_color);
    }

    // 关节：画出两个 frame 原点的连线。约束满足时应该是一个点。
    for (size_t i = 0; i < m_joints.size(); ++i) {
        const toy_physics::D6Joint& joint = *m_joints[i];
        const toy_physics::Vector3 p1 = joint.GetWorldFrame1().m_position;
        const toy_physics::Vector3 p2 = joint.GetWorldFrame2().m_position;

        m_ctx.DrawSphere(rigid_joints::ToRay(m_anchors[i]),
                         ::Vector3{0, 0, 0}, 0.06f,
                         ::Color{255, 220, 120, 255});
        DrawLine3D(rigid_joints::ToRay(p1), rigid_joints::ToRay(p2),
                   ::Color{255, 220, 120, 255});
    }
}

inline void RigidJointsExample::OnRender2D(float delta_time) {
    (void)delta_time;

    static constexpr float kPanelW = 320.f;
    static constexpr float kPanelX = 10.f;
    const float x = static_cast<float>(GetScreenWidth()) - kPanelW - kPanelX;
    float y = 90.f;

    GuiGroupBox({x, y, kPanelW, 252.f}, "Rigid joints (D6)");
    y += 12.f;

    DrawText(
        TextFormat("Bodies: %d  Joints: %d", static_cast<int>(m_bodies.size()),
                   static_cast<int>(m_joints.size())),
        static_cast<int>(x) + 10, static_cast<int>(y), 18, GREEN);
    y += 24.f;

    DrawText("weld / ball / hinge / slider / limited / chain / friction",
             static_cast<int>(x) + 10, static_cast<int>(y), 16, GRAY);
    y += 22.f;

    DrawText("motor (constant spin) / motor + limit (stall)",
             static_cast<int>(x) + 10, static_cast<int>(y), 16, GRAY);
    y += 22.f;

    DrawText("weld = rigid pair, Kick nudges everything",
             static_cast<int>(x) + 10, static_cast<int>(y), 16, GRAY);
    y += 26.f;

    DrawText(TextFormat("Physics: %.2f ms/frame", m_physics_ms),
             static_cast<int>(x) + 10, static_cast<int>(y), 18,
             m_physics_ms > 16.f ? ORANGE : GREEN);
    y += 26.f;

    if (GuiButton({x + 10.f, y, kPanelW - 20.f, 30.f},
                  m_paused ? "Resume" : "Pause")) {
        m_paused = !m_paused;
    }
    y += 38.f;

    if (GuiButton({x + 10.f, y, kPanelW - 20.f, 30.f}, "Kick")) {
        Kick();
    }
    y += 38.f;

    if (GuiButton({x + 10.f, y, kPanelW - 20.f, 30.f}, "Reset")) {
        ResetScene();
    }
}
