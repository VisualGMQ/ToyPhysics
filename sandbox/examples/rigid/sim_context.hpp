#pragma once

#include "../../context.hpp"

#include "toy_physics/foundation.hpp"
#include "toy_physics/geometry/box.hpp"
#include "toy_physics/geometry/capsule.hpp"
#include "toy_physics/geometry/convex_hull.hpp"
#include "toy_physics/geometry/cylinder.hpp"
#include "toy_physics/geometry/sphere.hpp"
#include "toy_physics/rigid_sim/joint.hpp"
#include "toy_physics/rigid_sim/rigidbody.hpp"
#include "toy_physics/rigid_sim/shape.hpp"
#include "toy_physics/world.hpp"

#include "raygui.h"
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace rigid_examples {

inline ::Vector3 ToRay(const toy_physics::Vector3& v) {
    return ::Vector3{v.x(), v.y(), v.z()};
}

inline ::Vector3 ToEulerDegrees(const toy_physics::Quaternion& q) {
    const ::Quaternion rq{q.x(), q.y(), q.z(), q.w()};
    const ::Vector3 euler = QuaternionToEuler(rq);

    return ::Vector3{euler.x * RAD2DEG, euler.y * RAD2DEG, euler.z * RAD2DEG};
}

inline ::Color DimColor(::Color color) {
    color.r = static_cast<unsigned char>(color.r * 0.55f);
    color.g = static_cast<unsigned char>(color.g * 0.55f);
    color.b = static_cast<unsigned char>(color.b * 0.55f);
    return color;
}

enum class SimShapeKind {
    Box,
    Sphere,
    Capsule,
    Cylinder,
    Custom,
};

struct SimBody {
    toy_physics::RigidActor* m_actor{};
    SimShapeKind m_kind{SimShapeKind::Box};
    toy_physics::Vector3 m_half_extent{toy_physics::Vector3::Ones()};
    toy_physics::real m_radius{0};
    toy_physics::real m_half_height{0};
    ::Color m_color{WHITE};
    std::function<void(Context&, const toy_physics::Transform&, ::Color)>
        m_custom_draw;
};

/**
 * Shared rigid simulation context.
 *
 * Owns the foundation/world/actors and provides:
 * - fixed timestep update loop + stats
 * - rendering for common shapes
 * - mouse picking through the engine's own World::Raycast
 * - highlight and Ctrl + LMB force dragging
 *
 * Scenes only create actors/joints and optionally override the rendering/UI
 * hooks.
 */
class SimContext : public IExample {
public:
    using DrawFn =
        std::function<void(Context&, const toy_physics::Transform&, ::Color)>;

    explicit SimContext(Context& ctx, const std::string& name)
        : IExample{ctx, name} {}

    ~SimContext() override { DestroyScene(); }

    void OnUpdate(float delta_time) override;
    void OnRender3D(float delta_time) override;
    void OnRender2D(float delta_time) override;

    void DestroyScene();
    void ResetScene();

protected:
    virtual void BuildScene() = 0;

    /// Called after common body rendering. Scenes with extra geometry can
    /// override this and call DrawBodies() themselves.
    virtual void OnRenderScene3D(float delta_time) { DrawBodies(); }

    /// Draw scene specific panel entries below the common panel.
    virtual void OnSceneUI(float x, float& y) {
        (void)x;
        (void)y;
    }

    /// Called once per frame after physics, for scene-specific input/effects.
    virtual void OnSceneUpdate(float delta_time) { (void)delta_time; }

    toy_physics::World* CreateWorld(toy_physics::World::Settings settings);

    toy_physics::DynamicRigidBody* CreateDynamicBody();
    toy_physics::StaticRigidBody* CreateStaticBody();

    toy_physics::DynamicRigidBody* AddDynamicBox(
        const toy_physics::Vector3& half_extent,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color,
        toy_physics::real friction = 0.6f, toy_physics::real density = 1.f,
        toy_physics::real corner_radius =
            toy_physics::BoxGeometry::kDefaultCornerRadius);

    toy_physics::DynamicRigidBody* AddDynamicSphere(
        toy_physics::real radius, const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color,
        toy_physics::real friction = 0.6f, toy_physics::real density = 1.f);

    toy_physics::DynamicRigidBody* AddDynamicCapsule(
        toy_physics::real radius, toy_physics::real half_height,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color,
        toy_physics::real friction = 0.6f, toy_physics::real density = 1.f);

    toy_physics::DynamicRigidBody* AddDynamicCylinder(
        toy_physics::real radius, toy_physics::real half_height,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color,
        toy_physics::real friction = 0.6f, toy_physics::real density = 1.f);

    toy_physics::DynamicRigidBody* AddDynamicConvex(
        const std::vector<toy_physics::Vector3>& local_vertices,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color,
        toy_physics::real friction = 0.6f, toy_physics::real density = 1.f,
        DrawFn draw = {});

    toy_physics::StaticRigidBody* AddStaticBox(
        const toy_physics::Vector3& half_extent,
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation, ::Color color,
        toy_physics::real friction = 0.6f);

    toy_physics::StaticRigidBody* AddStaticActor(
        const toy_physics::Vector3& position,
        const toy_physics::Quaternion& rotation =
            toy_physics::Quaternion::Identity());

    toy_physics::StaticRigidBody* AddGround(toy_physics::real half_size,
                                            ::Color color = ::Color{85, 85, 95,
                                                                    255},
                                            toy_physics::real friction = 0.8f);

    void AttachBoxShape(toy_physics::DynamicRigidBody& body,
                        const toy_physics::Vector3& half_extent,
                        const toy_physics::Transform& local_transform,
                        toy_physics::real friction, toy_physics::real density,
                        toy_physics::real corner_radius =
                            toy_physics::BoxGeometry::kDefaultCornerRadius);

    void AttachConvexShape(
        toy_physics::DynamicRigidBody& body,
        const std::vector<toy_physics::Vector3>& local_vertices,
        const toy_physics::Transform& local_transform,
        toy_physics::real friction, toy_physics::real density);

    /// Call after all shapes of a compound body are attached.
    void FinishCustomBody(toy_physics::DynamicRigidBody& body,
                          const toy_physics::Transform& transform,
                          ::Color color, DrawFn draw);

    toy_physics::D6Joint* AddJoint(toy_physics::RigidActor& body1,
                                   toy_physics::RigidActor& body2,
                                   const toy_physics::Transform& world_frame);

    toy_physics::D6Joint* AddJoint(toy_physics::RigidActor& body1,
                                   toy_physics::RigidActor& body2,
                                   const toy_physics::Vector3& anchor) {
        return AddJoint(body1, body2,
                        toy_physics::Transform{
                            anchor, toy_physics::Quaternion::Identity()});
    }

    void DrawBodies();
    void DrawJoints();

    [[nodiscard]] toy_physics::World* GetWorld() const { return m_world; }

    [[nodiscard]] const std::vector<SimBody>& GetBodyRecords() const {
        return m_bodies;
    }

    /// Draw a convex prism. Vertex order: 0-3 on one side, 4-7 on the other,
    /// both sides ordered around the quad.
    static void DrawPrism(Context& ctx, const toy_physics::Transform& transform,
                          std::span<const toy_physics::Vector3> vertices,
                          ::Color fill, ::Color wire);

    toy_physics::Foundation m_foundation;
    toy_physics::World* m_world{};
    std::vector<toy_physics::RigidActor*> m_actors;
    std::vector<SimBody> m_bodies;
    std::vector<std::unique_ptr<toy_physics::ConvexData>> m_convex_data;

    struct JointRecord {
        toy_physics::D6Joint* m_joint{};
    };

    std::vector<JointRecord> m_joint_records;
    std::vector<std::unique_ptr<toy_physics::D6Joint>> m_owned_joints;

    // input / selection
    toy_physics::RigidActor* m_selected{};
    toy_physics::DynamicRigidBody* m_drag_body{};
    toy_physics::Vector3 m_drag_local_anchor{toy_physics::Vector3::Zero()};
    toy_physics::Vector3 m_drag_plane_point{toy_physics::Vector3::Zero()};
    toy_physics::Vector3 m_drag_plane_normal{toy_physics::Vector3::UnitZ()};
    toy_physics::Vector3 m_drag_target{toy_physics::Vector3::Zero()};

    // simulation state
    float m_accumulator{0.f};
    float m_physics_ms{0.f};
    int m_steps_last_frame{0};
    int m_solver_substeps{1};
    int m_velocity_iters{0};
    int m_position_iters{0};
    bool m_solver_iters_overridden{false};
    bool m_manifold_friction{true};
    bool m_manifold_friction_overridden{false};
    bool m_max_position_correction_overridden{false};
    toy_physics::real m_max_position_correction{0.05f};
    bool m_penetration_slop_overridden{false};
    toy_physics::real m_penetration_slop{0.02f};
    bool m_paused{false};
    bool m_sleep_enabled{true};
    /// Joint anchor / joint error debug overlay.
    bool m_show_joint_markers{true};

    /// Apply the drag spring force for one physics step.
    void ApplyDragForce(toy_physics::real dt);

private:
    struct PickResult {
        toy_physics::RigidActor* m_actor{};
        toy_physics::Vector3 m_point{toy_physics::Vector3::Zero()};
    };

    [[nodiscard]] PickResult PickAtMouse();
    [[nodiscard]] bool IsMouseOverUI() const;
    void HandleInput();
    void StartDrag(toy_physics::DynamicRigidBody& body,
                   const toy_physics::Vector3& hit_point);
    void ClearDrag();
    void UpdateDragTarget();
    void KickAlongCameraRay();

    void DrawSelection();
    void DrawDragVisual();
    void DrawCommonPanel();

    [[nodiscard]] toy_physics::Vector3 CameraForward() const;
    [[nodiscard]] toy_physics::Vector3 CameraPosition() const;
    [[nodiscard]] Vector2 PickScreenPosition() const;

    void AddActorToWorld(toy_physics::RigidActor& actor);
    [[nodiscard]] const toy_physics::ConvexData& StoreConvex(
        const std::vector<toy_physics::Vector3>& local_vertices);
};

// ---------------------------------------------------------------------------
// Implementation
// ---------------------------------------------------------------------------

inline toy_physics::World* SimContext::CreateWorld(
    toy_physics::World::Settings settings) {
    settings.m_sleep_settings.m_enable = m_sleep_enabled;

    if (m_solver_iters_overridden) {
        settings.m_solver_settings.m_iter_num =
            static_cast<uint32_t>(m_velocity_iters);
        settings.m_solver_settings.m_position_iter_num =
            static_cast<uint32_t>(m_position_iters);
    } else {
        m_velocity_iters =
            static_cast<int>(settings.m_solver_settings.m_iter_num);
        m_position_iters =
            static_cast<int>(settings.m_solver_settings.m_position_iter_num);
    }

    if (m_manifold_friction_overridden) {
        settings.m_solver_settings.m_use_manifold_friction =
            m_manifold_friction;
    } else {
        m_manifold_friction =
            settings.m_solver_settings.m_use_manifold_friction;
    }

    if (m_penetration_slop_overridden) {
        settings.m_solver_settings.m_penetration_slop = m_penetration_slop;
    } else {
        m_penetration_slop = settings.m_solver_settings.m_penetration_slop;
    }

    if (m_max_position_correction_overridden) {
        settings.m_solver_settings.m_max_position_correction =
            m_max_position_correction;
    } else {
        m_max_position_correction =
            settings.m_solver_settings.m_max_position_correction;
    }

    m_world = m_foundation.CreateWorld(settings);
    return m_world;
}

inline void SimContext::DestroyScene() {
    m_selected = nullptr;
    ClearDrag();

    m_joint_records.clear();
    m_owned_joints.clear();

    for (toy_physics::RigidActor* actor : m_actors) {
        if (actor != nullptr) {
            m_foundation.DestroyRigidActor(*actor);
        }
    }
    m_actors.clear();
    m_bodies.clear();
    m_convex_data.clear();

    if (m_world != nullptr) {
        m_foundation.DestroyWorld(*m_world);
        m_world = nullptr;
    }
}

inline void SimContext::ResetScene() {
    const int solver_substeps = m_solver_substeps;

    DestroyScene();
    BuildScene();

    // Keep the right-panel value across resets.
    m_solver_substeps = solver_substeps;

    m_accumulator = 0.f;
    m_physics_ms = 0.f;
    m_steps_last_frame = 0;
}

inline void SimContext::AddActorToWorld(toy_physics::RigidActor& actor) {
    m_world->AddRigidActor(actor);
    m_actors.push_back(&actor);
}

inline toy_physics::DynamicRigidBody* SimContext::CreateDynamicBody() {
    return m_foundation.CreateDynamic();
}

inline toy_physics::StaticRigidBody* SimContext::CreateStaticBody() {
    return m_foundation.CreateStatic();
}

inline void SimContext::AttachBoxShape(
    toy_physics::DynamicRigidBody& body,
    const toy_physics::Vector3& half_extent,
    const toy_physics::Transform& local_transform, toy_physics::real friction,
    toy_physics::real density, toy_physics::real corner_radius) {
    toy_physics::Shape* shape = m_foundation.CreateShape(
        toy_physics::BoxGeometry{half_extent, corner_radius});
    shape->SetFriction(friction);
    shape->SetDensity(density);
    shape->SetLocalTransform(local_transform);
    body.AttachShape(*shape);
}

inline const toy_physics::ConvexData& SimContext::StoreConvex(
    const std::vector<toy_physics::Vector3>& local_vertices) {
    m_convex_data.push_back(
        std::make_unique<toy_physics::ConvexData>(local_vertices));
    return *m_convex_data.back();
}

inline void SimContext::AttachConvexShape(
    toy_physics::DynamicRigidBody& body,
    const std::vector<toy_physics::Vector3>& local_vertices,
    const toy_physics::Transform& local_transform, toy_physics::real friction,
    toy_physics::real density) {
    const toy_physics::ConvexData& data = StoreConvex(local_vertices);
    toy_physics::Shape* shape =
        m_foundation.CreateShape(toy_physics::ConvexHullGeometry{data});
    shape->SetFriction(friction);
    shape->SetDensity(density);
    shape->SetLocalTransform(local_transform);
    body.AttachShape(*shape);
}

inline toy_physics::DynamicRigidBody* SimContext::AddDynamicBox(
    const toy_physics::Vector3& half_extent,
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color,
    toy_physics::real friction, toy_physics::real density,
    toy_physics::real corner_radius) {
    toy_physics::DynamicRigidBody* body = CreateDynamicBody();
    AttachBoxShape(*body, half_extent, toy_physics::Transform{}, friction,
                   density, corner_radius);
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);
    m_bodies.push_back(
        SimBody{body, SimShapeKind::Box, half_extent, 0, 0, color, {}});
    return body;
}

inline toy_physics::DynamicRigidBody* SimContext::AddDynamicSphere(
    toy_physics::real radius, const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color,
    toy_physics::real friction, toy_physics::real density) {
    toy_physics::DynamicRigidBody* body = CreateDynamicBody();
    toy_physics::Shape* shape =
        m_foundation.CreateShape(toy_physics::SphereGeometry{radius});
    shape->SetFriction(friction);
    shape->SetDensity(density);
    body->AttachShape(*shape);
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);
    m_bodies.push_back(SimBody{body,
                               SimShapeKind::Sphere,
                               toy_physics::Vector3::Ones(),
                               radius,
                               0,
                               color,
                               {}});
    return body;
}

inline toy_physics::DynamicRigidBody* SimContext::AddDynamicCapsule(
    toy_physics::real radius, toy_physics::real half_height,
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color,
    toy_physics::real friction, toy_physics::real density) {
    toy_physics::DynamicRigidBody* body = CreateDynamicBody();
    toy_physics::Shape* shape = m_foundation.CreateShape(
        toy_physics::CapsuleGeometry{radius, half_height});
    shape->SetFriction(friction);
    shape->SetDensity(density);
    body->AttachShape(*shape);
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);
    m_bodies.push_back(SimBody{body,
                               SimShapeKind::Capsule,
                               toy_physics::Vector3::Ones(),
                               radius,
                               half_height,
                               color,
                               {}});
    return body;
}

inline toy_physics::DynamicRigidBody* SimContext::AddDynamicCylinder(
    toy_physics::real radius, toy_physics::real half_height,
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color,
    toy_physics::real friction, toy_physics::real density) {
    toy_physics::DynamicRigidBody* body = CreateDynamicBody();
    toy_physics::Shape* shape = m_foundation.CreateShape(
        toy_physics::CylinderGeometry{radius, half_height});
    shape->SetFriction(friction);
    shape->SetDensity(density);
    body->AttachShape(*shape);
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);
    m_bodies.push_back(SimBody{body,
                               SimShapeKind::Cylinder,
                               toy_physics::Vector3::Ones(),
                               radius,
                               half_height,
                               color,
                               {}});
    return body;
}

inline toy_physics::DynamicRigidBody* SimContext::AddDynamicConvex(
    const std::vector<toy_physics::Vector3>& local_vertices,
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color,
    toy_physics::real friction, toy_physics::real density, DrawFn draw) {
    toy_physics::DynamicRigidBody* body = CreateDynamicBody();
    AttachConvexShape(*body, local_vertices, toy_physics::Transform{}, friction,
                      density);
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);

    if (!draw && local_vertices.size() == 8) {
        std::vector<toy_physics::Vector3> vertices = local_vertices;
        draw = [vertices](Context& ctx, const toy_physics::Transform& transform,
                          ::Color fill) {
            DrawPrism(ctx, transform, vertices, fill, ::Color{40, 40, 40, 255});
        };
    }

    SimBody record{
        body, SimShapeKind::Custom, toy_physics::Vector3::Ones(), 0, 0, color,
        {}};
    record.m_custom_draw = std::move(draw);
    m_bodies.push_back(std::move(record));
    return body;
}

inline void SimContext::FinishCustomBody(
    toy_physics::DynamicRigidBody& body,
    const toy_physics::Transform& transform, ::Color color, DrawFn draw) {
    body.Teleport(transform);
    AddActorToWorld(body);
    m_bodies.push_back(SimBody{&body, SimShapeKind::Custom,
                               toy_physics::Vector3::Ones(), 0, 0, color,
                               std::move(draw)});
}

inline toy_physics::StaticRigidBody* SimContext::AddStaticBox(
    const toy_physics::Vector3& half_extent,
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation, ::Color color,
    toy_physics::real friction) {
    toy_physics::StaticRigidBody* body = CreateStaticBody();
    toy_physics::Shape* shape =
        m_foundation.CreateShape(toy_physics::BoxGeometry{half_extent});
    shape->SetFriction(friction);
    body->AttachShape(*shape);
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);
    m_bodies.push_back(
        SimBody{body, SimShapeKind::Box, half_extent, 0, 0, color, {}});
    return body;
}

inline toy_physics::StaticRigidBody* SimContext::AddStaticActor(
    const toy_physics::Vector3& position,
    const toy_physics::Quaternion& rotation) {
    toy_physics::StaticRigidBody* body = CreateStaticBody();
    body->Teleport(toy_physics::Transform{position, rotation});
    AddActorToWorld(*body);
    return body;
}

inline toy_physics::StaticRigidBody* SimContext::AddGround(
    toy_physics::real half_size, ::Color color, toy_physics::real friction) {
    return AddStaticBox(toy_physics::Vector3{half_size, 0.5f, half_size},
                        toy_physics::Vector3{0.f, -0.5f, 0.f},
                        toy_physics::Quaternion::Identity(), color, friction);
}

inline toy_physics::D6Joint* SimContext::AddJoint(
    toy_physics::RigidActor& body1, toy_physics::RigidActor& body2,
    const toy_physics::Transform& world_frame) {
    auto joint = std::make_unique<toy_physics::D6Joint>(
        body1, body2,
        toy_physics::D6Joint::LocalFrameFromWorld(body1, world_frame),
        toy_physics::D6Joint::LocalFrameFromWorld(body2, world_frame));

    toy_physics::D6Joint* raw = joint.get();
    m_owned_joints.push_back(std::move(joint));
    m_world->AddJoint(*raw);
    m_joint_records.push_back(JointRecord{raw});
    return raw;
}

inline void SimContext::DrawPrism(
    Context& ctx, const toy_physics::Transform& transform,
    std::span<const toy_physics::Vector3> vertices, ::Color fill,
    ::Color wire) {
    (void)ctx;
    if (vertices.size() != 8) {
        return;
    }

    std::array<::Vector3, 8> world{};
    for (size_t i = 0; i < world.size(); ++i) {
        world[i] = ToRay(transform.TransformBy(vertices[i]));
    }

    static constexpr int kFaces[6][4] = {
        {0, 1, 2, 3},
        {4, 5, 6, 7},
        {0, 1, 5, 4},
        {1, 2, 6, 5},
        {2, 3, 7, 6},
        {3, 0, 4, 7},
    };

    rlDisableBackfaceCulling();
    for (const auto& face : kFaces) {
        DrawTriangle3D(world[face[0]], world[face[1]], world[face[2]], fill);
        DrawTriangle3D(world[face[0]], world[face[2]], world[face[3]], fill);
    }
    rlEnableBackfaceCulling();

    static constexpr int kEdges[12][2] = {
        {0, 1},
        {1, 2},
        {2, 3},
        {3, 0},
        {4, 5},
        {5, 6},
        {6, 7},
        {7, 4},
        {0, 4},
        {1, 5},
        {2, 6},
        {3, 7},
    };
    for (const auto& edge : kEdges) {
        DrawLine3D(world[edge[0]], world[edge[1]], wire);
    }
}

inline void SimContext::DrawBodies() {
    for (const SimBody& body : m_bodies) {
        if (body.m_actor == nullptr) {
            continue;
        }

        const toy_physics::Transform& transform = body.m_actor->GetTransform();
        ::Color color = body.m_color;
        if (body.m_actor->IsSleeping()) {
            color = DimColor(color);
        }

        const ::Vector3 center = ToRay(transform.m_position);
        const ::Vector3 rotation = ToEulerDegrees(transform.m_rotation);

        switch (body.m_kind) {
            case SimShapeKind::Box:
                m_ctx.DrawBox(center, rotation, ToRay(body.m_half_extent),
                              color);
                break;
            case SimShapeKind::Sphere:
                m_ctx.DrawSphere(center, rotation, body.m_radius, color);
                break;
            case SimShapeKind::Capsule:
                m_ctx.DrawCapsule(center, rotation, body.m_half_height * 2.f,
                                  body.m_radius, color);
                break;
            case SimShapeKind::Cylinder:
                m_ctx.DrawCylinder(center, rotation, body.m_half_height * 2.f,
                                   body.m_radius, color);
                break;
            case SimShapeKind::Custom:
                if (body.m_custom_draw) {
                    body.m_custom_draw(m_ctx, transform, color);
                }
                break;
        }
    }
}

inline void SimContext::DrawJoints() {
    for (const JointRecord& record : m_joint_records) {
        if (record.m_joint == nullptr) {
            continue;
        }

        const toy_physics::Vector3 p1 =
            record.m_joint->GetWorldFrame1().m_position;
        const toy_physics::Vector3 p2 =
            record.m_joint->GetWorldFrame2().m_position;

        m_ctx.DrawSphere(ToRay(p1), ::Vector3{0, 0, 0}, 0.06f,
                         ::Color{255, 220, 120, 255});
        DrawLine3D(ToRay(p1), ToRay(p2), ::Color{255, 220, 120, 255});
    }
}

inline toy_physics::Vector3 SimContext::CameraForward() const {
    const Camera3D& camera = m_ctx.GetCamera();
    toy_physics::Vector3 forward{camera.target.x - camera.position.x,
                                 camera.target.y - camera.position.y,
                                 camera.target.z - camera.position.z};
    if (forward.squaredNorm() <= 1e-8f) {
        return -toy_physics::Vector3::UnitZ();
    }
    return forward.normalized();
}

inline toy_physics::Vector3 SimContext::CameraPosition() const {
    const Camera3D& camera = m_ctx.GetCamera();
    return toy_physics::Vector3{camera.position.x, camera.position.y,
                                camera.position.z};
}

inline Vector2 SimContext::PickScreenPosition() const {
    if (IsCursorHidden()) {
        return Vector2{0.5f * static_cast<float>(GetScreenWidth()),
                       0.5f * static_cast<float>(GetScreenHeight())};
    }
    return GetMousePosition();
}

inline bool SimContext::IsMouseOverUI() const {
    if (IsCursorHidden()) {
        return false;
    }

    const Vector2 mouse = GetMousePosition();
    const float panel_x = static_cast<float>(GetScreenWidth()) - 350.f;

    if (mouse.x >= panel_x && mouse.y >= 70.f) {
        return true;
    }

    // Example menu starts in the top-left and can be moved. Treat the
    // top-left region as UI to avoid selecting through the default position.
    if (mouse.x < 360.f && mouse.y < 520.f) {
        return true;
    }

    return false;
}

inline SimContext::PickResult SimContext::PickAtMouse() {
    PickResult result;
    if (m_world == nullptr) {
        return result;
    }

    const Ray ray =
        GetScreenToWorldRay(PickScreenPosition(), m_ctx.GetCamera());
    const toy_physics::Vector3 origin{ray.position.x, ray.position.y,
                                      ray.position.z};
    const toy_physics::Vector3 direction{ray.direction.x, ray.direction.y,
                                         ray.direction.z};
    if (direction.squaredNorm() <= 1e-8f) {
        return result;
    }

    std::array<toy_physics::RaycastHit, 1> hits{};
    std::array<toy_physics::Shape*, 1> shapes{};
    const size_t count =
        m_world->Raycast(origin, direction.normalized(), 10000.f,
                         std::span<toy_physics::RaycastHit>{hits},
                         toy_physics::QueryFlag::Default,
                         std::span<toy_physics::Shape*>{shapes});

    if (count == 0 || shapes[0] == nullptr) {
        return result;
    }

    result.m_actor = shapes[0]->GetOwner();
    result.m_point = hits[0].m_hit;
    return result;
}

inline void SimContext::StartDrag(toy_physics::DynamicRigidBody& body,
                                  const toy_physics::Vector3& hit_point) {
    m_drag_body = &body;
    const toy_physics::Transform& transform = body.GetTransform();
    m_drag_local_anchor =
        transform.m_rotation.conjugate() * (hit_point - transform.m_position);
    m_drag_plane_point = hit_point;
    m_drag_plane_normal = CameraForward();
    m_drag_target = hit_point;
}

inline void SimContext::ClearDrag() {
    m_drag_body = nullptr;
}

inline void SimContext::UpdateDragTarget() {
    if (m_drag_body == nullptr) {
        return;
    }

    const Ray ray =
        GetScreenToWorldRay(PickScreenPosition(), m_ctx.GetCamera());
    const toy_physics::Vector3 origin{ray.position.x, ray.position.y,
                                      ray.position.z};
    const toy_physics::Vector3 direction{ray.direction.x, ray.direction.y,
                                         ray.direction.z};
    const toy_physics::Vector3 normal = CameraForward();

    const float denom = direction.dot(normal);
    if (std::abs(denom) <= 1e-5f) {
        return;
    }

    const float t = (m_drag_plane_point - origin).dot(normal) / denom;
    if (t <= 0.f) {
        return;
    }

    m_drag_target = origin + direction * t;
}

inline void SimContext::ApplyDragForce(toy_physics::real dt) {
    (void)dt;
    if (m_drag_body == nullptr) {
        return;
    }

    const toy_physics::Transform& transform = m_drag_body->GetTransform();
    const toy_physics::Vector3 anchor =
        transform.TransformBy(m_drag_local_anchor);

    const toy_physics::real inv_mass =
        m_drag_body->GetMassProperties().m_inv_mass;
    if (inv_mass <= 0) {
        return;
    }

    constexpr toy_physics::real kSpring = 40.f;
    constexpr toy_physics::real kDamping = 12.f;
    constexpr toy_physics::real kMaxAcceleration = 250.f;

    toy_physics::Vector3 acceleration =
        (m_drag_target - anchor) * kSpring -
        m_drag_body->GetVelocityAt(anchor) * kDamping;

    const toy_physics::real accel_len = acceleration.norm();
    if (accel_len > kMaxAcceleration) {
        acceleration *= kMaxAcceleration / accel_len;
    }

    const toy_physics::Vector3 force = acceleration / inv_mass;
    m_drag_body->ApplyForceAtPoint(force, anchor);
}

inline void SimContext::KickAlongCameraRay() {
    if (m_world == nullptr) {
        return;
    }

    const toy_physics::Vector3 origin = CameraPosition();
    const toy_physics::Vector3 direction = CameraForward();

    std::array<toy_physics::RaycastHit, 1> hits{};
    std::array<toy_physics::Shape*, 1> shapes{};
    const size_t count = m_world->Raycast(
        origin, direction, 10000.f, std::span<toy_physics::RaycastHit>{hits},
        toy_physics::QueryFlag::Default,
        std::span<toy_physics::Shape*>{shapes});

    if (count == 0 || shapes[0] == nullptr) {
        return;
    }

    toy_physics::RigidActor* actor = shapes[0]->GetOwner();
    toy_physics::DynamicRigidBody* body =
        actor != nullptr ? actor->AsDynamic() : nullptr;
    if (body == nullptr) {
        return;
    }

    const toy_physics::real inv_mass = body->GetMassProperties().m_inv_mass;
    if (inv_mass <= 0) {
        return;
    }

    constexpr toy_physics::real kKickSpeed = 6.f;
    const toy_physics::Vector3 impulse = direction * (kKickSpeed / inv_mass);
    const toy_physics::Vector3 r =
        hits[0].m_hit - body->GetCenterOfMassPosition();
    body->ApplyImpulse(impulse, r);
}

inline void SimContext::HandleInput() {
    if (IsKeyPressed(KEY_ESCAPE)) {
        m_selected = nullptr;
        ClearDrag();
    }

    if (IsKeyPressed(KEY_K)) {
        KickAlongCameraRay();
    }

    const bool ctrl =
        IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
    const bool over_ui = IsMouseOverUI();

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !over_ui) {
        const PickResult pick = PickAtMouse();
        m_selected = pick.m_actor;

        if (ctrl && m_selected != nullptr) {
            if (toy_physics::DynamicRigidBody* body = m_selected->AsDynamic()) {
                StartDrag(*body, pick.m_point);
            } else {
                ClearDrag();
            }
        } else {
            ClearDrag();
        }
    }

    if (m_drag_body != nullptr) {
        if (!ctrl || IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
            ClearDrag();
        } else {
            UpdateDragTarget();
        }
    }
}

inline void SimContext::DrawSelection() {
    if (m_selected == nullptr) {
        return;
    }

    m_ctx.DrawAABBFlatWires(m_selected->GetBoundingBox(),
                            ::Color{255, 220, 80, 255});
}

inline void SimContext::DrawDragVisual() {
    if (m_drag_body == nullptr) {
        return;
    }

    const toy_physics::Transform& transform = m_drag_body->GetTransform();
    const toy_physics::Vector3 anchor =
        transform.TransformBy(m_drag_local_anchor);

    DrawLine3D(ToRay(anchor), ToRay(m_drag_target), ::Color{255, 170, 60, 255});
    m_ctx.DrawSphere(ToRay(m_drag_target), ::Vector3{0, 0, 0}, 0.08f,
                     ::Color{255, 170, 60, 255});
}

inline void SimContext::DrawCommonPanel() {
    static constexpr float kPanelW = 340.f;
    static constexpr float kPanelX = 10.f;
    const float x = static_cast<float>(GetScreenWidth()) - kPanelW - kPanelX;
    float y = 80.f;

    int sleeping = 0;
    for (toy_physics::RigidActor* actor : m_actors) {
        if (actor != nullptr && actor->AsDynamic() != nullptr &&
            actor->IsSleeping()) {
            ++sleeping;
        }
    }

    // Semi-transparent black background for the right panel only. GuiGroupBox
    // draws only a border, so the fill is drawn here; this keeps the left menu
    // and other GUI controls untouched.
    DrawRectangleRec(Rectangle{x, y, kPanelW, 600.f},
                     Color{0, 0, 0, 220});

    const int prev_text_normal = GuiGetStyle(DEFAULT, TEXT_COLOR_NORMAL);
    const int prev_text_focused = GuiGetStyle(DEFAULT, TEXT_COLOR_FOCUSED);
    const int prev_text_pressed = GuiGetStyle(DEFAULT, TEXT_COLOR_PRESSED);

    GuiSetStyle(DEFAULT, TEXT_COLOR_NORMAL, 0xffffffff);
    GuiSetStyle(DEFAULT, TEXT_COLOR_FOCUSED, 0xffffffff);
    GuiSetStyle(DEFAULT, TEXT_COLOR_PRESSED, 0xffffffff);

    GuiGroupBox({x, y, kPanelW, 600.f}, "Simulation");
    y += 12.f;

    DrawText(TextFormat("Bodies: %d  Sleeping: %d",
                        static_cast<int>(m_bodies.size()), sleeping),
             static_cast<int>(x) + 10, static_cast<int>(y), 18, WHITE);
    y += 22.f;

    const char* selected_name = "none";
    if (m_selected != nullptr) {
        selected_name =
            m_selected->AsDynamic() != nullptr ? "dynamic" : "static";
    }
    DrawText(
        TextFormat("Joints: %d  Selected: %s",
                   static_cast<int>(m_joint_records.size()), selected_name),
        static_cast<int>(x) + 10, static_cast<int>(y), 18, WHITE);
    y += 22.f;

    DrawText(TextFormat("Physics: %.2f ms/frame", m_physics_ms),
             static_cast<int>(x) + 10, static_cast<int>(y), 18,
             m_physics_ms > 16.f ? WHITE : WHITE);
    y += 20.f;

    DrawText(TextFormat("Frame: %.1f ms  Steps: %d  FPS: %d",
                        GetFrameTime() * 1000.f, m_steps_last_frame, GetFPS()),
             static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
    y += 24.f;

    bool sleep_enabled = m_sleep_enabled;
    GuiCheckBox({x + 10.f, y, 20.f, 20.f}, "Sleep islands", &sleep_enabled);
    if (sleep_enabled != m_sleep_enabled && m_world != nullptr) {
        m_sleep_enabled = sleep_enabled;
        toy_physics::SleepSettings settings = m_world->GetSleepSettings();
        settings.m_enable = m_sleep_enabled;
        m_world->ChangeSleepSettings(settings);
    }
    y += 30.f;

    float solver_substeps = static_cast<float>(m_solver_substeps);
    DrawText(TextFormat("Solver substeps: %d", m_solver_substeps),
             static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
    y += 20.f;
    GuiSliderBar({x + 10.f, y, kPanelW - 20.f, 20.f}, nullptr, nullptr,
                 &solver_substeps, 1.f, 8.f);
    m_solver_substeps =
        std::clamp(static_cast<int>(std::lround(solver_substeps)), 1, 8);
    y += 24.f;

    float velocity_iters = static_cast<float>(m_velocity_iters);
    DrawText(TextFormat("Velocity iters: %d", m_velocity_iters),
             static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
    y += 20.f;
    GuiSliderBar({x + 10.f, y, kPanelW - 20.f, 20.f}, nullptr, nullptr,
                 &velocity_iters, 1.f, 40.f);
    const int wanted_velocity_iters =
        std::clamp(static_cast<int>(std::lround(velocity_iters)), 1, 40);
    if (wanted_velocity_iters != m_velocity_iters) {
        m_velocity_iters = wanted_velocity_iters;
        m_solver_iters_overridden = true;

        toy_physics::RigidSolver::Settings solver_settings =
            m_world->GetSolverSettings();
        solver_settings.m_iter_num = static_cast<uint32_t>(m_velocity_iters);
        m_world->ChangeSolverSettings(solver_settings);
    }
    y += 24.f;

    float position_iters = static_cast<float>(m_position_iters);
    DrawText(TextFormat("Position iters: %d", m_position_iters),
             static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
    y += 20.f;
    GuiSliderBar({x + 10.f, y, kPanelW - 20.f, 20.f}, nullptr, nullptr,
                 &position_iters, 1.f, 16.f);
    const int wanted_position_iters =
        std::clamp(static_cast<int>(std::lround(position_iters)), 1, 16);
    if (wanted_position_iters != m_position_iters) {
        m_position_iters = wanted_position_iters;
        m_solver_iters_overridden = true;

        toy_physics::RigidSolver::Settings solver_settings =
            m_world->GetSolverSettings();
        solver_settings.m_position_iter_num =
            static_cast<uint32_t>(m_position_iters);
        m_world->ChangeSolverSettings(solver_settings);
    }
    y += 24.f;

    if (m_world != nullptr) {
        float max_correction = static_cast<float>(m_max_position_correction);
        DrawText(TextFormat("Max position correction: %.3f", max_correction),
                 static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
        y += 20.f;
        GuiSliderBar({x + 10.f, y, kPanelW - 20.f, 20.f}, nullptr, nullptr,
                     &max_correction, 0.001f, 0.05f);

        const float wanted_correction =
            std::round(max_correction * 2000.f) / 2000.f;
        if (std::abs(wanted_correction -
                     static_cast<float>(m_max_position_correction)) > 1e-6f) {
            m_max_position_correction =
                static_cast<toy_physics::real>(wanted_correction);
            m_max_position_correction_overridden = true;

            toy_physics::RigidSolver::Settings solver_settings =
                m_world->GetSolverSettings();
            solver_settings.m_max_position_correction =
                m_max_position_correction;
            m_world->ChangeSolverSettings(solver_settings);
        }
        y += 24.f;
    }

    if (m_world != nullptr) {
        float penetration_slop = static_cast<float>(m_penetration_slop);
        DrawText(TextFormat("Penetration slop: %.3f", penetration_slop),
                 static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
        y += 20.f;
        GuiSliderBar({x + 10.f, y, kPanelW - 20.f, 20.f}, nullptr, nullptr,
                     &penetration_slop, 0.001f, 0.05f);

        const float wanted_slop =
            std::round(penetration_slop * 2000.f) / 2000.f;
        if (std::abs(wanted_slop -
                     static_cast<float>(m_penetration_slop)) > 1e-6f) {
            m_penetration_slop =
                static_cast<toy_physics::real>(wanted_slop);
            m_penetration_slop_overridden = true;

            toy_physics::RigidSolver::Settings solver_settings =
                m_world->GetSolverSettings();
            solver_settings.m_penetration_slop = m_penetration_slop;
            m_world->ChangeSolverSettings(solver_settings);
        }
        y += 24.f;
    }

    bool manifold_friction = m_manifold_friction;
    GuiCheckBox({x + 10.f, y, 20.f, 20.f}, "Manifold friction",
                &manifold_friction);
    if (manifold_friction != m_manifold_friction && m_world != nullptr) {
        m_manifold_friction = manifold_friction;
        m_manifold_friction_overridden = true;

        toy_physics::RigidSolver::Settings solver_settings =
            m_world->GetSolverSettings();
        solver_settings.m_use_manifold_friction = m_manifold_friction;
        m_world->ChangeSolverSettings(solver_settings);
    }
    y += 30.f;

    if (GuiButton({x + 10.f, y, kPanelW - 20.f, 30.f},
                  m_paused ? "Resume" : "Pause")) {
        m_paused = !m_paused;
    }
    y += 36.f;

    if (GuiButton({x + 10.f, y, kPanelW - 20.f, 30.f}, "Reset")) {
        ResetScene();
    }
    y += 38.f;

    DrawText("LMB: select   Ctrl+LMB: drag", static_cast<int>(x) + 10,
             static_cast<int>(y), 16, WHITE);
    y += 20.f;
    DrawText("K: push along camera ray   Esc: deselect",
             static_cast<int>(x) + 10, static_cast<int>(y), 16, WHITE);
    y += 20.f;

    y = 80.f + 600.f + 10.f;
    OnSceneUI(x, y);

    GuiSetStyle(DEFAULT, TEXT_COLOR_NORMAL, prev_text_normal);
    GuiSetStyle(DEFAULT, TEXT_COLOR_FOCUSED, prev_text_focused);
    GuiSetStyle(DEFAULT, TEXT_COLOR_PRESSED, prev_text_pressed);
}

inline void SimContext::OnUpdate(float delta_time) {
    if (m_world == nullptr) {
        return;
    }

    HandleInput();

    int total_steps = 0;
    float physics_ms = 0.f;

    if (!m_paused) {
        constexpr float kFixedDt = 1.f / 60.f;
        constexpr int kMaxCatchUpSteps = 4;

        m_accumulator += delta_time;

        int catch_up_steps = 0;
        while (m_accumulator >= kFixedDt &&
               catch_up_steps < kMaxCatchUpSteps) {
            const float solver_dt =
                kFixedDt / static_cast<float>(m_solver_substeps);

            for (int i = 0; i < m_solver_substeps; ++i) {
                ApplyDragForce(solver_dt);

                const auto begin = std::chrono::steady_clock::now();
                m_world->Simulate(solver_dt);
                const auto end = std::chrono::steady_clock::now();

                physics_ms +=
                    std::chrono::duration<double, std::milli>(end - begin)
                        .count();
                ++total_steps;
            }

            m_accumulator -= kFixedDt;
            ++catch_up_steps;
        }

        if (m_accumulator > kFixedDt * 8.f) {
            m_accumulator = 0.f;
        }
    }

    m_steps_last_frame = total_steps;
    m_physics_ms = m_physics_ms * 0.8f + physics_ms * 0.2f;

    OnSceneUpdate(delta_time);
}

inline void SimContext::OnRender3D(float delta_time) {
    if (m_world == nullptr) {
        return;
    }

    OnRenderScene3D(delta_time);
    if (m_show_joint_markers) {
        DrawJoints();
    }
    DrawSelection();
    DrawDragVisual();
}

inline void SimContext::OnRender2D(float delta_time) {
    (void)delta_time;
    DrawCommonPanel();
}

}  // namespace rigid_examples
