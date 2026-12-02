#pragma once

#include "toy_physics/common/storage.hpp"
#include "toy_physics/common/tight_pool.hpp"
#include "toy_physics/common/transform.hpp"
#include "toy_physics/geometry/bounding_box.hpp"
#include "toy_physics/geometry/geometry.hpp"
#include "toy_physics/common/common.hpp"

#include <span>
#include <vector>

namespace toy_physics {

class Shape;

class DynamicRigidBody;
class StaticRigidBody;
class Foundation;
class World;
class SleepIslandManager;

class RigidActor : public NonCopyable {
public:
    friend class World;
    friend class SleepIslandManager;

    enum class Type {
        Dynamic,
        Static,
    };

    explicit RigidActor(Type type, Foundation&);
    virtual ~RigidActor();

    [[nodiscard]] DynamicRigidBody* AsDynamic();
    [[nodiscard]] StaticRigidBody* AsStatic();

    [[nodiscard]] const DynamicRigidBody* AsDynamic() const;
    [[nodiscard]] const StaticRigidBody* AsStatic() const;

    [[nodiscard]] Type GetType() const;

    [[nodiscard]] TightPoolID GetID() const;

    virtual void Teleport(const Transform& transform);
    [[nodiscard]] const Transform& GetTransform() const;

    [[nodiscard]] const AABB& GetBoundingBox() const;

    void RefreshBoundingBox();

    [[nodiscard]] std::span<Shape*> GetShapes();
    [[nodiscard]] std::span<Shape* const> GetShapes() const;

    virtual void AttachShape(Shape& shape);
    virtual void RemoveShape(size_t index);
    void RemoveShape(Shape& shape);

    [[nodiscard]] World* GetWorld() const;

    [[nodiscard]] bool IsSleeping() const;
    [[nodiscard]] bool IsSleepAllowed() const;
    void SetSleepAllowed(bool allowed);

    /// Wake this body and every body in its sleeping island.
    void WakeUp();

protected:
    Transform m_transform;
    std::vector<Shape*> m_shapes;
    AABB m_aabb;
    Type m_type;
    TightPoolID m_tight_id{InvalidTightPoolID};  // for World use
    World* m_world{nullptr};

    Foundation& m_foundation;

    bool m_sleeping{false};
    bool m_sleep_allowed{true};
    // stable id while sleeping; 0 means not in a sleeping island
    uint32_t m_island_id{kInvalidSleepIslandID};
    uint32_t m_sleep_index{0}; // scratch index used while building islands
};

struct RigidBodyMassProperties {
    real m_inv_mass{0};

    Vector3 m_inv_inertia{Vector3::Zero()};
    Quaternion m_inertia_rotation{
        Quaternion::Identity()};  // principal inertia axes -> body local
    Vector3 m_center_of_mass{Vector3::Zero()};
};

class DynamicRigidBody : public StorageElem<DynamicRigidBody>,
                         public RigidActor {
public:
    friend class Shape;
    friend class RigidSolver;
    friend class World;
    friend class SleepIslandManager;

    explicit DynamicRigidBody(Foundation&);

    [[nodiscard]] Vector3 GetVelocity() const;
    [[nodiscard]] Vector3 GetAngularVelocity() const;

    void SetVelocity(const Vector3& velocity);
    void SetAngularVelocity(const Vector3& angular_velocity);

    void AttachShape(Shape& shape) override;
    using RigidActor::RemoveShape;
    void RemoveShape(size_t index) override;

    [[nodiscard]] const RigidBodyMassProperties& GetMassProperties() const;

    /**
     * convenient function to do $I^{-1} v$,
     * where I is inertia in world space.
     */
    [[nodiscard]] Vector3 MultiplyInvInertiaWorld(Vector3 v) const;

    [[nodiscard]] Vector3 GetCenterOfMassPosition() const;
    [[nodiscard]] Vector3 GetVelocityAt(const Vector3& world_point) const;
    void ApplyImpulse(const Vector3& impulse, const Vector3& r);

    void ApplyForce(const Vector3& force);
    void ApplyForceAtPoint(const Vector3& force, const Vector3& world_point);
    void ApplyTorque(const Vector3& torque);
    [[nodiscard]] Vector3 GetForce() const;
    [[nodiscard]] Vector3 GetTorque() const;
    void ClearForces();

private:
    RigidBodyMassProperties m_mp;

    Vector3 m_velocity{Vector3::Zero()};
    Vector3 m_angular_velocity{Vector3::Zero()};

    // for pseudo impulse method
    Vector3 m_pseudo_linear{Vector3::Zero()};
    Vector3 m_pseudo_angular{Vector3::Zero()};

    Vector3 m_force{Vector3::Zero()};
    Vector3 m_torque{Vector3::Zero()};

    // point for tracking sleeping
    Vector3 m_sleep_local_points[3]{
        Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    Vector3 m_sleep_anchor_points[3]{
        Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    real m_sleep_timer{0};

    void ensureMassProperties();

    /// Recompute the local test points and reset their world anchors.
    void ResetSleepTest();

    /// Reset only the anchors and the timer; local test points stay cached.
    void ResetSleepAnchors();

    /// Returns true when the body has been stable long enough to sleep.
    [[nodiscard]] bool UpdateSleepTest(real dt, real max_movement,
                                       real time_to_sleep);
};

RigidBodyMassProperties ComputeRigidBodyMassProperties(
    std::span<const Shape* const> shapes);

class StaticRigidBody : public StorageElem<StaticRigidBody>, public RigidActor {
public:
    explicit StaticRigidBody(Foundation&);
};

class DynamicRigidBodyFactory : public Storage<DynamicRigidBody> {};

class StaticRigidBodyFactory : public Storage<StaticRigidBody> {};

}  // namespace toy_physics
