#include "toy_physics/rigid_sim/rigidbody.hpp"

#include "toy_physics/common/check.hpp"
#include "toy_physics/foundation.hpp"
#include "toy_physics/geometry/mass_property.hpp"
#include "toy_physics/lowlevel/bv.hpp"
#include "toy_physics/rigid_sim/shape.hpp"
#include "toy_physics/world.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace toy_physics {

RigidActor::RigidActor(Type type, Foundation& foundation)
    : m_type{type}, m_foundation{foundation} {}

RigidActor::~RigidActor() {
    if (m_world != nullptr) {
        m_world->RemoveRigidActor(*this);
        m_world = nullptr;
    }

    for (auto shape : m_shapes) {
        m_foundation.DestroyShape(*shape);
    }
}

DynamicRigidBody* RigidActor::AsDynamic() {
    return const_cast<DynamicRigidBody*>(std::as_const(*this).AsDynamic());
}

StaticRigidBody* RigidActor::AsStatic() {
    return const_cast<StaticRigidBody*>(std::as_const(*this).AsStatic());
}

const DynamicRigidBody* RigidActor::AsDynamic() const {
    if (GetType() == Type::Dynamic) {
        return static_cast<const DynamicRigidBody*>(this);
    }
    return nullptr;
}

const StaticRigidBody* RigidActor::AsStatic() const {
    if (GetType() == Type::Dynamic) {
        return static_cast<const StaticRigidBody*>(this);
    }
    return nullptr;
}

RigidActor::Type RigidActor::GetType() const {
    return m_type;
}

TightPoolID RigidActor::GetID() const {
    return m_tight_id;
}

void RigidActor::Teleport(const Transform& transform) {
    WakeUp();
    m_transform = transform;

    for (auto shape : m_shapes) {
        shape->updateByOwnerTransform();
    }

    RefreshBoundingBox();
}

const Transform& RigidActor::GetTransform() const {
    return m_transform;
}

const AABB& RigidActor::GetBoundingBox() const {
    return m_aabb;
}

void RigidActor::RefreshBoundingBox() {
    if (m_shapes.empty()) {
        m_aabb = AABB::FromCenter(m_transform.m_position,
                                  Vector3::Constant(real(1e-4)));
        return;
    }

    m_aabb = m_shapes[0]->GetBoundingBox();
    for (size_t i = 1; i < m_shapes.size(); ++i) {
        m_aabb = m_aabb.Merge(m_shapes[i]->GetBoundingBox());
    }
}

std::span<Shape*> RigidActor::GetShapes() {
    return m_shapes;
}

std::span<Shape* const> RigidActor::GetShapes() const {
    return m_shapes;
}

void RigidActor::AttachShape(Shape& shape) {
    WakeUp();
    m_shapes.push_back(&shape);
    shape.attachToActor(this);

    RefreshBoundingBox();

    if (m_world != nullptr) {
        m_world->addShape(shape);
    }
}

void RigidActor::RemoveShape(Shape& shape) {
    auto it = std::ranges::find_if(m_shapes,
                                   [&](const Shape* o) { return o == &shape; });

    if (it != m_shapes.end()) {
        RemoveShape(it - m_shapes.begin());
    }
}

World* RigidActor::GetWorld() const {
    return m_world;
}

bool RigidActor::IsSleeping() const {
    return m_sleeping;
}

bool RigidActor::IsSleepAllowed() const {
    return m_sleep_allowed;
}

void RigidActor::SetSleepAllowed(bool allowed) {
    if (m_sleep_allowed == allowed) {
        return;
    }

    m_sleep_allowed = allowed;

    if (!allowed && m_sleeping) {
        WakeUp();
    }
}

void RigidActor::WakeUp() {
    if (!m_sleeping) {
        return;
    }

    if (m_world != nullptr) {
        m_world->wakeUpIsland(*this);
        return;
    }

    m_sleeping = false;
    m_island_id = 0;
}

void RigidActor::RemoveShape(size_t index) {
    WakeUp();
    Shape* shape = m_shapes[index];
    m_shapes.erase(m_shapes.begin() + index);

    RefreshBoundingBox();

    if (m_world != nullptr) {
        m_world->removeShape(*shape);
    }
}

DynamicRigidBody::DynamicRigidBody(Foundation& foundation)
    : RigidActor{RigidActor::Type::Dynamic, foundation} {}

Vector3 DynamicRigidBody::GetVelocity() const {
    return m_velocity;
}

Vector3 DynamicRigidBody::GetAngularVelocity() const {
    return m_angular_velocity;
}

void DynamicRigidBody::SetVelocity(const Vector3& velocity) {
    WakeUp();
    m_velocity = velocity;
}

void DynamicRigidBody::SetAngularVelocity(const Vector3& angular_velocity) {
    WakeUp();
    m_angular_velocity = angular_velocity;
}

void DynamicRigidBody::AttachShape(Shape& shape) {
    RigidActor::AttachShape(shape);
    ensureMassProperties();
    ResetSleepTest();
}

void DynamicRigidBody::RemoveShape(size_t index) {
    RigidActor::RemoveShape(index);
    ensureMassProperties();
    ResetSleepTest();
}

const RigidBodyMassProperties& DynamicRigidBody::GetMassProperties() const {
    return m_mp;
}

Vector3 DynamicRigidBody::MultiplyInvInertiaWorld(Vector3 v) const {
    Quaternion q = m_transform.m_rotation * m_mp.m_inertia_rotation;

    Vector3 local = q.conjugate() * v;
    local = m_mp.m_inv_inertia.cwiseProduct(local);
    return q * local;
}

Vector3 DynamicRigidBody::GetCenterOfMassPosition() const {
    return m_transform.TransformBy(m_mp.m_center_of_mass);
}

Vector3 DynamicRigidBody::GetVelocityAt(const Vector3& world_point) const {
    const Vector3 r = world_point - GetCenterOfMassPosition();
    return m_velocity + m_angular_velocity.cross(r);
}

void DynamicRigidBody::ApplyImpulse(const Vector3& impulse, const Vector3& r) {
    WakeUp();
    m_velocity += impulse * m_mp.m_inv_mass;
    m_angular_velocity += MultiplyInvInertiaWorld(r.cross(impulse));
}

void DynamicRigidBody::ApplyForce(const Vector3& force) {
    WakeUp();
    m_force += force;
}

void DynamicRigidBody::ApplyForceAtPoint(const Vector3& force,
                                         const Vector3& world_point) {
    WakeUp();
    m_force += force;

    const Vector3 r = world_point - GetCenterOfMassPosition();
    m_torque += r.cross(force);
}

void DynamicRigidBody::ApplyTorque(const Vector3& torque) {
    WakeUp();
    m_torque += torque;
}

Vector3 DynamicRigidBody::GetForce() const {
    return m_force;
}

Vector3 DynamicRigidBody::GetTorque() const {
    return m_torque;
}

void DynamicRigidBody::ClearForces() {
    m_force.setZero();
    m_torque.setZero();
}

struct ShapeMassProperties {
    Vector3 m_center_of_mass{Vector3::Zero()};
    Matrix33 m_inertia{Matrix33::Identity()};
    real m_mass{0};
};

void DynamicRigidBody::ensureMassProperties() {
    m_mp = ComputeRigidBodyMassProperties(m_shapes);
}

void DynamicRigidBody::ResetSleepAnchors() {
    const Vector3 com = GetCenterOfMassPosition();
    const Quaternion& rotation = m_transform.m_rotation;

    for (int i = 0; i < 3; ++i) {
        m_sleep_anchor_points[i] =
            com + rotation * m_sleep_local_points[i];
    }

    m_sleep_timer = 0;
}

void DynamicRigidBody::ResetSleepTest() {
    AABB local_box;
    bool has_shapes = false;

    for (Shape* shape : m_shapes) {
        const Transform& local = shape->GetLocalTransform();
        AABB box = BuildBV(*shape->GetGeometry(), local.m_rotation);
        box.m_min += local.m_position;
        box.m_max += local.m_position;

        local_box = has_shapes ? local_box.Merge(box) : box;
        has_shapes = true;
    }

    Vector3 half_extent = Vector3::Zero();
    Vector3 local_center = Vector3::Zero();
    if (has_shapes) {
        local_center = (local_box.m_min + local_box.m_max) * real(0.5);
        half_extent = (local_box.m_max - local_box.m_min) * real(0.5);
    }

    const Vector3 relative_center = local_center - m_mp.m_center_of_mass;

    int axis0 = 0;
    for (int i = 1; i < 3; ++i) {
        if (half_extent[i] > half_extent[axis0]) {
            axis0 = i;
        }
    }

    int axis1 = axis0 == 0 ? 1 : 0;
    for (int i = 0; i < 3; ++i) {
        if (i != axis0 && half_extent[i] > half_extent[axis1]) {
            axis1 = i;
        }
    }

    m_sleep_local_points[0] = Vector3::Zero();
    m_sleep_local_points[1] =
        relative_center + Vector3::Unit(axis0) * half_extent[axis0];
    m_sleep_local_points[2] =
        relative_center + Vector3::Unit(axis1) * half_extent[axis1];

    ResetSleepAnchors();
}

bool DynamicRigidBody::UpdateSleepTest(real dt, real max_movement,
                                       real time_to_sleep) {
    const real max_movement_sq = max_movement * max_movement;
    const Vector3 com = GetCenterOfMassPosition();
    const Quaternion& rotation = m_transform.m_rotation;

    for (int i = 0; i < 3; ++i) {
        const Vector3 point = com + rotation * m_sleep_local_points[i];
        if ((point - m_sleep_anchor_points[i]).squaredNorm() >
            max_movement_sq) {
            ResetSleepAnchors();
            return false;
        }
    }

    m_sleep_timer += dt;
    return m_sleep_timer >= time_to_sleep;
}

RigidBodyMassProperties ComputeRigidBodyMassProperties(
    std::span<const Shape* const> shapes) {
    std::vector<ShapeMassProperties> shape_mp_list;

    for (auto shape : shapes) {
        auto density = shape->GetDensity();

        // Step1: compute geometry mass properties
        auto mp = ComputeMassProperties(*shape->GetGeometry(), density);

        // Step2: transform inertia & center of mass from geometry space to
        // shape space
        const Transform& shape_local_trans = shape->GetLocalTransform();
        const Matrix33 R = shape_local_trans.m_rotation.toRotationMatrix();
        const Vector3 t = shape_local_trans.m_position;

        ShapeMassProperties shape_mp;
        shape_mp.m_center_of_mass = t + R * mp.m_center_of_mass;

        Matrix33 principal_axes = R * mp.m_principle_axes;

        shape_mp.m_inertia = principal_axes * mp.m_inertia.asDiagonal() *
                             principal_axes.transpose();

        shape_mp.m_mass = mp.m_mass;

        // prepare for remaining steps
        shape_mp_list.push_back(shape_mp);
    }

    // Step3: average center of mass
    Vector3 rigid_center_of_mass = Vector3::Zero();
    real mass_sum = 0;

    for (auto& mp : shape_mp_list) {
        if (mp.m_mass <= 0) {
            LOGW("mass <= 0");
        } else {
            mass_sum += mp.m_mass;
            rigid_center_of_mass += mp.m_center_of_mass * mp.m_mass;
        }
    }

    if (IsRealApproxEq<real>(mass_sum, 0)) {
        // NOTE: can't do other steps, just return!
        return {};
    }

    rigid_center_of_mass /= mass_sum;

    // Step4: using `parallel axis theorem`
    // to move inertia from shape space to rigidbody space
    Matrix33 body_inertia = Matrix33::Zero();
    for (auto& mp : shape_mp_list) {
        if (mp.m_mass <= 0) {
            continue;
        }

        const Vector3 d = mp.m_center_of_mass - rigid_center_of_mass;

        const Matrix33 shift =
            Matrix33::Identity() * d.squaredNorm() - d * d.transpose();

        body_inertia += mp.m_inertia + mp.m_mass * shift;
    }

    // Step5: get eigen values & eigen vectors
    // NOTE: SelfAdjointEigenSolver use to decompose symmetric matrix,
    //       faster than EigenSolver
    Eigen::SelfAdjointEigenSolver<Matrix33> solver(body_inertia);

    if (solver.info() != Eigen::Success) {
        return {};
    }

    Vector3 principal_inertia = solver.eigenvalues();
    Matrix33 principal_axes = solver.eigenvectors();

    // float error may cause negative value, force to positive
    principal_inertia = principal_inertia.cwiseMax(0);

    // Make sure that the rotation matrix is a right handed matrix
    if (principal_axes.determinant() < 0) {
        principal_axes.col(2) = -principal_axes.col(2);
    }

    RigidBodyMassProperties result;
    result.m_inv_mass = 1.0 / mass_sum;
    result.m_inv_inertia = Vector3{
        principal_inertia[0] > kREAL_EPSILON ? 1 / principal_inertia[0] : 0,
        principal_inertia[1] > kREAL_EPSILON ? 1 / principal_inertia[1] : 0,
        principal_inertia[2] > kREAL_EPSILON ? 1 / principal_inertia[2] : 0,
    };
    result.m_inertia_rotation = Quaternion(principal_axes).normalized();
    result.m_center_of_mass = rigid_center_of_mass;

    // validate solution is correct
#ifdef TOY_PHYSICS_CHECK
    // I = A * diag(Ix, Iy, Iz) * A^T
    const Matrix33 reconstructed = principal_axes *
                                   principal_inertia.asDiagonal() *
                                   principal_axes.transpose();

    for (int i = 0; i < 3; ++i) {
        TOY_ASSERT(reconstructed.col(i).isApprox(body_inertia.col(i),
                                                 kDefaultRealTolerance));
    }
#endif

    return result;
}

StaticRigidBody::StaticRigidBody(Foundation& foundation)
    : RigidActor{RigidActor::Type::Static, foundation} {}

}  // namespace toy_physics
