#include "toy_physics/rigid_sim/joint.hpp"

#include "toy_physics/common/check.hpp"
#include "toy_physics/world.hpp"

#include <algorithm>
#include <cmath>

namespace toy_physics {

Transform toLocalFrame(const Transform& body, const Transform& world_frame) {
    Transform local;
    local.m_rotation = body.m_rotation.conjugate() * world_frame.m_rotation;
    local.m_position = body.m_rotation.conjugate() *
                       (world_frame.m_position - body.m_position);
    return local;
}

struct JointError {
    Vector3 m_linear{Vector3::Zero()};
    real m_twist{0};
    Vector3 m_swing{Vector3::Zero()};
};

JointError computeJointError(const Transform& frame1, const Transform& frame2) {
    JointError error;

    error.m_linear =
        frame1.m_rotation.conjugate() * (frame2.m_position - frame1.m_position);

    Quaternion rel = frame1.m_rotation.conjugate() * frame2.m_rotation;
    rel.normalize();

    if (rel.w() < 0) {
        rel.coeffs() = -rel.coeffs();
    }

    Quaternion twist(rel.w(), rel.x(), 0, 0);
    const real twist_norm = twist.norm();
    if (twist_norm > kREAL_EPSILON) {
        twist.coeffs() /= twist_norm;
    } else {
        twist = Quaternion::Identity();
    }

    error.m_twist = 2 * std::atan2(twist.x(), twist.w());

    const Quaternion swing = (rel * twist.conjugate()).normalized();
    const Vector3 swing_vec = swing.vec();
    const real swing_norm = swing_vec.norm();

    if (swing_norm > kREAL_EPSILON) {
        const real angle = 2 * std::atan2(swing_norm, std::abs(swing.w()));
        error.m_swing = swing_vec / swing_norm * angle;
    }

    return error;
}

[[nodiscard]] bool isAngularChannel(size_t axis) {
    return axis >= D6Joint::kLinearCount;
}

[[nodiscard]] size_t frameAxisIndex(size_t axis) {
    return isAngularChannel(axis) ? axis - D6Joint::kLinearCount : axis;
}

[[nodiscard]] real channelError(const JointError& error, size_t axis) {
    switch (axis) {
        case 0:
            return error.m_linear.x();
        case 1:
            return error.m_linear.y();
        case 2:
            return error.m_linear.z();
        case 3:
            return error.m_twist;
        case 4:
            return error.m_swing.y();
        case 5:
            return error.m_swing.z();
        default:
            return 0;
    }
}

D6Joint::D6Joint(RigidActor& body1, RigidActor& body2,
                 const Transform& local_frame1, const Transform& local_frame2)
    : m_body1{&body1},
      m_body2{&body2},
      m_local_frame1{local_frame1},
      m_local_frame2{local_frame2} {}

Transform D6Joint::LocalFrameFromWorld(const RigidActor& body,
                                       const Transform& world_frame) {
    return toLocalFrame(body.GetTransform(), world_frame);
}

D6Joint::~D6Joint() {
    if (m_world != nullptr) {
        m_world->RemoveJoint(*this);
        m_world = nullptr;
    }
}

void D6Joint::SetMotion(Axis axis, Motion motion) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    m_channels[static_cast<size_t>(axis)].m_motion = motion;
}

void D6Joint::SetAllMotion(Motion motion) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    for (Channel& channel : m_channels) {
        channel.m_motion = motion;
    }
}

void D6Joint::SetLimit(Axis axis, real lower, real upper) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    Channel& channel = m_channels[static_cast<size_t>(axis)];
    channel.m_lower = std::min(lower, upper);
    channel.m_upper = std::max(lower, upper);
    channel.m_motion = Motion::Limited;
}

void D6Joint::SetFriction(Axis axis, real max_force) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    Channel& channel = m_channels[static_cast<size_t>(axis)];
    channel.m_friction_max_force = std::max<real>(0, max_force);
    channel.m_friction_enabled = channel.m_friction_max_force > 0;
}

void D6Joint::SetFrictionEnabled(Axis axis, bool enabled) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    m_channels[static_cast<size_t>(axis)].m_friction_enabled = enabled;
}

bool D6Joint::IsFrictionEnabled(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_friction_enabled;
}

real D6Joint::GetFrictionMaxForce(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_friction_max_force;
}

void D6Joint::SetMotor(Axis axis, real target_velocity, real max_force) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    Channel& channel = m_channels[static_cast<size_t>(axis)];
    channel.m_motor_target_velocity = target_velocity;
    channel.m_motor_max_force = std::max<real>(0, max_force);
    channel.m_motor_enabled = channel.m_motor_max_force > 0;
}

void D6Joint::SetMotorEnabled(Axis axis, bool enabled) {
    m_body1->WakeUp();
    m_body2->WakeUp();
    m_channels[static_cast<size_t>(axis)].m_motor_enabled = enabled;
}

bool D6Joint::IsMotorEnabled(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_motor_enabled;
}

real D6Joint::GetMotorTargetVelocity(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_motor_target_velocity;
}

real D6Joint::GetMotorMaxForce(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_motor_max_force;
}

D6Joint::Motion D6Joint::GetMotion(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_motion;
}

real D6Joint::GetLowerLimit(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_lower;
}

real D6Joint::GetUpperLimit(Axis axis) const {
    return m_channels[static_cast<size_t>(axis)].m_upper;
}

RigidActor& D6Joint::GetBody1() {
    return *m_body1;
}

RigidActor& D6Joint::GetBody2() {
    return *m_body2;
}

const RigidActor& D6Joint::GetBody1() const {
    return *m_body1;
}

const RigidActor& D6Joint::GetBody2() const {
    return *m_body2;
}

Transform D6Joint::GetWorldFrame1() const {
    return m_body1->GetTransform().TransformBy(m_local_frame1);
}

Transform D6Joint::GetWorldFrame2() const {
    return m_body2->GetTransform().TransformBy(m_local_frame2);
}

std::array<real, D6Joint::kAxisCount> D6Joint::GetCurrentError() const {
    const JointError error =
        computeJointError(GetWorldFrame1(), GetWorldFrame2());

    return {error.m_linear.x(), error.m_linear.y(), error.m_linear.z(),
            error.m_twist,      error.m_swing.y(),  error.m_swing.z()};
}

void D6Joint::buildRows(real dt, real beta, real max_correction,
                        real impulse_ratio, bool position_pass,
                        std::vector<JointRow>& out_rows) const {
    DynamicRigidBody* dyn1 = m_body1->AsDynamic();
    DynamicRigidBody* dyn2 = m_body2->AsDynamic();

    if (dyn1 == nullptr && dyn2 == nullptr) {
        return;
    }

    const Transform frame1 = GetWorldFrame1();
    const Transform frame2 = GetWorldFrame2();
    const JointError error = computeJointError(frame1, frame2);

    const real max_bias = dt > 0 ? max_correction / dt : 0;

    // 1 / J M^{-1} J^{T}
    auto fillEffectiveMass = [&](JointRow& row) -> bool {
        real k = 0;

        if (dyn1 != nullptr) {
            if (row.m_angular) {
                k += row.m_axis.dot(dyn1->MultiplyInvInertiaWorld(row.m_axis));
            } else {
                const Vector3 rn = row.m_r1.cross(row.m_axis);
                k += dyn1->GetMassProperties().m_inv_mass +
                     rn.dot(dyn1->MultiplyInvInertiaWorld(rn));
            }
        }

        if (dyn2 != nullptr) {
            if (row.m_angular) {
                k += row.m_axis.dot(dyn2->MultiplyInvInertiaWorld(row.m_axis));
            } else {
                const Vector3 rn = row.m_r2.cross(row.m_axis);
                k += dyn2->GetMassProperties().m_inv_mass +
                     rn.dot(dyn2->MultiplyInvInertiaWorld(rn));
            }
        }

        if (k <= kREAL_EPSILON) {
            return false;
        }

        row.m_effective_mass = 1 / k;
        return true;
    };

    for (size_t i = 0; i < kAxisCount; ++i) {
        const Channel& channel = m_channels[i];

        const bool angular = isAngularChannel(i);
        const bool has_motion_row = channel.m_motion != Motion::Free;
        const bool has_friction_row =
            !position_pass && channel.m_friction_enabled &&
            channel.m_motion != Motion::Locked &&
            channel.m_friction_max_force > 0 && dt > 0;
        const bool has_motor_row = !position_pass && channel.m_motor_enabled &&
                                   channel.m_motion != Motion::Locked &&
                                   channel.m_motor_max_force > 0 && dt > 0;

        if (!has_motion_row && !has_friction_row && !has_motor_row) {
            continue;
        }

        const real value = channelError(error, i);

        Vector3 axis = Vector3::Unit(static_cast<int>(frameAxisIndex(i)));
        axis = frame1.m_rotation * axis;

        Vector3 r1 = Vector3::Zero();
        Vector3 r2 = Vector3::Zero();
        if (!angular) {
            if (dyn1 != nullptr) {
                r1 = frame1.m_position - dyn1->GetCenterOfMassPosition();
            }
            if (dyn2 != nullptr) {
                r2 = frame2.m_position - dyn2->GetCenterOfMassPosition();
            }
        }

        real velocity = 0;
        if (angular) {
            const Vector3 w1 =
                dyn1 ? dyn1->GetAngularVelocity() : Vector3::Zero();
            const Vector3 w2 =
                dyn2 ? dyn2->GetAngularVelocity() : Vector3::Zero();
            velocity = (w2 - w1).dot(axis);
        } else {
            Vector3 v1 = Vector3::Zero();
            Vector3 v2 = Vector3::Zero();
            if (dyn1 != nullptr) {
                v1 = dyn1->GetVelocity() + dyn1->GetAngularVelocity().cross(r1);
            }
            if (dyn2 != nullptr) {
                v2 = dyn2->GetVelocity() + dyn2->GetAngularVelocity().cross(r2);
            }
            velocity = (v2 - v1).dot(axis);
        }

        if (has_motion_row) {
            real direction = 1;
            real bias = 0;
            bool emit = true;

            if (channel.m_motion == Motion::Limited) {
                if (value < channel.m_lower) {
                    direction = 1;
                    bias = position_pass ? beta * (value - channel.m_lower) / dt
                                         : 0;
                } else if (value > channel.m_upper) {
                    direction = -1;
                    bias = position_pass ? beta * (channel.m_upper - value) / dt
                                         : 0;
                } else if (!position_pass &&
                           value + velocity * dt < channel.m_lower) {
                    direction = 1;
                    bias = (value - channel.m_lower) / dt;
                } else if (!position_pass &&
                           value + velocity * dt > channel.m_upper) {
                    direction = -1;
                    bias = (channel.m_upper - value) / dt;
                } else {
                    emit = false;
                }
            } else {
                // Locked: C = 0
                bias = position_pass ? beta * value / dt : 0;
            }

            if (position_pass || channel.m_motion == Motion::Locked) {
                bias = std::clamp(bias, -max_bias, max_bias);
            }

            if (emit) {
                JointRow row;
                row.m_joint = const_cast<D6Joint*>(this);
                row.m_channel = static_cast<uint8_t>(i);
                row.m_dyn1 = dyn1;
                row.m_dyn2 = dyn2;
                row.m_angular = angular;
                row.m_direction = direction;
                row.m_bias = bias;
                row.m_axis = axis * direction;
                row.m_r1 = r1;
                row.m_r2 = r2;
                row.m_lower_bound =
                    channel.m_motion == Motion::Limited ? 0 : -kREAL_MAX;

                if (fillEffectiveMass(row)) {
                    if (!position_pass &&
                        channel.m_cached_direction == direction) {
                        row.m_impulse =
                            channel.m_cached_impulse * impulse_ratio;
                    }

                    out_rows.push_back(row);
                }
            }
        }

        if (has_motor_row) {
            const real max_impulse = channel.m_motor_max_force * dt;

            JointRow row;
            row.m_joint = const_cast<D6Joint*>(this);
            row.m_channel = static_cast<uint8_t>(i);
            row.m_dyn1 = dyn1;
            row.m_dyn2 = dyn2;
            row.m_angular = angular;
            row.m_kind = JointRowKind::Motor;
            row.m_axis = axis;
            row.m_r1 = r1;
            row.m_r2 = r2;
            row.m_bias = -channel.m_motor_target_velocity;
            row.m_lower_bound = -max_impulse;
            row.m_upper_bound = max_impulse;

            if (fillEffectiveMass(row)) {
                row.m_impulse =
                    std::clamp(channel.m_cached_motor_impulse * impulse_ratio,
                               row.m_lower_bound, row.m_upper_bound);
                out_rows.push_back(row);
            }
        }

        if (has_friction_row) {
            const real max_impulse = channel.m_friction_max_force * dt;

            JointRow row;
            row.m_joint = const_cast<D6Joint*>(this);
            row.m_channel = static_cast<uint8_t>(i);
            row.m_dyn1 = dyn1;
            row.m_dyn2 = dyn2;
            row.m_angular = angular;
            row.m_kind = JointRowKind::Friction;
            row.m_axis = axis;
            row.m_r1 = r1;
            row.m_r2 = r2;
            row.m_bias = 0;
            row.m_lower_bound = -max_impulse;
            row.m_upper_bound = max_impulse;

            if (fillEffectiveMass(row)) {
                row.m_impulse = std::clamp(
                    channel.m_cached_friction_impulse * impulse_ratio,
                    row.m_lower_bound, row.m_upper_bound);
                out_rows.push_back(row);
            }
        }
    }
}

void D6Joint::storeImpulses(const std::vector<JointRow>& rows) {
    for (Channel& channel : m_channels) {
        channel.m_cached_impulse = 0;
        channel.m_cached_direction = 1;
        channel.m_cached_friction_impulse = 0;
        channel.m_cached_motor_impulse = 0;
    }

    for (const JointRow& row : rows) {
        if (row.m_joint != this) {
            continue;
        }

        Channel& channel = m_channels[row.m_channel];

        switch (row.m_kind) {
            case JointRowKind::Friction:
                channel.m_cached_friction_impulse = row.m_impulse;
                break;
            case JointRowKind::Motor:
                channel.m_cached_motor_impulse = row.m_impulse;
                break;
            case JointRowKind::Constraint:
                channel.m_cached_impulse = row.m_impulse;
                channel.m_cached_direction = row.m_direction;
                break;
        }
    }
}

}  // namespace toy_physics
