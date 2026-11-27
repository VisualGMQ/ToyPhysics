#pragma once

#include "toy_physics/common/transform.hpp"
#include "toy_physics/rigid_sim/rigidbody.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace toy_physics {

class D6Joint;
class RigidSolver;
class World;

enum class JointRowKind {
    Constraint,  // Locked / Limited
    Friction,
    Motor,
};

struct JointRow {
    DynamicRigidBody* m_dyn1{};
    DynamicRigidBody* m_dyn2{};

    Vector3 m_r1{Vector3::Zero()};
    Vector3 m_r2{Vector3::Zero()};

    // constraint axis(world space, unit vector, has multiplied direction)
    Vector3 m_axis{Vector3::Zero()};
    bool m_angular{false};

    // 1 / (J M^{-1} J^T)
    real m_effective_mass{0};

    // when
    // for solve J u + bias = 0 in different situations:
    // * constraint: baumgarte stability, beta·C / dt
    // * prediction: (C - limit) / dt
    // * velocity motor: -v*
    real m_bias{0};

    // * Locked   : [-infty, +infty]
    // * Limited  : [0, +infty)
    // * Friction : [-F·dt, +F·dt]
    // * Motor    : [-F·dt, +F·dt]
    real m_lower_bound{-kREAL_MAX};
    real m_upper_bound{kREAL_MAX};

    JointRowKind m_kind{JointRowKind::Constraint};

    // accumulate impulse
    real m_impulse{0};

    // for warm start
    D6Joint* m_joint{};
    uint8_t m_channel{0};
    real m_direction{1};
};

class D6Joint {
public:
    enum class Axis {
        LinearX = 0,
        LinearY,
        LinearZ,

        Twist,
        Swing1,
        Swing2,
    };

    enum class Motion {
        Locked,
        Limited,
        Free,
    };

    static constexpr size_t kAxisCount = 6;
    static constexpr size_t kLinearCount = 3;

    D6Joint(RigidActor& body1, RigidActor& body2, const Transform& local_frame1,
            const Transform& local_frame2);
    ~D6Joint();

    [[nodiscard]] static Transform LocalFrameFromWorld(
        const RigidActor& body, const Transform& world_frame);

    D6Joint(const D6Joint&) = delete;
    D6Joint& operator=(const D6Joint&) = delete;

    void SetMotion(Axis axis, Motion motion);
    void SetAllMotion(Motion motion);

    void SetLimit(Axis axis, real lower, real upper);

    void SetFriction(Axis axis, real max_force);
    void SetFrictionEnabled(Axis axis, bool enabled);

    [[nodiscard]] bool IsFrictionEnabled(Axis axis) const;
    [[nodiscard]] real GetFrictionMaxForce(Axis axis) const;

    // velocity motor
    void SetMotor(Axis axis, real target_velocity, real max_force);
    void SetMotorEnabled(Axis axis, bool enabled);

    [[nodiscard]] bool IsMotorEnabled(Axis axis) const;
    [[nodiscard]] real GetMotorTargetVelocity(Axis axis) const;
    [[nodiscard]] real GetMotorMaxForce(Axis axis) const;

    [[nodiscard]] Motion GetMotion(Axis axis) const;
    [[nodiscard]] real GetLowerLimit(Axis axis) const;
    [[nodiscard]] real GetUpperLimit(Axis axis) const;

    [[nodiscard]] RigidActor& GetBody1();
    [[nodiscard]] RigidActor& GetBody2();
    [[nodiscard]] const RigidActor& GetBody1() const;
    [[nodiscard]] const RigidActor& GetBody2() const;

    [[nodiscard]] Transform GetWorldFrame1() const;
    [[nodiscard]] Transform GetWorldFrame2() const;

    [[nodiscard]] std::array<real, kAxisCount> GetCurrentError() const;

private:
    friend class RigidSolver;
    friend class World;

    struct Channel {
        Motion m_motion{Motion::Locked};
        real m_lower{0};
        real m_upper{0};

        bool m_friction_enabled{false};
        real m_friction_max_force{0};

        bool m_motor_enabled{false};
        real m_motor_target_velocity{0};
        real m_motor_max_force{0};

        // for warm start
        real m_cached_impulse{0};
        real m_cached_direction{1};
        real m_cached_friction_impulse{0};
        real m_cached_motor_impulse{0};
    };

    void buildRows(real dt, real beta, real max_correction, real impulse_ratio,
                   bool position_pass, std::vector<JointRow>& out_rows) const;
    void storeImpulses(const std::vector<JointRow>& rows);

    RigidActor* m_body1{};
    RigidActor* m_body2{};

    Transform m_local_frame1;
    Transform m_local_frame2;

    std::array<Channel, kAxisCount> m_channels{};

    World* m_world{};
};

}  // namespace toy_physics
