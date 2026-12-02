#pragma once
#include "toy_physics/common/unordered_pair.hpp"
#include "toy_physics/geometry/geometry.hpp"
#include "toy_physics/rigid_sim/joint.hpp"
#include "toy_physics/rigid_sim/rigidbody.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <unordered_map>
#include <vector>

namespace toy_physics {

class RigidActor;
class DynamicRigidBody;
class Manifold;
class Shape;
class BroadPhase;

struct SolverContact {
    RigidActor* m_body1{};
    RigidActor* m_body2{};

    // body1/body2 alias
    DynamicRigidBody* m_dyn1{};
    DynamicRigidBody* m_dyn2{};

    // shape pair (for warm starting cache)
    const Shape* m_shape1{};
    const Shape* m_shape2{};

    // contact relate to center of mass
    Vector3 m_r1{Vector3::Zero()};
    Vector3 m_r2{Vector3::Zero()};

    // contact in body local space (for warm starting / contact matching)
    Vector3 m_local1{Vector3::Zero()};
    Vector3 m_local2{Vector3::Zero()};

    Vector3 m_normal{Vector3::Zero()};
    Vector3 m_tangent1{Vector3::Zero()};
    Vector3 m_tangent2{Vector3::Zero()};

    real m_depth{0};  // penetration depth
    real m_friction{0};

    // 1 / JM^{-1}J^T diag elems
    real m_normal_mass{0};
    std::array<real, 2> m_tangent_masses{0};

    // LCP unknown variable: p_n, p_f
    real m_normal_impulse{0};
    std::array<real, 2> m_tangent_impulses{0};

    // for pseudo impulse method
    real m_position_lambda{0};
    real m_separation{0};
};

struct SolverManifold {
    RigidActor* m_body1{};
    RigidActor* m_body2{};
    DynamicRigidBody* m_dyn1{};
    DynamicRigidBody* m_dyn2{};

    const Shape* m_shape1{};
    const Shape* m_shape2{};

    Vector3 m_normal{Vector3::Zero()};
    Vector3 m_tangent1{Vector3::Zero()};
    Vector3 m_tangent2{Vector3::Zero()};

    // friction is applied at the average contact point
    Vector3 m_friction_r1{Vector3::Zero()};
    Vector3 m_friction_r2{Vector3::Zero()};

    real m_friction{0};
    std::array<real, 2> m_linear_masses{0};
    real m_angular_mass{0};

    std::array<real, 2> m_linear_lambdas{0};
    real m_angular_lambda{0};

    std::array<real, 4> m_contact_distances{0};
    uint32_t m_contact_begin{0};
    uint32_t m_contact_end{0};

    bool m_has_angular{false};
};

class RigidSolver {
public:
    struct Settings {
        bool m_use_gyro = false;
        bool m_use_warm_start = true;

        enum FrictionPolicy {
            Max,
            Average,
            Sqrt,
        } m_friction_policy = Average;

        uint32_t m_iter_num = 10;

        real m_penetration_slop{0.02f};

        // pseudo impulse
        bool m_use_split_impulse{true};
        real m_position_baumgarte{0.2f};
        uint32_t m_position_iter_num = 4;
        real m_max_position_correction = 0.05f;

        // Solve friction once per manifold at the average contact point
        bool m_use_manifold_friction{true};

        real m_joint_position_baumgarte{0.5f};
    };

    explicit RigidSolver(const Settings&);
    void Solve(std::span<RigidActor*>, real dt,
               const BroadPhase& sim_broad_phase,
               std::span<D6Joint*> joints = {});

    [[nodiscard]] const Settings& GetSettings() const;
    void ChangeSettings(const Settings&);

    // for debug
    [[nodiscard]] std::span<const SolverContact> GetContacts() const {
        return m_contacts;
    }

private:
    using ShapePair = UnorderedPair<const Shape*, const Shape*>;

    struct CachedPoint {
        Vector3 m_local1{Vector3::Zero()};
        Vector3 m_local2{Vector3::Zero()};
        Vector3 m_normal{Vector3::Zero()};

        real m_normal_impulse{0};
        std::array<real, 2> m_tangent_impulses{0};
    };

    struct CachedManifold {
        const Shape* m_shape1{};
        std::vector<CachedPoint> m_points;

        std::array<real, 2> m_friction_lambdas{0};
        real m_angular_friction_lambda{0};
    };

    [[nodiscard]] int findMatch(
        const CachedManifold& cached, const SolverContact& contact,
        bool flipped,
        std::array<bool, 4>& used) const;

    void warmStartContacts(real impulse_ratio);
    void warmStartManifoldFriction(real impulse_ratio);
    void storeImpulses();

    Settings m_settings;
    std::vector<SolverContact> m_contacts;
    std::vector<SolverManifold> m_manifolds;
    std::vector<JointRow> m_joint_rows;
    std::vector<JointRow> m_joint_position_rows;

    std::unordered_map<ShapePair, CachedManifold> m_cache;

    real m_prev_dt{0};

    void integrateVelocities(std::span<RigidActor*>, real dt,
                             bool use_gyro) const;
    void detectContacts(std::span<RigidActor*>,
                        const BroadPhase& sim_broad_phase);
    void convertManifoldToSolverManifold(const Manifold& manifold);
    [[nodiscard]] real computeEffectiveMass(const SolverContact&,
                                            Vector3 tangent) const;
    [[nodiscard]] real computeEffectiveMass(DynamicRigidBody* dyn1,
                                            DynamicRigidBody* dyn2,
                                            const Vector3& r1, const Vector3& r2,
                                            const Vector3& dir) const;
    [[nodiscard]] real computeAngularEffectiveMass(DynamicRigidBody* dyn1,
                                                   DynamicRigidBody* dyn2,
                                                   const Vector3& normal) const;
    void solveVelocityConstraints();

    void prepareJointRows(std::span<D6Joint*>, real dt, real impulse_ratio,
                          bool position_pass, std::vector<JointRow>&);
    void warmStartJoints();
    void storeJointImpulses(std::span<D6Joint*>);
    [[nodiscard]] real jointRowVelocity(const JointRow&,
                                        bool position_pass) const;
    void applyJointImpulse(const JointRow&, real impulse, bool position_pass);
    void solveJointRow(JointRow&, bool position_pass);

    void solvePositionConstraints(std::span<RigidActor*>, real dt,
                                  std::span<D6Joint*>);
    [[nodiscard]] Vector3 pseudoRelativeVelocity(const SolverContact&) const;

    void integrateTransforms(std::span<RigidActor*>, real dt);

    [[nodiscard]] Vector3 velocityAt(DynamicRigidBody* body,
                                     const Vector3& r) const;
    [[nodiscard]] Vector3 relativeVelocity(const SolverContact& c) const;

    void solveNormal(SolverContact&);
    void solveFriction(SolverContact&);
    void solveManifoldFriction(SolverManifold&);
    [[nodiscard]] Vector3 manifoldRelativeVelocity(
        const SolverManifold&) const;
    void applyManifoldImpulse(SolverManifold&, const Vector3& linear_impulse,
                              real angular_impulse);
    void applyContactImpulse(SolverContact&, const Vector3& impulse);
    void applyPseudoImpulse(SolverContact&, const Vector3& impulse);
};

}  // namespace toy_physics