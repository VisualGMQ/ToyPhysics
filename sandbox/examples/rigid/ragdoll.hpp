#pragma once

#include "sim_context.hpp"

namespace rigid_examples {

class RigidRagdollExample : public SimContext {
public:
    RigidRagdollExample(Context& ctx, const std::string& name)
        : SimContext{ctx, name} {
        BuildScene();
    }

protected:
    void BuildScene() override {
        m_solver_substeps = 4;
        // The ragdoll has twelve joints and the markers end up inside the
        // capsules; they only get in the way here.
        m_show_joint_markers = false;

        toy_physics::World::Settings settings;
        settings.m_gravity = toy_physics::Vector3{0.f, -9.8f, 0.f};
        CreateWorld(settings);

        AddGround(10.f);

        constexpr float kPi = 3.14159265358979323846f;

        const ::Color skin{232, 190, 160, 255};
        const ::Color shirt{62, 112, 190, 255};
        const ::Color pants{48, 54, 78, 255};
        const ::Color shoes{32, 32, 38, 255};

        // Capsule dimensions. A capsule's vertical half length is
        // half_height + radius, and its core segment runs half_height either
        // side of the body centre.
        constexpr float kFootR = 0.05f;
        constexpr float kFootH = 0.06f;

        constexpr float kLowerLegR = 0.06f;
        constexpr float kLowerLegH = 0.15f;

        constexpr float kUpperLegR = 0.07f;
        constexpr float kUpperLegH = 0.17f;

        constexpr float kPelvisR = 0.10f;
        constexpr float kPelvisH = 0.09f;

        constexpr float kTorsoR = 0.12f;
        constexpr float kTorsoH = 0.18f;

        constexpr float kHeadR = 0.09f;
        constexpr float kHeadH = 0.07f;

        constexpr float kUpperArmR = 0.05f;
        constexpr float kUpperArmH = 0.12f;

        constexpr float kLowerArmR = 0.045f;
        constexpr float kLowerArmH = 0.10f;

        // Surface clearance kept between neighbouring capsules at rest.
        constexpr float kGap = 0.01f;

        // Layout rule, applied to every joint:
        //
        //   * the pivot sits at the core-segment endpoint of the *parent*
        //     capsule, i.e. at the centre of its end cap;
        //   * the child capsule is placed so that its own core-segment
        //     endpoint is (R_parent + R_child + kGap) away from the pivot.
        //
        // Rotating the child about the pivot then sweeps its end cap around
        // the parent's end cap at a constant centre distance, so the two
        // surfaces stay tangent instead of being dragged into each other.
        // That is what lets collision between jointed parts stay enabled.
        //
        // A capsule's end cap centre is half_height away from its body
        // centre, so the vertical layout below is measured in cap centres.

        // Foot: lies on the ground, axis along Z.
        const float footCenterY = kFootR;

        // Ankle: pivot at the lower leg's bottom cap centre.
        const float ankleY = footCenterY + kFootR + kLowerLegR + kGap;
        const float lowerLegCenterY = ankleY + kLowerLegH;

        // Knee: pivot at the upper leg's bottom cap centre.
        const float kneeY =
            lowerLegCenterY + kLowerLegH + kUpperLegR + kLowerLegR + kGap;
        const float upperLegCenterY = kneeY + kUpperLegH;

        // Hip: pivot on the pelvis axis, at its end cap centre.
        const float hipY =
            upperLegCenterY + kUpperLegH + kUpperLegR + kPelvisR + kGap;
        const float pelvisCenterY = hipY;

        // Spine: pivot at the pelvis centre.
        const float torsoBottomY = pelvisCenterY + kPelvisR + kTorsoR + kGap;
        const float torsoCenterY = torsoBottomY + kTorsoH;

        // Neck: pivot at the torso's top cap centre.
        const float neckY = torsoCenterY + kTorsoH;
        const float headBottomY = neckY + kTorsoR + kHeadR + kGap;
        const float headCenterY = headBottomY + kHeadH;

        // Arms. The shoulder pivot sits inside the chest so that the arm's
        // end cap orbits the torso's axis instead of cutting into it.
        const float legX = 0.09f;
        const float shoulderPivotX = 0.09f;
        const float armX = shoulderPivotX + kTorsoR + kUpperArmR + kGap;

        const float shoulderY = torsoCenterY + 0.12f;
        const float upperArmCenterY = shoulderY - kUpperArmH;
        const float elbowY = upperArmCenterY - kUpperArmH;
        const float lowerArmCenterY =
            elbowY - (kUpperArmR + kLowerArmR + kGap) - kLowerArmH;

        const toy_physics::Quaternion identity =
            toy_physics::Quaternion::Identity();
        const toy_physics::Quaternion footRotation(
            Eigen::AngleAxis<toy_physics::real>(kPi * 0.5f,
                                                toy_physics::Vector3::UnitX()));
        const toy_physics::Quaternion pelvisRotation(
            Eigen::AngleAxis<toy_physics::real>(kPi * 0.5f,
                                                toy_physics::Vector3::UnitZ()));

        auto* pelvis = AddDynamicCapsule(
            kPelvisR, kPelvisH, toy_physics::Vector3{0.f, pelvisCenterY, 0.f},
            pelvisRotation, pants, 0.7f, 1.f);

        auto* torso = AddDynamicCapsule(
            kTorsoR, kTorsoH, toy_physics::Vector3{0.f, torsoCenterY, 0.f},
            identity, shirt, 0.6f, 1.f);

        auto* head = AddDynamicCapsule(
            kHeadR, kHeadH, toy_physics::Vector3{0.f, headCenterY, 0.f},
            identity, skin, 0.6f, 1.f);

        auto* leftUpperLeg =
            AddDynamicCapsule(kUpperLegR, kUpperLegH,
                              toy_physics::Vector3{-legX, upperLegCenterY, 0.f},
                              identity, pants, 0.7f, 1.f);
        auto* rightUpperLeg =
            AddDynamicCapsule(kUpperLegR, kUpperLegH,
                              toy_physics::Vector3{legX, upperLegCenterY, 0.f},
                              identity, pants, 0.7f, 1.f);

        auto* leftLowerLeg =
            AddDynamicCapsule(kLowerLegR, kLowerLegH,
                              toy_physics::Vector3{-legX, lowerLegCenterY, 0.f},
                              identity, pants, 0.7f, 1.f);
        auto* rightLowerLeg =
            AddDynamicCapsule(kLowerLegR, kLowerLegH,
                              toy_physics::Vector3{legX, lowerLegCenterY, 0.f},
                              identity, pants, 0.7f, 1.f);

        auto* leftFoot = AddDynamicCapsule(
            kFootR, kFootH, toy_physics::Vector3{-legX, footCenterY, 0.06f},
            footRotation, shoes, 0.9f, 1.f);
        auto* rightFoot = AddDynamicCapsule(
            kFootR, kFootH, toy_physics::Vector3{legX, footCenterY, 0.06f},
            footRotation, shoes, 0.9f, 1.f);

        auto* leftUpperArm =
            AddDynamicCapsule(kUpperArmR, kUpperArmH,
                              toy_physics::Vector3{-armX, upperArmCenterY, 0.f},
                              identity, shirt, 0.6f, 1.f);
        auto* rightUpperArm =
            AddDynamicCapsule(kUpperArmR, kUpperArmH,
                              toy_physics::Vector3{armX, upperArmCenterY, 0.f},
                              identity, shirt, 0.6f, 1.f);

        auto* leftLowerArm =
            AddDynamicCapsule(kLowerArmR, kLowerArmH,
                              toy_physics::Vector3{-armX, lowerArmCenterY, 0.f},
                              identity, skin, 0.6f, 1.f);
        auto* rightLowerArm =
            AddDynamicCapsule(kLowerArmR, kLowerArmH,
                              toy_physics::Vector3{armX, lowerArmCenterY, 0.f},
                              identity, skin, 0.6f, 1.f);

        // No joint disables collision between the parts it connects: the
        // layout above keeps neighbouring capsules tangent instead.
        auto ball_joint = [this](toy_physics::RigidActor& parent,
                                 toy_physics::RigidActor& child,
                                 const toy_physics::Vector3& anchor,
                                 toy_physics::real twist_limit,
                                 toy_physics::real swing1_limit,
                                 toy_physics::real swing2_limit) {
            toy_physics::D6Joint* joint = AddJoint(parent, child, anchor);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetLimit(toy_physics::D6Joint::Axis::Twist, -twist_limit,
                            twist_limit);
            joint->SetLimit(toy_physics::D6Joint::Axis::Swing1, -swing1_limit,
                            swing1_limit);
            joint->SetLimit(toy_physics::D6Joint::Axis::Swing2, -swing2_limit,
                            swing2_limit);
            return joint;
        };

        auto hinge_joint = [this](toy_physics::RigidActor& parent,
                                  toy_physics::RigidActor& child,
                                  const toy_physics::Vector3& anchor,
                                  toy_physics::real lower,
                                  toy_physics::real upper) {
            toy_physics::D6Joint* joint = AddJoint(parent, child, anchor);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            joint->SetLimit(toy_physics::D6Joint::Axis::Twist, lower, upper);
            return joint;
        };

        auto fixed_joint = [this](toy_physics::RigidActor& parent,
                                  toy_physics::RigidActor& child,
                                  const toy_physics::Vector3& anchor) {
            toy_physics::D6Joint* joint = AddJoint(parent, child, anchor);
            joint->SetAllMotion(toy_physics::D6Joint::Motion::Locked);
            return joint;
        };

        // Spine and neck.
        ball_joint(*pelvis, *torso,
                   toy_physics::Vector3{0.f, pelvisCenterY, 0.f}, 0.6f, 0.5f,
                   0.4f);
        fixed_joint(*torso, *head, toy_physics::Vector3{0.f, neckY, 0.f});

        // Shoulders.
        ball_joint(*torso, *leftUpperArm,
                   toy_physics::Vector3{-shoulderPivotX, shoulderY, 0.f}, 1.2f,
                   0.5f, 0.6f);
        ball_joint(*torso, *rightUpperArm,
                   toy_physics::Vector3{shoulderPivotX, shoulderY, 0.f}, 1.2f,
                   0.5f, 0.6f);

        // Elbows bend forward only.
        hinge_joint(*leftUpperArm, *leftLowerArm,
                    toy_physics::Vector3{-armX, elbowY, 0.f}, -1.6f, 0.05f);
        hinge_joint(*rightUpperArm, *rightLowerArm,
                    toy_physics::Vector3{armX, elbowY, 0.f}, -1.6f, 0.05f);

        // Hips.
        ball_joint(*pelvis, *leftUpperLeg,
                   toy_physics::Vector3{-legX, hipY, 0.f}, 1.2f, 0.5f, 0.4f);
        ball_joint(*pelvis, *rightUpperLeg,
                   toy_physics::Vector3{legX, hipY, 0.f}, 1.2f, 0.5f, 0.4f);

        // Knees bend backwards only.
        hinge_joint(*leftUpperLeg, *leftLowerLeg,
                    toy_physics::Vector3{-legX, kneeY, 0.f}, -0.05f, 1.6f);
        hinge_joint(*rightUpperLeg, *rightLowerLeg,
                    toy_physics::Vector3{legX, kneeY, 0.f}, -0.05f, 1.6f);

        // Ankles.
        fixed_joint(*leftLowerLeg, *leftFoot,
                    toy_physics::Vector3{-legX, ankleY, 0.f});
        fixed_joint(*rightLowerLeg, *rightFoot,
                    toy_physics::Vector3{legX, ankleY, 0.f});

        // A small sideways nudge makes the ragdoll start to topple instead of
        // balancing perfectly for a long time.
        torso->ApplyImpulse(toy_physics::Vector3{0.003f, 0.f, 0.f},
                            toy_physics::Vector3{0.f, 0.25f, 0.f});
    }

    void OnSceneUI(float x, float& y) override {
        DrawText("Ragdoll: jointed parts collide", static_cast<int>(x) + 10,
                 static_cast<int>(y), 20, WHITE);
        y += 22.f;
    }
};

}  // namespace rigid_examples
