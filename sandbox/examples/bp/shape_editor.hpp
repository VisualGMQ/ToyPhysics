#pragma once
#include "examples/bv/util.hpp"
#include "toy_physics/geometry/geometry.hpp"
#include "toy_physics/lowlevel/algorithm.hpp"
#include "toy_physics/rigid_sim/shape.hpp"

#include <algorithm>
#include <memory>

namespace bp_util {

/// Geometry parameters + placement of one editable convex shape.
struct EditItem {
    toy_physics::Geometry::Type m_type{};
    ::Vector3 m_center{};
    ::Vector3 m_rotation{};
    ::Vector3 m_half_extent{1, 1, 1};
    float m_radius{1};
    float m_height{2};
};

/// Distance along the ray to the shape, or -1 when it is missed.
inline float RaycastShape(const ::Ray& ray, const EditItem& item) {
    using toy_physics::Vector3;
    constexpr float kRayLen = 1000.f;

    switch (item.m_type) {
        case toy_physics::Geometry::Type::Sphere: {
            ::RayCollision hit =
                GetRayCollisionSphere(ray, item.m_center, item.m_radius);
            return hit.hit ? hit.distance : -1.f;
        }
        case toy_physics::Geometry::Type::Box: {
            toy_physics::Quaternion q = EulerToQuat(item.m_rotation);
            Vector3 lo =
                q.conjugate() * (ToVec3(ray.position) - ToVec3(item.m_center));
            Vector3 ld = q.conjugate() * ToVec3(ray.direction);
            ::Ray local_ray{FromVec3(lo), FromVec3(ld)};
            ::BoundingBox box{
                {-item.m_half_extent.x, -item.m_half_extent.y,
                 -item.m_half_extent.z},
                {item.m_half_extent.x, item.m_half_extent.y,
                 item.m_half_extent.z}
            };
            ::RayCollision hit = GetRayCollisionBox(local_ray, box);
            return hit.hit ? hit.distance : -1.f;
        }
        case toy_physics::Geometry::Type::Capsule:
        case toy_physics::Geometry::Type::Cylinder: {
            toy_physics::Quaternion q = EulerToQuat(item.m_rotation);
            Vector3 axis = q * Vector3::UnitY();
            Vector3 center = ToVec3(item.m_center);
            Vector3 half = axis * (item.m_height * 0.5f);

            Vector3 r1 = ToVec3(ray.position);
            Vector3 r2 = r1 + ToVec3(ray.direction) * kRayLen;
            auto [p_on_ray, p_on_axis] = toy_physics::GetSegSegNearestPoints(
                r1, r2, center + half, center - half);

            toy_physics::real dist = (p_on_ray - p_on_axis).norm();
            if (dist > item.m_radius) {
                return -1.f;
            }
            if (item.m_type == toy_physics::Geometry::Type::Cylinder) {
                toy_physics::real s = (p_on_axis - center).dot(axis);
                if (std::abs(s) > item.m_height * 0.5f) {
                    return -1.f;
                }
            }
            return (p_on_ray - r1).norm();
        }
        default:
            return -1.f;
    }
}

inline std::unique_ptr<toy_physics::Shape> CreateShapeFromItem(
    const EditItem& item) {
    switch (item.m_type) {
        case toy_physics::Geometry::Type::Sphere:
            return std::make_unique<toy_physics::Shape>(
                toy_physics::SphereGeometry{item.m_radius});
        case toy_physics::Geometry::Type::Box:
            return std::make_unique<toy_physics::Shape>(
                toy_physics::BoxGeometry{
                    toy_physics::Vector3{item.m_half_extent.x,
                                         item.m_half_extent.y,
                                         item.m_half_extent.z}
            });
        case toy_physics::Geometry::Type::Capsule:
            return std::make_unique<toy_physics::Shape>(
                toy_physics::CapsuleGeometry{item.m_radius,
                                             item.m_height * 0.5f});
        case toy_physics::Geometry::Type::Cylinder:
            return std::make_unique<toy_physics::Shape>(
                toy_physics::CylinderGeometry{item.m_radius,
                                              item.m_height * 0.5f});
        default:
            return nullptr;
    }
}

inline void ApplyTransform(const EditItem& item, toy_physics::Shape& shape) {
    shape.SetLocalTransform(
        toy_physics::Vector3{item.m_center.x, item.m_center.y, item.m_center.z},
        EulerToQuat(item.m_rotation));
}

}  // namespace bp_util
