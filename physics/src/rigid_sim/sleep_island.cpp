#include "toy_physics/rigid_sim/sleep_island.hpp"

#include "toy_physics/bp/bp.hpp"
#include "toy_physics/rigid_sim/joint.hpp"
#include "toy_physics/rigid_sim/manifold.hpp"
#include "toy_physics/rigid_sim/rigidbody.hpp"
#include "toy_physics/rigid_sim/shape.hpp"
#include "toy_physics/rigid_sim/solver.hpp"

#include <algorithm>

namespace toy_physics {

SleepIslandManager::SleepIslandManager(const SleepSettings& settings) {
    ChangeSettings(settings);
}

void SleepIslandManager::ChangeSettings(const SleepSettings& settings) {
    m_settings = settings;
    m_settings.m_time_to_sleep = std::max<real>(0, m_settings.m_time_to_sleep);
    m_settings.m_point_velocity_sleep_threshold =
        std::max<real>(0, m_settings.m_point_velocity_sleep_threshold);
}

const SleepSettings& SleepIslandManager::GetSettings() const {
    return m_settings;
}

SleepIslandManager::Index SleepIslandManager::findRoot(Index index) {
    Index root = index;
    while (m_parent[root] != root) {
        root = m_parent[root];
    }

    // path compression
    while (m_parent[index] != root) {
        const Index next = m_parent[index];
        m_parent[index] = root;
        index = next;
    }

    return root;
}

void SleepIslandManager::unite(Index a, Index b) {
    a = findRoot(a);
    b = findRoot(b);
    if (a != b) {
        m_parent[b] = a;
    }
}

void SleepIslandManager::wakeActor(RigidActor& actor) {
    actor.m_island_id = 0;

    if (!actor.m_sleeping) {
        return;
    }

    actor.m_sleeping = false;
    if (DynamicRigidBody* body = actor.AsDynamic()) {
        body->ResetSleepTest();
    }
}

void SleepIslandManager::putActorToSleep(DynamicRigidBody& body) {
    body.m_sleeping = true;

    // A sleeping body must not keep hidden energy around.
    body.m_velocity.setZero();
    body.m_angular_velocity.setZero();
    body.m_force.setZero();
    body.m_torque.setZero();
    body.m_pseudo_linear.setZero();
    body.m_pseudo_angular.setZero();
}

void SleepIslandManager::Update(std::span<RigidActor*> actors, real dt,
                                std::span<const SolverContact> contacts,
                                std::span<D6Joint*> joints) {
    if (!m_settings.m_enable || dt <= 0 || actors.empty()) {
        return;
    }

    const size_t count = actors.size();

    m_parent.resize(count);
    m_body_no_sleep.assign(count, 0);

    for (size_t i = 0; i < count; ++i) {
        actors[i]->m_sleep_index = static_cast<Index>(i);
        m_parent[i] = static_cast<Index>(i);
    }

    // Contacts and joints connect dynamic bodies into islands. Static bodies
    // are intentionally not linked: the ground must not merge every stack.
    for (const SolverContact& contact : contacts) {
        if (contact.m_dyn1 != nullptr && contact.m_dyn2 != nullptr) {
            unite(contact.m_dyn1->m_sleep_index, contact.m_dyn2->m_sleep_index);
        }
    }

    for (D6Joint* joint : joints) {
        if (joint == nullptr) {
            continue;
        }

        DynamicRigidBody* dyn1 = joint->GetBody1().AsDynamic();
        DynamicRigidBody* dyn2 = joint->GetBody2().AsDynamic();

        bool has_motor = false;
        for (size_t axis = 0; axis < D6Joint::kAxisCount; ++axis) {
            if (joint->IsMotorEnabled(static_cast<D6Joint::Axis>(axis))) {
                has_motor = true;
                break;
            }
        }

        if (dyn1 != nullptr) {
            if (has_motor) {
                m_body_no_sleep[dyn1->m_sleep_index] = 1;
            }
            if (dyn2 != nullptr) {
                unite(dyn1->m_sleep_index, dyn2->m_sleep_index);
            }
        }
        if (dyn2 != nullptr && has_motor) {
            m_body_no_sleep[dyn2->m_sleep_index] = 1;
        }
    }

    // Per-body sleep readiness.
    const real max_movement = m_settings.m_point_velocity_sleep_threshold *
                              m_settings.m_time_to_sleep;

    m_body_can_sleep.assign(count, 0);
    for (size_t i = 0; i < count; ++i) {
        RigidActor* actor = actors[i];
        DynamicRigidBody* body = actor->AsDynamic();
        if (body == nullptr || actor->m_sleeping) {
            continue;
        }

        bool can_sleep =
            body->UpdateSleepTest(dt, max_movement, m_settings.m_time_to_sleep);

        if (!actor->m_sleep_allowed || m_body_no_sleep[i] != 0) {
            // Do not accumulate a stale timer while sleeping is not allowed.
            body->ResetSleepAnchors();
            can_sleep = false;
        }

        m_body_can_sleep[i] = can_sleep ? 1 : 0;
    }

    // Aggregate per island. Every body must report that it can sleep.
    m_island_has_awake.assign(count, 0);
    m_island_has_sleeping.assign(count, 0);
    m_island_sleepable.assign(count, 1);

    for (size_t i = 0; i < count; ++i) {
        RigidActor* actor = actors[i];
        if (actor->AsDynamic() == nullptr) {
            continue;
        }

        const Index root = findRoot(static_cast<Index>(i));
        if (actor->m_sleeping) {
            m_island_has_sleeping[root] = 1;
        } else {
            m_island_has_awake[root] = 1;
        }
    }

    for (size_t i = 0; i < count; ++i) {
        RigidActor* actor = actors[i];
        if (actor->AsDynamic() == nullptr || actor->m_sleeping) {
            continue;
        }

        if (m_body_can_sleep[i] == 0) {
            m_island_sleepable[findRoot(static_cast<Index>(i))] = 0;
        }
    }

    // Put whole islands to sleep. If an island somehow contains both awake
    // and sleeping bodies, wake the sleeping ones instead.
    m_root_island.assign(count, 0);

    for (size_t i = 0; i < count; ++i) {
        RigidActor* actor = actors[i];
        DynamicRigidBody* body = actor->AsDynamic();
        if (body == nullptr) {
            continue;
        }

        const Index root = findRoot(static_cast<Index>(i));

        if (actor->m_sleeping) {
            if (m_island_has_awake[root] != 0) {
                wakeActor(*actor);
            }
            continue;
        }

        const bool can_sleep_island = m_island_has_awake[root] != 0 &&
                                      m_island_has_sleeping[root] == 0 &&
                                      m_island_sleepable[root] != 0;

        if (!can_sleep_island) {
            actor->m_island_id = 0;
            continue;
        }

        if (m_root_island[root] == 0) {
            m_root_island[root] = m_next_island_id++;
            if (m_next_island_id == 0) {
                m_next_island_id = 1;
            }
        }

        actor->m_island_id = m_root_island[root];
        putActorToSleep(*body);
    }
}

void SleepIslandManager::WakeIsland(RigidActor& actor,
                                    std::span<RigidActor*> actors) {
    const Index island = actor.m_island_id;

    if (island == 0) {
        wakeActor(actor);
        return;
    }

    for (RigidActor* other : actors) {
        if (other->m_island_id == island) {
            wakeActor(*other);
        }
    }
}

void SleepIslandManager::WakeAll(std::span<RigidActor*> actors) {
    for (RigidActor* actor : actors) {
        if (actor->AsDynamic() != nullptr) {
            wakeActor(*actor);
        }
    }
}

void SleepIslandManager::WakeBodiesInProximity(
    std::span<RigidActor*> actors, const BroadPhase& sim_broad_phase) {
    for (RigidActor* actor : actors) {
        if (actor->AsDynamic() == nullptr || actor->IsSleeping()) {
            continue;
        }

        const std::span<Shape*> awake_shapes = actor->GetShapes();
        if (awake_shapes.empty()) {
            continue;
        }

        const AABB& actor_aabb = actor->GetBoundingBox();

        sim_broad_phase.DoFilter(actor_aabb, [&](Shape* shape) {
            RigidActor* owner = shape->GetOwner();
            if (owner == nullptr || owner == actor || !owner->IsSleeping()) {
                return;
            }

            // Tight AABB removes most candidates, then a real penetration
            // test avoids waking a sleeping stack that is merely close by.
            for (Shape* awake_shape : awake_shapes) {
                if (!awake_shape->GetBoundingBox().IsIntersect(
                        shape->GetBoundingBox())) {
                    continue;
                }

                if (ComputePenetration(
                        *awake_shape->GetGeometry(),
                        awake_shape->GetTransform(), *shape->GetGeometry(),
                        shape->GetTransform(), nullptr, nullptr, nullptr)) {
                    WakeIsland(*owner, actors);
                    return;
                }
            }
        });
    }
}

}  // namespace toy_physics
