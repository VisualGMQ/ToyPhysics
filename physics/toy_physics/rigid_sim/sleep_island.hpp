#pragma once

#include "toy_physics/common/config.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace toy_physics {

class RigidActor;
class DynamicRigidBody;
class BroadPhase;
class D6Joint;
struct SolverContact;

/**
 * Sleeping settings.
 *
 * The sleep test follows JoltPhysics: three body points are tracked and the
 * body is allowed to sleep when none of them has moved more than
 *   m_point_velocity_sleep_threshold * m_time_to_sleep
 * during the last m_time_to_sleep seconds.
 */
struct SleepSettings {
    bool m_enable{true};

    /// Time before an island is allowed to go to sleep (unit: seconds).
    real m_time_to_sleep{0.5f};

    /// Maximum point speed while sleeping (unit: m/s).
    real m_point_velocity_sleep_threshold{0.03f};
};

/**
 * Island based sleeping.
 *
 * Contacts and joints connect dynamic bodies into islands. An island is put
 * to sleep as a whole when every body in it is ready, and waking any body
 * wakes the whole island. Static bodies never join an island, otherwise the
 * ground would connect every stack into one giant island.
 */
class SleepIslandManager {
public:
    explicit SleepIslandManager(const SleepSettings& settings = {});

    void ChangeSettings(const SleepSettings& settings);
    [[nodiscard]] const SleepSettings& GetSettings() const;

    /**
     * Update sleep timers, build islands from the current contacts/joints and
     * put eligible islands to sleep.
     */
    void Update(std::span<RigidActor*> actors, real dt,
                std::span<const SolverContact> contacts,
                std::span<D6Joint*> joints);

    /// Wake all bodies that belong to the same sleeping island as `actor`.
    void WakeIsland(RigidActor& actor, std::span<RigidActor*> actors);

    /// Wake every dynamic body.
    void WakeAll(std::span<RigidActor*> actors);

    /**
     * Wake sleeping bodies whose tight AABB overlaps an awake dynamic body.
     * Sleeping bodies stay in the broad phase, so an awake body can still
     * find them here.
     */
    void WakeBodiesInProximity(std::span<RigidActor*> actors,
                               const BroadPhase& sim_broad_phase);

private:
    using Index = uint32_t;

    [[nodiscard]] Index findRoot(Index index);
    void unite(Index a, Index b);

    void wakeActor(RigidActor& actor);
    void putActorToSleep(DynamicRigidBody& body);

    SleepSettings m_settings;

    // scratch buffers reused between updates
    std::vector<Index> m_parent;
    std::vector<uint8_t> m_body_no_sleep;
    std::vector<uint8_t> m_body_can_sleep;
    std::vector<uint8_t> m_island_has_awake;
    std::vector<uint8_t> m_island_has_sleeping;
    std::vector<uint8_t> m_island_sleepable;
    std::vector<Index> m_root_island;

    Index m_next_island_id{1};
};

}  // namespace toy_physics
