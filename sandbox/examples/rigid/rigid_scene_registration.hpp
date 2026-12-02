#pragma once

#include "../../context.hpp"

#include "box_stack.hpp"
#include "card_house.hpp"
#include "dominoes.hpp"
#include "jenga_stack.hpp"
#include "ragdoll.hpp"
#include "washer.hpp"

namespace rigid_examples {

/**
 * main.cpp is intentionally not modified. Register the extra rigid scenes
 * from the existing RigidBoxes example constructor instead. At that point the
 * Context already has a current example, so registering more examples does not
 * change the startup scene.
 */
inline void RegisterRigidScenes(Context& ctx) {
    static bool registered = false;
    if (registered) {
        return;
    }
    registered = true;

    ctx.RegisterExample<RigidBoxStackExample>(ctx, "Rigid/Box Stack");
    ctx.RegisterExample<RigidCardHouseExample>(ctx, "Rigid/Card House");
    ctx.RegisterExample<RigidDominoesExample>(ctx, "Rigid/Dominoes");
    ctx.RegisterExample<RigidJengaStackExample>(ctx, "Rigid/Jenga Stack");
    ctx.RegisterExample<RigidRagdollExample>(ctx, "Rigid/Ragdoll");
    ctx.RegisterExample<RigidWasherExample>(ctx, "Rigid/Washer");
}

}  // namespace rigid_examples
