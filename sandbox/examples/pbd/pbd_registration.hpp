#pragma once

#include "../../context.hpp"

#include "cloth.hpp"
#include "pendulum.hpp"
#include "softbody.hpp"

namespace pbd_examples {

inline void RegisterPBDScenes(Context& ctx) {
    ctx.RegisterExample<PBDPendulumExample>(ctx, "PBD/Pendulum");
    ctx.RegisterExample<PBDClothExample>(ctx, "PBD/Cloth");
    ctx.RegisterExample<PBDSoftBodyExample>(ctx, "PBD/SoftBody");
}

}  // namespace pbd_examples
