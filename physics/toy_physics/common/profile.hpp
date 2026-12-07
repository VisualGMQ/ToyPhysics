#pragma once

#ifdef TOY_PHYSICS_ENABLE_PROFILE
#include "tracy/Tracy.hpp"
#define TOY_PROFILE_FUNCTION() ZoneScoped
#define TOY_PROFILE_SCOPE(name) ZoneScopedN(name)
#define TOY_PROFILE_FRAME() FrameMark
#define TOY_PROFILE_PLOT(name, value) \
    TracyPlot(name, static_cast<double>(value))
#define TOY_PROFILE_TEXT(text, size) ZoneText(text, size)
#else
#define TOY_PROFILE_FUNCTION()
#define TOY_PROFILE_SCOPE(name)
#define TOY_PROFILE_FRAME()
#define TOY_PROFILE_PLOT(name, value)
#define TOY_PROFILE_TEXT(text, size)
#endif
