#pragma once
#include "example.hpp"

class RenderTestExample : public IExample {
public:
    using IExample::IExample;
    void OnRender3D(float delta_time) override;
};