#pragma once
#include "toy_physics/common/math.hpp"
#include "raygui.h"
#include "raylib.h"
#include "raymath.h"
#include <array>
#include <cstdio>

namespace {

inline toy_physics::Vector3 ToVec3(const ::Vector3& v) { return {v.x, v.y, v.z}; }
inline ::Vector3 FromVec3(const toy_physics::Vector3& v) { return {v.x(), v.y(), v.z()}; }

/// Right aligned label, used by every example for its GUI rows.
inline void GuiRightLabel(Rectangle rect, const char* text) {
    const int previous = GuiGetStyle(LABEL, TEXT_ALIGNMENT);
    GuiSetStyle(LABEL, TEXT_ALIGNMENT, TEXT_ALIGN_RIGHT);
    GuiLabel(rect, text);
    GuiSetStyle(LABEL, TEXT_ALIGNMENT, previous);
}

/// Hexagonal prism used as the generic convex in the sweep/manifold examples.
inline void ComputeHexPrismWorld(::Vector3 center, ::Vector3 rotation,
                                 float radius, float half_height,
                                 std::array<::Vector3, 12>& world) {
    Matrix rot = MatrixRotateXYZ(
        {rotation.x * DEG2RAD, rotation.y * DEG2RAD, rotation.z * DEG2RAD});
    for (int k = 0; k < 6; ++k) {
        float ang = k * 60.f * DEG2RAD;
        ::Vector3 top = {radius * cosf(ang), half_height, radius * sinf(ang)};
        ::Vector3 bot = {radius * cosf(ang), -half_height, radius * sinf(ang)};
        world[k] = Vector3Add(center, Vector3Transform(top, rot));
        world[k + 6] = Vector3Add(center, Vector3Transform(bot, rot));
    }
}

inline void DrawHexPrism(const std::array<::Vector3, 12>& world, Color edge,
                         Color face) {
    for (int k = 0; k < 6; ++k) {
        int k1 = (k + 1) % 6;
        DrawTriangle3D(world[k], world[k1], world[k1 + 6], face);
        DrawTriangle3D(world[k], world[k1 + 6], world[k + 6], face);
    }
    for (int k = 1; k < 5; ++k) {
        DrawTriangle3D(world[0], world[k + 1], world[k], face);
        DrawTriangle3D(world[6], world[6 + k], world[6 + k + 1], face);
    }
    for (int k = 0; k < 6; ++k) {
        DrawLine3D(world[k], world[(k + 1) % 6], edge);
        DrawLine3D(world[k + 6], world[(k + 1) % 6 + 6], edge);
        DrawLine3D(world[k], world[k + 6], edge);
    }
}

}  // namespace

struct SphericalPoint {
    float m_dist = 8.f;
    float m_theta = 330.f;
    float m_phi = 45.f;

    ::Vector3 ToCartesian(::Vector3 center) const {
        float elev = m_theta * DEG2RAD;
        float azim = m_phi * DEG2RAD;
        return {
            center.x + m_dist * cosf(elev) * sinf(azim),
            center.y + m_dist * sinf(elev),
            center.z + m_dist * cosf(elev) * cosf(azim),
        };
    }

    void RenderGUI(float x, float& y, float panelW, float labelW = 80.f,
                   float ctrlH = 20.f,
                   const char* title = "Point P (Spherical)") {
        static constexpr float kPad = 6.f;
        static constexpr float kSecPad = 16.f;
        static constexpr float kValH = 18.f;
        float kRowH = kValH + ctrlH + kPad;

        GuiGroupBox({x, y, panelW, kRowH * 4 + kSecPad + kPad}, title);
        y += kRowH;

        GuiRightLabel({x, y + kValH, labelW, ctrlH}, "Distance");
        {
            char buf[16];
            snprintf(buf, sizeof(buf), "%.1f", m_dist);
            DrawText(buf, (int)(x + labelW), (int)y, 20, GRAY);
            GuiSliderBar({x + labelW, y + kValH, panelW - labelW, ctrlH},
                         nullptr, nullptr, &m_dist, 0.1f, 30);
        }
        y += kRowH;
        GuiRightLabel({x, y + kValH, labelW, ctrlH}, "Elevation");
        {
            char buf[16];
            snprintf(buf, sizeof(buf), "%.0f", m_theta);
            DrawText(buf, (int)(x + labelW), (int)y, 20, GRAY);
            GuiSliderBar({x + labelW, y + kValH, panelW - labelW, ctrlH},
                         nullptr, nullptr, &m_theta, 0, 360);
        }
        y += kRowH;
        GuiRightLabel({x, y + kValH, labelW, ctrlH}, "Azimuth");
        {
            char buf[16];
            snprintf(buf, sizeof(buf), "%.0f", m_phi);
            DrawText(buf, (int)(x + labelW), (int)y, 20, GRAY);
            GuiSliderBar({x + labelW, y + kValH, panelW - labelW, ctrlH},
                         nullptr, nullptr, &m_phi, 0, 360);
        }
        y += kRowH;
    }
};
