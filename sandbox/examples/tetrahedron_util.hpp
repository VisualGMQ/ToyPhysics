#pragma once
#include "examples/nearest_points/util.hpp"

// Helpers shared by the GJK and MTD tetrahedron examples.

inline ::Vector3 ComputeTetVertex(::Vector3 c, ::Vector3 rot, float size,
                                  float scale, ::Vector3 local) {
    ::Vector3 l = {local.x * scale * size, local.y * scale * size,
                   local.z * scale * size};
    Matrix m =
        MatrixRotateXYZ({rot.x * DEG2RAD, rot.y * DEG2RAD, rot.z * DEG2RAD});
    return Vector3Add(c, Vector3Transform(l, m));
}

/// Faces + edges + vertex dots of a tetrahedron.
inline void DrawTetrahedron(::Vector3 w[4], Color edge, Color face) {
    static constexpr int kFaces[4][3] = {
        {1, 2, 3},
        {0, 3, 2},
        {0, 1, 3},
        {0, 2, 1},
    };
    for (const auto& f : kFaces) {
        DrawTriangle3D(w[f[0]], w[f[1]], w[f[2]], face);
    }
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            DrawLine3D(w[i], w[j], edge);
        }
    }
    for (int i = 0; i < 4; ++i) {
        ::DrawSphere(w[i], 0.2f, edge);
    }
}

/// Center/size/rotation/vertex-scale controls of one tetrahedron.
inline void TetControlPanel(float x, float& y, const char* title, ::Vector3& c,
                            ::Vector3& r, float& sz, float* sc) {
    static constexpr float kPanelW = 300.f;
    static constexpr float kLabelW = 110.f;
    static constexpr float kCtrlH = 28.f;
    static constexpr float kPad = 6.f;
    static constexpr float kRowH = kCtrlH + kPad;
    static constexpr float kSecPad = 16.f;

    GuiGroupBox({x, y, kPanelW, kRowH * 13 + kSecPad + kPad}, title);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Center X");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &c.x, -15, 15);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Center Y");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &c.y, 0, 20);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Center Z");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &c.z, -15, 15);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Size");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &sz, 1.f, 8);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Pitch");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &r.x, -180, 180);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Yaw");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &r.y, -180, 180);
    y += kRowH;
    GuiRightLabel({x, y, kLabelW, kCtrlH}, "Roll");
    GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr, nullptr,
                 &r.z, -180, 180);
    y += kRowH + kSecPad;
    for (int i = 0; i < 4; ++i) {
        char buf[8];
        snprintf(buf, sizeof(buf), "V%d", i);
        GuiRightLabel({x, y, kLabelW, kCtrlH}, buf);
        GuiSliderBar({x + kLabelW, y, kPanelW - kLabelW, kCtrlH}, nullptr,
                     nullptr, &sc[i], 0.3f, 2.5f);
        y += kRowH;
    }
    y += kSecPad;
}

/// Copy both tetrahedra as JSON to the clipboard.
inline void CopyTetrahedrons(::Vector3 w1[4], ::Vector3 w2[4]) {
    char buf[1024];
    snprintf(
        buf, sizeof(buf),
        R"({"tetrahedron1":{"x1":%.2f,"y1":%.2f,"z1":%.2f,"x2":%.2f,"y2":%.2f,"z2":%.2f,"x3":%.2f,"y3":%.2f,"z3":%.2f,"x4":%.2f,"y4":%.2f,"z4":%.2f},"tetrahedron2":{"x1":%.2f,"y1":%.2f,"z1":%.2f,"x2":%.2f,"y2":%.2f,"z2":%.2f,"x3":%.2f,"y3":%.2f,"z3":%.2f,"x4":%.2f,"y4":%.2f,"z4":%.2f}})",
        w1[0].x, w1[0].y, w1[0].z, w1[1].x, w1[1].y, w1[1].z, w1[2].x, w1[2].y,
        w1[2].z, w1[3].x, w1[3].y, w1[3].z, w2[0].x, w2[0].y, w2[0].z, w2[1].x,
        w2[1].y, w2[1].z, w2[2].x, w2[2].y, w2[2].z, w2[3].x, w2[3].y, w2[3].z);
    SetClipboardText(buf);
}
