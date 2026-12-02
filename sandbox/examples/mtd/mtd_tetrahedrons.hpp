#pragma once
#include "examples/tetrahedron_util.hpp"
#include "toy_physics/lowlevel/algorithm.hpp"
#include "example.hpp"
#include "examples/nearest_points/util.hpp"

class MtdTetrahedronsExample : public IExample {
public:
    using IExample::IExample;
    void OnUpdate(float delta_time) override;
    void OnRender3D(float delta_time) override;
    void OnRender2D(float delta_time) override;

private:
    ::Vector3 m_c1 = {0, 10, -1}, m_c2 = {0, 10, 0};
    ::Vector3 m_c1_moved = {0, 10, -1};  // m_c1 after translating along MTD
    ::Vector3 m_r1 = {0, 0, 0}, m_r2 = {0, 0, 0};
    float m_size1 = 3.f, m_size2 = 2.5f;
    float m_scale1[4] = {1, 1, 1, 1};
    float m_scale2[4] = {1, 1, 1, 1};
    float m_success_timer = 0;
    bool m_hit = false;
    bool m_has_points = false;
    toy_physics::Vector3 m_p1{toy_physics::Vector3::Zero()};
    toy_physics::Vector3 m_p2{toy_physics::Vector3::Zero()};
    toy_physics::Vector3 m_penetration{toy_physics::Vector3::Zero()};
};

inline void MtdTetrahedronsExample::OnUpdate(float delta_time) {
    if (m_success_timer > 0) m_success_timer -= delta_time;
}

inline void MtdTetrahedronsExample::OnRender3D(float delta_time) {
    ::Vector3 local[4] = {
        { 1,  1,  1},
        { 1, -1, -1},
        {-1,  1, -1},
        {-1, -1,  1}
    };

    ::Vector3 w1[4], w1_moved[4], w2[4];
    for (int i = 0; i < 4; ++i) {
        w1[i] = ComputeTetVertex(m_c1, m_r1, m_size1, m_scale1[i], local[i]);
        w1_moved[i] =
            ComputeTetVertex(m_c1_moved, m_r1, m_size1, m_scale1[i], local[i]);
        w2[i] = ComputeTetVertex(m_c2, m_r2, m_size2, m_scale2[i], local[i]);
    }

    Color c = m_hit ? RED : BLUE;
    Color faceColor = m_hit ? Color{255, 0, 0, 76} : Color{0, 0, 255, 76};
    Color movedFaceColor = Color{0, 228, 48, 76};

    DrawTetrahedron(w1, c, faceColor);
    DrawTetrahedron(w2, c, faceColor);
    DrawTetrahedron(w1_moved, GREEN, movedFaceColor);

    // Draw penetration depth & witness points
    if (!m_has_points) return;

    ::Vector3 rp1 = FromVec3(m_p1);
    ::Vector3 rp2 = FromVec3(m_p2);
    DrawCylinderEx(rp1, rp2, 0.15f, 0.15f, 12, GREEN);
    ::DrawSphere(rp1, 0.25f, GREEN);
    ::DrawSphere(rp2, 0.25f, DARKGREEN);
}

inline void MtdTetrahedronsExample::OnRender2D(float delta_time) {
    static constexpr float kPanelW = 300.f;
    static constexpr float kPanelX = 10.f;
    static constexpr float kLabelW = 110.f;
    static constexpr float kCtrlH = 28.f;
    static constexpr float kPad = 6.f;
    static constexpr float kRowH = kCtrlH + kPad;
    static constexpr float kSecPad = 16.f;

    float x = (float)GetScreenWidth() - kPanelW - kPanelX;
    float y = 100.f;

    TetControlPanel(x, y, "Tetrahedron A", m_c1, m_r1, m_size1, m_scale1);
    TetControlPanel(x, y, "Tetrahedron B", m_c2, m_r2, m_size2, m_scale2);

    // Compute penetration depth & witness points
    ::Vector3 local[4] = {
        { 1,  1,  1},
        { 1, -1, -1},
        {-1,  1, -1},
        {-1, -1,  1}
    };
    ::Vector3 w1[4], w2[4];
    for (int i = 0; i < 4; ++i) {
        w1[i] = ComputeTetVertex(m_c1, m_r1, m_size1, m_scale1[i], local[i]);
        w2[i] = ComputeTetVertex(m_c2, m_r2, m_size2, m_scale2[i], local[i]);
    }
    std::array<toy_physics::Vector3, 4> tv1, tv2;
    for (int i = 0; i < 4; ++i) {
        tv1[i] = ToVec3(w1[i]);
        tv2[i] = ToVec3(w2[i]);
    }
    toy_physics::MTD mtd;
    m_has_points = false;
    m_hit = toy_physics::GetTetrahedronsMTD(tv1, tv2, mtd, &m_p1, &m_p2);

    // Translate tetrahedron 1 along the MTD so the two become separated
    if (m_hit) {
        m_penetration = mtd.m_dir * mtd.m_len;
        m_has_points = true;
        m_c1_moved = Vector3Add(m_c1, FromVec3(-m_penetration * 1.001f));
    } else {
        m_penetration = toy_physics::Vector3::Zero();
        m_c1_moved = m_c1;
    }

    y += 4;
    if (m_hit) {
        DrawText("INTERSECT", (int)x + 4, (int)y, 30, RED);
        y += 24;
        char buf[128];
        snprintf(buf, sizeof(buf), "Pen: (%.2f, %.2f, %.2f) len=%.2f",
                 m_penetration.x(), m_penetration.y(), m_penetration.z(),
                 m_penetration.norm());
        DrawText(buf, (int)x + 4, (int)y, 20, GREEN);
    } else {
        DrawText("SEPARATED", (int)x + 4, (int)y, 30, GREEN);
    }

    y += 32;
    if (GuiButton({x + 4, y, kPanelW - 8, kCtrlH}, "Copy Info")) {
        CopyTetrahedrons(w1, w2);
        m_success_timer = 1.0f;
    }
    if (m_success_timer > 0)
        DrawText("Copy Success", (int)x + 4, (int)y + (int)kRowH, 20, GREEN);
}
