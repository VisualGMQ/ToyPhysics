#pragma once
#include "examples/tetrahedron_util.hpp"
#include "toy_physics/lowlevel/algorithm.hpp"
#include "example.hpp"
#include "examples/nearest_points/util.hpp"

class GjkTetrahedronsExample : public IExample {
public:
    using IExample::IExample;
    void OnUpdate(float delta_time) override;
    void OnRender3D(float delta_time) override;
    void OnRender2D(float delta_time) override;

private:
    ::Vector3 m_c1 = {0, 10, -1}, m_c2 = {0, 10, 0};
    ::Vector3 m_r1 = {0, 0, 0}, m_r2 = {0, 0, 0};
    float m_size1 = 3.f, m_size2 = 2.5f;
    float m_scale1[4] = {1, 1, 1, 1};
    float m_scale2[4] = {1, 1, 1, 1};
    float m_success_timer = 0;
    bool m_result = false;
    bool m_has_points = false;
    toy_physics::Vector3 m_p1{toy_physics::Vector3::Zero()};
    toy_physics::Vector3 m_p2{toy_physics::Vector3::Zero()};
};

inline void GjkTetrahedronsExample::OnUpdate(float delta_time) {
    if (m_success_timer > 0) m_success_timer -= delta_time;
}

inline void GjkTetrahedronsExample::OnRender3D(float delta_time) {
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

    Color c = m_result ? RED : BLUE;
    Color faceColor = m_result ? Color{255, 0, 0, 51} : Color{0, 0, 255, 51};
    DrawTetrahedron(w1, c, faceColor);
    DrawTetrahedron(w2, c, faceColor);

    if (!m_has_points) return;

    if (m_result) {
        ::DrawSphere(FromVec3(m_p1), 0.3f, MAGENTA);
    } else {
        ::Vector3 p1 = FromVec3(m_p1);
        ::Vector3 p2 = FromVec3(m_p2);
        ::DrawSphere(p1, 0.25f, GREEN);
        ::DrawSphere(p2, 0.25f, DARKGREEN);
        DrawLine3D(p1, p2, GREEN);
    }
}

inline void GjkTetrahedronsExample::OnRender2D(float delta_time) {
    static constexpr float kPanelW = 300.f;
    static constexpr float kPanelX = 10.f;
    static constexpr float kLabelW = 110.f;
    static constexpr float kCtrlH = 28.f;
    static constexpr float kPad = 6.f;
    static constexpr float kRowH = kCtrlH + kPad;
    static constexpr float kSecPad = 16.f;

    // --- compute world vertices & GJK ---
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

    toy_physics::PolygonSupportFunction ps1(tv1), ps2(tv2);
    toy_physics::Vector3 init_dir = ToVec3(m_c2) - ToVec3(m_c1);
    if (init_dir.squaredNorm() <= toy_physics::kREAL_EPSILON) {
        init_dir = toy_physics::Vector3::UnitX();
    }

    m_result = toy_physics::IsIntersect(ps1, ps2, init_dir,
                                        toy_physics::kDefaultRealTolerance);

    m_has_points = false;
    if (m_result) {
        m_has_points = toy_physics::CalcCommonPoint(
            ps1, ps2, init_dir, m_p1, m_p2, toy_physics::kDefaultRealTolerance);
    } else {
        (void)toy_physics::CalcClosestPoints(
            ps1, ps2, m_p1, m_p2, toy_physics::kREAL_MAX,
            toy_physics::kDefaultRealTolerance);
        m_has_points = true;
    }

    // --- control panel (right side) ---
    float x = (float)GetScreenWidth() - kPanelW - kPanelX;
    float y = 100.f;

    TetControlPanel(x, y, "Tetrahedron A", m_c1, m_r1, m_size1, m_scale1);
    TetControlPanel(x, y, "Tetrahedron B", m_c2, m_r2, m_size2, m_scale2);

    y += 4;
    Color textClr = m_result ? RED : GREEN;
    DrawText(m_result ? "INTERSECT" : "SEPARATED", (int)x + 4, (int)y, 30,
             textClr);

    y += 32;
    if (GuiButton({x + 4, y, kPanelW - 8, kCtrlH}, "Copy Info")) {
        CopyTetrahedrons(w1, w2);
        m_success_timer = 1.0f;
    }
    if (m_success_timer > 0)
        DrawText("Copy Success", (int)x + 4, (int)y + (int)kRowH, 20, GREEN);
}
