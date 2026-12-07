#pragma once

#include "../../context.hpp"

#include "pbd_util.hpp"
#include "toy_physics/pbd_sim/softbody.hpp"

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

/**
 * A soft body box made of a tetrahedral lattice, falling onto a static ground
 * plane. Rendering uses the boundary triangles of the tetrahedral mesh with
 * the same lighting shader as the cloth demo.
 */
class PBDSoftBodyExample : public IExample {
public:
    PBDSoftBodyExample(Context& ctx, const std::string& name)
        : IExample{ctx, name}, m_body{MakeSettings()} {
        m_body.AddGround(kGroundY);

#ifdef TOY_PHYSICS_PLATFORM_WEB
        m_shader = LoadShader("sandbox/assets/vert_web.glsl",
                              "sandbox/assets/frag_web.glsl");
#else
        m_shader = LoadShader("sandbox/assets/vert.glsl",
                              "sandbox/assets/frag.glsl");
#endif

        m_material = LoadMaterialDefault();
        if (m_shader.id != 0) {
            m_material.shader = m_shader;
            m_view_pos_loc = GetShaderLocation(m_shader, "viewPos");

            const int light_dir_loc =
                GetShaderLocation(m_shader, "lightDir");
            const int light_color_loc =
                GetShaderLocation(m_shader, "lightColor");
            const int ambient_loc =
                GetShaderLocation(m_shader, "ambientColor");
            const int specular_loc =
                GetShaderLocation(m_shader, "specularStrength");
            const int shininess_loc =
                GetShaderLocation(m_shader, "shininess");

            const float light_dir[3] = {-0.35f, -0.8f, -0.45f};
            const float light_color[3] = {1.0f, 1.0f, 1.0f};
            const float ambient[3] = {0.25f, 0.25f, 0.30f};
            const float specular = 0.15f;
            const float shininess = 32.0f;

            SetShaderValue(m_shader, light_dir_loc, light_dir,
                           SHADER_UNIFORM_VEC3);
            SetShaderValue(m_shader, light_color_loc, light_color,
                           SHADER_UNIFORM_VEC3);
            SetShaderValue(m_shader, ambient_loc, ambient,
                           SHADER_UNIFORM_VEC3);
            SetShaderValue(m_shader, specular_loc, &specular,
                           SHADER_UNIFORM_FLOAT);
            SetShaderValue(m_shader, shininess_loc, &shininess,
                           SHADER_UNIFORM_FLOAT);
        }

        m_material.maps[MATERIAL_MAP_DIFFUSE].color =
            Color{235, 160, 110, 255};

        BuildRenderMesh();
    }

    ~PBDSoftBodyExample() override {
        if (m_mesh.vertexCount > 0) {
            UnloadMesh(m_mesh);
        }
        UnloadMaterial(m_material);
    }

    void OnUpdate(float delta_time) override {
        if (m_paused) {
            return;
        }

        constexpr float kFixedDt = 1.f / 60.f;
        m_accumulator += delta_time;

        int steps = 0;
        while (m_accumulator >= kFixedDt && steps < 3) {
            m_body.Step(static_cast<toy_physics::real>(kFixedDt));
            m_accumulator -= kFixedDt;
            ++steps;
        }

        if (steps == 3) {
            m_accumulator = 0.f;
        }

        UpdateRenderMesh();
    }

    void OnRender3D(float /*delta_time*/) override {
        if (m_shader.id != 0 && m_view_pos_loc != -1) {
            const auto cam = m_ctx.GetCamera();
            const float view_pos[3] = {cam.position.x, cam.position.y,
                                       cam.position.z};
            SetShaderValue(m_shader, m_view_pos_loc, view_pos,
                           SHADER_UNIFORM_VEC3);
        }

        rlDisableBackfaceCulling();
        DrawMesh(m_mesh, m_material, MatrixIdentity());
        rlEnableBackfaceCulling();

        DrawGrid(20, 1.0f);
    }

    void OnRender2D(float /*delta_time*/) override {
        constexpr float kPanelW = 250.f;
        const float panel_x =
            std::max(10.f,
                     static_cast<float>(GetScreenWidth()) - kPanelW - 16.f);
        float y = 10.f;

        DrawRectangle(static_cast<int>(panel_x) - 8, 8,
                      static_cast<int>(kPanelW) + 16, 190,
                      Fade(RAYWHITE, 0.88f));

        DrawText("PBD Soft Body", static_cast<int>(panel_x),
                 static_cast<int>(y), 20, RAYWHITE);
        y += 26.f;

        DrawText(TextFormat("Vertices: %u  Tets: %u",
                            m_body.VertexCount(), m_body.TetCount()),
                 static_cast<int>(panel_x), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 24.f;

        DrawText(TextFormat("Mass: %.1f kg",
                            static_cast<float>(m_body.TotalMass())),
                 static_cast<int>(panel_x), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 28.f;

        if (GuiButton({panel_x, y, kPanelW, 28.f},
                      m_paused ? "Resume" : "Pause")) {
            m_paused = !m_paused;
        }
        y += 34.f;

        if (GuiButton({panel_x, y, kPanelW, 28.f}, "Reset")) {
            Reset();
        }
        y += 34.f;

        DrawText("Ground: y = 0", static_cast<int>(panel_x),
                 static_cast<int>(y), 16, LIGHTGRAY);
    }

private:
    static constexpr toy_physics::real kGroundY = 0.f;

    static toy_physics::pbd::SoftBodySettings MakeSettings() {
        toy_physics::pbd::SoftBodySettings settings;
        settings.m_nx = 6;
        settings.m_ny = 6;
        settings.m_nz = 6;
        settings.m_size = 1.5f;
        settings.m_density = 400.0f;
        settings.m_edge_compliance = 2e-4f;
        settings.m_volume_compliance = 1e-8f;
        settings.m_collision_thickness = 0.01f;
        settings.m_substep_num = 20;
        settings.m_iteration_num = 1;
        settings.m_center = toy_physics::Vector3{0, 4, 0};
        return settings;
    }

    void BuildRenderMesh() {
        if (m_mesh.vertexCount > 0) {
            UnloadMesh(m_mesh);
        }
        m_mesh = Mesh{};

        const auto& triangles = m_body.SurfaceTriangles();
        const int vertex_count = static_cast<int>(m_body.VertexCount());
        const int index_count = static_cast<int>(triangles.size());

        m_mesh.vertexCount = vertex_count;
        m_mesh.triangleCount = index_count / 3;
        m_mesh.vertices = static_cast<float*>(
            MemAlloc(sizeof(float) * 3 * vertex_count));
        m_mesh.normals = static_cast<float*>(
            MemAlloc(sizeof(float) * 3 * vertex_count));
        m_mesh.texcoords = static_cast<float*>(
            MemAlloc(sizeof(float) * 2 * vertex_count));
        m_mesh.colors = static_cast<unsigned char*>(
            MemAlloc(sizeof(unsigned char) * 4 * vertex_count));
        m_mesh.indices = static_cast<unsigned short*>(
            MemAlloc(sizeof(unsigned short) * index_count));

        for (int i = 0; i < vertex_count; ++i) {
            m_mesh.texcoords[2 * i + 0] = 0.f;
            m_mesh.texcoords[2 * i + 1] = 0.f;
            m_mesh.colors[4 * i + 0] = 255;
            m_mesh.colors[4 * i + 1] = 255;
            m_mesh.colors[4 * i + 2] = 255;
            m_mesh.colors[4 * i + 3] = 255;
            m_mesh.normals[3 * i + 0] = 0.f;
            m_mesh.normals[3 * i + 1] = 0.f;
            m_mesh.normals[3 * i + 2] = 1.f;
        }

        for (int i = 0; i < index_count; ++i) {
            m_mesh.indices[i] = static_cast<unsigned short>(triangles[i]);
        }

        UploadMesh(&m_mesh, true);
        UpdateRenderMesh();
    }

    void UpdateRenderMesh() {
        const auto particles = m_body.Particles();
        const int count = m_mesh.vertexCount;
        for (int i = 0; i < count; ++i) {
            m_mesh.vertices[3 * i + 0] =
                static_cast<float>(particles[i].m_position.x());
            m_mesh.vertices[3 * i + 1] =
                static_cast<float>(particles[i].m_position.y());
            m_mesh.vertices[3 * i + 2] =
                static_cast<float>(particles[i].m_position.z());
        }

        const auto& triangles = m_body.SurfaceTriangles();
        for (int i = 0; i < count * 3; ++i) {
            m_mesh.normals[i] = 0.f;
        }

        for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
            const auto& a = particles[triangles[t]].m_position;
            const auto& b = particles[triangles[t + 1]].m_position;
            const auto& c = particles[triangles[t + 2]].m_position;
            const toy_physics::Vector3 face = (b - a).cross(c - a);

            for (int k = 0; k < 3; ++k) {
                const int vi = static_cast<int>(triangles[t + k]);
                m_mesh.normals[3 * vi + 0] += static_cast<float>(face.x());
                m_mesh.normals[3 * vi + 1] += static_cast<float>(face.y());
                m_mesh.normals[3 * vi + 2] += static_cast<float>(face.z());
            }
        }

        for (int i = 0; i < count; ++i) {
            float* n = &m_mesh.normals[3 * i];
            const float len =
                std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            if (len > 1e-8f) {
                n[0] /= len;
                n[1] /= len;
                n[2] /= len;
            } else {
                n[0] = 0.f;
                n[1] = 0.f;
                n[2] = 1.f;
            }
        }

        UpdateMeshBuffer(m_mesh, 0, m_mesh.vertices,
                         count * 3 * static_cast<int>(sizeof(float)), 0);
        UpdateMeshBuffer(m_mesh, 2, m_mesh.normals,
                         count * 3 * static_cast<int>(sizeof(float)), 0);
    }

    void Reset() {
        m_body.Rebuild();
        m_body.AddGround(kGroundY);
        m_accumulator = 0.f;
        m_paused = false;
        UpdateRenderMesh();
    }

    toy_physics::pbd::SoftBody m_body;
    Mesh m_mesh{};
    Material m_material{};
    Shader m_shader{};
    int m_view_pos_loc{-1};

    float m_accumulator{0.f};
    bool m_paused{false};
};
