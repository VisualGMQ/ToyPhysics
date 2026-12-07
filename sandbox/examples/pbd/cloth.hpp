#pragma once

#include "../../context.hpp"

#include "pbd_util.hpp"
#include "toy_physics/pbd_sim/cloth.hpp"

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

/**
 * A rectangular cloth pinned along its top edge, blown by a travelling wind
 * wave. No collision yet; this is the C1 demo.
 */
class PBDClothExample : public IExample {
public:
    PBDClothExample(Context& ctx, const std::string& name)
        : IExample{ctx, name}, m_cloth{kWidth, kHeight, MakeSettings()} {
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
            Color{120, 170, 235, 255};

        m_cloth.AddSphere(m_sphere_center, kSphereRadius);

        BuildRenderMesh();
    }

    ~PBDClothExample() override {
        if (m_mesh.vertexCount > 0) {
            UnloadMesh(m_mesh);
        }
        // UnloadMaterial also unloads m_shader when it is not the default one.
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
            m_cloth.Step(static_cast<toy_physics::real>(kFixedDt),
                         toy_physics::Vector3{0, 0, m_wind_strength});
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

        m_ctx.DrawSphere(pbd_examples::ToRay(m_sphere_center),
                         ::Vector3{0, 0, 0},
                         static_cast<float>(kSphereRadius),
                         Color{220, 120, 90, 255});

        const auto particles = m_cloth.Particles();
        const uint32_t nx = m_cloth.Nx();
        const uint32_t ny = m_cloth.Ny();

        // Sparse wireframe grid; the lit surface shows the folds, the grid
        // makes the simulation topology visible.
        const Color grid_color{25, 45, 75, 140};
        for (uint32_t y = 0; y < ny; y += 4) {
            for (uint32_t x = 0; x + 1 < nx; ++x) {
                const uint32_t i = y * nx + x;
                DrawLine3D(pbd_examples::ToRay(particles[i].m_position),
                           pbd_examples::ToRay(particles[i + 1].m_position),
                           grid_color);
            }
        }
        for (uint32_t x = 0; x < nx; x += 4) {
            for (uint32_t y = 0; y + 1 < ny; ++y) {
                const uint32_t i = y * nx + x;
                DrawLine3D(pbd_examples::ToRay(particles[i].m_position),
                           pbd_examples::ToRay(particles[i + nx].m_position),
                           grid_color);
            }
        }

        // Highlight the pinned top row.
        for (uint32_t x = 0; x + 1 < nx; ++x) {
            DrawLine3D(pbd_examples::ToRay(particles[x].m_position),
                       pbd_examples::ToRay(particles[x + 1].m_position), GOLD);
        }
    }

    void OnRender2D(float /*delta_time*/) override {
        constexpr float kPanelW = 250.f;
        const float kPanelX =
            std::max(10.f, static_cast<float>(GetScreenWidth()) - kPanelW -
                               16.f);
        float y = 10.f;

        DrawRectangle(static_cast<int>(kPanelX) - 8, 8,
                      static_cast<int>(kPanelW) + 16, 262,
                      Fade(RAYWHITE, 0.88f));

        DrawText("PBD Cloth", static_cast<int>(kPanelX),
                 static_cast<int>(y), 20, RAYWHITE);
        y += 26.f;

        DrawText(TextFormat("Vertices: %u  Triangles: %u",
                            m_cloth.Nx() * m_cloth.Ny(),
                            static_cast<uint32_t>(
                                m_cloth.Triangles().size() / 3)),
                 static_cast<int>(kPanelX), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 24.f;

        DrawText(TextFormat("Wind: %.1f", m_wind_strength),
                 static_cast<int>(kPanelX), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 22.f;

        DrawText(TextFormat("Sphere r: %.2f", static_cast<float>(kSphereRadius)),
                 static_cast<int>(kPanelX), static_cast<int>(y), 18,
                 LIGHTGRAY);
        y += 22.f;

        float wind = m_wind_strength;
        GuiSliderBar({kPanelX, y, kPanelW, 20.f}, nullptr, nullptr, &wind, 0.f,
                     50.f);
        m_wind_strength = wind;
        y += 30.f;

        if (GuiButton({kPanelX, y, kPanelW, 28.f},
                      m_paused ? "Resume" : "Pause")) {
            m_paused = !m_paused;
        }
        y += 34.f;

        if (GuiButton({kPanelX, y, kPanelW, 28.f}, "Reset")) {
            Reset();
        }
        y += 34.f;

        DrawText("Top row is pinned", static_cast<int>(kPanelX),
                 static_cast<int>(y), 16, LIGHTGRAY);
    }

private:
    static constexpr float kWidth = 10.f;
    static constexpr float kHeight = 10.f;
    static constexpr toy_physics::real kSphereRadius = 1.0f;

    toy_physics::Vector3 m_sphere_center{0, 3.0f, 1.2f};

    static toy_physics::pbd::ClothSettings MakeSettings() {
        toy_physics::pbd::ClothSettings settings;
        settings.m_nx = 64;
        settings.m_ny = 64;
        settings.m_density = 0.2f;
        settings.m_stretch_compliance = 1e-5f;
        settings.m_shear_compliance = 1e-5f;
        settings.m_bend_compliance = 0.1f;
        settings.m_substep_num = 20;
        settings.m_iteration_num = 1;
        return settings;
    }

    void BuildRenderMesh() {
        if (m_mesh.vertexCount > 0) {
            UnloadMesh(m_mesh);
        }
        m_mesh = Mesh{};

        const auto& triangles = m_cloth.Triangles();
        const int vertex_count =
            static_cast<int>(m_cloth.Nx() * m_cloth.Ny());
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

        const uint32_t nx = m_cloth.Nx();
        const uint32_t ny = m_cloth.Ny();
        for (uint32_t y = 0; y < ny; ++y) {
            for (uint32_t x = 0; x < nx; ++x) {
                const int i = static_cast<int>(y * nx + x);
                m_mesh.texcoords[2 * i + 0] =
                    static_cast<float>(x) / static_cast<float>(nx - 1);
                m_mesh.texcoords[2 * i + 1] =
                    static_cast<float>(y) / static_cast<float>(ny - 1);
                m_mesh.colors[4 * i + 0] = 255;
                m_mesh.colors[4 * i + 1] = 255;
                m_mesh.colors[4 * i + 2] = 255;
                m_mesh.colors[4 * i + 3] = 255;
                m_mesh.normals[3 * i + 0] = 0.f;
                m_mesh.normals[3 * i + 1] = 0.f;
                m_mesh.normals[3 * i + 2] = 1.f;
            }
        }

        for (int i = 0; i < index_count; ++i) {
            m_mesh.indices[i] = static_cast<unsigned short>(triangles[i]);
        }

        UploadMesh(&m_mesh, true);
        UpdateRenderMesh();
    }

    void UpdateRenderMesh() {
        const auto particles = m_cloth.Particles();
        const int count = m_mesh.vertexCount;
        for (int i = 0; i < count; ++i) {
            m_mesh.vertices[3 * i + 0] =
                static_cast<float>(particles[i].m_position.x());
            m_mesh.vertices[3 * i + 1] =
                static_cast<float>(particles[i].m_position.y());
            m_mesh.vertices[3 * i + 2] =
                static_cast<float>(particles[i].m_position.z());
        }

        // Accumulate area-weighted face normals, then normalize.
        const auto& triangles = m_cloth.Triangles();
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
        m_cloth.Rebuild();
        m_cloth.AddSphere(m_sphere_center, kSphereRadius);
        m_accumulator = 0.f;
        m_paused = false;
        UpdateRenderMesh();
    }

    toy_physics::pbd::Cloth m_cloth;
    Mesh m_mesh{};
    Material m_material{};
    Shader m_shader{};
    int m_view_pos_loc{-1};

    float m_accumulator{0.f};
    float m_wind_strength{30.f};
    bool m_paused{false};
};
