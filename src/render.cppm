// 3D drawing: robot parts (flat-shaded, lit), the moving groups (head spin, laser lift, camera tilt), exploded view,
// see-through shells, the world scene, mouse picking. raylib with a z-up camera, mm.
module;

#include <algorithm>
#include <cmath>
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <string>
#include <vector>

export module perabots.sim.render;

import perabots.sim.robot;
import perabots.sim.scene;

export namespace perabots::sim {

inline const char *kVS = R"(#version 330
in vec3 vertexPosition; in vec3 vertexNormal;
uniform mat4 mvp; uniform mat4 matModel; uniform mat4 matNormal;
out vec3 fragN; out vec3 fragP;
void main() { fragP = vec3(matModel * vec4(vertexPosition, 1.0)); fragN = normalize(vec3(matNormal * vec4(vertexNormal, 0.0))); gl_Position = mvp * vec4(vertexPosition, 1.0); })";
inline const char *kFS = R"(#version 330
in vec3 fragN; in vec3 fragP; uniform vec4 colDiffuse; uniform vec3 viewPos; out vec4 finalColor;
void main() {
  vec3 n = normalize(fragN); if (!gl_FrontFacing) n = -n;
  vec3 L = normalize(vec3(0.35, -0.5, 0.8)), V = normalize(viewPos - fragP), H = normalize(L + V);
  float hemi = 0.5 + 0.5 * n.z, d = max(dot(n, L), 0.0), sp = pow(max(dot(n, H), 0.0), 40.0) * 0.18;
  finalColor = vec4(colDiffuse.rgb * (0.30 + 0.35 * hemi + 0.55 * d) + sp, colDiffuse.a); })";

struct ViewState {                       // what the panel controls
    float headDeg = 0, laserZ = 0, tiltDeg = 0, explode = 0, opacity = 0.25f;
    bool showWindow = true, showHood = true, xray = false, box200 = false;
    float poseX = 0, poseY = 0, poseYawDeg = 0, pitchDeg = 0;
    const std::vector<char> *highlight = nullptr;   // collision check: parts to show in red (others dimmed); index = part, last = servo horn
    float pulse = 1;
};

struct GpuPart { Mesh mesh{}; Color col{}; const Part *p = nullptr; };

// unindexed copy with flat face normals (crisp CAD look, like the web viewer's flatShading)
inline Mesh flat_mesh(const MeshData &d) {
    Mesh m{};
    const int nt = static_cast<int>(d.idx.size() / 3);
    m.triangleCount = nt; m.vertexCount = nt * 3;
    m.vertices = static_cast<float *>(MemAlloc(sizeof(float) * 9 * nt));
    m.normals = static_cast<float *>(MemAlloc(sizeof(float) * 9 * nt));
    for (int t = 0; t < nt; ++t) {
        Vector3 v[3];
        for (int k = 0; k < 3; ++k) { const uint32_t i = d.idx[3 * t + k]; v[k] = {d.pos[3 * i], d.pos[3 * i + 1], d.pos[3 * i + 2]}; }
        const Vector3 n = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(v[1], v[0]), Vector3Subtract(v[2], v[0])));
        for (int k = 0; k < 3; ++k) {
            m.vertices[9 * t + 3 * k] = v[k].x; m.vertices[9 * t + 3 * k + 1] = v[k].y; m.vertices[9 * t + 3 * k + 2] = v[k].z;
            m.normals[9 * t + 3 * k] = n.x; m.normals[9 * t + 3 * k + 1] = n.y; m.normals[9 * t + 3 * k + 2] = n.z;
        }
    }
    UploadMesh(&m, false);
    return m;
}

class Renderer {
public:
    void init(const Robot &R) {
        shader_ = LoadShaderFromMemory(kVS, kFS);
        shader_.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(shader_, "matModel");
        shader_.locs[SHADER_LOC_MATRIX_NORMAL] = GetShaderLocation(shader_, "matNormal");
        viewLoc_ = GetShaderLocation(shader_, "viewPos");
        mat_ = LoadMaterialDefault(); mat_.shader = shader_;
        robot_ = &R;
        for (const auto &p : R.parts) parts_.push_back({flat_mesh(p.mesh), Color{p.r, p.g, p.b, 255}, &p});
        for (const auto &h : R.horns) horns_.push_back(flat_mesh(h));
        cube_ = GenMeshCube(1, 1, 1);
        cyl_ = GenMeshCylinder(1, 1, 40);
        floor_ = GenMeshCube(1, 1, 1);
    }

    void unload() {
        for (auto &g : parts_) UnloadMesh(g.mesh);
        for (auto &h : horns_) UnloadMesh(h);
        UnloadMesh(cube_); UnloadMesh(cyl_); UnloadMesh(floor_); UnloadShader(shader_);
    }

    // world transform of a part for the current view state
    Matrix part_transform(const Part &p, const ViewState &v) const {
        const float k = v.explode;
        Matrix local = MatrixTranslate(p.explode[0] * k, p.explode[1] * k, p.explode[2] * k + (p.laser ? v.laserZ - robot_->beamLo : 0));
        if (p.camTilt) {                                    // tilt about the camera's horizontal axis (y) at its pivot
            const float *pv = robot_->camPivot;
            local = MatrixMultiply(MatrixMultiply(MatrixMultiply(MatrixTranslate(-pv[0], -pv[1], -pv[2]), local),
                                                  MatrixRotateY(-v.tiltDeg * DEG2RAD)), MatrixTranslate(pv[0], pv[1], pv[2]));
        }
        if (p.head) local = MatrixMultiply(local, MatrixRotateZ(v.headDeg * DEG2RAD));
        return MatrixMultiply(local, robot_pose(v));
    }
    static Matrix robot_pose(const ViewState &v) { return MatrixMultiply(MatrixMultiply(MatrixRotateY(v.pitchDeg * DEG2RAD), MatrixRotateZ(v.poseYawDeg * DEG2RAD)), MatrixTranslate(v.poseX, v.poseY, 0)); }

    bool visible(const Part &p, const ViewState &v) const {
        if (p.window && !v.showWindow) return false;
        if (p.hood && !v.showHood) return false;
        return true;
    }

    void draw(const Camera3D &cam, const ViewState &v, const Scene &S) {
        const float vp[3] = {cam.position.x, cam.position.y, cam.position.z};
        SetShaderValue(shader_, viewLoc_, vp, SHADER_UNIFORM_VEC3);
        rlDisableBackfaceCulling();
        draw_world(S);
        std::vector<std::pair<const GpuPart *, Color>> glass;
        const bool hl = v.highlight && !v.highlight->empty();
        for (size_t pi = 0; pi < parts_.size(); ++pi) {
            const auto &g = parts_[pi];
            if (!visible(*g.p, v)) continue;
            Color c = g.col;
            if (hl) {                                          // collision highlight: offenders red (pulsing), the rest faded
                if (pi < v.highlight->size() && (*v.highlight)[pi]) c = ColorLerp(Color{255, 40, 40, 255}, Color{255, 170, 60, 255}, 0.5f - 0.5f * v.pulse);
                else { c.a = 40; glass.push_back({&g, c}); continue; }
            }
            if (g.p->window && g.p->name.rfind("window ring", 0) == 0) { c.a = 77; glass.push_back({&g, c}); continue; }
            if (v.xray && g.p->shell) { c.a = static_cast<unsigned char>(255 * v.opacity); glass.push_back({&g, c}); continue; }
            draw_mesh(g.mesh, c, part_transform(*g.p, v));
        }
        // the servo horn frame for this laser height (head group)
        if (!horns_.empty()) {
            const int i = static_cast<int>(std::lround((v.laserZ - robot_->beamLo) / (robot_->beamHi - robot_->beamLo) * (horns_.size() - 1)));
            const int k = i < 0 ? 0 : i >= static_cast<int>(horns_.size()) ? static_cast<int>(horns_.size()) - 1 : i;
            const bool hornHl = hl && v.highlight->size() > parts_.size() && (*v.highlight)[parts_.size()];
            draw_mesh(horns_[k], hornHl ? Color{255, 40, 40, 255} : hl ? Color{241, 245, 249, 40} : Color{241, 245, 249, 255}, MatrixMultiply(MatrixRotateZ(v.headDeg * DEG2RAD), robot_pose(v)));
        }
        rlDisableDepthMask();                                // see-through last, without writing depth
        for (auto &[g, c] : glass) draw_mesh(g->mesh, c, part_transform(*g->p, v));
        rlEnableDepthMask();
        if (v.box200) {
            rlPushMatrix(); rlTranslatef(v.poseX, v.poseY, 100); rlRotatef(v.poseYawDeg, 0, 0, 1);
            DrawCubeWires({0, 0, 0}, 200, 200, 200, Color{255, 80, 80, 255}); rlPopMatrix();
        }
    }

    // nearest visible part under the mouse
    std::string pick(const Camera3D &cam, const ViewState &v) const {
        const Ray ray = GetScreenToWorldRay(GetMousePosition(), cam);
        float best = 1e30f; std::string name;
        for (const auto &g : parts_) {
            if (!visible(*g.p, v)) continue;
            const RayCollision h = GetRayCollisionMesh(ray, g.mesh, part_transform(*g.p, v));
            if (h.hit && h.distance < best) { best = h.distance; name = g.p->name; }
        }
        return name;
    }

public:
    const Mesh *horn_mesh(const ViewState &v) const { if (horns_.empty()) return nullptr; const int i = static_cast<int>(std::lround((v.laserZ - robot_->beamLo) / (robot_->beamHi - robot_->beamLo) * (horns_.size() - 1))); return &horns_[std::clamp(i, 0, static_cast<int>(horns_.size()) - 1)]; }
    Matrix head_transform(const ViewState &v) const { return MatrixMultiply(MatrixRotateZ(v.headDeg * DEG2RAD), robot_pose(v)); }
    const Part *find(const std::string &n) const { for (const auto &g : parts_) if (g.p->name == n) return g.p; return nullptr; }
    const Mesh *mesh_of(const std::string &n) const { for (const auto &g : parts_) if (g.p->name == n) return &g.mesh; return nullptr; }
private:
    void draw_mesh(const Mesh &m, Color c, Matrix T) { mat_.maps[MATERIAL_MAP_DIFFUSE].color = c; DrawMesh(m, mat_, T); }

    void draw_world(const Scene &S) {
        const auto &fm = mat(S.floorMat);
        draw_mesh(floor_, ColorFromNormalized({fm.r, fm.g, fm.b, 1}), MatrixMultiply(MatrixScale(4000, 4000, 1), MatrixTranslate(400, 300, -0.6f)));
        for (int i = -16; i <= 24; ++i) {                    // 50 mm grid
            DrawLine3D({i * 50.0f, -800, 0.05f}, {i * 50.0f, 1200, 0.05f}, Color{58, 65, 76, 255});
            DrawLine3D({-800, i * 50.0f, 0.05f}, {1200, i * 50.0f, 0.05f}, Color{58, 65, 76, 255});
        }
        float lift = 0.1f;
        for (const auto &p : S.patches) {
            const auto &m = mat(p.mat); lift += 0.05f;
            draw_mesh(cube_, ColorFromNormalized({m.r, m.g, m.b, 1}), MatrixMultiply(MatrixScale(static_cast<float>(2 * p.hx), static_cast<float>(2 * p.hy), 0.2f), MatrixTranslate(static_cast<float>(p.cx), static_cast<float>(p.cy), lift)));
        }
        for (const auto &o : S.objs) {
            if (o.self) continue;                            // the robot's own outline (for the physics) is not drawn
            const auto &m = mat(o.mat); const Color c = ColorFromNormalized({m.r, m.g, m.b, 1});
            const float cx = static_cast<float>(o.cx), cy = static_cast<float>(o.cy), z0 = static_cast<float>(o.z0), z1 = static_cast<float>(o.z1);
            if (o.cyl) draw_mesh(cyl_, c, MatrixMultiply(MatrixMultiply(MatrixScale(static_cast<float>(o.r), z1 - z0, static_cast<float>(o.r)), MatrixRotateX(PI / 2)), MatrixTranslate(cx, cy, z0)));
            else draw_mesh(cube_, c, MatrixMultiply(MatrixMultiply(MatrixScale(static_cast<float>(2 * o.hx), static_cast<float>(2 * o.hy), z1 - z0), MatrixRotateZ(static_cast<float>(o.yaw))),
                                                   MatrixTranslate(cx, cy, (z0 + z1) / 2)));
        }
    }

    Shader shader_{}; Material mat_{}; int viewLoc_ = -1;
    const Robot *robot_ = nullptr;
    std::vector<GpuPart> parts_; std::vector<Mesh> horns_;
    Mesh cube_{}, cyl_{}, floor_{};
};

} // namespace perabots::sim
