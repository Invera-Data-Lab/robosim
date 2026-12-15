// Part-vs-part collision check for the robot model (closed triangle meshes, world coordinates, mm).
// Method: sample each part's surface (vertices, centroids, a barycentric grid ~spacing apart) inside the pair's overlap box,
// and count the samples that are strictly INSIDE the other part (ray parity along +x) and farther than `tol` from its
// surface (so flush contact / touching faces do not count). Depth = distance to the other surface along x (estimate).
// Pairs whose groups may touch (robot.json "contactsAllowed", from the CAD audit) and parts of the same group are skipped.
module;

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <utility>
#include <vector>

export module perabots.sim.collide;

export namespace perabots::sim {

using Tri = std::array<float, 9>;

struct CollisionHit { int a = -1, b = -1; int points = 0; float depth = 0; std::array<float, 3> where{}; };

class CollisionChecker {
public:
    float tol = 0.3f, spacing = 1.5f; int minPoints = 3;

    // tris[i] = world triangles of part i; group[i] = its audit group; allowed = group pairs that may touch
    std::vector<CollisionHit> run(const std::vector<std::vector<Tri>> &tris, const std::vector<std::string> &group,
                                  const std::set<std::pair<std::string, std::string>> &allowed) {
        const int n = static_cast<int>(tris.size());
        meshes_.assign(n, {});
        for (int i = 0; i < n; ++i) build(meshes_[i], tris[i]);
        std::vector<CollisionHit> out;
        for (int a = 0; a < n; ++a) for (int b = a + 1; b < n; ++b) {
            const auto &A = meshes_[a], &B = meshes_[b];
            if (A.tris.empty() || B.tris.empty() || group[a] == group[b]) continue;
            if (allowed.count({group[a], group[b]}) || allowed.count({group[b], group[a]})) continue;
            float lo[3], hi[3]; bool ov = true;
            for (int k = 0; k < 3; ++k) { lo[k] = std::max(A.lo[k], B.lo[k]) - tol; hi[k] = std::min(A.hi[k], B.hi[k]) + tol; if (lo[k] > hi[k]) ov = false; }
            if (!ov) continue;
            CollisionHit h; h.a = a; h.b = b;
            probe(A, B, lo, hi, h); probe(B, A, lo, hi, h);
            if (h.points >= minPoints) out.push_back(h);
        }
        std::sort(out.begin(), out.end(), [](const CollisionHit &x, const CollisionHit &y) { return x.points > y.points; });
        return out;
    }

private:
    struct Mesh {
        std::vector<Tri> tris; float lo[3]{1e30f, 1e30f, 1e30f}, hi[3]{-1e30f, -1e30f, -1e30f};
        float cell = 2.0f; int ny = 0, nz = 0, gx = 0, gy = 0, gz = 0;
        std::vector<std::vector<int>> yz, g3;          // 2D (y,z) buckets for the +x parity ray; 3D buckets for the proximity test
    };
    std::vector<Mesh> meshes_;

    static void build(Mesh &m, const std::vector<Tri> &t) {
        m.tris = t; if (t.empty()) return;
        for (const auto &tr : t) for (int v = 0; v < 3; ++v) for (int k = 0; k < 3; ++k) { m.lo[k] = std::min(m.lo[k], tr[3 * v + k]); m.hi[k] = std::max(m.hi[k], tr[3 * v + k]); }
        const float ext = std::max({m.hi[0] - m.lo[0], m.hi[1] - m.lo[1], m.hi[2] - m.lo[2]});
        m.cell = std::max(1.0f, ext / 64.0f);
        m.ny = static_cast<int>((m.hi[1] - m.lo[1]) / m.cell) + 1; m.nz = static_cast<int>((m.hi[2] - m.lo[2]) / m.cell) + 1;
        m.gx = static_cast<int>((m.hi[0] - m.lo[0]) / m.cell) + 1; m.gy = m.ny; m.gz = m.nz;
        m.yz.assign(static_cast<size_t>(m.ny) * m.nz, {}); m.g3.assign(static_cast<size_t>(m.gx) * m.gy * m.gz, {});
        for (int i = 0; i < static_cast<int>(t.size()); ++i) {
            float l[3], h[3]; for (int k = 0; k < 3; ++k) { l[k] = std::min({t[i][k], t[i][3 + k], t[i][6 + k]}); h[k] = std::max({t[i][k], t[i][3 + k], t[i][6 + k]}); }
            int a[3], b[3]; for (int k = 0; k < 3; ++k) { a[k] = static_cast<int>((l[k] - m.lo[k]) / m.cell); b[k] = static_cast<int>((h[k] - m.lo[k]) / m.cell); }
            for (int y = a[1]; y <= b[1]; ++y) for (int z = a[2]; z <= b[2]; ++z) {
                m.yz[static_cast<size_t>(y) * m.nz + z].push_back(i);
                for (int x = a[0]; x <= b[0]; ++x) m.g3[(static_cast<size_t>(x) * m.gy + y) * m.gz + z].push_back(i);
            }
        }
    }
    // point strictly inside (parity of +x ray crossings); also returns the nearest crossing distance along x
    static bool inside(const Mesh &m, float px, float py, float pz, float &dx) {
        py += 1.37e-4f; pz += 2.91e-4f;                                   // off any edge / vertex
        if (px < m.lo[0] || px > m.hi[0] || py < m.lo[1] || py > m.hi[1] || pz < m.lo[2] || pz > m.hi[2]) return false;
        const int y = std::min(m.ny - 1, static_cast<int>((py - m.lo[1]) / m.cell)), z = std::min(m.nz - 1, static_cast<int>((pz - m.lo[2]) / m.cell));
        int cnt = 0; dx = 1e30f;
        for (int i : m.yz[static_cast<size_t>(y) * m.nz + z]) {
            const auto &t = m.tris[i];
            const float y0 = t[1], z0 = t[2], y1 = t[4], z1 = t[5], y2 = t[7], z2 = t[8];
            const float d = (y1 - y0) * (z2 - z0) - (y2 - y0) * (z1 - z0); if (std::fabs(d) < 1e-12f) continue;
            const float u = ((py - y0) * (z2 - z0) - (y2 - y0) * (pz - z0)) / d, v = ((y1 - y0) * (pz - z0) - (py - y0) * (z1 - z0)) / d;
            if (u < 0 || v < 0 || u + v > 1) continue;
            const float x = t[0] + u * (t[3] - t[0]) + v * (t[6] - t[0]);
            if (x > px) ++cnt;
            dx = std::min(dx, std::fabs(x - px));
        }
        return cnt & 1;
    }
    static float seg_dist2(const float *p, const float *a, const float *b) {
        float ab[3], ap[3]; for (int k = 0; k < 3; ++k) { ab[k] = b[k] - a[k]; ap[k] = p[k] - a[k]; }
        const float L = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]; const float t = L > 0 ? std::clamp((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / L, 0.0f, 1.0f) : 0;
        float d = 0; for (int k = 0; k < 3; ++k) { const float q = ap[k] - t * ab[k]; d += q * q; } return d;
    }
    static float tri_dist2(const float *p, const Tri &t) {                // squared distance point - triangle
        const float *a = &t[0], *b = &t[3], *c = &t[6];
        float e0[3], e1[3], n[3]; for (int k = 0; k < 3; ++k) { e0[k] = b[k] - a[k]; e1[k] = c[k] - a[k]; }
        n[0] = e0[1] * e1[2] - e0[2] * e1[1]; n[1] = e0[2] * e1[0] - e0[0] * e1[2]; n[2] = e0[0] * e1[1] - e0[1] * e1[0];
        const float nn = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
        if (nn > 1e-20f) {
            const float s = ((p[0] - a[0]) * n[0] + (p[1] - a[1]) * n[1] + (p[2] - a[2]) * n[2]) / nn;
            float q[3]; for (int k = 0; k < 3; ++k) q[k] = p[k] - s * n[k];
            auto side = [&](const float *u, const float *v) { float x[3], y[3]; for (int k = 0; k < 3; ++k) { x[k] = v[k] - u[k]; y[k] = q[k] - u[k]; }
                return (x[1] * y[2] - x[2] * y[1]) * n[0] + (x[2] * y[0] - x[0] * y[2]) * n[1] + (x[0] * y[1] - x[1] * y[0]) * n[2]; };
            if (side(a, b) >= 0 && side(b, c) >= 0 && side(c, a) >= 0) return s * s * nn;
        }
        return std::min({seg_dist2(p, a, b), seg_dist2(p, b, c), seg_dist2(p, c, a)});
    }
    bool near_surface(const Mesh &m, const float *p) const {
        const int cx = static_cast<int>((p[0] - m.lo[0]) / m.cell), cy = static_cast<int>((p[1] - m.lo[1]) / m.cell), cz = static_cast<int>((p[2] - m.lo[2]) / m.cell);
        const float t2 = tol * tol;
        for (int x = cx - 1; x <= cx + 1; ++x) for (int y = cy - 1; y <= cy + 1; ++y) for (int z = cz - 1; z <= cz + 1; ++z) {
            if (x < 0 || y < 0 || z < 0 || x >= m.gx || y >= m.gy || z >= m.gz) continue;
            for (int i : m.g3[(static_cast<size_t>(x) * m.gy + y) * m.gz + z]) if (tri_dist2(p, m.tris[i]) < t2) return true;
        }
        return false;
    }
    void probe(const Mesh &A, const Mesh &B, const float *lo, const float *hi, CollisionHit &h) const {
        auto test = [&](float x, float y, float z) {
            if (x < lo[0] || x > hi[0] || y < lo[1] || y > hi[1] || z < lo[2] || z > hi[2]) return;
            float dx; const float p[3] = {x, y, z};
            if (!inside(B, x, y, z, dx) || near_surface(B, p)) return;
            if (h.points == 0 || dx > h.depth) { h.depth = std::min(dx, 50.0f); h.where = {x, y, z}; }
            ++h.points;
        };
        for (const auto &t : A.tris) {
            float l[3], u[3]; for (int k = 0; k < 3; ++k) { l[k] = std::min({t[k], t[3 + k], t[6 + k]}); u[k] = std::max({t[k], t[3 + k], t[6 + k]}); }
            if (u[0] < lo[0] || l[0] > hi[0] || u[1] < lo[1] || l[1] > hi[1] || u[2] < lo[2] || l[2] > hi[2]) continue;
            float e = 0; for (int s = 0; s < 3; ++s) { const int a = 3 * s, b = 3 * ((s + 1) % 3); e = std::max(e, std::hypot(t[b] - t[a], t[b + 1] - t[a + 1], t[b + 2] - t[a + 2])); }
            const int nsub = std::clamp(static_cast<int>(std::ceil(e / spacing)), 1, 24);
            for (int i = 0; i <= nsub; ++i) for (int j = 0; j <= nsub - i; ++j) {
                const float a = static_cast<float>(i) / nsub, b = static_cast<float>(j) / nsub, c = 1 - a - b;
                test(c * t[0] + a * t[3] + b * t[6], c * t[1] + a * t[4] + b * t[7], c * t[2] + a * t[5] + b * t[8]);
            }
        }
    }
};

} // namespace perabots::sim
