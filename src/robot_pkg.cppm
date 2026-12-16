// Robot package loader. A package is a folder robots/<name>/ with robot.json and the meshes:
//   * parts.bin (float32 xyz + uint32 triangles, written by a CAD exporter; parts give vOff/vCount/iOff/iCount), and/or
//   * ordinary model files per part: "file": "parts/base.stl" (STL binary/ASCII, OBJ, glTF, GLB), with the package's
//     "meshes": {"scale": 1, "up": "z"} (scale to mm; "up": "y" for y-up exports).
// Units mm, z up, x forward. See README.md for the full schema.
module;

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <raylib.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

export module perabots.sim.robot;

export namespace perabots::sim {

struct MeshData { std::vector<float> pos; std::vector<uint32_t> idx; };

struct Part {
    std::string name, group;            // group: collision-audit group (parts of one group / allowed group pairs may touch)
    uint8_t r = 128, g = 128, b = 128;
    bool head = false, laser = false, camTilt = false, shell = false, window = false, hood = false;
    float explode[3]{};
    MeshData mesh;
};

struct FootBox { bool cyl = false; float cx = 0, cy = 0, hx = 0, hy = 0, r = 0, z0 = 0, z1 = 0; std::string name; };

struct Robot {
    std::string name, dir;
    std::vector<Part> parts;
    std::vector<MeshData> horns;
    float beamLo = 0, beamHi = 0, moduleZ = 0, optZ = 0, gearRatio = 2.0f, maxRevPerS = 3.0f;
    float winRi = 0, winRo = 0, winZ0 = 0, winZ1 = 0;
    float camPivot[3]{}, camLens[3]{}, camTiltMax = 25, camHfov = 60;
    std::vector<FootBox> footprint;
    std::vector<std::pair<std::string, std::string>> contactsAllowed;
    std::string rawJson;                // robot.json text (a json member here trips MSVC's module support; parse it where needed)
};

inline void hex_color(const std::string &h, uint8_t &r, uint8_t &g, uint8_t &b) {
    if (h.size() == 7 && h[0] == '#') {
        r = static_cast<uint8_t>(std::stoi(h.substr(1, 2), nullptr, 16));
        g = static_cast<uint8_t>(std::stoi(h.substr(3, 2), nullptr, 16));
        b = static_cast<uint8_t>(std::stoi(h.substr(5, 2), nullptr, 16));
    }
}

inline MeshData slice(const std::vector<char> &bin, const nlohmann::json &j) {
    MeshData m;
    const size_t vo = j.at("vOff"), vc = j.at("vCount"), io = j.at("iOff"), ic = j.at("iCount");
    if (vo + vc * 12 > bin.size() || io + ic * 4 > bin.size()) throw std::runtime_error("parts.bin too short");
    m.pos.resize(vc * 3); std::memcpy(m.pos.data(), bin.data() + vo, vc * 12);
    m.idx.resize(ic);     std::memcpy(m.idx.data(), bin.data() + io, ic * 4);
    return m;
}

// STL (binary or ASCII) -> triangle soup
inline MeshData load_stl(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<char> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    MeshData m;
    auto push = [&](float x, float y, float z) { m.pos.push_back(x); m.pos.push_back(y); m.pos.push_back(z); m.idx.push_back(static_cast<uint32_t>(m.idx.size())); };
    if (d.size() >= 84) {
        uint32_t n; std::memcpy(&n, d.data() + 80, 4);
        if (84 + static_cast<size_t>(n) * 50 == d.size()) {               // binary
            for (uint32_t t = 0; t < n; ++t) { const char *p = d.data() + 84 + t * 50 + 12; float v[9]; std::memcpy(v, p, 36); for (int k = 0; k < 3; ++k) push(v[3 * k], v[3 * k + 1], v[3 * k + 2]); }
            return m;
        }
    }
    std::istringstream s(std::string(d.begin(), d.end())); std::string w;       // ASCII
    while (s >> w) if (w == "vertex") { float x, y, z; s >> x >> y >> z; push(x, y, z); }
    if (m.idx.size() % 3) throw std::runtime_error("bad STL " + path);
    return m;
}

// OBJ / glTF / GLB / IQM via raylib (all meshes of the model merged)
inline MeshData load_model_file(const std::string &path) {
    Model mdl = LoadModel(path.c_str());
    if (mdl.meshCount <= 0) throw std::runtime_error("cannot load " + path);
    MeshData m;
    for (int i = 0; i < mdl.meshCount; ++i) {
        const Mesh &me = mdl.meshes[i]; const uint32_t base = static_cast<uint32_t>(m.pos.size() / 3);
        m.pos.insert(m.pos.end(), me.vertices, me.vertices + me.vertexCount * 3);
        if (me.indices) for (int k = 0; k < me.triangleCount * 3; ++k) m.idx.push_back(base + me.indices[k]);
        else for (int k = 0; k < me.vertexCount; ++k) m.idx.push_back(base + k);
    }
    UnloadModel(mdl);
    return m;
}

inline MeshData load_mesh_file(const std::string &path, float scale, bool yUp) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    MeshData m = ext == ".stl" ? load_stl(path) : load_model_file(path);
    for (size_t i = 0; i < m.pos.size(); i += 3) {
        float x = m.pos[i] * scale, y = m.pos[i + 1] * scale, z = m.pos[i + 2] * scale;
        if (yUp) { const float t = y; y = -z; z = t; }                    // y-up file -> z-up world
        m.pos[i] = x; m.pos[i + 1] = y; m.pos[i + 2] = z;
    }
    return m;
}

// robot packages under a folder: every sub-folder with a robot.json
std::vector<std::string> list_robots(const std::string &root) {
    std::vector<std::string> out;
    std::error_code ec;
    for (const auto &e : std::filesystem::directory_iterator(root, ec))
        if (e.is_directory() && std::filesystem::exists(e.path() / "robot.json")) out.push_back(e.path().string());
    std::sort(out.begin(), out.end());
    return out;
}

Robot load_robot(const std::string &dir) {
    Robot R; R.dir = dir;
    std::ifstream jf(dir + "/robot.json");
    if (!jf) throw std::runtime_error("cannot open " + dir + "/robot.json");
    R.rawJson.assign(std::istreambuf_iterator<char>(jf), std::istreambuf_iterator<char>());
    const auto J = nlohmann::json::parse(R.rawJson);
    for (const char *k : {"parts", "lidar", "camera", "sensors", "footprint", "optics"})
        if (!J.contains(k)) throw std::runtime_error(std::string("robot.json has no \"") + k + "\" section (see README.md)");
    std::vector<char> bin;
    if (std::ifstream bf(dir + "/parts.bin", std::ios::binary); bf) bin.assign((std::istreambuf_iterator<char>(bf)), std::istreambuf_iterator<char>());
    const float scale = J.contains("meshes") ? J["meshes"].value("scale", 1.0f) : 1.0f;
    const bool yUp = J.contains("meshes") && J["meshes"].value("up", "z") == "y";
    R.name = J.value("name", std::filesystem::path(dir).filename().string());
    for (const auto &p : J.at("parts")) {
        Part P; P.name = p.at("name"); P.group = p.value("group", P.name);
        hex_color(p.value("color", "#888888"), P.r, P.g, P.b);
        P.head = p.value("head", false); P.laser = p.value("laser", false); P.camTilt = p.value("camTilt", false);
        P.shell = p.value("shell", false); P.window = p.value("window", false); P.hood = p.value("hood", false);
        if (p.contains("explode")) for (int k = 0; k < 3; ++k) P.explode[k] = p["explode"][k];
        P.mesh = p.contains("file") ? load_mesh_file(dir + "/" + p["file"].get<std::string>(), p.value("scale", scale), yUp) : slice(bin, p);
        if (p.contains("offset")) for (size_t i = 0; i < P.mesh.pos.size(); i += 3) for (int k = 0; k < 3; ++k) P.mesh.pos[i + k] += p["offset"][k].get<float>();
        R.parts.push_back(std::move(P));
    }
    if (J.contains("horns")) for (const auto &h : J["horns"]) R.horns.push_back(slice(bin, h));
    const auto &L = J.at("lidar");
    R.beamLo = L.at("beamLo"); R.beamHi = L.at("beamHi"); R.moduleZ = L.at("moduleZ"); R.optZ = L.at("optZ");
    R.gearRatio = L.value("gearRatio", 2.0f); R.maxRevPerS = L.value("maxRevPerS", 3.0f);
    if (L.contains("window")) { const auto &W = L["window"]; R.winRi = W.at("ri"); R.winRo = W.at("ro"); R.winZ0 = W.at("z0"); R.winZ1 = W.at("z1"); }
    const auto &C = J.at("camera");
    for (int k = 0; k < 3; ++k) { R.camPivot[k] = C.at("pivot")[k]; R.camLens[k] = C.at("lens")[k]; }
    R.camTiltMax = C.value("tiltMaxDeg", 25.0f); R.camHfov = C.value("hfovDeg", 60.0f);
    if (J.contains("contactsAllowed")) for (const auto &c : J["contactsAllowed"]) R.contactsAllowed.push_back({c[0], c[1]});
    for (const auto &f : J.at("footprint")) {
        FootBox b; b.cyl = f.value("cyl", false); b.cx = f.at("cx"); b.cy = f.at("cy");
        b.hx = f.value("hx", 0.0f); b.hy = f.value("hy", 0.0f); b.r = f.value("r", 0.0f); b.z0 = f.at("z0"); b.z1 = f.at("z1"); b.name = f.value("name", "");
        R.footprint.push_back(b);
    }
    return R;
}

} // namespace perabots::sim
