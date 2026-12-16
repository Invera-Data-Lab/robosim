-- PeraBots RoboSim: robot simulator GUI (C++23 + raylib), standalone tool. Robots are data packages in robots/<name>/.
-- Use the Makefile (make help). Direct: xmake f -P . -m release -y && xmake -P . -y
-- Windows: MSVC (VS 2022 Build Tools); raylib + nlohmann_json come from xmake's package repo. See README (Windows).
set_project("perabots-robosim")
set_version("0.2.0")
set_languages("c++23")
add_rules("mode.debug", "mode.release")

if is_plat("windows") then
    add_requires("raylib", "nlohmann_json")
    add_defines("_USE_MATH_DEFINES", "NOMINMAX", "WIN32_LEAN_AND_MEAN")
    add_cxflags("/utf-8", "/EHsc", "/permissive-", "/Zc:__cplusplus", {tools = {"cl"}})
else
    set_toolchains("llvm", { sdkdir = "/opt/homebrew/opt/llvm" })
end

target("robosim")
    set_kind("binary")
    set_policy("build.c++.modules", true)
    add_files("src/*.cppm", "src/main.cpp")
    add_includedirs("third_party/pbdp")               -- PBDP: dictionary + codec + the firmware's diagnostic service (copies, make sync)
    if is_plat("windows") then
        add_packages("raylib", "nlohmann_json")
        add_syslinks("ws2_32")
    else
        add_includedirs("/opt/homebrew/include")          -- raylib, raymath, rlgl, nlohmann/json
        add_linkdirs("/opt/homebrew/lib")
        add_links("raylib")
        add_frameworks("Cocoa", "IOKit", "CoreVideo", "OpenGL", "ImageIO", "CoreGraphics")
        add_cxflags("-Wall", "-Wextra", "-Wno-missing-field-initializers")
    end
    set_rundir("$(projectdir)")

-- headless cross-check of the C++ engine vs the JS engine (cad/sim/sim_engine.js), same scenarios
target("engine_check")
    set_kind("binary")
    set_policy("build.c++.modules", true)
    add_files("src/engine.cppm", "src/scene.cppm", "tests/engine_check.cpp")
    if is_plat("windows") then
        add_packages("nlohmann_json")
    else
        add_includedirs("/opt/homebrew/include")
    end
    set_rundir("$(projectdir)")
