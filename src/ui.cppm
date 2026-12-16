module;

#include <algorithm>
#include <cstdio>
#include <raylib.h>
#include <cstdlib>
#include <string>
#include <vector>

export module perabots.ui;

import perabots.phosphor;

export namespace perabots::ui {

// Neutral Carbon / Zinc Professional Dark Mode Palette (Linear / Xcode Dark inspired)
inline constexpr Color kBg      { 13,  14,  17, 255}; // #0D0E11 canvas
inline constexpr Color kCard    { 20,  22,  27, 255}; // #14161B card surface
inline constexpr Color kCardHi  { 28,  31,  38, 255}; // #1C1F26 elevated surface / pills
inline constexpr Color kWell    {  9,  10,  13, 255}; // #090A0D deep media/log well
inline constexpr Color kBorder  { 42,  46,  56, 255}; // #2A2E38 crisp 1px hairline
inline constexpr Color kText    {243, 244, 246, 255}; // #F3F4F6 primary text
inline constexpr Color kMuted   {142, 149, 165, 255}; // #8E95A5 secondary text
inline constexpr Color kAccent  { 37,  99, 235, 255}; // #2563EB refined cobalt blue
inline constexpr Color kAccentH { 59, 130, 246, 255}; // #3B82F6 hover
inline constexpr Color kDanger  {190,  24,  48, 255}; // #BE1830 refined crimson
inline constexpr Color kDangerH {220,  38,  58, 255}; // #DC263A hover
inline constexpr Color kSlate   { 31,  35,  44, 255}; // #1F232C neutral button
inline constexpr Color kSlateH  { 44,  50,  62, 255}; // #2C323E hover

// Phosphor Icons aliases used by the UI
namespace icons {
inline constexpr int kCamera    = ph::kCamera;
inline constexpr int kAperture  = ph::kAperture;
inline constexpr int kVideo     = ph::kVideoCamera;
inline constexpr int kBolt      = ph::kLightning;
inline constexpr int kUsb       = ph::kUsb;
inline constexpr int kWifi      = ph::kWifiHigh;
inline constexpr int kBroadcast = ph::kBroadcast;
inline constexpr int kSdCard    = ph::kHardDrive;
inline constexpr int kPalette   = ph::kPalette;
inline constexpr int kTerminal  = ph::kTerminal;
inline constexpr int kCircle    = ph::kRecord;
inline constexpr int kLeaf      = ph::kLeaf;
inline constexpr int kEye       = ph::kEye;
inline constexpr int kChip      = ph::kCpu;
} // namespace icons

struct Theme {
    Font sans{};
    Font mono{};
    Font icon{};
    bool sans_loaded = false;
    bool mono_loaded = false;
    bool icon_loaded = false;

    void load() {
        // ASCII + degree symbol for sans/mono fonts
        std::vector<int> ascii_cps;
        ascii_cps.reserve(100);
        for (int c = 32; c <= 126; ++c) ascii_cps.push_back(c);
        ascii_cps.push_back(0x00B0);

        const char *sans_path = "/System/Library/Fonts/SFNS.ttf";
        if (!FileExists(sans_path)) sans_path = "C:/Windows/Fonts/segoeui.ttf";   // Windows: Segoe UI
        if (FileExists(sans_path)) {
            sans = LoadFontEx(sans_path, 48, ascii_cps.data(), static_cast<int>(ascii_cps.size()));
            SetTextureFilter(sans.texture, TEXTURE_FILTER_BILINEAR);
            sans_loaded = true;
        } else {
            sans = GetFontDefault();
        }

        const std::string userMono = std::string(std::getenv("HOME") ? std::getenv("HOME") : "") + "/Library/Fonts/JetBrainsMonoNLNerdFont-Regular.ttf";
        const char *mono_candidates[] = {
            userMono.c_str(),                                    // JetBrains Mono NL Nerd Font if installed
            "/System/Library/Fonts/SFNSMono.ttf",
            "C:/Windows/Fonts/consola.ttf",                      // Windows: Consolas
        };
        for (const char *p : mono_candidates) {
            if (FileExists(p)) {
                mono = LoadFontEx(p, 48, ascii_cps.data(), static_cast<int>(ascii_cps.size()));
                SetTextureFilter(mono.texture, TEXTURE_FILTER_BILINEAR);
                mono_loaded = true;
                break;
            }
        }
        if (!mono_loaded) mono = GetFontDefault();

        // Phosphor Icons TTF (loaded at 64 px for razor-sharp vector icons on Retina!)
        std::vector<int> icon_cps{
            ph::kAperture, ph::kBroadcast, ph::kCamera, ph::kCircle, ph::kEye, ph::kFloppyDisk,
            ph::kHardDrive, ph::kLeaf, ph::kLightning, ph::kRecord, ph::kTerminal,
            ph::kVideoCamera, ph::kWifiHigh, ph::kCpu, ph::kPalette, ph::kUsb, ph::kMemory
        };
        const char *icon_candidates[] = {
            "assets/fonts/Phosphor.ttf",
        };
        for (const char *p : icon_candidates) {
            if (FileExists(p)) {
                icon = LoadFontEx(p, 64, icon_cps.data(), static_cast<int>(icon_cps.size()));
                SetTextureFilter(icon.texture, TEXTURE_FILTER_BILINEAR);
                icon_loaded = true;
                break;
            }
        }
        if (!icon_loaded) icon = GetFontDefault();
    }

    void unload() {
        if (sans_loaded) UnloadFont(sans);
        if (mono_loaded) UnloadFont(mono);
        if (icon_loaded) UnloadFont(icon);
        sans_loaded = mono_loaded = icon_loaded = false;
    }
};

void draw_text(const Font &f, const char *txt, float x, float y, float size, Color c) {
    DrawTextEx(f, txt, {x, y}, size, 0.3f, c);
}

void draw_icon(const Theme &th, int codepoint, float x, float y, float size, Color c) {
    DrawTextCodepoint(th.icon, codepoint, {x, y}, size, c);
}

void draw_card(Rectangle r) {
    DrawRectangleRounded(r, 0.03f, 10, kCard);
    DrawRectangleRoundedLinesEx(r, 0.03f, 10, 1.2f, kBorder);
}

bool draw_button(const Theme &th, Rectangle r, int icon_cp, const char *label, Color base, Color hover) {
    const Vector2 mouse = GetMousePosition();
    const bool over = CheckCollisionPointRec(mouse, r);
    const bool clicked = over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);

    DrawRectangleRounded(r, 0.22f, 10, over ? hover : base);
    DrawRectangleRoundedLinesEx(r, 0.22f, 10, 1.0f, ColorAlpha(WHITE, over ? 0.28f : 0.12f));

    const float font_sz = 16.0f;
    const float icon_sz = 18.0f;
    const Vector2 ts = MeasureTextEx(th.sans, label, font_sz, 0.3f);
    const float total_w = icon_sz + 8.0f + ts.x;
    const float sx = r.x + (r.width - total_w) * 0.5f;
    const float iy = r.y + (r.height - icon_sz) * 0.5f;
    const float ty = r.y + (r.height - ts.y) * 0.5f;

    draw_icon(th, icon_cp, sx, iy, icon_sz, WHITE);
    draw_text(th.sans, label, sx + icon_sz + 8.0f, ty, font_sz, WHITE);
    return clicked;
}

// ---------------------------------------------------------------------------------------------
// Dropdown (immediate-mode, raylib). Two calls per frame:
//   1) dropdown_header(...) where the control sits in the layout (toggles open on click)
//   2) dropdown_list(...) AFTER everything else is drawn, so the open list paints on top;
//      returns the picked index (or -1). Clicking outside closes it. Only one open at a time.
// ---------------------------------------------------------------------------------------------
struct Dropdown {
    bool      open = false;
    bool      up   = false; // Open upward (bottom-row controls) instead of downward
    Rectangle head{};
};

inline Dropdown *g_open_dropdown = nullptr;

inline void draw_caret(float cx, float cy, bool up, Color c) {
    if (up) DrawTriangle({cx - 4.5f, cy + 2.5f}, {cx + 4.5f, cy + 2.5f}, {cx, cy - 2.5f}, c);
    else    DrawTriangle({cx - 4.5f, cy - 2.5f}, {cx, cy + 2.5f}, {cx + 4.5f, cy - 2.5f}, c);
}

void dropdown_header(const Theme &th, Dropdown &dd, Rectangle r, int icon_cp,
                     const char *label, float font_sz = 15.0f) {
    dd.head = r;
    const bool over = CheckCollisionPointRec(GetMousePosition(), r);
    if (over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        dd.open = !dd.open;
        if (dd.open) {
            if (g_open_dropdown && g_open_dropdown != &dd) g_open_dropdown->open = false;
            g_open_dropdown = &dd;
        }
    }
    const float rnd = (r.height <= 30.0f) ? 0.45f : 0.22f;
    DrawRectangleRounded(r, rnd, 10, (over || dd.open) ? kSlateH : kSlate);
    DrawRectangleRoundedLinesEx(r, rnd, 10, dd.open ? 1.6f : 1.0f,
                                dd.open ? Color{56, 189, 248, 255} : ColorAlpha(WHITE, over ? 0.28f : 0.12f));

    const float icon_sz = font_sz + 2.0f;
    const Vector2 ts = MeasureTextEx(th.sans, label, font_sz, 0.3f);
    const float caret_w = 16.0f;
    const float total_w = icon_sz + 7.0f + ts.x + caret_w;
    const float sx = r.x + (r.width - total_w) * 0.5f;
    draw_icon(th, icon_cp, sx, r.y + (r.height - icon_sz) * 0.5f, icon_sz, kText);
    draw_text(th.sans, label, sx + icon_sz + 7.0f, r.y + (r.height - ts.y) * 0.5f, font_sz, kText);
    draw_caret(sx + icon_sz + 7.0f + ts.x + caret_w * 0.6f, r.y + r.height * 0.5f, dd.open ? !dd.up : dd.up, kMuted);
}

int dropdown_list(const Theme &th, Dropdown &dd, const char *const *items, int n, int current) {
    if (!dd.open || n <= 0) return -1;
    constexpr float kRowH = 30.0f;
    const float list_h = kRowH * static_cast<float>(n) + 8.0f;
    const Rectangle list{dd.head.x, dd.up ? (dd.head.y - list_h - 4.0f) : (dd.head.y + dd.head.height + 4.0f),
                         dd.head.width, list_h};

    const Vector2 m = GetMousePosition();
    int picked = -1;
    DrawRectangleRounded({list.x + 2.0f, list.y + 3.0f, list.width, list.height}, 0.10f, 8, ColorAlpha(BLACK, 0.45f));
    DrawRectangleRounded(list, 0.10f, 8, kCardHi);
    DrawRectangleRoundedLinesEx(list, 0.10f, 8, 1.2f, kBorder);
    for (int i = 0; i < n; ++i) {
        const Rectangle row{list.x + 4.0f, list.y + 4.0f + kRowH * static_cast<float>(i), list.width - 8.0f, kRowH};
        const bool hov = CheckCollisionPointRec(m, row);
        if (hov) DrawRectangleRounded(row, 0.25f, 6, kSlateH);
        const bool sel = (i == current);
        if (sel) DrawRectangleRounded({row.x + 3.0f, row.y + 8.0f, 3.0f, row.height - 16.0f}, 1.0f, 4, {56, 189, 248, 255});
        const Vector2 ts = MeasureTextEx(th.sans, items[i], 14.5f, 0.3f);
        draw_text(th.sans, items[i], row.x + 14.0f, row.y + (row.height - ts.y) * 0.5f, 14.5f,
                  sel ? Color{56, 189, 248, 255} : kText);
        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) picked = i;
    }

    if (picked >= 0 ||
        (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !CheckCollisionPointRec(m, list) && !CheckCollisionPointRec(m, dd.head)) ||
        IsKeyPressed(KEY_ESCAPE)) {
        dd.open = false;
        if (g_open_dropdown == &dd) g_open_dropdown = nullptr;
    }
    return picked;
}

void draw_progress_bar(const Theme &th, Rectangle r, const char *label, float pct, Color fill) {
    char val_buf[24];
    std::snprintf(val_buf, sizeof(val_buf), "%.1f%%", pct);

    draw_text(th.sans, label, r.x, r.y, 14.5f, kText);
    const Vector2 vs = MeasureTextEx(th.mono, val_buf, 14.0f, 0.3f);
    draw_text(th.mono, val_buf, r.x + r.width - vs.x, r.y + 1.0f, 14.0f, kText);

    Rectangle track{r.x, r.y + 21.0f, r.width, 8.0f};
    DrawRectangleRounded(track, 0.5f, 8, kCardHi);
    const float frac = std::clamp(pct / 100.0f, 0.0f, 1.0f);
    if (frac > 0.005f) {
        Rectangle bar{track.x, track.y, track.width * frac, track.height};
        DrawRectangleRounded(bar, 0.5f, 8, fill);
    }
}

void draw_stage_badge(const Theme &th, Rectangle r, const std::string &stage) {
    Color bg = kSlate;
    Color fg = kText;
    Color border = kBorder;
    int ic = icons::kEye;

    if (stage.find("RED") != std::string::npos) {
        bg = {127, 29, 29, 255}; fg = {254, 202, 202, 255}; border = {239, 68, 68, 180}; ic = icons::kCircle;
    } else if (stage.find("YELLOW") != std::string::npos) {
        bg = {113, 63, 18, 255}; fg = {254, 240, 138, 255}; border = {234, 179, 8, 180}; ic = icons::kCircle;
    } else if (stage.find("GREEN") != std::string::npos) {
        bg = { 20, 83, 45, 255}; fg = {187, 247, 208, 255}; border = {34, 197, 94, 180}; ic = icons::kLeaf;
    } else if (stage.find("BLUE") != std::string::npos) {
        bg = { 30,  58, 138, 255}; fg = {191, 219, 254, 255}; border = {59, 130, 246, 180}; ic = icons::kCircle;
    } else if (stage.find("DARK") != std::string::npos) {
        bg = { 49, 46, 129, 255}; fg = {199, 210, 254, 255}; border = {99, 102, 241, 180}; ic = icons::kCircle;
    }

    std::string clean = stage;
    std::replace(clean.begin(), clean.end(), '_', ' ');

    DrawRectangleRounded(r, 0.22f, 10, bg);
    DrawRectangleRoundedLinesEx(r, 0.22f, 10, 1.2f, border);

    const float font_sz = 18.0f;
    const float icon_sz = 18.0f;
    const Vector2 ts = MeasureTextEx(th.sans, clean.c_str(), font_sz, 0.3f);
    const float total_w = icon_sz + 10.0f + ts.x;
    const float sx = r.x + (r.width - total_w) * 0.5f;

    draw_icon(th, ic, sx, r.y + (r.height - icon_sz) * 0.5f, icon_sz, fg);
    draw_text(th.sans, clean.c_str(), sx + icon_sz + 10.0f, r.y + (r.height - ts.y) * 0.5f, font_sz, fg);
}

void draw_roi_overlay(const Theme &th, Rectangle cam_rect) {
    Rectangle roi{
        cam_rect.x + cam_rect.width * 0.25f,
        cam_rect.y + cam_rect.height * 0.25f,
        cam_rect.width * 0.50f,
        cam_rect.height * 0.50f
    };
    DrawRectangleLinesEx(roi, 2.0f, {56, 189, 248, 235});
    Rectangle tag{roi.x, roi.y - 24.0f, 118.0f, 22.0f};
    DrawRectangleRounded(tag, 0.25f, 6, {2, 132, 199, 230});
    draw_text(th.sans, "Maturity ROI", tag.x + 10.0f, tag.y + 3.0f, 14.0f, WHITE);
}

} // namespace perabots::ui
