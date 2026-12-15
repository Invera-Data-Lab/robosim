// Panel widgets in the studio's style (perabots.ui theme): sections, notes, sliders, checkboxes, buttons, segmented choices,
// dropdown selects (list drawn on top at the end of the frame), and a scrolling panel. Clicks under an open list are blocked.
module;

#include <algorithm>
#include <cstdio>
#include <raylib.h>
#include <string>
#include <vector>

export module perabots.sim.widgets;

import perabots.ui;

export namespace perabots::sim::w {

namespace ui = perabots::ui;

struct Layout { float x, y, w; };

inline const void *g_active = nullptr;              // slider being dragged
inline const void *g_open = nullptr;                // open dropdown (identified by its value pointer)
inline Rectangle g_listRect{};                      // where the open list is drawn
inline bool g_block = false;                        // the mouse is over the open list: other widgets ignore clicks
struct Pending { int *value; std::vector<std::string> items; Rectangle head; bool changed = false; };
inline Pending g_pending{nullptr, {}, {}};
inline const void *g_changed = nullptr;             // the dropdown whose value was chosen last frame

inline bool clicked(Rectangle r) { return !g_block && CheckCollisionPointRec(GetMousePosition(), r) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT); }

// call at the start of each frame
void begin_frame() { g_block = g_open && CheckCollisionPointRec(GetMousePosition(), g_listRect); g_pending.value = nullptr; }

void section(const ui::Theme &th, Layout &L, const char *title) {
    L.y += 10; ui::draw_text(th.sans, title, L.x, L.y, 13, Color{255, 122, 0, 255}); L.y += 22;
}
void note(const ui::Theme &th, Layout &L, const std::string &text, Color c = ui::kMuted) {
    ui::draw_text(th.sans, text.c_str(), L.x, L.y, 12, c); L.y += 17;
}

bool checkbox(const ui::Theme &th, Layout &L, const char *label, bool &v) {
    const Rectangle row{L.x, L.y, L.w, 22}, box{L.x + L.w - 18, L.y + 3, 16, 16};
    const bool over = !g_block && CheckCollisionPointRec(GetMousePosition(), row);
    bool changed = false;
    if (clicked(row)) { v = !v; changed = true; }
    ui::draw_text(th.sans, label, L.x, L.y + 3, 14, ui::kText);
    DrawRectangleRounded(box, 0.3f, 6, v ? ui::kAccent : ui::kSlate);
    DrawRectangleRoundedLinesEx(box, 0.3f, 6, 1.0f, ColorAlpha(WHITE, over ? 0.35f : 0.15f));
    if (v) { DrawLineEx({box.x + 4, box.y + 8}, {box.x + 7, box.y + 12}, 2, WHITE); DrawLineEx({box.x + 7, box.y + 12}, {box.x + 12, box.y + 4}, 2, WHITE); }
    L.y += 26; return changed;
}

// returns true while the value changes; 'released' (optional) is set when the drag ends
bool slider(const ui::Theme &th, Layout &L, const char *label, float &v, float lo, float hi, const char *fmt, bool *released = nullptr) {
    char val[64]; std::snprintf(val, sizeof val, fmt, v);
    ui::draw_text(th.sans, label, L.x, L.y, 14, ui::kText);
    const Vector2 vs = MeasureTextEx(th.sans, val, 13, 0.3f);
    ui::draw_text(th.sans, val, L.x + L.w - vs.x, L.y + 1, 13, ui::kMuted);
    const Rectangle track{L.x, L.y + 22, L.w, 6}, hit{L.x - 4, L.y + 14, L.w + 8, 22};
    const Vector2 m = GetMousePosition();
    if (clicked(hit)) g_active = &v;
    if (released) *released = false;
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT) && g_active == &v) { g_active = nullptr; if (released) *released = true; }
    bool changed = false;
    if (g_active == &v) { const float t = std::clamp((m.x - track.x) / track.width, 0.0f, 1.0f), nv = lo + t * (hi - lo); changed = nv != v; v = nv; }
    const float t = hi > lo ? std::clamp((v - lo) / (hi - lo), 0.0f, 1.0f) : 0;
    DrawRectangleRounded(track, 1.0f, 6, ui::kSlate);
    DrawRectangleRounded({track.x, track.y, track.width * t, track.height}, 1.0f, 6, ui::kAccent);
    DrawCircleV({track.x + track.width * t, track.y + 3}, g_active == &v ? 8.0f : 7.0f, ui::kText);
    L.y += 40; return changed;
}

bool button(const ui::Theme &th, Rectangle r, const char *label, bool on = false) {
    const bool over = !g_block && CheckCollisionPointRec(GetMousePosition(), r);
    DrawRectangleRounded(r, 0.3f, 8, on ? Color{255, 122, 0, 255} : over ? ui::kSlateH : ui::kSlate);
    DrawRectangleRoundedLinesEx(r, 0.3f, 8, 1.0f, ColorAlpha(WHITE, over ? 0.3f : 0.12f));
    const Vector2 ts = MeasureTextEx(th.sans, label, 13, 0.3f);
    ui::draw_text(th.sans, label, r.x + (r.width - ts.x) / 2, r.y + (r.height - ts.y) / 2, 13, on ? Color{21, 24, 29, 255} : ui::kText);
    return clicked(r);
}

int segmented(const ui::Theme &th, Layout &L, const std::vector<std::string> &items, int current) {
    const int n = static_cast<int>(items.size()); const float bw = (L.w - (n - 1) * 4) / n; int hit = -1;
    for (int i = 0; i < n; ++i) if (button(th, {L.x + i * (bw + 4), L.y, bw, 26}, items[i].c_str(), i == current)) hit = i;
    L.y += 34; return hit;
}

// dropdown: label left, current choice in a box right; the list itself is drawn by end_frame() on top of everything.
// Returns true on the frame the choice changed.
bool select(const ui::Theme &th, Layout &L, const char *label, int &value, const std::vector<std::string> &items) {
    ui::draw_text(th.sans, label, L.x, L.y + 5, 14, ui::kText);
    const float bw = L.w * 0.58f; const Rectangle head{L.x + L.w - bw, L.y, bw, 26};
    const bool open = g_open == &value, over = !g_block && CheckCollisionPointRec(GetMousePosition(), head);
    DrawRectangleRounded(head, 0.3f, 8, (over || open) ? ui::kSlateH : ui::kSlate);
    DrawRectangleRoundedLinesEx(head, 0.3f, 8, 1.0f, open ? Color{56, 189, 248, 255} : ColorAlpha(WHITE, over ? 0.3f : 0.12f));
    std::string cur = value >= 0 && value < static_cast<int>(items.size()) ? items[value] : "-";
    while (cur.size() > 4 && MeasureTextEx(th.sans, cur.c_str(), 13, 0.3f).x > bw - 26) cur = cur.substr(0, cur.size() - 2);
    ui::draw_text(th.sans, cur.c_str(), head.x + 8, head.y + 6, 13, ui::kText);
    ui::draw_caret(head.x + head.width - 12, head.y + 13, open, ui::kMuted);
    if (clicked(head)) g_open = open ? nullptr : &value;
    if (g_open == &value) g_pending = {&value, items, head};
    L.y += 32;
    return g_changed == &value;
}

// draw the open list on top; handle the choice. Call after all panels.
void end_frame(const ui::Theme &th) {
    g_changed = nullptr;
    if (!g_open) return;
    if (!g_pending.value || g_pending.value != g_open) { g_open = nullptr; return; }
    const auto &P = g_pending; const float rowH = 26; const float h = rowH * P.items.size() + 6;
    Rectangle list{P.head.x - 60, P.head.y + P.head.height + 3, P.head.width + 60, h};
    if (list.y + h > GetScreenHeight() - 10) list.y = P.head.y - h - 3;
    g_listRect = list;
    DrawRectangleRounded(list, 0.06f, 8, ui::kCardHi); DrawRectangleRoundedLinesEx(list, 0.06f, 8, 1.0f, ui::kBorder);
    const Vector2 m = GetMousePosition();
    for (size_t i = 0; i < P.items.size(); ++i) {
        const Rectangle r{list.x + 3, list.y + 3 + i * rowH, list.width - 6, rowH};
        const bool over = CheckCollisionPointRec(m, r);
        if (over || static_cast<int>(i) == *P.value) DrawRectangleRounded(r, 0.3f, 6, over ? ui::kAccent : ui::kSlate);
        ui::draw_text(th.sans, P.items[i].c_str(), r.x + 8, r.y + 6, 13, ui::kText);
        if (over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { *P.value = static_cast<int>(i); g_open = nullptr; g_changed = P.value; }
    }
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !CheckCollisionPointRec(m, list) && !CheckCollisionPointRec(m, P.head)) g_open = nullptr;
}

// scrolling panel: card + scissor; returns the layout start; call end_scroll with the final layout y
struct Scroll { float off = 0, content = 0; Rectangle r{}; };
Layout begin_scroll(Scroll &s, Rectangle r, float pad = 16) {
    s.r = r; ui::draw_card(r);
    if (!g_block && CheckCollisionPointRec(GetMousePosition(), r)) s.off -= GetMouseWheelMove() * 40;
    s.off = std::clamp(s.off, 0.0f, std::max(0.0f, s.content - r.height + 2 * pad));
    BeginScissorMode(static_cast<int>(r.x), static_cast<int>(r.y + 4), static_cast<int>(r.width), static_cast<int>(r.height - 8));
    return Layout{r.x + pad, r.y + 12 - s.off, r.width - 2 * pad};
}
void end_scroll(Scroll &s, const Layout &L) {
    EndScissorMode(); s.content = L.y + s.off - s.r.y;
    if (s.content > s.r.height) {                     // scroll bar
        const float frac = s.r.height / s.content, bh = std::max(30.0f, (s.r.height - 8) * frac), by = s.r.y + 4 + (s.r.height - 8 - bh) * (s.off / std::max(1.0f, s.content - s.r.height));
        DrawRectangleRounded({s.r.x + s.r.width - 6, by, 3, bh}, 1.0f, 4, ColorAlpha(WHITE, 0.25f));
    }
}

} // namespace perabots::sim::w
