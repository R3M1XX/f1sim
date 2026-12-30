#pragma once
#include "raylib.h"
#include "power.h"
#include <cstdio>
inline void loadSetup(Setup& s) { if (FILE* f = std::fopen("setup.cfg", "rb")) { if (std::fread(&s, sizeof s, 1, f) != 1) s = {}; std::fclose(f); } }
// Setup screen. Returns true when done.
inline bool setupScreen(Setup& s, int& sel) {
    struct Row { const char* label; float* v; float lo, hi, step; const char* fmt; };
    Row r[] = {{"Tyres", &s.compound, 0, 2, 1, ""}, {"Fuel", &s.fuel, 5, 100, 5, "%.0f kg"}, {"Front pressure", &s.psiF, 20, 27, 0.5f, "%.1f psi"},
        {"Rear pressure", &s.psiR, 18, 24, 0.5f, "%.1f psi"}, {"Front brake bias", &s.bias, 50, 64, 1, "%.0f %%"}, {"Front springs", &s.springF, 0.7f, 1.3f, 0.05f, "%.2f x"},
        {"Rear springs", &s.springR, 0.7f, 1.3f, 0.05f, "%.2f x"}, {"Gear length", &s.gearing, 0.9f, 1.1f, 0.01f, "%.2f x"}};
    float k = GetScreenHeight()/720.0f;
    if (IsKeyPressed(KEY_DOWN)) sel = (sel+1)%8;
    if (IsKeyPressed(KEY_UP)) sel = (sel+7)%8;
    auto text = [&](const char* t, float x, float y, float size, Color c) { DrawText(t, (int)(x*k), (int)(y*k), (int)(size*k), c); };
    auto button = [&](const char* t, float x, float y, float w) {
        Rectangle b = {x*k, y*k, w*k, 40*k}; bool over = CheckCollisionPointRec(GetMousePosition(), b);
        DrawRectangleRec(b, over ? GRAY : DARKGRAY); text(t, x+14, y+10, 20, WHITE);
        return over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    };
    BeginDrawing(); ClearBackground({14, 17, 22, 255});
    text("Car setup", 60, 40, 40, WHITE);
    for (int i = 0; i < 8; i++) {
        float y = 110 + i*60.0f;
        int d = sel == i ? (int)IsKeyPressed(KEY_RIGHT) - (int)IsKeyPressed(KEY_LEFT) : 0;
        if (button("-", 420, y, 40)) { d = -1; sel = i; }
        if (button("+", 660, y, 40)) { d = 1; sel = i; }
        *r[i].v = std::clamp(*r[i].v + d*r[i].step, r[i].lo, r[i].hi);
        const char* tyre[] = {"Soft", "Medium", "Hard"};
        text(r[i].label, 60, y+8, 24, sel == i ? ORANGE : LIGHTGRAY);
        text(i == 0 ? tyre[(int)s.compound] : TextFormat(r[i].fmt, *r[i].v), 490, y+8, 24, WHITE);
    }
    bool def = button("Reset to default", 60, 620, 220), done = button("Save and go back", 300, 620, 230);
    if (def) s = {};
    done = done || IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_ESCAPE);
    EndDrawing();
    if (done) if (FILE* f = std::fopen("setup.cfg", "wb")) { std::fwrite(&s, sizeof s, 1, f); std::fclose(f); }
    return done;
}
