#pragma once
#include "raylib.h"
#include "physics.h"
inline Color heatColor(float T) { // blue cold, green in the window, red overheated
    const float at[] = {50, 80, 105, 130, 155};
    const Color c[] = {{40,80,230,255}, {0,190,220,255}, {50,200,70,255}, {255,160,0,255}, {230,30,30,255}};
    if (T <= at[0]) return c[0];
    for (int i = 1; i < 5; i++) if (T < at[i]) return ColorLerp(c[i-1], c[i], (T - at[i-1])/(at[i] - at[i-1]));
    return c[4];
}
// Bottom-left tyre heatmaps, laid out as seen from above.
inline void drawTyres(const Car& car) {
    const char* name[] = {"FL", "FR", "RL", "RR"};
    int top = GetScreenHeight() - 330;
    DrawRectangle(10, top, 220, 320, Fade(BLACK, 0.65f));
    for (int i = 0; i < 4; i++) {
        const Wheel& w = car.w[i]; const float* z = w.tyre.zone;
        int x = 30 + (i%2)*110, y = top + 30 + (i/2)*145;
        DrawText(TextFormat("%s  %.0f", name[i], surfaceTemp(w.tyre)), x, y - 20, 18, WHITE);
        for (int px = 0; px < 70; px++) { // smooth blend between zone centres
            float u = std::clamp((px - 11.5f)/23.5f, 0.0f, 2.0f); int k = std::min((int)u, 1);
            DrawRectangle(x + px, y, 1, 84, heatColor(z[k] + (z[k+1] - z[k])*(u - k)));
        }
        DrawRectangleLinesEx({(float)x - 3, (float)y - 3, 76, 90}, 3, BLACK);
        for (int k = 0; k < 3; k++) DrawText(TextFormat("%.0f", z[k]), x + 2 + k*23, y + 36, 10, BLACK);
        DrawText(TextFormat("core %.0f", w.tyre.core), x, y + 90, 16, heatColor(w.tyre.core));
        DrawText(TextFormat("%.0f%% %.1fpsi", 100*(1 - w.wear), w.psi), x, y + 108, 14, WHITE);
    }
}
