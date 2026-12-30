#pragma once
#include <algorithm>
#include <cmath>
// Tyre thermals: three surface zones (car-left, middle, car-right) over one core. Temperatures in Celsius.
struct Tyre { float zone[3] = {80, 80, 80}, core = 80; };
constexpr float AIR_T = 25, TRACK_T = 38;
// slide, flex, brake are in watts; fy is the leftward tyre force; v is airspeed (m/s).
inline void heatTyre(Tyre& t, bool left, bool front, float N, float fy, float slide, float flex, float brake, float v, bool grass, float dt, float mid = 1) {
    // Camber works the inner edge; cornering load rolls onto the edge opposite the force.
    float camber = front ? 0.16f : 0.09f, roll = N > 100 ? std::clamp(fy/N/1.8f, -1.0f, 1.0f)*0.55f : 0.0f;
    float share[3] = {1 - roll + (left ? -camber : camber), mid, 1 + roll + (left ? camber : -camber)};
    float sum = share[0] + share[1] + share[2], toCore = 0;
    float air = (5 + 0.6f*v)*(grass ? 2.0f : 1.0f), road = N > 0 ? 15.0f : 0.0f;
    for (int i = 0; i < 3; i++) {
        float s = share[i]/sum, T = t.zone[i];
        float core = 150*(T - t.core);
        float side = i == 1 ? 0.0f : 40*(T - t.zone[1]);
        float in = s*slide*0.8f - core - side - air*(T - AIR_T) - road*3*s*(T - TRACK_T);
        if (i == 1) in += 40*(t.zone[0] - T) + 40*(t.zone[2] - T);
        t.zone[i] += in/2500*dt; toCore += core;
    }
    t.core += (toCore + flex + brake - (8 + 0.25f*v)*(t.core - AIR_T))/14000*dt;
}
inline float surfaceTemp(const Tyre& t) { return (t.zone[0] + t.zone[1] + t.zone[2])/3; }
// Grip multiplier: best with the surface near 105 and the core near 100.
inline float tyreGrip(const Tyre& t) {
    float s = (surfaceTemp(t) - 105)/110, c = (t.core - 100)/100;
    return 1 - std::min(0.3f, s*s*0.55f) - std::min(0.1f, c*c*0.3f);
}
