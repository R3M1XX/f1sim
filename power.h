#pragma once
#include <algorithm>
#include <cmath>
struct Setup { float compound=1, fuel=30, psiF=23, psiR=20.5f, bias=57, springF=1, springR=1, gearing=1; };
// Electric deployment tapers with speed (2026 rules): 350 kW until 290 km/h, zero by 345.
inline float ersLimit(float v) {
    float kmh = v*3.6f;
    return 1000*std::clamp(kmh < 340 ? 1800 - 5*kmh : 6900 - 20*kmh, 0.0f, 350.0f);
}
struct Power {
    int gear = 1, mode = 1, request = 0; bool autoBox = true;
    float rpm = 4000, soc = 4e6f, fuel = 30, cut = 0;
    static float ratio(int g, float gearing) { // engine rad/s per wheel rad/s; top speed per gear at 12500 rpm
        const float top[] = {105, 135, 170, 205, 240, 275, 310, 355};
        return 1309*0.36f/(top[g-1]*gearing/3.6f);
    }
    // Returns total rear-axle torque.
    float update(float dt, float throttle, float brake, float wm, float v, float gearing) {
        const float RPM = 9.5493f;
        rpm = std::max(4000.0f, std::fabs(wm)*ratio(gear, gearing)*RPM);
        int to = gear + request; request = 0;
        if (autoBox && cut <= 0) {
            if (rpm > 11800) to = gear + 1;
            else if (gear > 1 && std::fabs(wm)*ratio(gear-1, gearing)*RPM < (brake > 0.1f ? 11400 : 10400)) to = gear - 1;
        }
        to = std::clamp(to, 1, 8);
        if (to != gear && std::fabs(wm)*ratio(to, gearing)*RPM < 13200) { gear = to; cut = autoBox ? 0.06f : 0.04f; }
        cut -= dt;
        // Harvest under braking, and in harvest mode on part throttle.
        float regen = brake*350000*std::min(1.0f, v/50);
        if (mode == 0 && throttle < 0.7f && v > 30) regen += 120000;
        soc = std::min(4e6f, soc + regen*dt);
        if (cut > 0 || rpm > 13000) return 0; // shift cut and limiter
        float use = std::max(rpm, gear == 1 ? 8500.0f : 5000.0f); // clutch slip off the line
        float ice = fuel > 0 ? 400000*throttle*std::min(1.0f, std::pow(use/10500, 0.9f)) : 0;
        const float share[] = {0.35f, 0.7f, 1.0f};
        float k = soc > 0 && throttle > 0.5f ? ersLimit(v)*share[mode]*throttle : 0;
        soc = std::max(0.0f, soc - k*dt);
        fuel = std::max(0.0f, fuel - (fuel > 0 ? throttle*0.0194f*dt : 0));
        return std::min(5200.0f, ice*ratio(gear, gearing)/(use/RPM) + k/std::max(std::fabs(wm), 60.0f));
    }
};
