#pragma once
#include <vector>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <cstring>
#include "trackdata.h"
enum Surf { ASPHALT, KERB, GRASS, GRAVEL };
struct Pt { float x, y, h; };
struct Tri { float x[3], y[3], h[3]; char mat; };
struct Track {
    const char* name; const char* file; const char* mats; float scale;
    const float (*raw)[2]; int count; float length, width;
    std::vector<Pt> p; std::vector<Tri> tris; std::unordered_map<long long, std::vector<int>> grid;
    static long long key(int i, int j) { return (long long)i*1000003 + j; }
    static int cell(float v) { return (int)std::floor(v/8); }
    int wrap(int i) const { int n = (int)p.size(); return (i % n + n) % n; }
    // Keeps only near-level triangles: walls and fences are not ground.
    void add(const Tri& t) {
        float ax = t.x[1]-t.x[0], ay = t.y[1]-t.y[0], az = t.h[1]-t.h[0];
        float bx = t.x[2]-t.x[0], by = t.y[2]-t.y[0], bz = t.h[2]-t.h[0];
        float nx = ay*bz-az*by, ny = az*bx-ax*bz, up = ax*by-ay*bx;
        if (std::fabs(up) <= 0.7f*std::sqrt(nx*nx + ny*ny + up*up)) return;
        int id = (int)tris.size(); tris.push_back(t);
        auto xs = std::minmax({t.x[0], t.x[1], t.x[2]}); auto ys = std::minmax({t.y[0], t.y[1], t.y[2]});
        for (int i = cell(xs.first); i <= cell(xs.second); i++)
            for (int j = cell(ys.first); j <= cell(ys.second); j++) grid[key(i,j)].push_back(id);
    }
    // Highest surface below `top`; road wins over terrain poking through it. lowest=true finds the bottom road.
    bool hit(float x, float y, float top, float& h, char& mat, bool lowest = false) const {
        auto it = grid.find(key(cell(x), cell(y)));
        if (it == grid.end()) return false;
        float best = -1e9f, road = -1e9f, low = 1e9f; char bm = 'A';
        for (int id : it->second) {
            const Tri& t = tris[id];
            float d = (t.y[1]-t.y[2])*(t.x[0]-t.x[2]) + (t.x[2]-t.x[1])*(t.y[0]-t.y[2]);
            if (std::fabs(d) < 1e-6f) continue;
            float a = ((t.y[1]-t.y[2])*(x-t.x[2]) + (t.x[2]-t.x[1])*(y-t.y[2]))/d;
            float b = ((t.y[2]-t.y[0])*(x-t.x[2]) + (t.x[0]-t.x[2])*(y-t.y[2]))/d;
            if (a < -0.001f || b < -0.001f || a+b > 1.001f) continue;
            float z = a*t.h[0] + b*t.h[1] + (1-a-b)*t.h[2];
            if (z > top) continue;
            if (t.mat == 'A') { road = std::max(road, z); low = std::min(low, z); }
            if (z > best) { best = z; bm = t.mat; }
        }
        if (lowest) { h = low; mat = 'A'; return low < 1e8f; }
        if (best < -1e8f) return false;
        if (road > best - 1.0f) { h = road; mat = 'A'; } else { h = best; mat = bm; }
        return true;
    }
    // Builds the lap line (about 2 m spacing) and follows its height, so bridges stay separate.
    bool finish() {
        p.clear();
        for (int i = 0; i < count; i++) {
            const float* a = raw[i]; const float* b = raw[(i+1)%count];
            float ax = a[0]*scale, ay = -a[1]*scale, bx = b[0]*scale, by = -b[1]*scale;
            int n = std::max(1, (int)(std::hypot(bx-ax, by-ay)/2));
            for (int k = 0; k < n; k++) p.push_back({ax+(bx-ax)*k/n, ay+(by-ay)*k/n, 0});
        }
        int n = (int)p.size(), first = -1; float prev = 0, h; char m;
        for (int i = 0; i < n && first < 0; i++) if (hit(p[i].x, p[i].y, 1e8f, h, m, true)) { first = i; prev = h; }
        if (first < 0) return false;
        for (int k = 0; k < n; k++) {
            int i = wrap(first+k);
            if (hit(p[i].x, p[i].y, prev+1.0f, h, m)) prev = h;
            p[i].h = prev;
        }
        return true;
    }
    int nearest(float x, float y, int hint) const {
        int best = hint; float bd = 1e18f;
        for (int k = -40; k <= 40; k++) {
            int i = wrap(hint+k); float d = std::hypot(p[i].x-x, p[i].y-y);
            if (d < bd) { bd = d; best = i; }
        }
        return best;
    }
    // Ground height and surface under a point; lat is positive to the left of the lap line.
    Surf sample(float x, float y, int hint, float z, float& h, float& lat) const {
        int i = nearest(x, y, hint); Pt a = p[i], b = p[wrap(i+1)];
        float tx = b.x-a.x, ty = b.y-a.y, l = std::max(std::hypot(tx, ty), 0.01f);
        lat = (-(x-a.x)*ty + (y-a.y)*tx)/l;
        char m = 'G';
        if (!hit(x, y, z+1.0f, h, m)) h = a.h;
        if (std::fabs(lat) <= width*0.5f) return ASPHALT;
        return m == 'G' ? GRASS : m == 'V' ? GRAVEL : m == 'K' ? KERB : ASPHALT;
    }
};
#define TRACK(n, f, V, len, w) {n, f, V##_MATS, V##_SCALE, V##_PTS, (int)(sizeof(V##_PTS)/sizeof(V##_PTS[0])), len, w}
inline std::vector<Track> makeTracks() {
    return { TRACK("Suzuka", "suzuka_circuit_2001_layout.glb", SUZUKA, 5807, 13),
             TRACK("Le Mans", "circuit_de_la_sarthe_le_mans_1989_layout.glb", LEMANS, 13626, 13.5f) };
}
