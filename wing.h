#pragma once
#include "raylib.h"
#include "sky.h"
#include "fx.h"
#include "power.h"
#include "raymath.h"
#include "rlgl.h"
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

struct WingSpec { float angle=16, chord=0.45f, span=1.5f, height=1.05f, camber=0.06f, plates=0.3f, elements=2; };
// Simplified aero estimate (not CFD). cz/cd are multiplied by 0.6125*v^2 to give newtons.
struct Aero { float cl, cz, cd, stall; bool stalled; };
inline Aero aeroOf(const WingSpec& w) {
    int n = (int)std::round(w.elements);
    float stall = 13 + 5*n, a = w.angle, over = std::max(0.0f, a - stall);
    float cl = (0.11f*std::min(a, stall) + 8*w.camber)*(0.75f + 0.25f*n)*(1 - std::min(0.6f, over*0.05f));
    float area = w.chord*w.span, clean = 0.7f + 0.3f*w.height + 0.25f*w.plates;
    float cz = cl*area*clean;
    float cd = area*(0.08f + 0.06f*cl*cl*(1.0f - 0.5f*w.plates) + over*0.04f) + 0.04f*w.plates;
    return {cl, cz, cd, stall, over > 0};
}
constexpr float WING_X = -2.3f, STOCK_CZ = 1.4f, STOCK_CD = 0.35f;

// Hides the rear wing that is baked into the car model.
inline void clipStockWing(Model& m) {
    for (int i = 0; i < m.meshCount; i++) {
        Mesh& g = m.meshes[i]; bool hit = false;
        for (int t = 0; t < g.triangleCount; t++) {
            int id[3]; bool in = true;
            for (int j = 0; j < 3; j++) {
                id[j] = g.indices ? g.indices[t*3+j] : t*3+j;
                Vector3 p = Vector3Transform({g.vertices[id[j]*3], g.vertices[id[j]*3+1], g.vertices[id[j]*3+2]}, m.transform);
                in = in && p.x < -1.9f && p.y > 0.62f && std::fabs(p.z) < 0.8f;
            }
            if (!in) continue;
            hit = true;
            if (g.indices) g.indices[t*3+1] = g.indices[t*3+2] = g.indices[t*3];
            else for (int j = 1; j < 3; j++) std::memcpy(g.vertices + id[j]*3, g.vertices + id[0]*3, 3*sizeof(float));
        }
        if (!hit) continue;
        if (g.indices) UpdateMeshBuffer(g, 6, g.indices, g.triangleCount*3*sizeof(unsigned short), 0);
        else UpdateMeshBuffer(g, 0, g.vertices, g.vertexCount*3*sizeof(float), 0);
    }
}

struct Seg { Vector2 a, b; };
// Side profile of each element (x forward, y up): leading edge ahead, trailing edge raised.
inline std::vector<Seg> sections(const WingSpec& w) {
    std::vector<Seg> s; int n = (int)std::round(w.elements);
    float c = w.chord/(1 + 0.55f*(n-1)); Vector2 le = {WING_X + w.chord*0.5f, w.height};
    for (int i = 0; i < n; i++) {
        float len = i ? c*0.55f : c, a = std::min(70.0f, w.angle*(1 + 0.6f*i))*DEG2RAD;
        Vector2 te = {le.x - len*std::cos(a), le.y + len*std::sin(a)};
        s.push_back({le, te}); le = {te.x + 0.03f, te.y + 0.035f};
    }
    return s;
}
inline Model buildWing(const WingSpec& w) {
    std::vector<Vector3> v;
    auto quad = [&](Vector3 a, Vector3 b, Vector3 c, Vector3 d) { for (Vector3 p : {a,b,c, a,c,d}) v.push_back(p); };
    auto slab = [&](const std::vector<Vector2>& o, float z0, float z1) { // closed side outline extruded across z
        int n = (int)o.size();
        for (int i = 0; i < n; i++) { Vector2 a = o[i], b = o[(i+1)%n]; quad({a.x,a.y,z0}, {b.x,b.y,z0}, {b.x,b.y,z1}, {a.x,a.y,z1}); }
        for (int i = 1; i+1 < n; i++) for (float z : {z0, z1}) for (int k : {0, i, i+1}) v.push_back({o[k].x, o[k].y, z});
    };
    float h = w.span/2; auto secs = sections(w);
    for (const Seg& s : secs) {
        Vector2 d = Vector2Subtract(s.b, s.a); float len = Vector2Length(d);
        Vector2 nrm = {d.y/len, -d.x/len}; // towards the top surface
        if (nrm.y < 0) nrm = Vector2Negate(nrm);
        std::vector<Vector2> top, bot;
        for (int i = 0; i <= 8; i++) {
            float t = i/8.0f, sag = -w.camber*len*4*t*(1-t), thick = len*0.12f*std::sqrt(t)*(1-t)*2;
            Vector2 m = Vector2Add(Vector2Add(s.a, Vector2Scale(d, t)), Vector2Scale(nrm, sag));
            top.push_back(Vector2Add(m, Vector2Scale(nrm, thick/2 + 0.006f)));
            bot.push_back(Vector2Subtract(m, Vector2Scale(nrm, thick/2 + 0.006f)));
        }
        for (int i = 0; i < 8; i++) slab({top[i], top[i+1], bot[i+1], bot[i]}, -h, h);
    }
    float top = secs.back().b.y + 0.06f, front = secs.front().a.x + 0.05f, back = secs.back().b.x - 0.05f;
    float low = w.height - 0.05f - w.plates*0.6f;
    for (float z : {-h, h}) slab({{front, w.height+0.05f}, {front-0.05f, low}, {back, low+0.05f}, {back, top}}, z-0.012f, z+0.012f);
    for (float z : {-0.14f, 0.14f}) slab({{WING_X+0.18f, 0.5f}, {WING_X+0.05f, 0.5f}, {WING_X-0.03f, w.height}, {WING_X+0.06f, w.height}}, z-0.015f, z+0.015f);
    Mesh g = {}; g.vertexCount = (int)v.size(); g.triangleCount = g.vertexCount/3;
    g.vertices = (float*)MemAlloc(v.size()*3*sizeof(float)); g.normals = (float*)MemAlloc(v.size()*3*sizeof(float));
    g.texcoords = (float*)MemAlloc(v.size()*2*sizeof(float));
    for (size_t i = 0; i < v.size(); i++) {
        size_t t = i - i%3;
        Vector3 n = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(v[t+1], v[t]), Vector3Subtract(v[t+2], v[t])));
        std::memcpy(g.vertices+i*3, &v[i], 12); std::memcpy(g.normals+i*3, &n, 12);
    }
    UploadMesh(&g, false);
    Model m = LoadModelFromMesh(g);
    m.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = {28, 30, 36, 255};
    return m;
}

// Streamlines: free stream toward -x, bent over the car's measured outline and by a vortex per wing element.
struct Flow {
    static constexpr int NX = 180, NZ = 33;
    float roof[NX][NZ] = {}; float phase = 0;
    static int xi(float x) { return std::clamp((int)((x + 4.5f)*20), 0, NX-1); }
    static int zi(float z) { return std::clamp((int)std::round((z + 1.2f)/0.075f), 0, NZ-1); }
    void measure(const Model& m) {
        std::memset(roof, 0, sizeof roof);
        for (int i = 0; i < m.meshCount; i++) for (int k = 0; k < m.meshes[i].vertexCount; k++) {
            const float* q = m.meshes[i].vertices + k*3;
            Vector3 p = Vector3Transform({q[0], q[1], q[2]}, m.transform);
            if (p.x < -1.9f && p.y > 0.62f) continue; // stock wing is gone
            float& r = roof[xi(p.x)][zi(p.z)]; r = std::max(r, p.y);
        }
    }
    struct Pt { Vector3 p; float speed; };
    std::vector<std::vector<Pt>> lines;
    void trace(const WingSpec& w, float dt, const std::vector<float>& lanes) {
        Aero a = aeroOf(w); auto secs = sections(w); phase += dt*2.2f;
        float gamma = a.cl*w.chord*0.16f, time = (float)GetTime();
        lines.clear();
        for (float z : lanes) for (int row = 0; row < 16; row++) {
            float y0 = 0.14f + row*0.1f, base = y0, lift = 0, x = 4.4f;
            bool onWing = std::fabs(z) <= w.span/2;
            lines.push_back({{{x, y0, z}, 1}});
            for (int i = 0; i < 360 && x > -4.4f; i++) {
                float ahead = 0;
                for (int k = -8; k <= 4; k++) ahead = std::max(ahead, roof[xi(x + k*0.05f)][zi(z)]*(1 - 0.03f*std::abs(k)));
                float want = ahead > 0 ? std::max(0.0f, ahead + 0.07f + y0*0.12f - base) : 0;
                lift += (want - lift)*(want > lift ? 0.134f : 0.018f);
                float u = -1, vy = 0;
                if (onWing) for (const Seg& s : secs) {
                    float dx = x - (s.a.x + s.b.x)/2, dy = base + lift - (s.a.y + s.b.y)/2, r2 = dx*dx + dy*dy + 0.06f;
                    u += gamma*dy/r2; vy -= gamma*dx/r2;
                }
                float step = 0.025f; x += std::min(u, -0.25f)*step; base += vy*step;
                float y = std::max(0.04f, base + lift);
                if (onWing) for (const Seg& s : secs) { // never pass through an element
                    if (x > s.a.x || x < s.b.x) continue;
                    float yw = s.a.y + (s.b.y - s.a.y)*(s.a.x - x)/std::max(0.01f, s.a.x - s.b.x);
                    bool above = y0 + lift > w.height;
                    if (std::fabs(y - yw) < 0.09f) { float ny = yw + (above ? 0.09f : -0.09f); base += ny - y; y = ny; }
                }
                if (a.stalled && onWing && x < secs.back().b.x + 0.1f && std::fabs(base - w.height) < 0.4f)
                    y += std::sin(x*14 + time*18 + row + z*9)*std::min(0.12f, (w.angle - a.stall)*0.012f);
                Vector3 p = {x, y, z};
                lines.back().push_back({p, std::hypot(u, vy)});
            }
        }
    }
    void draw() const {
        for (size_t n = 0; n < lines.size(); n++) {
            float travel = 0;
            for (size_t i = 1; i < lines[n].size(); i++) {
                Vector3 a = lines[n][i-1].p, b = lines[n][i].p;
                float k = std::clamp((lines[n][i].speed - 0.75f)*1.8f, 0.0f, 1.0f);
                Color c = ColorFromHSV(215*(1-k), 0.85f, 1);
                travel += Vector3Distance(a, b);
                if (std::fmod(travel*3 - phase*3 + n*0.37f + 1000, 1.0f) < 0.45f) DrawCylinderEx(a, b, 0.005f, 0.005f, 3, c);
                else DrawLine3D(a, b, Fade(c, 0.3f));
            }
        }
    }
};

// Smoke: the traced filaments are painted into a side-view density image, then ray-marched with the cloud code's noise and light scattering.
static const char* SMOKE_FS = SKY_GLSL R"(
in vec2 fragTexCoord; out vec4 outc;
uniform sampler2D texture0, depthTex; uniform mat4 invVP; uniform vec2 res; uniform float lane;
float smoke(vec3 p) {
    // Clean filaments at the nozzle, fully turbulent in the wake.
    float mx = 1.0 - smoothstep(-3.6, 2.6, p.x);
    vec3 flow = vec3(time*2.2, 0.0, 0.0);
    vec3 e = (p + flow)*3.2, f = (p + flow*1.15)*8.5;
    // Big eddies carry neighbouring trails across each other, small ones fray them.
    vec3 w = vec3(noise(e), noise(e + 19.0), noise(e + 43.0)) - 0.5;
    w += 0.5*(vec3(noise(f + 7.0), noise(f + 31.0), noise(f + 57.0)) - 0.5);
    vec2 uv = vec2((p.x + w.x*0.3*mx + 4.4)/8.8, (p.y + w.y*(0.015 + 0.34*mx))/2.2);
    float d = textureLod(texture0, uv, 0.0).r;
    float off = (0.02 + 0.09*mx)/2.2;
    float haze = 0.25*(textureLod(texture0, uv + vec2(0.0, off), 0.0).r + textureLod(texture0, uv - vec2(0.0, off), 0.0).r)
               + 0.25*(textureLod(texture0, uv + vec2(0.0, off*2.0), 0.0).r + textureLod(texture0, uv - vec2(0.0, off*2.0), 0.0).r);
    d = mix(d, haze*1.3, mx*0.75); // diffusion
    if (d < 0.01) return 0.0;
    float z = (p.z - lane - w.z*0.2*mx)/(0.035 + 0.08*mx);
    vec3 q = (p + flow)*vec3(7.0, 20.0, 20.0) + w*4.0*mx;
    float wisps = 0.65*noise(q) + 0.35*noise(q*2.3);
    return d*exp(-z*z)*mix(1.0, smoothstep(0.2, 0.8, wisps)*2.0, 0.35 + 0.65*mx);
}
void main() {
    vec2 uv = gl_FragCoord.xy/res;
    vec4 h = invVP*vec4(vec3(uv, texture(depthTex, uv).r)*2.0 - 1.0, 1.0);
    vec3 ray = h.xyz/h.w - viewPos; float far = length(ray); vec3 d = ray/far;
    vec3 a = (vec3(-4.4, 0.0, lane - 0.3) - viewPos)/d, b = (vec3(4.4, 2.2, lane + 0.3) - viewPos)/d;
    vec3 lo = min(a, b), hi = max(a, b);
    float t = max(max(lo.x, lo.y), max(lo.z, 0.0)), end = min(min(hi.x, hi.y), min(hi.z, far));
    if (t >= end) discard;
    float dt = (end - t)/80.0; t += dt*hash(vec3(gl_FragCoord.xy, 1.0));
    vec3 L = normalize(vec3(0.2, 1.0, 0.4)), light = vec3(0.0); float trans = 1.0;
    float phase = hg(dot(d, L), 0.4)*12.566;
    for (int i = 0; i < 80 && trans > 0.03; i++, t += dt) {
        vec3 p = viewPos + d*t; float rho = smoke(p);
        if (rho <= 0.0) continue;
        float shade = 0.0;
        for (int j = 1; j <= 3; j++) shade += smoke(p + L*float(j)*0.035);
        vec3 c = vec3(0.32, 0.36, 0.42) + vec3(0.75)*exp(-shade*0.7)*(0.7 + 0.3*phase);
        float al = 1.0 - exp(-rho*dt*22.0);
        light += trans*al*c; trans *= 1.0 - al;
    }
    float al = 1.0 - trans;
    outc = vec4(light/max(al, 0.001), al);
}
)";
struct Smoke {
    static constexpr int W = 1024, H = 256;
    Shader sh = {}; Texture2D tex = {}; RenderTexture2D scene = {}; std::vector<Color> px;
    void load() {
        sh = LoadShaderFromMemory(nullptr, SMOKE_FS); px.assign(W*H, BLACK);
        Image im = GenImageColor(W, H, BLACK); tex = LoadTextureFromImage(im); UnloadImage(im);
        SetTextureFilter(tex, TEXTURE_FILTER_BILINEAR); SetTextureWrap(tex, TEXTURE_WRAP_CLAMP);
    }
    void resize() {
        int w = GetRenderWidth(), h = GetRenderHeight();
        if (w < 1 || h < 1 || (scene.texture.width == w && scene.texture.height == h)) return;
        if (scene.id) UnloadRenderTexture(scene);
        scene = Effects::target(w, h, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
    }
    void bake(const Flow& f) {
        std::fill(px.begin(), px.end(), BLACK);
        for (const auto& line : f.lines) for (const auto& pt : line) {
            int cx = (int)((pt.p.x + 4.4f)/8.8f*W), cy = (int)(pt.p.y/2.2f*H);
            float down = std::clamp((2.0f - pt.p.x)/6.0f, 0.0f, 1.0f), sig = 1.4f + 2.0f*down;
            for (int y = -4; y <= 4; y++) for (int x = -2; x <= 2; x++) {
                int X = cx + x, Y = cy + y; if (X < 0 || X >= W || Y < 0 || Y >= H) continue;
                unsigned char v = (unsigned char)(255*(1 - 0.5f*down)*std::exp(-(x*x*0.3f + y*y)/(sig*sig)));
                if (v > px[Y*W+X].r) px[Y*W+X] = {v, v, v, 255};
            }
        }
        UpdateTexture(tex, px.data());
    }
    void draw(const Camera3D& cam, Matrix vp, float lane) {
        float res[2] = {(float)scene.texture.width, (float)scene.texture.height}, time = (float)GetTime();
        BeginShaderMode(sh);
        SetShaderValueMatrix(sh, GetShaderLocation(sh, "invVP"), MatrixInvert(vp));
        SetShaderValue(sh, GetShaderLocation(sh, "viewPos"), &cam.position, SHADER_UNIFORM_VEC3);
        SetShaderValue(sh, GetShaderLocation(sh, "res"), res, SHADER_UNIFORM_VEC2);
        SetShaderValue(sh, GetShaderLocation(sh, "time"), &time, SHADER_UNIFORM_FLOAT);
        SetShaderValue(sh, GetShaderLocation(sh, "lane"), &lane, SHADER_UNIFORM_FLOAT);
        SetShaderValueTexture(sh, GetShaderLocation(sh, "depthTex"), scene.depth);
        DrawTexturePro(tex, {0, 0, W, H}, {0, 0, (float)GetScreenWidth(), (float)GetScreenHeight()}, {0, 0}, 0, WHITE);
        EndShaderMode();
    }
};

inline float topSpeed(float cd) { // km/h where drag uses up engine plus electric power
    float v = 50; while (v < 120 && 400000 + ersLimit(v) > 0.6125f*cd*v*v*v) v += 0.1f; return v*3.6f;
}
struct WingLab {
    WingSpec spec[4]; bool on[4] = {}; // one saved design per car
    Model room = {}, mesh = {}; Shader lit = {}; Flow flow; Smoke fog; bool smoky = false; int lane = 2; int sel = 0, drag = -1; float yaw = 1.32f, pitch = 0.16f, dist = 7.0f;
    void load(const std::string& dir) {
        fog.load();
        if (FILE* f = std::fopen("wings.cfg", "rb")) { if (std::fread(spec, sizeof spec, 1, f) != 1 || std::fread(on, sizeof on, 1, f) != 1) { for (auto& s : spec) s = {}; } std::fclose(f); }
        room = LoadModel((dir + "/wind_tunnel.glb").c_str());
        lit = LoadShaderFromMemory(
            "#version 330\nin vec3 vertexPosition,vertexNormal; in vec2 vertexTexCoord; uniform mat4 mvp,matNormal; out vec3 n; out vec2 uv;"
            "void main(){uv=vertexTexCoord; n=normalize(vec3(matNormal*vec4(vertexNormal,0.0))); gl_Position=mvp*vec4(vertexPosition,1.0);}",
            "#version 330\nin vec3 n; in vec2 uv; uniform sampler2D texture0; uniform vec4 colDiffuse; out vec4 o;"
            "void main(){vec4 t=texture(texture0,uv)*colDiffuse; float l=0.45+0.55*abs(dot(normalize(n),normalize(vec3(0.3,0.8,0.5)))); o=vec4(t.rgb*l,t.a);}");
    }
    void save() { if (FILE* f = std::fopen("wings.cfg", "wb")) { std::fwrite(spec, sizeof spec, 1, f); std::fwrite(on, sizeof on, 1, f); std::fclose(f); } }
    void rebuild(int ci) { if (mesh.meshCount) UnloadModel(mesh); mesh = buildWing(spec[ci]); }
    // Draws the designer; returns true when the player is done.
    bool run(Model& car, int ci, const char* name, float dt) {
        WingSpec& w = spec[ci];
        float s = GetScreenHeight()/720.0f, pw = 380*s; Vector2 m = GetMousePosition();
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && m.x > pw && drag < 0) { Vector2 d = GetMouseDelta(); yaw += d.x*0.006f; pitch = std::clamp(pitch + d.y*0.004f, 0.02f, 0.45f); }
        dist = std::clamp(dist - GetMouseWheelMove()*0.4f, 3.5f, 8.0f);
        Camera3D cam = {{-1.35f + std::cos(yaw)*std::cos(pitch)*dist, 0.6f + std::sin(pitch)*dist, std::sin(yaw)*std::cos(pitch)*dist}, {-1.35f, 0.55f, 0}, {0,1,0}, 45, CAMERA_PERSPECTIVE};
        for (Model* md : {&room, &car, &mesh}) for (int i = 0; i < md->materialCount; i++) md->materials[i].shader = lit;
        const float lanes[] = {-0.6f, -0.3f, 0.0f, 0.3f, 0.6f};
        Matrix vp = MatrixIdentity(); fog.resize();
        if (smoky) { flow.trace(w, dt, {lanes[lane]}); fog.bake(flow); }
        else flow.trace(w, dt, {-0.68f, -0.51f, -0.34f, -0.17f, 0.0f, 0.17f, 0.34f, 0.51f, 0.68f});
        BeginDrawing();
        if (smoky) BeginTextureMode(fog.scene);
        ClearBackground({14, 17, 22, 255});
        BeginMode3D(cam); rlDisableBackfaceCulling();
        vp = MatrixMultiply(rlGetMatrixModelview(), rlGetMatrixProjection());
        DrawModel(room, {0,0,0}, 1, smoky ? Color{90,90,90,255} : WHITE); DrawModel(car, {0,0,0}, 1, WHITE); DrawModel(mesh, {0,0,0}, 1, WHITE);
        if (!smoky) flow.draw();
        EndMode3D();
        if (smoky) {
            EndTextureMode();
            DrawTextureRec(fog.scene.texture, {0, 0, (float)fog.scene.texture.width, -(float)fog.scene.texture.height}, {0, 0}, WHITE);
            fog.draw(cam, vp, lanes[lane]);
        }
        struct S { const char* label; float* v; float lo, hi, step; const char* fmt; };
        S sl[] = {{"Angle", &w.angle, 0, 35, 1, "%.0f deg"}, {"Depth", &w.chord, 0.25f, 0.75f, 0.01f, "%.2f m"}, {"Width", &w.span, 1.0f, 1.9f, 0.05f, "%.2f m"},
                  {"Height", &w.height, 0.8f, 1.4f, 0.02f, "%.2f m"}, {"Curve", &w.camber, 0, 0.14f, 0.005f, "%.3f"}, {"End plates", &w.plates, 0, 0.6f, 0.05f, "%.2f"}, {"Elements", &w.elements, 1, 3, 1, "%.0f"}};
        const Color orange = {255, 122, 0, 255};
        auto text = [&](const char* t, float x, float y, float size, Color c) { DrawText(t, (int)(x*s), (int)(y*s), (int)(size*s), c); };
        DrawRectangle(0, 0, (int)pw, GetScreenHeight(), Fade(BLACK, 0.82f));
        text("Wing design", 28, 24, 34, WHITE); text(name, 28, 62, 18, orange);
        if (IsKeyPressed(KEY_DOWN)) sel = (sel+1)%7;
        if (IsKeyPressed(KEY_UP)) sel = (sel+6)%7;
        bool changed = false;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) drag = -1;
        for (int i = 0; i < 7; i++) {
            S& k = sl[i]; float y = 98 + i*54.0f, old = *k.v;
            Rectangle hit = {20*s, (y+18)*s, 340*s, 26*s};
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, hit)) drag = sel = i;
            if (drag == i) *k.v = k.lo + std::clamp((m.x/s - 28)/324, 0.0f, 1.0f)*(k.hi - k.lo);
            if (sel == i) *k.v += k.step*((IsKeyPressed(KEY_RIGHT) || IsKeyPressedRepeat(KEY_RIGHT)) - (IsKeyPressed(KEY_LEFT) || IsKeyPressedRepeat(KEY_LEFT)));
            *k.v = std::clamp(std::round(*k.v/k.step)*k.step, k.lo, k.hi);
            changed |= std::fabs(*k.v - old) > 1e-5f;
            float f = (*k.v - k.lo)/(k.hi - k.lo);
            text(k.label, 28, y, 18, sel == i ? WHITE : LIGHTGRAY); text(TextFormat(k.fmt, *k.v), 270, y, 18, orange);
            DrawRectangle((int)(28*s), (int)((y+29)*s), (int)(324*s), (int)(4*s), DARKGRAY);
            DrawRectangle((int)(28*s), (int)((y+29)*s), (int)(324*f*s), (int)(4*s), orange);
            DrawCircle((int)((28 + 324*f)*s), (int)((y+31)*s), 8*s, WHITE);
        }
        if (changed) rebuild(ci);
        Aero a = aeroOf(w); float q = 0.6125f*69.4f*69.4f, cd = 1.35f - STOCK_CD + a.cd;
        text(TextFormat("Wing downforce at 250 km/h: %.0f kg", a.cz*q/9.81f), 28, 488, 17, WHITE);
        text(TextFormat("Wing drag at 250 km/h: %.0f kg", a.cd*q/9.81f), 28, 512, 17, WHITE);
        text(TextFormat("Estimated top speed: %.0f km/h", topSpeed(cd)), 28, 536, 17, WHITE);
        if (a.stalled) text("Stalled: lower the angle or add an element", 28, 562, 16, RED);
        auto button = [&](const char* t, float x, float y, float bw, bool primary) {
            Rectangle r = {x*s, y*s, bw*s, 40*s}; bool over = CheckCollisionPointRec(m, r);
            DrawRectangleRec(r, primary ? (over ? GOLD : orange) : (over ? GRAY : DARKGRAY));
            text(t, x+14, y+11, 18, primary ? BLACK : WHITE);
            return over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        };
        float right = GetScreenWidth()/s - 244;
        if (button(smoky ? "Smoke view: on (V)" : "Smoke view: off (V)", right, 24, 220, smoky) || IsKeyPressed(KEY_V)) smoky = !smoky;
        const char* where[] = {"Smoke: far outer", "Smoke: far inner", "Smoke: centre", "Smoke: near inner", "Smoke: near outer"};
        if (smoky && button(where[lane], right, 72, 220, false)) lane = (lane+1)%5;
        bool done = false;
        if (button("Drive with this wing", 28, 596, 324, true) || IsKeyPressed(KEY_ENTER)) { on[ci] = true; done = true; }
        if (button("Use stock wing", 28, 648, 324, false)) { on[ci] = false; done = true; }
        text("Drag the view to orbit, scroll to zoom. Esc goes back.", 396, 692, 16, LIGHTGRAY);
        text(smoky ? "Airflow is a simplified model." : "Airflow is a simplified model. Green is free stream, red is faster, blue is slower.", 396, 668, 16, LIGHTGRAY);
        EndDrawing();
        if (done) save();
        return done;
    }
};
