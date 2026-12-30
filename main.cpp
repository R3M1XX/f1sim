#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include "physics.h"
#include "sky.h"
#include "menu.h"
#include "fx.h"
#include "env.h"
#include "wheels.h"
#include <string>
#include "wing.h"
#include "tyrehud.h"
#include "setup.h"

static Model loadCar(const std::string& path) {
    Model m = LoadModel(path.c_str());
    BoundingBox b = GetModelBoundingBox(m);
    float dx = b.max.x-b.min.x, dz = b.max.z-b.min.z, sc = 5.4f/std::max(dx, dz);
    Matrix t = MatrixTranslate(-(b.min.x+b.max.x)/2, -b.min.y, -(b.min.z+b.max.z)/2);
    if (dz > dx) t = MatrixMultiply(t, MatrixRotateY(PI/2));
    m.transform = MatrixMultiply(m.transform, MatrixMultiply(t, MatrixScale(sc, sc, sc)));
    return m;
}
// Loads a track model once, drawing it and using its triangles as the ground.
static bool loadTrack(Track& t, Model& m, Shader sh, const std::string& dir) {
    if (!t.p.empty()) return true;
    m = LoadModel((dir + "/" + t.file).c_str());
    // NOTE: raylib prepends a default material at index 0, so raylib material i is gltf material i-1.
    // 'S' marks the semi-transparent racing-groove strips baked into the models: hide them (they render as a shiny ribbon).
    int nGlbMats = (int)std::strlen(t.mats);
    for (int i = 0; i < m.materialCount; i++) {
        m.materials[i].shader = sh;
        int glb = i - 1;
        if (glb >= 0 && glb < nGlbMats && t.mats[glb] == 'S') m.materials[i].maps[MATERIAL_MAP_DIFFUSE].color.a = 0;
    }
    for (int i = 0; i < m.meshCount; i++) {
        const Mesh& g = m.meshes[i];
        int mat = m.meshMaterial[i] - 1;
        char c = mat >= 0 && mat < (int)std::strlen(t.mats) ? t.mats[mat] : 'A';
        if (c == 'S') c = 'A'; // still counts as road for the physics
        for (int k = 0; k < g.triangleCount; k++) {
            Tri tri; tri.mat = c;
            for (int j = 0; j < 3; j++) {
                const float* v = g.vertices + 3*(g.indices ? g.indices[k*3+j] : k*3+j);
                tri.x[j] = v[0]*t.scale; tri.y[j] = -v[2]*t.scale; tri.h[j] = v[1]*t.scale;
            }
            t.add(tri);
        }
    }
    return t.finish();
}
int main(int argc, char** argv) {
    std::string dir = argc > 1 ? argv[1] : "models";
    const char* files[] = {"2026_ferrari_sf-26.glb","2026_mercedes_w17.glb","2026_audi_r26.glb","2026_redbull_rb22.glb"};
    const char* names[] = {"Ferrari SF-26","Mercedes W17","Audi R26","Red Bull RB22"};
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT);
    InitWindow(1280, 720, "F1 2026");
    rlSetClipPlanes(0.5, 6000);
    auto tracks = makeTracks(); std::vector<Model> maps(tracks.size());
    Atmosphere atmo; atmo.load(); int quality = 1;
    auto shade = [&](Model& m) { for (int i = 0; i < m.materialCount; i++) m.materials[i].shader = atmo.scene; };
    auto load = [&](int i) {
        BeginDrawing(); ClearBackground(BLACK); DrawText("Loading track...", 40, 40, 30, WHITE); EndDrawing();
        if (loadTrack(tracks[i], maps[i], atmo.scene, dir)) return true;
        TraceLog(LOG_ERROR, "Could not load %s from %s", tracks[i].file, dir.c_str()); return false;
    };
    if (!load(0)) { CloseWindow(); return 1; }
    int ti = 0, ci = 0, last = 0; bool cockpit = false, halfway = false, pad = false;
    Model model = loadCar(dir + "/" + files[0]); shade(model);
    Car car; loadSetup(car.setup); int row = 0; bool tuning = false; car.reset(tracks[0], 0);
    Wheels wheels; wheels.init(model);
    WingLab lab; lab.load(dir); lab.rebuild(0); bool designing = false, fitted = false;
    auto reloadCar = [&]() { // fresh model, with the stock rear wing hidden when a custom one is fitted
        UnloadModel(model); model = loadCar(dir + "/" + files[ci]); shade(model);
        fitted = lab.on[ci]; lab.flow.measure(model);
        if (fitted || designing) clipStockWing(model);
        wheels.init(model); lab.rebuild(ci);
    };
    reloadCar();
    Input in; float acc = 0, lap = 0, best = 0;
    Camera3D cam = {{0,5,10}, {0,0,0}, {0,1,0}, 65, CAMERA_PERSPECTIVE};
    auto restart = [&](int i) { car.reset(tracks[ti], i); last = car.idx; lap = 0; halfway = false; };
    SetExitKey(KEY_NULL); // Esc opens the menu instead of quitting
    Effects post; post.load(); bool effects = true;
    Env env; env.load(dir + "/sky.hdr"); bool hdrAvailable = env.on;
    Menu ui; Action action = NONE; bool menu = true, started = false; float orbit = 2.3f;
    while (!WindowShouldClose() && action != QUIT) {
        float dt = std::min(GetFrameTime(), 0.05f);
        if (tuning) {
            if (setupScreen(car.setup, row)) { tuning = false; restart(0); started = false; }
            continue;
        }
        if (action == SETUP) { tuning = true; action = NONE; continue; }
        if (designing) {
            bool leave = IsKeyPressed(KEY_ESCAPE);
            if (leave) { lab.save(); BeginDrawing(); EndDrawing(); }
            else leave = lab.run(model, ci, names[ci], dt);
            if (leave) { designing = false; reloadCar(); }
            continue;
        }
        if (action == WING) { designing = true; action = NONE; reloadCar(); continue; }
        if (IsKeyPressed(KEY_ESCAPE) || (IsGamepadAvailable(0) && IsGamepadButtonPressed(0, GAMEPAD_BUTTON_MIDDLE_RIGHT))) {
            if (!menu) { menu = true; ui.open(Menu::PAUSE); }
            else if (!ui.back() && started) menu = false;
        }
        // Car selection is intentionally menu-only; number keys never switch cars while driving.
        if (action == CAR) {
            ci = (ci+1) % 4;
            reloadCar();
        }
        if (IsKeyPressed(KEY_M) || action == TRACK) {
            int next = (ti+1) % (int)tracks.size(); if (!load(next)) break;
            ti = next; best = 0; restart(0); started = false;
        }
        if (action == PLAY) { menu = false; started = true; }
        if (action == CLOUDS) quality = 1 - quality;
        if (action == EFFECTS) effects = !effects;
        if (action == HDRI && hdrAvailable) env.on = !env.on;
        if (action == MAINMENU) { started = false; restart(0); ui.open(Menu::MAIN); }
        action = NONE;
        if (IsKeyPressed(KEY_R)) { car.recover(tracks[ti]); last = car.idx; }
        auto button = [](int b) { return IsGamepadAvailable(0) && IsGamepadButtonPressed(0, b); };
        if (!menu) {
            if (IsKeyPressed(KEY_E) || button(GAMEPAD_BUTTON_RIGHT_TRIGGER_1)) car.pt.request = 1;
            if (IsKeyPressed(KEY_Q) || button(GAMEPAD_BUTTON_LEFT_TRIGGER_1)) car.pt.request = -1;
            if (IsKeyPressed(KEY_F)) car.pt.autoBox = !car.pt.autoBox;
            if (IsKeyPressed(KEY_B) || button(GAMEPAD_BUTTON_RIGHT_FACE_UP)) car.pt.mode = (car.pt.mode+1)%3;
        }
        if (IsKeyPressed(KEY_C)) cockpit = !cockpit;
        if (IsKeyPressed(KEY_T)) in.tc = !in.tc;
        if (IsKeyPressed(KEY_X)) in.xmode = !in.xmode;
        if (IsKeyPressed(KEY_G) && std::fabs(car.vx) < 3) in.reverse = !in.reverse;
        auto ramp = [&](float& v, float to, float rate) { v += std::clamp(to-v, -rate*dt, rate*dt); };
        ramp(in.throttle, IsKeyDown(KEY_W) || IsKeyDown(KEY_UP), 4);
        ramp(in.brake, IsKeyDown(KEY_S) || IsKeyDown(KEY_DOWN), 5);
        ramp(in.steer, float(IsKeyDown(KEY_A) || IsKeyDown(KEY_LEFT)) - float(IsKeyDown(KEY_D) || IsKeyDown(KEY_RIGHT)), 4);
        // Ignore controllers until deliberately used, so stick drift cannot steer.
        if (IsGamepadAvailable(0) && (GetGamepadButtonPressed() > 0 || std::fabs(GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X)) > 0.5f)) pad = true;
        if (pad && IsGamepadAvailable(0)) {
            float x = GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X);
            in.steer = std::fabs(x) > 0.15f ? -x : 0;
            in.throttle = (GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_TRIGGER)+1)/2;
            in.brake = (GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_TRIGGER)+1)/2;
        }
        if (in.brake > 0.3f) in.xmode = false;
        const Track& t = tracks[ti];
        Aero aero = aeroOf(lab.spec[ci]);
        car.wingCz = fitted ? aero.cz : STOCK_CZ; car.wingCd = fitted ? aero.cd : STOCK_CD;
        if (menu) { in.throttle = in.brake = in.steer = 0; acc = 0; }
        else for (acc += dt; acc >= 0.0005f; acc -= 0.0005f) car.step(t, in, 0.0005f);
        int n = (int)t.p.size(); if (!menu) lap += dt;
        if (car.idx > n*2/5 && car.idx < n*3/5) halfway = true;
        if (last > n*9/10 && car.idx < n/10) {
            if (halfway && (best == 0 || lap < best)) best = lap;
            lap = 0; halfway = false;
        }
        last = car.idx;
        Vector3 pos = {car.X, car.z, -car.Y}, fwd = {std::cos(car.yaw), 0, -std::sin(car.yaw)};
        if (menu) { // slow showroom orbit, car kept right of the panel
            orbit += dt*0.15f;
            cam.position = Vector3Add(pos, {std::cos(orbit)*7.5f, 1.9f, std::sin(orbit)*7.5f});
            Vector3 look = Vector3Add(pos, {0, 0.6f, 0});
            Vector3 side = Vector3Normalize(Vector3CrossProduct(Vector3Subtract(look, cam.position), cam.up));
            cam.target = Vector3Subtract(look, Vector3Scale(side, 1.8f));
        } else if (cockpit) {
            cam.position = Vector3Add(pos, {fwd.x*0.1f, 1.15f, fwd.z*0.1f});
            cam.target = Vector3Add(pos, {fwd.x*20, 0.8f, fwd.z*20});
        } else {
            Vector3 want = Vector3Add(pos, {-fwd.x*9, 3, -fwd.z*9});
            cam.position = Vector3Distance(cam.position, want) > 40 ? want : Vector3Lerp(cam.position, want, 1-std::exp(-10*dt));
            cam.target = Vector3Add(pos, {0, 0.8f, 0});
        }
        prepare(maps[ti]); prepare(model); prepare(lab.mesh);
        post.resize();
        wheels.update(model, car, false, menu ? 0.0f : dt);
        Matrix base = model.transform;
        model.transform = MatrixMultiply(base,
            MatrixMultiply(MatrixRotateX(car.roll), MatrixMultiply(MatrixRotateZ(car.pitch), MatrixRotateY(car.yaw))));
        auto scene = [&](bool depthOnly) {
            for (Model* md : {&maps[ti], &model, &lab.mesh})
                for (int i = 0; i < md->materialCount; i++) md->materials[i].shader = depthOnly ? post.depth : atmo.scene;
            rlDisableBackfaceCulling();
            if (!depthOnly) atmo.paint(0);
            DrawModel(maps[ti], {0, 0, 0}, tracks[ti].scale, WHITE);
            if (!depthOnly) atmo.paint(1);
            DrawModel(model, pos, 1, WHITE);
            if (fitted) {
                lab.mesh.transform = MatrixMultiply(MatrixRotateX(car.roll), MatrixMultiply(MatrixRotateZ(car.pitch), MatrixRotateY(car.yaw)));
                DrawModel(lab.mesh, pos, 1, WHITE);
            }
        };
        if (effects) { post.beginShadow(pos, env.dir()); scene(true); post.end(); }
        Vector3 cf = Vector3Normalize(Vector3Subtract(cam.target, cam.position)), cr = Vector3Normalize(Vector3CrossProduct(cf, cam.up));
        // Lens widens with speed; rough ground shakes the camera.
        float speed = menu ? 0.0f : std::hypot(car.vx, car.vy);
        cam.fovy = menu ? 45.0f : (cockpit ? 62.0f : 52.0f) + std::min(speed*0.18f, 16.0f);
        float rough = speed*0.00012f;
        for (const Wheel& w : car.w) if (w.surf != ASPHALT) rough += std::min(speed, 40.0f)*0.0003f;
        Camera3D steady = cam;
        if (!menu) {
            float tm = (float)GetTime();
            Vector3 jolt = {std::sin(tm*71)*rough, std::sin(tm*93)*rough, std::sin(tm*59)*rough};
            cam.position = Vector3Add(cam.position, jolt);
        }
        BeginDrawing(); ClearBackground(BLACK);
        BeginTextureMode(post.scene); ClearBackground(BLACK);
        env.bind(atmo.sky); env.bind(atmo.scene);
        atmo.draw(cam, cf, cr, Vector3CrossProduct(cr, cf), quality, post.scene.texture.width, post.scene.texture.height);
        BeginMode3D(cam);
        post.vp = MatrixMultiply(rlGetMatrixModelview(), rlGetMatrixProjection());
        post.bind(atmo.scene, effects);
        SetShaderValue(atmo.scene, GetShaderLocation(atmo.scene, "carPos"), &pos, SHADER_UNIFORM_VEC3);
        SetShaderValue(atmo.scene, GetShaderLocation(atmo.scene, "carYaw"), &car.yaw, SHADER_UNIFORM_FLOAT);
        scene(false);
        EndMode3D(); EndTextureMode();
        model.transform = base;
        post.present(cam.position, Vector3Add(pos, {0, 0.6f, 0}), menu ? 0.0f : 0.35f, env.dir(), effects);
        if (menu) action = ui.draw(names[ci], tracks[ti].name, quality > 0, effects, !hdrAvailable ? "No sky.hdr found" : env.on ? "On" : "Off");
        else {
        int kmh = int(std::hypot(car.vx, car.vy)*3.6f), gear = car.pt.gear;
        DrawRectangle(10, 10, 390, 215, Fade(BLACK, 0.6f));
        const char* modes[] = {"harvest", "balanced", "attack"};
        DrawRectangle(20, 168, 370, 8, DARKGRAY);
        DrawRectangle(20, 168, (int)(370*std::min(1.0f, car.pt.rpm/13000)), 8, car.pt.rpm > 11500 ? RED : LIME);
        DrawText(TextFormat("Battery %.0f%%  %s (B)", car.pt.soc/4e4f, modes[car.pt.mode]), 20, 182, 18, SKYBLUE);
        DrawText(TextFormat("Fuel %.1f kg   %s gearbox (F)", car.pt.fuel, car.pt.autoBox ? "Auto" : "Manual"), 20, 202, 18, WHITE);
        DrawText(TextFormat("%s  |  %s", names[ci], t.name), 20, 20, 20, WHITE);
        DrawText(TextFormat("%3d km/h   %s", kmh, in.reverse ? "R" : TextFormat("G%d", gear)), 20, 48, 30, WHITE);
        DrawText(TextFormat("Lap %.2f   Best %.2f", lap, best), 20, 86, 20, WHITE);
        DrawText(TextFormat("Assist %s (T)   Aero %s (X)", in.tc ? "on" : "off", in.xmode ? "STRAIGHT" : "CORNER"), 20, 112, 20, WHITE);
        if (car.airborne) DrawText("AIRBORNE", 20, 136, 20, ORANGE);
        drawTyres(car);
        float sc = 200/(t.length*0.4f); Vector2 mid = {GetScreenWidth()-160.0f, 170};
        float cx = 0, cy = 0; for (auto& p : t.p) { cx += p.x/n; cy += p.y/n; }
        auto map = [&](float x, float y) { return Vector2{mid.x+(x-cx)*sc, mid.y-(y-cy)*sc}; };
        for (int i = 0; i < n; i += 8) DrawLineEx(map(t.p[i].x,t.p[i].y), map(t.p[t.wrap(i+8)].x,t.p[t.wrap(i+8)].y), 3, BLACK);
        DrawCircleV(map(car.X, car.Y), 5, RED);
        DrawText("R reset   C camera   Esc pause", GetScreenWidth()/2 - MeasureText("R reset   C camera   Esc pause", 18)/2, GetScreenHeight()-30, 18, BLACK);
        }
        DrawText(TextFormat("%d FPS", GetFPS()), GetScreenWidth()/2 + 80, 12, 24, LIME);
        EndDrawing();
        cam = steady; // shake must not accumulate
    }
    UnloadModel(model); CloseWindow();
}
