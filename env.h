#pragma once
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include <cmath>
#include <string>
struct Env {
    Texture2D hdr = {}; Vector3 sun = Vector3Normalize({0.5f, 0.45f, 0.35f}), hdrSun = sun; bool on = false;
    // Loads an equirectangular .hdr and aims the game's sun at its brightest point.
    void load(const std::string& path) {
        Image im = LoadImage(path.c_str());
        if (!im.data) { TraceLog(LOG_WARNING, "No HDRI, using the procedural sky"); return; }
        ImageFormat(&im, PIXELFORMAT_UNCOMPRESSED_R32G32B32A32);
        const float* p = (const float*)im.data; int best = 0; float top = 0;
        for (int i = 0; i < im.width*im.height; i++) {
            float l = p[i*4] + p[i*4+1] + p[i*4+2];
            if (l > top) { top = l; best = i; }
        }
        float phi = ((best % im.width + 0.5f)/im.width - 0.5f)*2*PI, th = (best/im.width + 0.5f)/im.height*PI;
        hdrSun = Vector3Normalize({std::sin(th)*std::cos(phi), std::fmax(std::cos(th), 0.2f), std::sin(th)*std::sin(phi)});
        // Cap the sun disc before mipmapping, or it bleeds into ambient light and reflections.
        float* q = (float*)im.data;
        for (int i = 0; i < im.width*im.height; i++) {
            float peak = std::fmax(q[i*4], std::fmax(q[i*4+1], q[i*4+2]));
            if (peak > 3.0f) for (int c = 0; c < 3; c++) q[i*4+c] *= 3.0f/peak;
        }
        hdr = LoadTextureFromImage(im); UnloadImage(im);
        GenTextureMipmaps(&hdr); SetTextureFilter(hdr, TEXTURE_FILTER_TRILINEAR);
        on = hdr.id > 0;
    }
    Vector3 dir() const { return on ? hdrSun : sun; }
    void bind(Shader s) const {
        int use = on, slot = 11; Vector3 d = dir();
        SetShaderValue(s, GetShaderLocation(s, "useHdri"), &use, SHADER_UNIFORM_INT);
        SetShaderValue(s, GetShaderLocation(s, "SUN"), &d, SHADER_UNIFORM_VEC3);
        rlEnableShader(s.id); rlActiveTextureSlot(slot); rlEnableTexture(hdr.id);
        rlSetUniform(GetShaderLocation(s, "envMap"), &slot, SHADER_UNIFORM_INT, 1);
        rlActiveTextureSlot(0);
    }
};
// Mipmaps and anisotropic filtering stop road shimmer; a flat map fills in for missing normal maps.
inline void prepare(Model& m) {
    static Texture2D flat = {};
    if (!flat.id) { Image i = GenImageColor(1, 1, {128, 128, 255, 255}); flat = LoadTextureFromImage(i); UnloadImage(i); }
    if (m.materialCount && m.materials[0].params[3] == 1) return;
    if (m.materialCount) m.materials[0].params[3] = 1;
    for (int i = 0; i < m.materialCount; i++) {
        for (int k : {MATERIAL_MAP_ALBEDO, MATERIAL_MAP_NORMAL}) {
            Texture2D& t = m.materials[i].maps[k].texture;
            if (t.id <= 1 || t.id == flat.id) continue;
            if (t.mipmaps < 2) GenTextureMipmaps(&t);
            SetTextureFilter(t, TEXTURE_FILTER_TRILINEAR); SetTextureFilter(t, TEXTURE_FILTER_ANISOTROPIC_8X);
        }
        if (!m.materials[i].maps[MATERIAL_MAP_NORMAL].texture.id) m.materials[i].maps[MATERIAL_MAP_NORMAL].texture = flat;
    }
}
