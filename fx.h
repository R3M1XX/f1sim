#pragma once
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
static const char* DEPTH_FS = R"(#version 330
in vec2 fragTexCoord; uniform sampler2D texture0; uniform vec4 colDiffuse; out vec4 c;
void main() { if (texture(texture0, fragTexCoord).a*colDiffuse.a < 0.3) discard; c = vec4(1.0); }
)";
static const char* POST_FS = R"(#version 330
in vec2 fragTexCoord; out vec4 outc;
uniform sampler2D texture0, depthTex, shadowTex; uniform mat4 invVP, prevVP, lightVP;
uniform vec3 viewPos, carPos; uniform float blur; uniform int full;
vec3 film(vec3 x) { // ACES filmic curve, then display gamma
    x *= 0.7;
    return pow(clamp(x*(2.51*x+0.03)/(x*(2.43*x+0.59)+0.14), 0.0, 1.0), vec3(1.0/2.2));
}
uniform vec3 SUN;
vec3 world(vec2 uv) {
    vec4 h = invVP*vec4(vec3(uv, texture(depthTex, uv).r)*2.0 - 1.0, 1.0); return h.xyz/h.w;
}
// Edge smoothing: blend with neighbours only where contrast is high.
vec3 smoothed(vec2 uv) {
    vec2 px = 1.0/vec2(textureSize(texture0, 0));
    vec3 c = textureLod(texture0, uv, 0.0).rgb, n = vec3(0.0); float edge = 0.0;
    for (int i = 0; i < 4; i++) {
        vec2 o = i < 2 ? vec2(i == 0 ? 1.0 : -1.0, 0.0) : vec2(0.0, i == 2 ? 1.0 : -1.0);
        vec3 s = textureLod(texture0, uv + o*px*0.75, 0.0).rgb;
        n += s*0.25; edge = max(edge, length(s - c));
    }
    return mix(c, n, smoothstep(0.08, 0.35, edge)*0.7);
}
void main() {
    vec2 uv = fragTexCoord;
    if (full == 0) { outc = vec4(film(textureLod(texture0, uv, 0.0).rgb), 1.0); return; }
    float noise = fract(52.98*fract(dot(gl_FragCoord.xy, vec2(0.0671, 0.0058))));
    vec4 h = invVP*vec4(vec3(uv, texture(depthTex, uv).r)*2.0 - 1.0, 1.0);
    vec3 wp = h.xyz/h.w;
    // Motion blur: where was this point last frame? The car itself stays sharp.
    vec4 old = prevVP*vec4(wp, 1.0);
    vec2 vel = (uv - (old.xy/old.w*0.5 + 0.5))*blur;
    if (old.w <= 0.0 || distance(wp, carPos) < 3.3) vel = vec2(0.0);
    vel *= min(1.0, 0.04/max(length(vel), 1e-5));
    vec3 col = vec3(0.0);
    for (int i = 0; i < 10; i++) col += textureLod(texture0, uv - vel*((float(i)+noise)/10.0 - 0.5), 0.0).rgb;
    col /= 10.0;
    if (length(vel) < 0.001) col = smoothed(uv);
    // Ambient occlusion: darken creases and contact points.
    float dist = distance(wp, viewPos);
    if (dist < 60.0) {
        vec3 n = normalize(cross(dFdx(wp), dFdy(wp))); float occ = 0.0;
        vec2 rad = vec2(0.5/dist)*vec2(float(textureSize(texture0, 0).y)/float(textureSize(texture0, 0).x), 1.0);
        for (int i = 0; i < 12; i++) {
            float a = noise*6.283 + float(i)*2.3999;
            vec3 q = world(uv + vec2(cos(a), sin(a))*rad*sqrt((float(i)+0.5)/12.0)) - wp;
            float l = length(q);
            occ += max(dot(n, q/max(l, 0.001)) - 0.15, 0.0)*smoothstep(1.2, 0.3, l);
        }
        col *= 1.0 - clamp(occ/5.0, 0.0, 0.6)*smoothstep(60.0, 30.0, dist);
    }
    // Volumetric light: march the view ray and add sunlight wherever it is not shadowed.
    vec3 ray = wp - viewPos; float len = min(length(ray), 90.0); vec3 d = normalize(ray);
    float lit = 0.0;
    for (int i = 0; i < 24; i++) {
        vec4 l = lightVP*vec4(viewPos + d*len*(float(i)+noise)/24.0, 1.0);
        vec3 p = l.xyz/l.w*0.5 + 0.5;
        bool inside = all(greaterThan(p, vec3(0.0))) && all(lessThan(p, vec3(1.0)));
        lit += (!inside || p.z - 0.00005 < texture(shadowTex, p.xy).r) ? 1.0 : 0.0;
    }
    float c = dot(d, SUN), g = 0.6;
    float phase = (1.0-g*g)/(12.566*pow(1.0+g*g-2.0*g*c, 1.5));
    col += vec3(1.0, 0.88, 0.68)*(lit/24.0)*(1.0 - exp(-len*0.004))*phase*0.35;
    // Bloom from progressively blurrier mip levels.
    vec3 bloom = vec3(0.0);
    for (int lod = 2; lod <= 6; lod++) {
        vec2 px = 1.0/vec2(textureSize(texture0, lod));
        for (int x = -1; x <= 1; x += 2) for (int y = -1; y <= 1; y += 2)
            bloom += max(textureLod(texture0, uv + vec2(x, y)*px*0.6, float(lod)).rgb - 1.3, 0.0);
    }
    col += bloom*0.07;
    col = film(col);
    col *= 1.0 - 0.25*pow(length(fragTexCoord - 0.5)*1.3, 3.0);
    col += (noise - 0.5)*0.012; // faint grain hides banding
    outc = vec4(col, 1.0);
}
)";
struct Effects {
    Shader depth, post; RenderTexture2D scene = {}, shadow = {}; Matrix lightVP = MatrixIdentity(), prevVP = MatrixIdentity(), vp = MatrixIdentity();
    static RenderTexture2D target(int w, int h, int format) {
        RenderTexture2D t = {};
        t.id = rlLoadFramebuffer(); t.texture = {0, w, h, 1, format}; t.depth = {0, w, h, 1, 19};
        rlEnableFramebuffer(t.id);
        t.texture.id = rlLoadTexture(nullptr, w, h, format, 1);
        t.depth.id = rlLoadTextureDepth(w, h, false);
        rlFramebufferAttach(t.id, t.texture.id, RL_ATTACHMENT_COLOR_CHANNEL0, RL_ATTACHMENT_TEXTURE2D, 0);
        rlFramebufferAttach(t.id, t.depth.id, RL_ATTACHMENT_DEPTH, RL_ATTACHMENT_TEXTURE2D, 0);
        rlDisableFramebuffer();
        return t;
    }
    void load() {
        depth = LoadShaderFromMemory(nullptr, DEPTH_FS); post = LoadShaderFromMemory(nullptr, POST_FS);
        shadow = target(2048, 2048, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
    }
    void resize() {
        int w = GetRenderWidth(), h = GetRenderHeight();
        if (w < 1 || h < 1 || (scene.texture.width == w && scene.texture.height == h)) return;
        if (scene.id) UnloadRenderTexture(scene);
        scene = target(w, h, PIXELFORMAT_UNCOMPRESSED_R16G16B16A16); // HDR for bloom
        SetTextureWrap(scene.texture, TEXTURE_WRAP_CLAMP);
    }
    void beginShadow(Vector3 c, Vector3 sun) {
        Camera3D cam = {Vector3Add(c, Vector3Scale(sun, 300)), c, {0,1,0}, 70, CAMERA_ORTHOGRAPHIC};
        BeginTextureMode(shadow); ClearBackground(WHITE); BeginMode3D(cam);
        lightVP = MatrixMultiply(rlGetMatrixModelview(), rlGetMatrixProjection());
    }
    static void end() { EndMode3D(); EndTextureMode(); }
    // Hands the shadow map to the scene shader.
    void bind(Shader s, int on) {
        int slot = 10;
        SetShaderValue(s, GetShaderLocation(s, "fx"), &on, SHADER_UNIFORM_INT);
        SetShaderValueMatrix(s, GetShaderLocation(s, "lightVP"), lightVP);
        rlEnableShader(s.id); rlActiveTextureSlot(slot); rlEnableTexture(shadow.depth.id);
        rlSetUniform(GetShaderLocation(s, "shadowMap"), &slot, SHADER_UNIFORM_INT, 1);
        rlActiveTextureSlot(0);
    }
    void present(Vector3 eye, Vector3 car, float blur, Vector3 sun, int full) {
        int mips = 1;
        rlGenTextureMipmaps(scene.texture.id, scene.texture.width, scene.texture.height, scene.texture.format, &mips);
        rlTextureParameters(scene.texture.id, RL_TEXTURE_MIN_FILTER, RL_TEXTURE_FILTER_MIP_LINEAR);
        rlTextureParameters(scene.texture.id, RL_TEXTURE_MAG_FILTER, RL_TEXTURE_FILTER_LINEAR);
        BeginShaderMode(post);
        auto loc = [&](const char* n) { return GetShaderLocation(post, n); };
        SetShaderValueMatrix(post, loc("invVP"), MatrixInvert(vp));
        SetShaderValueMatrix(post, loc("prevVP"), prevVP);
        SetShaderValueMatrix(post, loc("lightVP"), lightVP);
        SetShaderValue(post, loc("full"), &full, SHADER_UNIFORM_INT);
        SetShaderValue(post, loc("SUN"), &sun, SHADER_UNIFORM_VEC3);
        SetShaderValue(post, loc("viewPos"), &eye, SHADER_UNIFORM_VEC3);
        SetShaderValue(post, loc("carPos"), &car, SHADER_UNIFORM_VEC3);
        SetShaderValue(post, loc("blur"), &blur, SHADER_UNIFORM_FLOAT);
        SetShaderValueTexture(post, loc("depthTex"), scene.depth);
        SetShaderValueTexture(post, loc("shadowTex"), shadow.depth);
        DrawTexturePro(scene.texture, {0, 0, (float)scene.texture.width, -(float)scene.texture.height},
                       {0, 0, (float)GetScreenWidth(), (float)GetScreenHeight()}, {0, 0}, 0, WHITE);
        EndShaderMode();
        prevVP = vp;
    }
};
