#pragma once
#include "raylib.h"
#include <initializer_list>
#include <cmath>
// Shared GLSL: atmosphere (Rayleigh tint + Mie glow) and ray-marched clouds.
#define SKY_GLSL R"(#version 330
uniform vec3 viewPos; uniform float time; uniform int quality;
uniform vec3 SUN; uniform sampler2D envMap; uniform int useHdri;
vec3 envAt(vec3 d, float lod) {
    vec2 uv = vec2(atan(d.z, d.x)/6.2831853 + 0.5, acos(clamp(d.y, -1.0, 1.0))/3.1415927);
    return min(textureLod(envMap, uv, lod).rgb, vec3(30.0));
}
const vec3 SUNCOL = vec3(1.0, 0.91, 0.76);
float hg(float c, float g) { return (1.0-g*g) / (12.566*pow(1.0+g*g-2.0*g*c, 1.5)); }
float hash(vec3 p) { p = fract(p*0.3183099 + 0.1); p *= 17.0; return fract(p.x*p.y*p.z*(p.x+p.y+p.z)); }
float noise(vec3 x) {
    vec3 i = floor(x), f = fract(x); f = f*f*(3.0-2.0*f);
    return mix(mix(mix(hash(i), hash(i+vec3(1,0,0)), f.x), mix(hash(i+vec3(0,1,0)), hash(i+vec3(1,1,0)), f.x), f.y),
               mix(mix(hash(i+vec3(0,0,1)), hash(i+vec3(1,0,1)), f.x), mix(hash(i+vec3(0,1,1)), hash(i+vec3(1,1,1)), f.x), f.y), f.z);
}
float density(vec3 p, int oct) {
    float h = (p.y-1500.0)/1100.0;
    if (h < 0.0 || h > 1.0) return 0.0;
    vec3 q = (p + vec3(time*12.0, 0.0, time*4.0))/700.0;
    float n = 0.0, a = 0.5;
    for (int i = 0; i < oct; i++) { n += a*noise(q); q *= 2.3; a *= 0.5; }
    return clamp((n-0.48)*4.0, 0.0, 1.0) * smoothstep(0.0, 0.15, h) * smoothstep(1.0, 0.5, h);
}
vec3 air(vec3 d) {
    float c = dot(d, SUN), y = max(d.y, 0.0);
    vec3 rayleigh = mix(vec3(0.62,0.74,0.88), vec3(0.16,0.35,0.68), pow(y, 0.5)) * (0.9 + 0.1*c*c);
    float haze = exp(-y*5.0);
    return rayleigh + SUNCOL * hg(c, 0.76) * (0.25 + 0.6*haze);
}
vec3 sky(vec3 d, int steps) {
    if (useHdri == 1) return envAt(d, 0.0);
    vec3 col = air(d) + SUNCOL * smoothstep(0.9995, 0.9998, dot(d, SUN)) * 3.0;
    if (d.y < 0.025 || steps == 0) return pow(col, vec3(2.2))*1.3;
    float t = (1500.0-viewPos.y)/d.y, dt = 1100.0/d.y/float(steps);
    t += dt*hash(d*911.0);
    float trans = 1.0; vec3 light = vec3(0.0);
    float phase = mix(hg(dot(d,SUN), 0.6), hg(dot(d,SUN), -0.2), 0.4)*12.566;
    for (int i = 0; i < steps && trans > 0.02; i++, t += dt) {
        vec3 p = viewPos + d*t;
        float rho = density(p, 5);
        if (rho <= 0.0) continue;
        float shade = 0.0;
        for (int j = 1; j <= 4; j++) shade += density(p + SUN*float(j)*110.0, 3);
        vec3 c = vec3(0.45,0.52,0.65) + SUNCOL * exp(-shade*0.9) * (0.35 + 0.35*phase);
        float a = 1.0 - exp(-rho*min(dt, 250.0)*0.012);
        light += trans*a*c; trans *= 1.0-a;
    }
    return pow(mix(col, col*trans + light, smoothstep(0.025, 0.15, d.y)), vec3(2.2))*1.3;
}
)"
static const char* SKY_FS = SKY_GLSL R"(
uniform float tanHalf; uniform vec2 res; uniform vec3 fwd, rightv, upv; out vec4 outc;
void main() {
    vec2 uv = (gl_FragCoord.xy/res*2.0 - 1.0) * tanHalf;
    outc = vec4(sky(normalize(fwd + rightv*uv.x*res.x/res.y + upv*uv.y), quality > 0 ? 32 : 0), 1.0);
}
)";
static const char* SCENE_VS = R"(#version 330
in vec3 vertexPosition; in vec2 vertexTexCoord; in vec3 vertexNormal; in vec4 vertexColor;
uniform mat4 mvp, matModel, matNormal;
out vec3 wp, nr; out vec2 uv; out vec4 vc;
void main() {
    wp = vec3(matModel*vec4(vertexPosition, 1.0)); nr = mat3(matNormal)*vertexNormal;
    uv = vertexTexCoord; vc = vertexColor; gl_Position = mvp*vec4(vertexPosition, 1.0);
}
)";
static const char* SCENE_FS = SKY_GLSL R"(
in vec3 wp, nr; in vec2 uv; in vec4 vc; out vec4 outc;
uniform sampler2D texture0, texture2, shadowMap; uniform vec4 colDiffuse; uniform int paint, fx; uniform mat4 lightVP; uniform vec3 carPos; uniform float carYaw;
// Soft shadows: 16 filtered taps on a rotated spiral.
float sunlight(vec3 p) {
    if (fx == 0) return 1.0;
    vec4 l = lightVP*vec4(p, 1.0); vec3 q = l.xyz/l.w*0.5 + 0.5;
    if (any(lessThan(q, vec3(0.0))) || any(greaterThan(q, vec3(1.0)))) return 1.0;
    float a = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233)))*43758.5)*6.283, s = 0.0;
    for (int i = 0; i < 16; i++) {
        float r = sqrt((float(i)+0.5)/16.0)*0.0016, t = a + float(i)*2.3999;
        s += q.z - 0.000008 < texture(shadowMap, q.xy + vec2(cos(t), sin(t))*r).r ? 1.0 : 0.0;
    }
    return s/16.0;
}
void main() {
    vec4 t = texture(texture0, uv)*colDiffuse*vc;
    if (t.a < 0.3) discard;
    vec3 V = normalize(viewPos - wp);
    vec3 N = length(nr) > 0.1 ? normalize(nr) : normalize(cross(dFdx(wp), dFdy(wp)));
    if (dot(N, V) < 0.0) N = -N;
    vec3 m = texture(texture2, uv).xyz*2.0 - 1.0; m.y = -m.y;
    float wet = 1.0 - clamp((max(t.r,max(t.g,t.b)) - min(t.r,min(t.g,t.b)))*5.0, 0.0, 1.0);
    if (paint == 0) { // fine surface grain, fading with distance
        float g = exp(-length(wp-viewPos)*0.04)*0.35;
        m.xy += (vec2(noise(wp*23.0), noise(wp.zxy*23.0)) - 0.5)*g*wet;
    }
    vec3 p1 = dFdx(wp), p2 = dFdy(wp); vec2 u1 = dFdx(uv), u2 = dFdy(uv);
    vec3 a1 = cross(p2, N), a2 = cross(N, p1);
    vec3 T = a1*u1.x + a2*u2.x, B = a1*u1.y + a2*u2.y;
    float big = max(dot(T,T), dot(B,B));
    if (big > 1e-20) N = normalize(mat3(T*inversesqrt(big), B*inversesqrt(big), N)*m);
    float sun = sunlight(wp + N*0.12);
    float diff = max(dot(N, SUN), 0.0)*sun;
    vec3 albedo = pow(t.rgb, vec3(2.2));
    vec3 amb = useHdri == 1 ? min(envAt(N, 7.0)*0.8, vec3(0.65)) + 0.03 : mix(vec3(0.12,0.10,0.08), vec3(0.30,0.40,0.60), N.y*0.5+0.5);
    vec3 col = albedo * (amb + SUNCOL*diff*2.2);
    // Schlick Fresnel: weak head-on, strong at grazing angles.
    float grey = 1.0 - clamp((max(t.r,max(t.g,t.b)) - min(t.r,min(t.g,t.b)))*5.0, 0.0, 1.0);
    float f0 = paint == 1 ? 0.05 : 0.02;
    float F = f0 + (1.0-f0)*pow(1.0 - max(dot(N, V), 0.0), 5.0);
    float k = paint == 1 ? 0.9 : 0.3*grey; // grass and gravel stay matte
    vec3 R = reflect(-V, N);
    vec3 env = useHdri == 1 ? envAt(R, paint == 1 ? 1.5 : 5.0) : R.y > 0.0 ? sky(R, paint == 1 && quality > 0 ? 8 : 0) : vec3(0.03,0.035,0.028);
    col = mix(col, env, F*k);
    float spec = pow(max(dot(N, normalize(SUN+V)), 0.0), paint == 1 ? 250.0 : 40.0);
    col += SUNCOL * spec * sun * 2.0 * (paint == 1 ? 0.8 : 0.08*grey);
    if (paint == 0 && abs(wp.y - carPos.y) < 0.9) { // contact shadow grounds the car
        vec2 o = wp.xz - carPos.xz; float c = cos(carYaw), s = sin(carYaw);
        vec2 l = vec2(o.x*c - o.y*s, o.x*s + o.y*c);
        col *= mix(0.35, 1.0, smoothstep(0.0, 0.7, length(max(abs(l) - vec2(2.1, 0.65), 0.0))));
    }
    // Aerial perspective with forward Mie scattering toward the sun.
    float fog = 1.0 - exp(-length(wp-viewPos)*0.00035);
    outc = vec4(mix(col, useHdri == 1 ? envAt(normalize(vec3(-V.x, 0.05, -V.z)), 5.0) : pow(air(normalize(vec3(-V.x, max(-V.y, 0.02), -V.z))), vec3(2.2)), fog), t.a);
}
)";
struct Atmosphere {
    Shader sky, scene;
    void load() { sky = LoadShaderFromMemory(nullptr, SKY_FS); scene = LoadShaderFromMemory(SCENE_VS, SCENE_FS); }
    static void set(Shader s, const char* n, const void* v, int type) { SetShaderValue(s, GetShaderLocation(s, n), v, type); }
    // Call before BeginMode3D: paints the sky and feeds both shaders.
    void draw(const Camera3D& cam, Vector3 f, Vector3 r, Vector3 u, int quality, int w, int h) {
        float time = (float)GetTime(), res[2] = {(float)w, (float)h};
        for (Shader s : {sky, scene}) {
            set(s, "viewPos", &cam.position, SHADER_UNIFORM_VEC3);
            set(s, "time", &time, SHADER_UNIFORM_FLOAT);
            set(s, "quality", &quality, SHADER_UNIFORM_INT);
        }
        float th = std::tan(cam.fovy*DEG2RAD/2);
        set(sky, "tanHalf", &th, SHADER_UNIFORM_FLOAT);
        set(sky, "res", res, SHADER_UNIFORM_VEC2);
        set(sky, "fwd", &f, SHADER_UNIFORM_VEC3); set(sky, "rightv", &r, SHADER_UNIFORM_VEC3); set(sky, "upv", &u, SHADER_UNIFORM_VEC3);
        BeginShaderMode(sky); DrawRectangle(0, 0, w, h, WHITE); EndShaderMode();
    }
    void paint(int on) { set(scene, "paint", &on, SHADER_UNIFORM_INT); }
};
