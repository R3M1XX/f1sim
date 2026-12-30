#pragma once
#include "raylib.h"
#include "raymath.h"
#include "physics.h"
#include <vector>
#include <cmath>
#include <algorithm>
// Each wheel mesh in the car models holds all four wheels, so vertices are grouped by corner and moved on the CPU.
struct Wheels {
    struct Part { int mesh; std::vector<Vector3> pos, nrm; std::vector<int> corner; };
    std::vector<Part> parts; Vector3 centre[4]; float angle[4] = {};
    static int cornerOf(Vector3 p) { return (p.x > 0 ? 0 : 2) + (p.z > 0 ? 1 : 0); }
    void init(const Model& m) {
        parts.clear();
        Vector3 lo[4], hi[4];
        for (int c = 0; c < 4; c++) { lo[c] = {1e9f,1e9f,1e9f}; hi[c] = {-1e9f,-1e9f,-1e9f}; }
        for (int i = 0; i < m.meshCount; i++) {
            const Mesh& g = m.meshes[i];
            Part part; part.mesh = i; int outer = 0; float top = 0, zmin = 0, zmax = 0;
            for (int v = 0; v < g.vertexCount; v++) {
                Vector3 p = Vector3Transform({g.vertices[v*3], g.vertices[v*3+1], g.vertices[v*3+2]}, m.transform);
                part.pos.push_back(p); part.corner.push_back(cornerOf(p));
                outer += std::fabs(p.z) > 0.45f; top = std::max(top, p.y); zmin = std::min(zmin, p.z); zmax = std::max(zmax, p.z);
            }
            // Wheel parts sit low, reach both sides and have nothing near the middle.
            if (top > 0.85f || zmin > -0.75f || zmax < 0.75f || outer < g.vertexCount*9/10) continue;
            for (int v = 0; v < g.vertexCount; v++) {
                int c = part.corner[v]; lo[c] = Vector3Min(lo[c], part.pos[v]); hi[c] = Vector3Max(hi[c], part.pos[v]);
                Vector3 n = {0,1,0};
                if (g.normals) n = {g.normals[v*3], g.normals[v*3+1], g.normals[v*3+2]};
                Matrix r = m.transform; r.m12 = r.m13 = r.m14 = 0;
                part.nrm.push_back(Vector3Normalize(Vector3Transform(n, r)));
            }
            parts.push_back(std::move(part));
        }
        for (int c = 0; c < 4; c++) centre[c] = Vector3Scale(Vector3Add(lo[c], hi[c]), 0.5f);
    }
    void update(Model& m, const Car& car, bool flip, float dt) {
        Matrix inv = MatrixInvert(m.transform), rinv = inv; rinv.m12 = rinv.m13 = rinv.m14 = 0;
        Matrix move[4], turn[4];
        for (int c = 0; c < 4; c++) {
            bool front = (c < 2) != flip, left = (c % 2 == 0) != flip;
            const Wheel& w = car.w[(front ? 0 : 2) + (left ? 0 : 1)];
            // Capped per frame, otherwise fast wheels appear to spin backwards.
            angle[c] = std::fmod(angle[c] + std::clamp(w.omega*dt, -0.6f, 0.6f)*(flip ? 1.0f : -1.0f), 2*PI);
            turn[c] = MatrixMultiply(MatrixRotateZ(angle[c]), MatrixRotateY(front ? car.steer : 0));
            Vector3 o = centre[c];
            move[c] = MatrixMultiply(MatrixMultiply(MatrixTranslate(-o.x, -o.y, -o.z), turn[c]), MatrixTranslate(o.x, o.y, o.z));
        }
        std::vector<float> v, n;
        for (const Part& p : parts) {
            v.clear(); n.clear();
            for (size_t i = 0; i < p.pos.size(); i++) {
                int c = p.corner[i];
                Vector3 a = Vector3Transform(Vector3Transform(p.pos[i], move[c]), inv);
                Vector3 b = Vector3Normalize(Vector3Transform(Vector3Transform(p.nrm[i], turn[c]), rinv));
                v.insert(v.end(), {a.x, a.y, a.z}); n.insert(n.end(), {b.x, b.y, b.z});
            }
            Mesh& g = m.meshes[p.mesh];
            UpdateMeshBuffer(g, 0, v.data(), (int)(v.size()*sizeof(float)), 0);
            if (g.normals) UpdateMeshBuffer(g, 2, n.data(), (int)(n.size()*sizeof(float)), 0);
        }
    }
};
