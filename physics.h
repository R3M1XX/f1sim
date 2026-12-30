#pragma once
#include "tracks.h"
struct Input { float throttle=0, brake=0, steer=0; bool xmode=false, tc=true, reverse=false; };
struct Wheel { float x, y, omega=0, temp=80, load=0, comp=0; Surf surf=ASPHALT; };
struct Car {
    float X=0, Y=0, yaw=0, vx=0, vy=0, r=0, z=0, vz=0, pitch=0, dpitch=0, roll=0, droll=0, steer=0, ground=0;
    int idx=0; bool airborne=false;
    Wheel w[4] = {{1.87f,0.8f},{1.87f,-0.8f},{-1.53f,0.8f},{-1.53f,-0.8f}};
    void reset(const Track& t, int i) {
        *this = Car(); idx = t.wrap(i); Pt a = t.p[idx], b = t.p[t.wrap(i+3)];
        X = a.x; Y = a.y; z = ground = a.h; yaw = std::atan2(b.y-a.y, b.x-a.x);
    }
    void step(const Track& t, const Input& in, float dt) {
        const float M=768, G=9.81f, CG=0.3f, R=0.36f;
        float c = std::cos(yaw), s = std::sin(yaw), v = std::hypot(vx, vy);
        // Full lock shrinks with speed to about what the front tyres can use.
        float lock = std::min(0.36f, 3.4f*(17 + 0.0075f*v*v)/std::max(v*v, 1.0f) + 0.02f);
        float target = in.steer*lock;
        steer += std::clamp(target-steer, -1.5f*dt, 1.5f*dt);
        float q = 0.6125f*v*v, df = q*(in.xmode ? 3.0f : 4.6f), drag = q*(in.xmode ? 0.95f : 1.35f);
        // Flying: going sideways or backwards loses downforce and the floor can lift.
        if (v > 20 && vx/v < 0.5f) df = vx < 0 ? -q*2.5f*(-vx/v) : df*std::max(0.0f, vx/v);
        float Fx = 0, Fy = 0, Mz = 0, Fz = 0, Tp = 0, Tr = 0, h[4], lat, mean = 0;
        idx = t.nearest(X, Y, idx);
        for (int i = 0; i < 4; i++) {
            w[i].surf = t.sample(X + c*w[i].x - s*w[i].y, Y + s*w[i].x + c*w[i].y, idx, z, h[i], lat);
            mean += h[i]/4;
        }
        float drive = 0, wm = (w[2].omega + w[3].omega)/2;
        if (in.reverse) drive = vx > -8 ? -1500*in.throttle : 0;
        else {
            drive = in.throttle*std::min(5200.0f, 750000/std::max(std::fabs(wm), 1.0f));
            if (in.tc) drive *= std::clamp(1 - ((wm*R - vx)/std::max(std::fabs(vx), 5.0f) - 0.1f)*6, 0.15f, 1.0f);
            if (in.tc && vx > 8) drive *= std::clamp(1 - (std::fabs(vy - 1.53f*r)/vx - 0.07f)*12, 0.0f, 1.0f); // rear sliding
            if (in.throttle < 0.05f && vx > 5) drive = -900; // engine braking + harvesting: lift-off oversteer
        }
        airborne = true;
        float diff = 150*(w[2].omega - w[3].omega); // read both wheels before either changes
        for (int i = 0; i < 4; i++) {
            Wheel& k = w[i]; bool front = i < 2;
            float ks = front ? 160000.0f : 185000.0f, x0 = M*G*(front ? 0.45f : 0.55f)/2/ks;
            float comp = x0 + h[i] - (z + pitch*k.x + roll*k.y);
            float cv = std::clamp((comp - k.comp)/dt, -3.0f, 3.0f); k.comp = comp;
            float N = comp > 0 ? std::max(0.0f, ks*comp + 9000*cv + std::max(0.0f, comp-0.07f)*600000) : 0;
            k.load = N; Fz += N; Tp += N*k.x; Tr += N*k.y; if (N > 0) airborne = false;

            float d = front ? steer : 0, cd = std::cos(d), sd = std::sin(d);
            float bx = vx - r*k.y, by = vy + r*k.x, u = bx*cd + by*sd, side = -bx*sd + by*cd;
            float ref = std::max(std::fabs(u), 3.0f);
            float ux = (k.omega*R - u)/ref/0.10f, uy = -side/ref/0.13f, sl = std::hypot(ux, uy);
            const float grip[] = {1.0f, 0.92f, 0.42f, 0.5f};
            float tf = 1 - std::min(0.3f, std::pow((k.temp-100)/100, 2.0f)*0.6f);
            float mu = (front ? 1.8f : 2.0f)*grip[k.surf]*tf*std::max(0.7f, 1 - 0.00003f*(N-2500));
            float F = sl > 1e-4f ? mu*N*std::sin(1.5f*std::atan(1.73f*sl))/sl : 0;
            float tx = F*ux, ty = F*uy;

            float heat = (std::fabs(tx*(k.omega*R-u)) + std::fabs(ty*side))*0.3f + 0.012f*N*std::fabs(u);
            k.temp += (heat/8000 - (k.temp-30)*(0.004f + 0.00008f*v)*(k.surf == GRASS ? 2 : 1))*dt;

            float T = front ? 0 : drive/2 - (i == 2 ? diff : -diff); // limited-slip diff
            k.omega += (T - tx*R)/1.5f*dt;
            float bt = in.brake*10000*(front ? 0.285f : 0.215f)/1.5f*dt;
            k.omega -= std::clamp(k.omega, -bt, bt); // brakes can lock, never reverse

            if (v > 0.1f) { // rolling resistance; gravel digs in
                float rr = N*(k.surf == GRAVEL ? 0.35f : k.surf == GRASS ? 0.06f : 0.012f)*std::min(1.0f, v);
                Fx -= rr*vx/v; Fy -= rr*vy/v;
            }
            float fx = tx*cd - ty*sd, fy = tx*sd + ty*cd;
            Fx += fx; Fy += fy; Mz += k.x*fy - k.y*fx;
        }
        float tireFx = Fx, tireFy = Fy;
        // Assist (T): damp rotation beyond what the steering asks for.
        float extra = std::fabs(r) - std::fabs(vx*steer/3.4f) - 0.08f;
        if (in.tc && !airborne && vx > 8 && extra > 0) Mz -= std::copysign(std::min(extra*40000, 14000.0f), r);
        if (v > 0.1f) { Fx -= drag*vx/v; Fy -= drag*vy/v; }
        Pt a = t.p[idx], b = t.p[t.wrap(idx+1)];
        float tx = b.x-a.x, ty = b.y-a.y, l = std::hypot(tx, ty), slope = (b.h-a.h)/l;
        if (!airborne) { float g = -M*G*slope/l; Fx += g*(tx*c + ty*s); Fy += g*(-tx*s + ty*c); }
        float ax = Fx/M + r*vy, ay = Fy/M - r*vx;
        vx += ax*dt; vy += ay*dt; r += Mz/1100*dt; yaw += r*dt;
        X += (vx*c - vy*s)*dt; Y += (vx*s + vy*c)*dt;
        vz += ((Fz - df)/M - G)*dt; z += vz*dt;
        dpitch += (Tp + tireFx*CG - df*(0.44f*1.87f - 0.56f*1.53f))/1000*dt; pitch += dpitch*dt;
        droll += (Tr + tireFy*CG)/300*dt; roll += droll*dt;
        if (airborne) { dpitch *= 1 - 0.3f*dt; droll *= 1 - 0.3f*dt; }
        ground = mean;
        if (z < mean - 0.15f) { z = mean - 0.15f; vz = std::max(vz, 0.0f); }
        float e; t.sample(X, Y, idx, z, e, lat); // barriers
        if (std::fabs(lat) > 22) {
            float nx = -ty/l, ny = tx/l, over = lat - std::copysign(22.0f, lat);
            X -= nx*over; Y -= ny*over; vx *= 0.3f; vy *= 0.3f; r *= 0.3f;
        }
    }
};
