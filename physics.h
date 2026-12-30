#pragma once
#include "tracks.h"
#include "tyres.h"
#include "power.h"
struct Input { float throttle=0, brake=0, steer=0; bool xmode=false, tc=true, reverse=false; };
struct Wheel { float x, y, omega=0, load=0, comp=0; Surf surf=ASPHALT; Tyre tyre; float wear=0, psi=23; };
struct Car {
    float X=0, Y=0, yaw=0, vx=0, vy=0, r=0, z=0, vz=0, pitch=0, dpitch=0, roll=0, droll=0, steer=0, ground=0;
    int idx=0; bool airborne=false;
    float wingCz=1.4f, wingCd=0.35f; // rear wing share of downforce and drag
    Wheel w[4] = {{1.87f,0.8f},{1.87f,-0.8f},{-1.53f,0.8f},{-1.53f,-0.8f}};
    Setup setup; Power pt;
    // Back to the track without new tyres, fuel or charge.
    void recover(const Track& t) {
        Car old = *this; reset(t, idx); pt = old.pt; pt.gear = 1;
        for (int i = 0; i < 4; i++) { w[i].tyre = old.w[i].tyre; w[i].wear = old.w[i].wear; }
    }
    void reset(const Track& t, int i) {
        Setup keep = setup; bool box = pt.autoBox; *this = Car(); setup = keep; pt.autoBox = box; pt.fuel = keep.fuel; idx = t.wrap(i); Pt a = t.p[idx], b = t.p[t.wrap(i+3)];
        X = a.x; Y = a.y; z = ground = a.h; yaw = std::atan2(b.y-a.y, b.x-a.x);
    }
    void step(const Track& t, const Input& in, float dt) {
        const float DRY=768, M=DRY+pt.fuel, G=9.81f, CG=0.3f, R=0.36f;
        float c = std::cos(yaw), s = std::sin(yaw), v = std::hypot(vx, vy);
        // Full lock shrinks with speed to about what the front tyres can use.
        float lock = std::min(0.36f, 3.4f*(17 + 0.0075f*v*v)/std::max(v*v, 1.0f) + 0.02f);
        float target = in.steer*lock;
        steer += std::clamp(target-steer, -1.5f*dt, 1.5f*dt);
        float q = 0.6125f*v*v, body = q*(in.xmode ? 3.0f : 4.6f), drag = q*(in.xmode ? 0.95f : 1.35f);
        // Swap the stock rear wing's share for the fitted wing (flattened in straight-line mode).
        float extraDf = q*(wingCz - 1.4f)*(in.xmode ? 0.55f : 1.0f), df = body + extraDf;
        drag += q*(wingCd - 0.35f)*(in.xmode ? 0.5f : 1.0f);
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
            drive = pt.update(dt, in.throttle, in.brake, wm, v, setup.gearing);
            if (in.tc) drive *= std::clamp(1 - ((wm*R - vx)/std::max(std::fabs(vx), 5.0f) - 0.1f)*6, 0.15f, 1.0f);
            if (in.tc && vx > 8) drive *= std::clamp(1 - (std::fabs(vy - 1.53f*r)/vx - 0.07f)*12, 0.0f, 1.0f); // rear sliding
            if (in.throttle < 0.05f && vx > 5) drive = -900; // engine braking + harvesting: lift-off oversteer
        }
        airborne = true;
        float diff = 150*(w[2].omega - w[3].omega); // read both wheels before either changes
        for (int i = 0; i < 4; i++) {
            Wheel& k = w[i]; bool front = i < 2;
            float spring = front ? setup.springF : setup.springR;
            float ks = (front ? 160000.0f : 185000.0f)*spring, x0 = DRY*G*(front ? 0.45f : 0.55f)/2/ks;
            float comp = x0 + h[i] - (z + pitch*k.x + roll*k.y);
            float cv = std::clamp((comp - k.comp)/dt, -3.0f, 3.0f); k.comp = comp;
            float N = comp > 0 ? std::max(0.0f, ks*comp + 9000*std::sqrt(spring)*cv + std::max(0.0f, comp-0.07f)*600000) : 0;
            k.load = N; Fz += N; Tp += N*k.x; Tr += N*k.y; if (N > 0) airborne = false;

            float d = front ? steer : 0, cd = std::cos(d), sd = std::sin(d);
            float bx = vx - r*k.y, by = vy + r*k.x, u = bx*cd + by*sd, side = -bx*sd + by*cd;
            float ref = std::max(std::fabs(u), 3.0f);
            float ux = (k.omega*R - u)/ref/0.10f, uy = -side/ref/0.13f, sl = std::hypot(ux, uy);
            const float grip[] = {1.0f, 0.92f, 0.42f, 0.5f};
            int c3 = (int)setup.compound; const float cg[] = {1.03f, 1.0f, 0.97f}, cw[] = {2.0f, 1.0f, 0.6f};
            float opt = front ? 24.0f : 21.5f, off = (k.psi - opt)/5;
            float tf = tyreGrip(k.tyre)*cg[c3]*(1 - std::min(0.08f, off*off*0.1f))*(1 - 0.12f*k.wear - 0.5f*std::max(0.0f, k.wear - 0.7f));
            float mu = (front ? 1.8f : 2.0f)*grip[k.surf]*tf*std::max(0.7f, 1 - 0.00003f*(N-2500));
            float F = sl > 1e-4f ? mu*N*std::sin(1.5f*std::atan(1.73f*sl))/sl : 0;
            float tx = F*ux, ty = F*uy;

            float slide = std::fabs(tx*(k.omega*R-u)) + std::fabs(ty*side), flex = 0.012f*N*std::fabs(u)*(1 + std::max(-0.2f, (opt - k.psi)*0.04f));
            k.psi = (front ? setup.psiF : setup.psiR)*(273 + k.tyre.core)/353; // set on 80 C blankets
            k.wear = std::min(1.0f, k.wear + slide*cw[c3]*(1 + std::max(0.0f, surfaceTemp(k.tyre) - 120)/30)/30e6f*dt);

            float T = front ? 0 : drive/2 - (i == 2 ? diff : -diff); // limited-slip diff
            k.omega += (T - tx*R)/1.5f*dt;
            float bt = in.brake*10000*(front ? setup.bias : 100 - setup.bias)*0.005f/1.5f*dt;
            float braked = std::clamp(k.omega, -bt, bt); k.omega -= braked; // brakes can lock, never reverse
            float brakeW = std::fabs(braked*k.omega)*1.5f/dt; // disc heat soaks through the rim into the core
            heatTyre(k.tyre, i % 2 == 0, front, N, ty, slide, flex, brakeW*0.003f, v, k.surf == GRASS, dt, 1 + (k.psi - opt)*0.06f);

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
        vx += ax*dt; vy += ay*dt; r += Mz/(1100*M/DRY)*dt; yaw += r*dt;
        X += (vx*c - vy*s)*dt; Y += (vx*s + vy*c)*dt;
        vz += ((Fz - df)/M - G)*dt; z += vz*dt;
        dpitch += (Tp + tireFx*CG - (df - extraDf)*(0.44f*1.87f - 0.56f*1.53f) + extraDf*1.6f)/1000*dt; pitch += dpitch*dt;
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
