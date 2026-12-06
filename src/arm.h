#pragma once
#include <math.h>
#include <stdint.h>

namespace arm {
constexpr double pi = 3.141592653589793;
constexpr double rad = pi / 180.0;
constexpr double upper = 10, fore = 8, shoulderHeight = 5; // cm
struct Point { double x, y, z; };
struct Joints { double yaw, shoulder, flex; }; // degrees, positive flex bends downward

inline Point forward(Joints q) {
    const double a = q.shoulder * rad, b = (q.shoulder-q.flex) * rad;
    const double reach = upper*cos(a) + fore*cos(b);
    return {reach*cos(q.yaw*rad), reach*sin(q.yaw*rad),
            shoulderHeight + upper*sin(a) + fore*sin(b)};
}
inline bool safe(Joints q) {
    return q.yaw >= 0 && q.yaw <= 180 && q.shoulder >= 0 && q.shoulder <= 90 &&
           q.flex >= 0 && q.flex <= 135 && forward(q).z >= 1 &&
           upper*cos(q.shoulder*rad)+fore*cos((q.shoulder-q.flex)*rad) >= 0;
}
inline bool inverse(Point p, Joints &out) {
    if (!isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z) || p.y < 0 || p.z < 1) return false;
    const double r = hypot(p.x,p.y), h = p.z-shoulderHeight;
    if (r < 1e-7) return false; // yaw undefined
    const double d = (r*r+h*h-upper*upper-fore*fore)/(2*upper*fore);
    if (d < -1-1e-7 || d > 1+1e-7) return false;
    const double f = acos(fmax(-1,fmin(1,d)));
    Joints candidate{atan2(p.y,p.x)/rad,
                     (atan2(h,r)+atan2(fore*sin(f),upper+fore*cos(f)))/rad, f/rad};
    if (!safe(candidate)) return false;
    out = candidate;
    return true;
}
inline double boundedStep(double from, double to) { return from + fmax(-2,fmin(2,to-from)); }
struct Planner {
    Joints pose{90,45,45}, target = pose, points[8]{};
    unsigned count=0;
    bool stopped=true;
    uint32_t received=0;

    void hold() { stopped=true; target=pose; }
    bool command(Point p, uint32_t now) {
        if (!inverse(p,target)) { hold(); return false; }
        stopped=false; received=now; return true;
    }
    bool save() {
        if (count==8) return false;
        points[count++]=pose; return true;
    }
    bool replay(unsigned i,uint32_t now) {
        if (i>=count) { hold(); return false; }
        target=points[i]; stopped=false; received=now; return true;
    }
    void tick(uint32_t now) {
        if (stopped || now-received>500) { hold(); return; }
        Joints next{boundedStep(pose.yaw,target.yaw),boundedStep(pose.shoulder,target.shoulder),
                    boundedStep(pose.flex,target.flex)};
        if (safe(next)) pose=next; else hold();
    }
};
}
