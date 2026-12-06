#include "arm.h"
#include "check.h"
#include <fstream>
#include <limits>
int main() {
    using namespace arm;
    unsigned samples=0; double worst=0;
    for(int y=10;y<=170;y+=20) for(int a=10;a<=80;a+=10) for(int f=10;f<=120;f+=10) {
        Joints q{double(y),double(a),double(f)}, decoded{};
        if (!safe(q)) continue;
        Point p=forward(q);
        if(!inverse(p,decoded)) return 2;
        Point actual=forward(decoded);
        worst=fmax(worst,hypot(hypot(actual.x-p.x,actual.y-p.y),actual.z-p.z));
        ++samples;
    }
    std::printf("round_trips=%u worst_cm=%.12g\n",samples,worst);
    check(samples>500 && worst<1e-8,"independent FK/IK grid");
    Joints q{};
    check(inverse({18,0,5},q),"fully extended boundary");
    check(!inverse({18.01,0,5},q),"outside reach");
    check(!inverse({2,2,-1},q),"ground veto");
    check(!inverse({0,0,14},q),"singular yaw");
    check(!inverse({0,1,std::numeric_limits<double>::quiet_NaN()},q),"nonfinite input");
    Planner arm;
    check(arm.command(forward({60,55,20}),0),"accept safe target");
    std::ofstream out("examples/motion.csv");
    out<<"t_ms,yaw_deg,shoulder_deg,flex_deg,held\n";
    for(uint32_t t=0;t<=600;t+=20) {
        auto prev=arm.pose;
        arm.tick(t);
        if(!safe(arm.pose) || fabs(arm.pose.yaw-prev.yaw)>2.00001 ||
           fabs(arm.pose.shoulder-prev.shoulder)>2.00001 || fabs(arm.pose.flex-prev.flex)>2.00001) return 3;
        out<<t<<','<<arm.pose.yaw<<','<<arm.pose.shoulder<<','<<arm.pose.flex<<','<<arm.stopped<<'\n';
    }
    check(arm.stopped,"stale input holds");
    for (int i=0;i<8;i++) if(!arm.save()) return 4;
    check(!arm.save(),"waypoint capacity");
    check(arm.replay(7,700),"replay stored pose");
    check(!arm.replay(8,701) && arm.stopped,"out of bounds holds");
    arm.command(forward({60,55,20}),710); arm.hold(); auto prev=arm.pose; arm.tick(730);
    check(arm.stopped && arm.pose.yaw==prev.yaw,"emergency hold");
    check(out.good(),"desktop trace");
}
