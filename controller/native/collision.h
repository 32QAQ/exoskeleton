#pragma once
#include <algorithm>
#include <cmath>

// Passive contact resistance, in motor N.m. No position targets, gravity,
// friction feed-forward or persistent holding torque. Sign always opposes rpm.
struct Collision {
    double cap=0, strength=0, began=0, until=0, ramp=0;
    int direction=0;
    void pulse(double value,double duration,double now){
        strength=value;began=now;until=now+duration;ramp=0;direction=0;
    }
    double step(double rpm,double now,double dt){
        if(now>=until || std::abs(rpm)<.15){ramp=0;direction=0;return 0;}
        int next=rpm>0?-1:1;
        if(direction!=next)ramp=0;
        direction=next;
        double envelope=std::clamp(std::min((now-began)/.020,(until-now)/.025),0.,1.);
        double target=cap*strength*envelope*std::clamp((std::abs(rpm)-.15)/4.,0.,1.);
        ramp=std::min(target,ramp+cap*30*dt);
        return direction*std::floor(ramp*100+1e-8)/100;
    }
};
