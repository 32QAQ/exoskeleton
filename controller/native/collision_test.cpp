#include "collision.h"
#include <cassert>
#include <iostream>
int main(){
    Collision c;c.cap=.25;c.pulse(1,.18,1);
    assert(c.step(0,1.04,.004)==0);
    for(int i=0;i<25;i++){double q=c.step(20,1.02+i*.004,.004);assert(q<=0 && q>=-.25);}
    assert(c.step(-20,1.13,.004)>=0); // reversal never carries the old torque sign
    assert(c.step(0,1.14,.004)==0);
    assert(c.step(20,1.181,.004)==0);
    for(double cap:{0.,.01,.10,.12,.40,1.2})for(double v:{-100.,-5.,-.15,0.,.15,5.,100.}){
        c.cap=cap;c.pulse(.7,.18,2);
        for(int i=0;i<60;i++){double q=c.step(v,2+i*.004,.004);assert(std::abs(q)<=cap*.7+1e-9);assert(q*v<=0);}
    }
    std::cout<<"collision cap, zero, reversal, expiry and passive torque tests passed\n";
}
