// RDK SocketCAN friction loop. One addressed torque request also returns state.
// Build: g++ -std=c++17 -O2 -Wall -Wextra -pthread drag_rt.cpp -o drag_rt
#include <algorithm>
#include <array>
#include <cassert>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include <vector>

static volatile sig_atomic_t quitting=0;
static void interrupted(int){quitting=1;}
static double mono(){timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec*1e-9;}
static int sign(double x){return (x>0)-(x<0);}
static double delta_angle(double a,double b){return std::remainder(a-b,2359.296);}

struct Friction {
    static constexpr double debounce_seconds=.100;
    double fc=.05,boost=.2,cap=.12,slew=2,boost_slew=2,fade_start=60,fade_stop=90;
    double ramp=0,anchor=0,last_position=0,last_change=0,rest_since=0,boost_until=0;
    double previous_speed=0,velocity_filter=0,confirmed_since=0;
    int direction=0,candidate=0,phase=0; // 0 rest, 1 assist, 2 decelerating, 3 confirming
    bool armed=true,initialized=false;

    double step(double position,double velocity,double now,double dt){
        if(!initialized){initialized=true;anchor=last_position=position;last_change=now;rest_since=now;}
        double delta=delta_angle(position,last_position);last_position=position;
        if(std::abs(delta)>=.036-1e-8)last_change=now;
        // 4ms velocity filter, updated at native control rate, not web rate.
        velocity_filter += dt/(.004+dt)*(velocity-velocity_filter);
        double speed=std::abs(velocity_filter);
        int proposed=sign(velocity_filter);
        bool rest=std::abs(velocity)<=.06 && now-last_change>=.012;
        if(rest){
            if(rest_since==0)rest_since=now;
            if(now-rest_since>=.12){armed=true;anchor=position;}
            direction=candidate=0;confirmed_since=0;boost_until=0;ramp=0;phase=0;previous_speed=speed;
            return 0;
        }
        rest_since=0;
        // Every fresh start/reversal needs 100ms of consecutive same-direction
        // feedback. Neither high speed nor an old direction may bypass this.
        // A stopped/reversed sample cancels the entire candidate, not just boost.
        bool consistent=speed>=.06 && std::abs(velocity)>=.06 && velocity*proposed>0 &&
                        delta*proposed>=-.018 && now-last_change<=.12;
        if(!consistent){
            direction=candidate=0;confirmed_since=0;boost_until=0;ramp=0;phase=0;previous_speed=speed;
            return 0;
        }
        if(proposed!=candidate){candidate=proposed;confirmed_since=now;anchor=position-delta;}
        double moved=delta_angle(position,anchor);
        if(proposed!=direction){
            direction=0;boost_until=0;ramp=0;
            if(now-confirmed_since<debounce_seconds || moved*proposed<.036-1e-8){
                phase=3;previous_speed=speed;return 0;
            }
            direction=proposed;
            if(armed && speed<3){boost_until=now+.1;armed=false;}
        }
        if(!direction || now-last_change>.12){ramp=0;boost_until=0;phase=0;previous_speed=speed;return 0;}
        // Predict reaching rest 35ms ahead. Withdrawal is immediate; subsequent
        // intentional acceleration/reversal is never latched out for 250ms.
        double acceleration=(speed-previous_speed)/std::max(dt,.0001);
        previous_speed=speed;
        double stop_gain=1;
        if(acceleration<-std::max(3.,speed*2) && speed<8)
            stop_gain=std::clamp((speed+.035*acceleration)/std::max(speed,.06),0.,1.);
        if(stop_gain<.05)boost_until=0;
        double fade=std::clamp((fade_stop-speed)/(fade_stop-fade_start),0.,1.);
        double target=std::min(fc,cap)*std::clamp((speed-.06)/.24,0.,1.)*fade;
        double rate=slew;
        if(now<boost_until && speed<3){target=boost;rate=boost_slew;}
        target*=stop_gain;
        double magnitude=std::abs(ramp);
        // Never retain a larger previous command while the human is stopping.
        magnitude=target<magnitude?target:std::min(target,magnitude+rate*dt);
        ramp=direction*magnitude;phase=stop_gain<.95?2:1;
        return std::copysign(std::floor(std::abs(ramp)*100+1e-7)/100,ramp);
    }
};

struct Axis {
    int id=0,fault=0,error=0;bool active=true,seen=false,pending=false;
    Friction control;
    double position=0,velocity=0,torque=0,command=0,last_rx=0,started=0,last_tx=0;
    double speed_limit=120,torque_limit=.3,max_period=0,last_control=0;
    uint64_t tx=0,rx=0,backpressure=0;int stop_rx=0;
};

static can_frame request(int id,int mode,int16_t torque=0){
    can_frame f{};f.can_id=CAN_EFF_FLAG|0x18000|id;
    f.can_dlc=mode==0x1b?4:2;f.data[0]=mode;f.data[1]=0x0e;
    f.data[2]=static_cast<uint16_t>(torque)&255;f.data[3]=static_cast<uint16_t>(torque)>>8;
    return f;
}
static bool feedback(const can_frame& f,Axis& a,double now){
    if(f.can_id!=(CAN_EFF_FLAG|0x10000|(a.id<<8))||f.can_dlc!=8||f.data[0]!=0x0e)return false;
    auto i16=[&](int offset){return static_cast<int16_t>(uint16_t(f.data[offset])|(uint16_t(f.data[offset+1])<<8));};
    a.fault=f.data[1];a.position=i16(2)*.036;a.velocity=i16(4)*.015;a.torque=i16(6)*.01;
    a.last_rx=now;a.seen=true;a.pending=false;++a.rx;if(!a.active)++a.stop_rx;return true;
}
static int open_can(const std::string& name,const std::vector<Axis>& axes){
    int fd=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK,CAN_RAW);if(fd<0)throw std::runtime_error("socket failed");
    ifreq iface{};std::strncpy(iface.ifr_name,name.c_str(),IFNAMSIZ-1);
    if(ioctl(fd,SIOCGIFINDEX,&iface)<0){close(fd);throw std::runtime_error("CAN interface missing");}
    std::vector<can_filter> filters;
    for(auto& a:axes)filters.push_back({CAN_EFF_FLAG|0x10000|unsigned(a.id<<8),CAN_EFF_FLAG|CAN_RTR_FLAG|CAN_EFF_MASK});
    can_err_mask_t errors=CAN_ERR_MASK;
    if(setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FILTER,filters.data(),filters.size()*sizeof(can_filter))<0 ||
       setsockopt(fd,SOL_CAN_RAW,CAN_RAW_ERR_FILTER,&errors,sizeof(errors))<0){close(fd);throw std::runtime_error("CAN filter failed");}
    sockaddr_can address{};address.can_family=AF_CAN;address.can_ifindex=iface.ifr_ifindex;
    if(bind(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0){close(fd);throw std::runtime_error("CAN bind failed");}
    return fd;
}
static bool send_frame(int fd,const can_frame& f){return write(fd,&f,sizeof(f))==sizeof(f);}
static void stop(int fd,Axis& a,bool read_only,int error=0){
    if(!a.active)return;
    a.active=false;a.error=error;a.command=0;
    if(!read_only)for(int i=0;i<2;++i)if(!send_frame(fd,request(a.id,1)))a.error=6;
}

static void self_test(){
    assert(request(8,0x1b,-15).can_id==(CAN_EFF_FLAG|0x18008));
    assert(request(8,0x1b,-15).data[2]==0xf1&&request(8,0x1b,-15).data[3]==0xff);
    Axis a;a.id=8;can_frame f{};f.can_id=CAN_EFF_FLAG|0x10800;f.can_dlc=8;f.data[0]=14;
    f.data[2]=0xff;f.data[3]=0xff;f.data[4]=100;f.data[6]=15;
    assert(feedback(f,a,1)&&std::abs(a.position+.036)<1e-8&&a.velocity==1.5&&a.torque==.15);
    f.can_id|=CAN_RTR_FLAG;assert(!feedback(f,a,2));
    Friction c;c.fc=.15;c.cap=.4;double now=1,pos=0;
    for(int i=0;i<100;++i){now+=.002;assert(c.step(0,i%2?.015:-.015,now,.002)==0);}
    double command=0;
    for(int i=0;i<100;++i){now+=.002;pos+=.06;command=c.step(pos,5,now,.002);}
    assert(command==.15);
    // Continuous reversal regains compensation after direction debounce.
    for(int i=0;i<100;++i){now+=.002;pos-=.06;command=c.step(pos,-5,now,.002);}
    assert(command==-.15);
    for(int i=0;i<100;++i){now+=.002;command=c.step(pos,0,now,.002);}
    assert(command==0);
    // Check elapsed-time debounce at 500Hz and the measured ~229Hz rate.
    for(double dt:{.002,1./229.}){
        Friction d;d.fc=.15;d.cap=.4;d.boost_slew=10;
        double t=1,p=0,q=0;
        auto sample=[&](double v,bool move=true){
            t+=dt;if(move)p+=v*6*dt;return d.step(std::round(p/.036)*.036,v,t,dt);
        };
        for(int i=0;i<100;++i)assert(sample(0)==0);
        // Fast short reversals must never receive torque.
        for(int cycle=0;cycle<8;++cycle){
            for(int i=0;i<int(.06/dt);++i)assert(sample(5)==0);
            for(int i=0;i<int(.06/dt);++i)assert(sample(-5)==0);
        }
        for(int i=0;i<100;++i)assert(sample(0)==0);
        double first=t+dt;
        while(t+dt-first<.1-1e-9){assert(sample(2)==0);assert(d.boost_until==0);}
        while(t-first<.16)q=sample(2);
        assert(q==.2&&d.phase==1);double boost_end=d.boost_until;
        while(t-first<.5)q=sample(2);
        assert(q==.15&&d.boost_until==boost_end); // No periodic boost retrigger.
        first=t+dt;
        while(t+dt-first<.1-1e-9)assert(sample(-5)==0); // Drop previous sign immediately.
        while(t-first<.22)q=sample(-5);
        assert(q==-.15);
        assert(sample(0)==0);
        // Interrupted confirmation must start a full new 100ms window.
        for(int i=0;i<int(.07/dt);++i)assert(sample(5)==0);
        assert(sample(0)==0);
        first=t+dt;
        while(t+dt-first<.1-1e-9)assert(sample(5)==0);
        while(t-first<.22)q=sample(5);
        assert(q==.15);
        for(int i=0;i<100;++i)assert(sample(0)==0);
        // Velocity alone without any encoder position change cannot start.
        for(int i=0;i<100;++i)assert(sample(2,false)==0);
    }
    std::cout<<"native codec, rest, 100ms debounce, interrupted/reversed intent, continuous assist and boost tests passed\n";
}

int main(int argc,char** argv){
    if(argc==2&&std::string(argv[1])=="--self-test"){self_test();return 0;}
    int fd=-1;bool read_only=false;std::vector<Axis> axes;
    try{
        if(argc<3)throw std::runtime_error("usage: drag_rt can0 hz [--read-only]");
        int hz=std::stoi(argv[2]);read_only=argc>3&&std::string(argv[3])=="--read-only";
        if(hz<50||hz>500)throw std::runtime_error("invalid rate");
        if(!read_only&&(!getenv("HT_RDK_ALLOW_CONTROL")||std::string(getenv("HT_RDK_ALLOW_CONTROL"))!="1"))throw std::runtime_error("control disabled");
        std::string line;
        while(std::getline(std::cin,line)&&line!="START"){
            std::istringstream in(line);std::string op;Axis a;in>>op>>a.id>>a.control.fc>>a.control.boost>>a.control.cap>>a.control.slew>>a.control.boost_slew>>a.control.fade_start>>a.control.fade_stop>>a.speed_limit>>a.torque_limit;
            if(!in||op!="AXIS"||a.id<1||a.id>126||axes.size()>=8 ||
               !(a.control.fc>=0&&a.control.fc<=a.control.cap&&a.control.cap<=1.2&&a.control.boost>=a.control.fc&&a.control.boost<=3&&a.control.slew>0&&a.control.slew<=100&&a.control.boost_slew>0&&a.control.boost_slew<=100&&a.control.fade_start>0&&a.control.fade_stop>a.control.fade_start&&a.control.fade_stop<=90&&a.speed_limit>0&&a.speed_limit<=120&&a.torque_limit>0&&a.torque_limit<=6))throw std::runtime_error("invalid axis");
            for(auto& previous:axes)if(previous.id==a.id)throw std::runtime_error("duplicate axis");
            axes.push_back(a);
        }
        if(line!="START"||axes.empty()||(axes.size()>4&&hz>250))throw std::runtime_error("invalid start/rate for bus load");
        fd=open_can(argv[1],axes);
        signal(SIGTERM,interrupted);signal(SIGINT,interrupted);signal(SIGPIPE,SIG_IGN);
        fcntl(STDIN_FILENO,F_SETFL,O_NONBLOCK);fcntl(STDOUT_FILENO,F_SETFL,O_NONBLOCK);
        double started=mono(),lease=started+1.2,next=started,next_status=started;
        double max_period=0;uint64_t cycles=0,overruns=0;std::array<uint64_t,501> histogram{};
        size_t cursor=0;double slot=1./(hz*axes.size());
        std::string input;int bus_error=0;
        for(auto& a:axes){a.started=started;a.pending=true;if(!send_frame(fd,request(a.id,0)))throw std::runtime_error("initial read failed");}
        while(!quitting){
            double now=mono();
            pollfd descriptors[2]={{fd,POLLIN,0},{STDIN_FILENO,POLLIN,0}};
            double wake=next;
            for(auto& a:axes)if(a.active&&a.seen&&!a.pending)wake=std::min(wake,a.last_tx+1./hz);
            double remaining=std::max(0.,wake-now);timespec timeout{0,long(remaining*1e9)};
            int ready=ppoll(descriptors,2,&timeout,nullptr);now=mono();
            if(ready<0&&errno!=EINTR)throw std::runtime_error("poll failed");
            if(descriptors[1].revents&(POLLIN|POLLHUP)){
                char buffer[1024];ssize_t length=read(STDIN_FILENO,buffer,sizeof(buffer));
                if(length==0)break;
                if(length>0)input.append(buffer,length);
                size_t end;
                while((end=input.find('\n'))!=std::string::npos){
                    std::string command=input.substr(0,end);input.erase(0,end+1);
                    if(command=="HEARTBEAT")lease=now+1.2;
                    else if(command=="QUIT")quitting=1;
                    else if(command=="STOPALL")for(auto& a:axes)stop(fd,a,read_only);
                    else if(command.rfind("STOP ",0)==0){int id=std::stoi(command.substr(5));for(auto& a:axes)if(a.id==id)stop(fd,a,read_only);}
                }
            }
            if(descriptors[0].revents&POLLIN){
                can_frame frame{};
                for(int n=0;n<256&&read(fd,&frame,sizeof(frame))==sizeof(frame);++n){
                    if(frame.can_id&CAN_ERR_FLAG){
                        if((frame.can_id&0xf9)||((frame.can_id&4)&&(frame.data[1]&0x3f))||((frame.can_id&0x200)&&(frame.data[6]||frame.data[7])))bus_error=1;
                    }else for(auto& a:axes)if(feedback(frame,a,now))break;
                }
            }
            if(now>=next){
                auto& a=axes[cursor];cursor=(cursor+1)%axes.size();
                double dt=a.last_control?now-a.last_control:1./hz;a.last_control=now;max_period=std::max(max_period,dt);
                ++histogram[std::min<size_t>(500,size_t(dt*10000))];++cycles;
                if(now-next>slot)++overruns;
                next+=slot;if(next<now)next=now+slot; // never burst catch-up commands
                if(a.active){
                    int error=bus_error?3:now>lease?1:dt>.02?5:!a.seen?(now-started>.1?2:0):now-a.last_rx>.02?2:a.fault?4:(!read_only&&(std::abs(a.velocity)>a.speed_limit||std::abs(a.torque)>a.torque_limit))?7:0;
                    if(error)stop(fd,a,read_only,error);
                }
            }
            // Reply-paced per-axis control: an arriving state can be consumed
            // immediately, without waiting for that axis's next polling slot.
            for(auto& a:axes)if(a.active&&a.seen&&!a.pending&&now-a.last_tx>=1./hz){
                double dt=a.tx?std::min(.02,now-a.last_tx):1./hz;
                a.command=read_only?0:a.control.step(a.position,a.velocity,now,dt);
                if(send_frame(fd,request(a.id,read_only?0:0x1b,int16_t(std::lround(a.command*100))))){
                    if(a.tx)a.max_period=std::max(a.max_period,now-a.last_tx);
                    a.last_tx=now;++a.tx;a.pending=true;
                }else if(errno==ENOBUFS||errno==EAGAIN){++a.backpressure;a.last_tx=now;}
                else stop(fd,a,read_only,6);
            }
            if(now>=next_status){
                next_status=now+.02;uint64_t cumulative=0;double p99=0;
                for(size_t i=0;i<histogram.size();++i){cumulative+=histogram[i];if(cumulative>=cycles*.99){p99=(i+1)*.1;break;}}
                std::ostringstream out;out.precision(9);
                out<<"{\"backend\":\"cpp-socketcan\",\"target_hz\":"<<hz<<",\"loop_hz\":"<<cycles/(axes.size()*std::max(.001,now-started))<<",\"max_period_ms\":"<<max_period*1000<<",\"p99_period_ms\":"<<p99<<",\"overruns\":"<<overruns<<",\"bus_error\":"<<bus_error<<",\"axes\":[";
                bool first=true;for(auto& a:axes){if(!first)out<<',';first=false;
                    out<<"{\"id\":"<<a.id<<",\"active\":"<<(a.active?"true":"false")<<",\"error\":"<<a.error<<",\"fault\":"<<a.fault<<",\"phase\":"<<a.control.phase<<",\"boost\":"<<(now<a.control.boost_until?"true":"false")<<",\"position_deg\":"<<a.position<<",\"velocity_rpm\":"<<a.velocity<<",\"torque_nm\":"<<a.torque<<",\"command\":"<<a.command<<",\"age_ms\":"<<(a.seen?(now-a.last_rx)*1000:100000)<<",\"tx\":"<<a.tx<<",\"rx\":"<<a.rx<<",\"tx_hz\":"<<a.tx/std::max(.001,now-a.started)<<",\"rx_hz\":"<<a.rx/std::max(.001,now-a.started)<<",\"backpressure\":"<<a.backpressure<<",\"stop_rx\":"<<a.stop_rx<<"}";
                }out<<"]}\n";auto text=out.str();if(text.size()>4096)throw std::runtime_error("snapshot too large");
                // Atomic <= PIPE_BUF write; drop a telemetry frame if the UI
                // reader stalls, never delay motor control to render a page.
                ssize_t written=write(STDOUT_FILENO,text.data(),text.size());
                if(written<0&&errno==EPIPE)break;
            }
        }
        for(auto& a:axes)stop(fd,a,read_only);
        close(fd);return 0;
    }catch(const std::exception& e){
        if(fd>=0){for(auto& a:axes)stop(fd,a,read_only);close(fd);}
        std::cerr<<e.what()<<'\n';return 1;
    }
}
