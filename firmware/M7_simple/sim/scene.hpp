#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <array>
using std::min;using std::max;using std::clamp;
constexpr double pi=3.141592653589793,dt=.02;
struct Rect{double x,y,X,Y,z;};
#include "m7_field_geometry.h"
struct Pose{double x,y,h;};
using Samples=std::array<int,3>;
// M7_simple sim copy: frontTilt (rad, positive = down) added; everything else as M7_30cm/scene.hpp.
struct Profile{double frontTilt=0;int ms=100;double vertical=.0873, range=.52,gain=1,skew=0,yaw=0,mount=0,boxShift=0,railShift=0,pitch=0,insetError=0,extra=0;int protrusion=0;bool jitter=false,oldSpacing=false,flat=false;};
inline double ground(double x,double y){return x<rampW?deck*clamp(min(y-inset,L-inset-y)/rampRun,0.,1.):0.;}
inline double slope(Pose p){return ground(p.x-.001,p.y+.002)>ground(p.x-.001,p.y-.002)?deck/rampRun:(ground(p.x,p.y+.002)<ground(p.x,p.y-.002)?-deck/rampRun:0.);}
inline double wrap(double a){return std::remainder(a,2*pi);}
inline void move(Pose &p,double left,double right){
    double d=.5*(left+right)*dt,a=(right-left)*dt/track;
    p.x+=d*cos(p.h+a*.5);p.y+=d*sin(p.h+a*.5);p.h=wrap(p.h+a);
}
struct TestObstacle{
    double x,y,a,b,heading;
    bool circle;
    double ray(double ox,double oy,double dx,double dy)const{
        double vx=ox-x,vy=oy-y;
        if(circle){
            double proj=vx*dx+vy*dy;
            double disc=proj*proj-vx*vx-vy*vy+a*a;
            if(disc<0)return 10;
            double near=-proj-sqrt(disc),far=-proj+sqrt(disc);
            return near>0?near:far>0?far:10;
        }
        double c=cos(heading),s=sin(heading);
        double px=c*vx+s*vy,py=-s*vx+c*vy,ux=c*dx+s*dy,uy=-s*dx+c*dy;
        if(std::abs(ux)<1e-10)ux=1e-10;
        if(std::abs(uy)<1e-10)uy=1e-10;
        double u=(-a-px)/ux,v=(a-px)/ux,m=(-b-py)/uy,n=(b-py)/uy;
        double lo=max(min(u,v),min(m,n)),hi=min(max(u,v),max(m,n));
        return hi>=lo && hi>0?(lo>0?lo:hi):10;
    }
    bool overlaps(double ox,double oy,double ax,double ay,double h) const{
        double c=cos(h),s=sin(h),dx=x-ox,dy=y-oy;
        if(circle){
            double i=c*dx+s*dy,j=-s*dx+c*dy;
            return std::hypot(i-clamp(i,-ax,ax),j-clamp(j,-ay,ay))<=a;
        }
        double co=cos(heading),si=sin(heading);
        for(double axis:{h,h+pi/2,heading,heading+pi/2}){
            double u=cos(axis),v=sin(axis);
            if(std::abs(dx*u+dy*v)>ax*std::abs(c*u+s*v)+ay*std::abs(-s*u+c*v)
               +a*std::abs(co*u+si*v)+b*std::abs(-si*u+co*v))return false;
        }return true;
    }
};
struct Scene{
    std::vector<TestObstacle> tests;
    void scenario(int id){
        if(id<6 || id>13)return;
        // Put the legacy straight-corridor shapes along the right field rail.
        obs.erase(obs.begin(),obs.begin()+3);
        auto box=[&](double lo,double hi,double face,double angle=0.){
            tests.push_back({W-(.02+face)/2,(lo+hi)/2,(hi-lo)/2,(face-.02)/2,pi/2+angle,false});
        };
        if(id==6)return;
        if(id==10){tests.push_back({W-.16,1.19,.11,.11,0,true});return;}
        if(id==13){box(1.10,1.27,.52);box(1.85,2.02,.48);return;}
        box(1.10,id==8?1.53:1.27,.26,id==9?25*pi/180:0.);
        if(id==11)box(1.43,1.60,.24);
        if(id==12)box(1.85,2.02,.24);
    }
    Profile cfg;std::vector<Rect> obs;
    explicit Scene(Profile f):cfg(f),obs(std::begin(objects),std::end(objects)){
        for(size_t i=0;i<obs.size()-1;i++){obs[i].x+=cfg.boxShift;obs[i].X+=cfg.boxShift;}
    }
    static double rayBox(double x,double y,double dx,double dy,const Rect &r){
        double a=(r.x-x)/dx,b=(r.X-x)/dx,c=(r.y-y)/dy,d=(r.Y-y)/dy;
        double lo=max(min(a,b),min(c,d)),hi=min(max(a,b),max(c,d));
        return hi>=lo && hi>0?(lo>0?lo:hi):10.;
    }
    static double bias(int i,double mm){
        const double cal[2][4]={{-16,-8,-8,-6},{-1,-2,1,6}};
        double u=clamp((mm-50)/50,0.,3.);int k=int(u);
        return cal[i-1][k]+(u-k)*(cal[i-1][min(3,k+1)]-cal[i-1][k]);
    }
    Samples scan(Pose p,int tick,bool noise=true) const {
        Samples out;double c=cos(p.h),s=sin(p.h),g=cfg.flat?0:ground(p.x,p.y);
        double grad=cfg.flat?0:slope(p),pitch=atan(grad*s)+cfg.pitch*(grad<0 && s>0 || grad>0 && s<0);
        for(int i=0;i<3;i++){
            double u=i==0?front:i==1?front-.085:rear+.060;
            if(i && cfg.oldSpacing)u=(front-.085+rear+.060)/2+(i==1?.070:-.070);
            double v=i?cy-halfw:cy+halfw-.040;
            double x=p.x+c*u-s*v,y=p.y+s*u+c*v,z=g+(i==0?.115:i==1?.080:.100)+u*sin(pitch);
            double best=cfg.range+1;
            for(double off:{-.10,0.,.10}){
                double a=p.h+(i?-pi/2+cfg.yaw*(i==1?1:-1):0)+off,dx=cos(a),dy=sin(a);
                if(std::abs(dx)<1e-10)dx=1e-10;if(std::abs(dy)<1e-10)dy=1e-10;
                double down=tan((i?0.:pitch-cfg.frontTilt)-cfg.vertical);
                auto hit=[&](double t,double height){
                    if(t>cfg.range || t>=best || t<=0)return;
                    double base=cfg.flat?0:ground(x+t*dx,y+t*dy);
                    if(z+t*down<=base+height && z+t*(down+2*tan(cfg.vertical))>=base)best=t;
                };
                const Rect bounds{0,0,W,L,0};
                hit(rayBox(x,y,dx,dy,bounds),railH+cfg.railShift);
                for(auto &b:obs)hit(rayBox(x,y,dx,dy,b),b.z);
                for(auto &b:tests)hit(b.ray(x,y,dx,dy),.145);
                // Intersect the lower beam with the piecewise ramp floor.
                if(!cfg.flat && (g>0 || x<rampW+.1)){
                    double prev=0;
                    for(double t=.04;t<=min(cfg.range,best);t+=.04){
                        if(z+down*t<=ground(x+t*dx,y+t*dy)){best=min(best,.5*(prev+t));break;}prev=t;
                    }
                }
            }
            if(best>cfg.range){out[i]=-1;continue;}
            double mm=best*1000;if(i)mm+=bias(i,mm);
            if(cfg.jitter && noise)mm+=3*sin(tick*.71+i*3)+2*cos(tick*.19+i);
            out[i]=max(1,int(lround(mm)));
        }return out;
    }
    bool contact(Pose p) const{
        double c=cos(p.h),s=sin(p.h),a=(front-rear)*.5+cfg.extra,b=halfw+cfg.extra;
        double ox=p.x+c*(front+rear)/2-s*cy,oy=p.y+s*(front+rear)/2+c*cy;
        double ex=a*std::abs(c)+b*std::abs(s),ey=a*std::abs(s)+b*std::abs(c);
        if(cfg.protrusion){
            // Unmeasured upper fixture as a small disk on one front corner.
            // Its lateral extent stays within the main body, its nose projects past the plate.
            double u=front+.021,v=cy+cfg.protrusion*(halfw-.018);
            double x=p.x+c*u-s*v,y=p.y+s*u+c*v,r=.020;
            if(x-r<=0 || x+r>=W || y-r<=0 || y+r>=L)return true;
            for(auto &obj:obs)
                if(std::hypot(x-clamp(x,obj.x,obj.X),y-clamp(y,obj.y,obj.Y))<=r)return true;
            for(auto &obj:tests){
                if(obj.circle){
                    if(std::hypot(x-obj.x,y-obj.y)<=r+obj.a)return true;
                }else{
                    double vx=x-obj.x,vy=y-obj.y,cc=cos(obj.heading),ss=sin(obj.heading);
                    double dx=cc*vx+ss*vy,dy=-ss*vx+cc*vy;
                    if(std::hypot(dx-clamp(dx,-obj.a,obj.a),dy-clamp(dy,-obj.b,obj.b))<=r)return true;
                }
            }
        }
        if(ox-ex<=0||ox+ex>=W||oy-ey<=0||oy+ey>=L)return true;
        for(auto &o:tests)if(o.overlaps(ox,oy,a,b,p.h))return true;
        for(auto &r:obs){
            double x=(r.X+r.x)*.5-ox,y=(r.Y+r.y)*.5-oy,rx=(r.X-r.x)*.5,ry=(r.Y-r.y)*.5;
            if(std::abs(x)<=rx+ex && std::abs(y)<=ry+ey &&
               std::abs(c*x+s*y)<=a+rx*std::abs(c)+ry*std::abs(s) &&
               std::abs(-s*x+c*y)<=b+rx*std::abs(s)+ry*std::abs(c))return true;
        }return false;
    }
};
inline Profile profile(int n){
    Profile p;
    if(n==1){p.oldSpacing=true;}
    if(n==2){p.ms=120;p.range=.30;p.skew=.035;p.gain=.90;p.yaw=.05;p.jitter=true;p.pitch=-.07;p.boxShift=-.035;p.extra=.006;}
    if(n==3){p.ms=80;p.range=.60;p.skew=-.035;p.gain=1.10;p.yaw=-.05;p.jitter=true;p.railShift=-.012;p.boxShift=.025;p.extra=.006;}
    if(n==4){p.gain=.94;p.ms=120;p.oldSpacing=true;p.boxShift=-.055;p.jitter=true;p.railShift=.015;p.pitch=-.12;p.extra=.012;}
    if(n==5){p.pitch=-.18;p.range=.38;p.gain=.97;p.skew=.018;p.ms=80;p.boxShift=-.021;p.extra=.009;p.jitter=true;}
    if(n==14 || n==15 || n==18 || n==19){p.vertical=.18;p.range=.78;}
    if(n==15 || n==18 || n==19){p.ms=120;p.gain=1.04;p.skew=-.012;p.boxShift=.035;p.pitch=-.09;p.extra=.012;p.jitter=true;p.yaw=.043;}
    if(n==16 || n==17){p.protrusion=n==16?-1:1;p.vertical=.14;p.range=.46;p.jitter=true;p.extra=.006;p.gain=.975;p.skew=.015;p.boxShift=-.025;}
    return p;
}


