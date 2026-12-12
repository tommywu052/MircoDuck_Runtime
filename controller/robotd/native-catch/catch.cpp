#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <new>
#include "frozen.inc"
#include "r83_data.inc"

namespace {
using V=std::array<double,3>;
using M=std::array<V,3>;
using J=std::array<double,14>;
constexpr int waiting=100000;
constexpr double deg=57.29577951308232088;
constexpr int other[14]={9,10,11,12,13,5,6,7,8,0,1,2,3,4};
constexpr int parity[14]={-1,-1,-1,-1,-1,1,1,-1,-1,-1,-1,-1,-1,-1};
double ease(double a){a=std::clamp(a,0.,1.);return a*a*(3-2*a);}
double dot(const V& a,const V& b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
V cross(const V& a,const V& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
V mul(const M& m,const V& v){return {dot(m[0],v),dot(m[1],v),dot(m[2],v)};}
M mul(const M& a,const M& b){
    M c{};
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)c[i][j]+=a[i][k]*b[k][j];
    return c;
}
struct Sole {double height;std::array<double,5> jac, forward;};
Sole sole(const double* q,const double* g,int side,bool full){
    double norm=std::hypot(g[0],g[1],g[2]);
    V up{-g[0]/norm,-g[1]/norm,-g[2]/norm},pos{},orig[5],axes[5];
    M rot{};for(int i=0;i<3;i++)rot[i][i]=1;
    for(int l=0;l<5;l++){
        const double* off=offset[side][l];V t=mul(rot,V{off[0],off[1],off[2]});
        for(int i=0;i<3;i++)pos[i]+=t[i];
        orig[l]=pos;
        M rest_m{};for(int i=0;i<3;i++)std::copy_n(rest[side][l][i],3,rest_m[i].begin());
        rot=mul(rot,rest_m);
        const double* a=axis[side][l];V unit{a[0],a[1],a[2]};axes[l]=mul(rot,unit);
        const double angle=q[(side?9:0)+l]-ref[side][l],sn=std::sin(angle),cs=std::cos(angle);
        M skew{{{0,-a[2],a[1]},{a[2],0,-a[0]},{-a[1],a[0],0}}},rr=mul(skew,skew);
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)rr[i][j]=double(i==j)+sn*skew[i][j]+(1-cs)*rr[i][j];
        rot=mul(rot,rr);
    }
    V direction{};
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)direction[j]+=rot[i][j]*up[i];
    const double (*verts)[3]=full?(side?full1:full0):(side?reduced1:reduced0);
    const size_t n=full?(side?std::size(full1):std::size(full0)):(side?std::size(reduced1):std::size(reduced0));
    double low=INFINITY;size_t nearest=0;
    for(size_t i=0;i<n;i++){
        double h=verts[i][0]*direction[0]+verts[i][1]*direction[1]+verts[i][2]*direction[2];
        if(h<low){low=h;nearest=i;}
    }
    Sole result{dot(pos,up)+low,{}};
    if(!full){
        V tip=mul(rot,V{verts[nearest][0],verts[nearest][1],verts[nearest][2]});
        for(int i=0;i<3;i++)tip[i]+=pos[i];
        for(int j=0;j<5;j++){V d=tip;for(int i=0;i<3;i++)d[i]-=orig[j][i];V lever=cross(axes[j],d);
            result.jac[j]=dot(lever,up);
            const double length=std::hypot(up[1],up[2]);
            result.forward[j]=length>1e-9 ? (lever[0]-result.jac[j]*up[0])/length : 0.;}
    }
    return result;
}
struct Control{
    explicit Control(int s):side(s){}
    int side,age=0,off=waiting,handoff=waiting,blend=waiting,aborted=0,hold=-1,high=0,low=0,risk=0,near=0;
    bool air=false,cut=false,asked=false, touched=false;
    int onset_tick=waiting, rescue_tick=waiting;
    double saved_gap=0, ankle_offset=0, pitch=0, rate=0, theta_rate=0,
           recovery_mix=0, highest=0, rescue_ankle=0, yaw_bias=0, capture_mm=0;
    J rescue_from{};
    double speed=0,last_clear=0,last_goal=0,prev_diff=0,stance_z=0;
    J fr{},cmd{},landing{};
    std::array<double,5> down{};
    std::array<double,51> gw{},tw{};
};
bool finite(const double* v,int count){return std::all_of(v,v+count,[](double x){return std::isfinite(x);});}
}
using Infer=int (*)(void*,const double*,double*);
extern "C" void* catch_create(int side){return side==0||side==1?new(std::nothrow) Control(side):nullptr;}
extern "C" void catch_destroy(void* opaque){delete static_cast<Control*>(opaque);}
extern "C" void catch_lower(void* opaque){if(opaque)static_cast<Control*>(opaque)->asked=true;}
extern "C" int catch_step(void* opaque,int age,const double* sensors,const double* joy,const double* previous,
                         Infer infer,void* context,double* output,int* phases){
    if(!opaque||!sensors||!joy||!previous||!infer||!output||!phases)return 1;
    Control& saved=*static_cast<Control*>(opaque);
    if(age!=saved.age||!finite(sensors,34)||!finite(joy,14)||!finite(previous,14))return 2;
    const double gravity_norm=std::hypot(sensors[3],sensors[4],sensors[5]);
    if(gravity_norm<.5||gravity_norm>1.5)return 2;
    Control c=saved;
    const auto& p=params[c.side];bool mirror=c.side==0;
    double obs[61]{};std::copy_n(sensors,34,obs);
    J measured{},q{},prev{},jt{};
    for(int j=0;j<14;j++)measured[j]=sensors[6+j]+bh[j];
    const double gap=(mirror?1.:-1.)*1000.*(sole(measured.data(),sensors+3,0,true).height-sole(measured.data(),sensors+3,1,true).height);
    for(int j=0;j<14;j++){
        int k=mirror?other[j]:j;double sign=mirror?parity[j]:1.;
        q[j]=measured[k]*sign;obs[6+j]=q[j]-bh[j];obs[20+j]=sensors[20+k]*sign;
        prev[j]=previous[k]*sign;jt[j]=joy[k]*sign;
    }
    if(mirror){obs[0]*=-1;obs[2]*=-1;obs[4]*=-1;}
    if(age==0)c.cmd=prev;
    c.speed=.55*c.speed+.45*(gap-c.last_clear)*50.;c.last_clear=gap;
    const double shift=ease((age-27)/56.),fold_age=age-p[0],filling=ease((fold_age+5)/std::max(1.,p[1]));
    const double relax=1.-ease((fold_age-6)/37.);
    c.high=age>=45&&gap>=8.?c.high+1:0;c.air|=c.high>=4;
    c.low=c.air&&gap<=2.5?c.low+1:0;
    const double tilt=std::acos(std::clamp(-obs[5],-1.,1.))*deg;
    c.gw[age%51]=gap;c.tw[age%51]=tilt;
    const auto [gmin,gmax]=std::minmax_element(c.gw.begin(),c.gw.end());
    const auto [tmin,tmax]=std::minmax_element(c.tw.begin(),c.tw.end());
    const bool held=age>=51&&fold_age>=50&&c.air&&*gmin>=8.&&*gmax-*gmin<=7.5&&*tmax-*tmin<=2.8;
    double difference=prev[11]-c.last_goal;
    bool reversed=age>0&&c.prev_diff*difference<0&&std::abs(difference)>.19&&std::abs(prev[11]-q[11])>.50&&gap<12&&fold_age>40;
    if(age>0&&std::abs(difference)>.016)c.prev_diff=difference;
    c.last_goal=prev[11];
    c.risk=c.air&&fold_age>12&&gap>12&&tilt>p[35]?c.risk+1:0;
    int reason=c.asked?5:c.low>=3?1:tilt>38.||c.risk>=3?2:age>=245?3:reversed?4:0;
    if(age<c.off&&(held||reason)){c.off=age;if(held&&!c.asked)c.hold=age-50;else c.aborted=reason;}
    const bool active=age<c.off;
    const int lower=std::max(0,age-c.off);
    const double decay=1.-ease(lower/32.);
    double gravity[3]={obs[3],obs[4],obs[5]};
    obs[4]-=p[3]*shift*relax*decay;
    obs[5]=-std::sqrt(std::max(.001,1.-obs[3]*obs[3]-obs[4]*obs[4]));
    const double ramp=c.aborted==2?p[37]:p[9];
    obs[48]=active?p[2]*shift+(1-p[2]*shift)*filling:((!c.aborted||c.aborted==2)&&ramp>0?1.-ease((lower+1)/std::max(1.,ramp)):0.);
    obs[49]=-1.;std::copy(c.fr.begin(),c.fr.end(),obs+34);
    if(age>=40 && tilt>=12 && c.onset_tick>age)c.onset_tick=age;
    const int onset_age=age-c.onset_tick;
    const auto& cfg=settings[c.side];
    const auto& rr=onset[c.side][std::clamp(onset_age,0,64)];
    const double mix=std::min(std::clamp((onset_age+1)/4.,0.,1.),std::clamp((43-onset_age)/10.,0.,1.))*active;
    for(int j=0;j<17;j++){
        int k=j<3?j:20+j-3;
        double v=j<3 ? rr[j]*(mirror && j!=1?-1.:1.) :
            (mirror?parity[j-3]*rr[3+other[j-3]]:rr[j]);
        double band=j<3?.22:1.;
        double delta=obs[k]-v;
        obs[k]-=cfg[j<3?1:2]*mix*(delta-std::clamp(delta,-band,band));
    }
    obs[48]*=cfg[27];
    if(infer(context,obs,c.fr.data())||!finite(c.fr.data(),14))return 3;
    J target{};
    for(int j=0;j<14;j++)target[j]=bh[j]+c.fr[j]+shift_pose[j]*p[4]*shift*relax*decay;
    const double fw=ease((fold_age-p[6])/18.)*(1.-ease((fold_age-p[6]-28)/36.))*active;
    for(int j=0;j<3;j++)target[11+j]+=fold_pose[j]*fw*p[5];
    for(int j:{3,4,12,13})target[j]+=std::clamp(p[7]*(target[j]-q[j]),-.36,.36)*(active?1.:decay*p[11]);
    if(!active){
        if(!c.cut){c.landing=prev;c.cut=true;}
        const double release=ease((lower-p[12])/std::max(1.,p[13]));
        for(int j=0;j<5;j++)target[j]=c.landing[j]*(1.-release)+target[j]*release;
        const double bend=-p[14]*ease(lower/9.)*(1.-ease((lower-22)/40.));
        target[2]-=.48*bend;target[3]+=bend;target[4]-=.48*bend;
        const double head=ease((lower+1)/std::max(1.,p[15]));
        for(int j=5;j<9;j++)target[j]=c.landing[j]*(1.-head)+target[j]*head;
        if(p[17]!=0&&lower<78){
            auto dz=sole(q.data(),gravity,1,false).jac;dz[0]*=.15;
            double norm=.018*.018;for(auto z:dz)norm+=z*z;
            const double w=ease((lower+1)/std::max(1.,p[18]))*(1.-ease((lower-p[19])/30.));
            for(int j=0;j<5;j++){
                double goal=std::clamp(-dz[j]/norm*p[17]*.001,-.45,.45)*w;
                c.down[j]+=std::clamp(goal-c.down[j],-.035,.035);target[9+j]+=c.down[j];
            }
        }else c.down.fill(0);
        if(lower<p[23]&&gap>-4){
            const Sole proposed=sole(target.data(),gravity,0,false);
            const double current=sole(q.data(),gravity,0,false).height;
            if(lower==0)c.stance_z=current;
            double bounded=std::clamp(proposed.height,c.stance_z-p[20]*.001,c.stance_z+p[21]*.001);
            c.stance_z=std::clamp(bounded,current-p[22]*.001,current+p[22]*.001);
            double norm=.012*.012;for(auto z:proposed.jac)norm+=z*z;
            for(int j=0;j<5;j++)target[j]+=std::clamp(proposed.jac[j]*(c.stance_z-proposed.height)/norm,-.4,.4);
        }
    }
    const double lim_sag=active?p[8]:p[10];
    for(int j=0;j<14;j++){
        double limit=j<5?(active?.26:p[16]):(j>=11?lim_sag:.26);
        c.cmd[j]+=std::clamp(std::clamp(target[j],lo[j],hi[j])-c.cmd[j],-limit,limit);
    }
    c.near=!active&&lower>=p[34]&&gap<=p[31]&&gap>=-10.&&c.speed<=55.?c.near+1:0;
    if(c.blend>age&&c.near>=p[32])c.blend=age;
    const int start=std::min(c.blend,c.off+99);
    const double span=c.blend<=c.off+99?p[33]:38.;
    c.handoff=int(std::ceil(start+span));
    double w=std::min(ease((age+1)/38.),1.-ease((age-start)/span));
    if(c.aborted==2){double begin=c.off+p[38];w=std::min(w,1.-ease((age-begin)/p[39]));c.handoff=std::min(c.handoff,int(std::ceil(begin+p[39])));}
    for(int j=0;j<14;j++){int k=mirror?other[j]:j;output[j]=(mirror?parity[j]:1)*(jt[k]+w*(c.cmd[k]-jt[k]));}
        // All corrections below use physical (unmirrored) joints and measured gravity.
    const int side=c.side, swing=side?9:0, support=side?0:9;
    const int dt=age-c.off, tm=age-c.onset_tick, remain=c.handoff-age;
    const int origin=side?71:118;
    const double* g=sensors+3;
    const auto& k=settings[side];
    auto bound=[&](double rate){
        for(int j=0;j<14;j++)output[j]=std::clamp(std::clamp(output[j],lo[j],hi[j]),previous[j]-rate,previous[j]+rate);
    };
    auto adjust_height=[&](const Sole& foot,double dz,double damping,double limit,double weight) {
        double denom=damping*damping;
        for(int j=2;j<5;j++)denom+=foot.jac[j]*foot.jac[j];
        for(int j=2;j<5;j++)output[swing+j]+=weight*std::clamp(foot.jac[j]*dz/denom,-limit,limit);
    };
    const double theta=std::asin(std::clamp(g[0],-1.,1.));
    const double pitch_rate=age?(theta-c.pitch)*50.:0.;
    c.rate=.68*c.rate+.32*pitch_rate;
    c.theta_rate=.60*c.theta_rate+.40*pitch_rate;
    c.pitch=theta;
    if(remain>0){
        int idx=std::clamp(int(std::min(tm>=0?double(origin+tm):age-k[6],side?155.:198.)),0,309);
        double wfold=k[7]*std::min(ease((tm+5)/8.),ease((c.off-age)/8.))*active;
        for(int j=swing+2;j<swing+5;j++){
            double diff=guide[side][idx][j]-output[j];
            output[j]+=wfold*(diff-std::clamp(diff,-.07,.07));
        }
        if(dt==0)c.saved_gap=std::max(0.,gap);
        c.touched|=dt>=3 && gap<=2.;
        double fade=ease(std::max(dt,0)/6.)*ease(remain/18.);
        if(dt>=0 && dt<100 && k[8]>0 && fade>.001){
            auto foot=sole(output,g,side,false);
            double pred=(foot.height-sole(output,g,1-side,false).height)*1000.;
            double desired=(c.touched?0.:c.saved_gap*(1.-ease(dt/k[9])))-k[10];
            adjust_height(foot,-.001*std::clamp(pred-desired,0.,28.),.015,.28,k[8]*fade);
        }
        bound(.27);
        idx=std::clamp(int(dt>=0?(side?160:204)+dt:std::min(tm>=0?double(origin+tm):age-k[6],side?158.:202.)),0,309);
        double lead=theta-std::asin(std::clamp(guide[side][idx][28],-1.,1.))+k[20]*std::clamp(sensors[1],-3.,3.);
        lead-=std::clamp(lead,-.055,.055);
        double demand=(side?1.:-1.)*std::clamp(k[19]*lead,-.26,.26)*ease((age-35)/20.)*ease(remain/16.);
        c.ankle_offset+=std::clamp(demand-c.ankle_offset,-.042,.042);
        output[support+4]+=c.ankle_offset;output[support+2]+=.2*c.ankle_offset;
        bound(.28);
        if(dt>=0 && gap<38. && k[21]>0){
            auto foot=sole(output,g,side,false);
            double distance=1000*(foot.height-sole(measured.data(),g,side,false).height);
            double zmin=-k[22]+std::clamp((-c.speed-100)*.025,0.,7.);
            double desired=std::min(std::max(distance,zmin),k[23]);
            adjust_height(foot,.001*(desired-distance),.015,.32,ease((dt+1)/7.)*ease(remain/15.)*k[21]);
        }
        bound(.28);
        const double tracking=(active?k[24]:k[25])*ease((age-18)/30.)*ease(remain/24.);
        for(int j=0;j<14;j++){
            double extra=(output[j]-measured[j])*(1./gain[side][j]-1)*tracking;
            if(j>=5 && j<9)extra*=k[26];
            output[j]+=std::clamp(extra,-.21,.21);
        }
        bound(.28);
        double rate=std::clamp(.6*c.rate+.4*sensors[1],-4.,4.);
        bool danger=!active && theta>.05 && rate>.22 && theta+k[28]*rate>k[29]/deg;
        c.recovery_mix=std::clamp(c.recovery_mix+(danger?.36:(theta<.09 && rate<.2?-.09:-.018)),0.,1.);
        double recovery=c.recovery_mix*ease(remain/8.);
        for(int j=0;j<14;j++)output[j]+=k[30]*recovery*(joy[j]-output[j]);
        double pitch_correction=std::clamp(.68*theta+.10*rate,0.,.35)*recovery*k[31];
        double depth=std::clamp((15.-gap)/15.,.2,1.);
        output[4]+=pitch_correction*(side?1.:depth);
        output[13]-=pitch_correction*(side?depth:1.);
        bound(.28);
        c.highest=std::max(c.highest,gap);
        if(active && c.highest>12 && k[32]>0){
            auto foot=sole(output,g,side,false);
            double pred=(foot.height-sole(measured.data(),g,1-side,false).height)*1000;
            double floor=std::min(k[33],std::max(8.,c.highest-6));
            adjust_height(foot,.001*std::clamp(floor-pred,0.,30.),.012,.4,k[32]);
        }
        bound(.28);
        // Locked support-landing position/roll gains are zero on both legs.
        if(!side && !c.aborted){
            double weight=ease((dt-k[42])/8.)*ease(remain/12.);
            if(weight>.0001){
                for(int start:{0,9})for(int j=start+2;j<start+5;j++){
                    double frac=1.+weight*(k[start?41:40]-1.);
                    output[j]=measured[j]+std::clamp((output[j]-measured[j])*frac,-.8,.8);
                }
                bound(.28);
            }
        }
        if(!active && c.rescue_tick>age && (c.aborted==1 || (c.aborted==2 && std::abs(gap)<9))){
            c.rescue_tick=age;std::copy_n(previous,14,c.rescue_from.begin());
        }
        if(c.rescue_tick<=age && k[43]>0){
            int elapsed=age-c.rescue_tick;
            double angle=theta+k[46]*std::clamp(.65*c.theta_rate+.35*sensors[1],-4.,4.);
            double desired=k[45]*std::clamp(angle-std::clamp(angle,-.035,.035),-.42,.42);
            c.rescue_ankle+=std::clamp(desired-c.rescue_ankle,-.046,.046);
            double weight=ease((elapsed+1)/4.)*ease(remain/10.);
            for(int j=0;j<14;j++){
                double cmd=c.rescue_from[j]+(joy[j]-c.rescue_from[j])*ease((elapsed+1)/k[44]);
                if(j==4)cmd+=weight*c.rescue_ankle;
                if(j==13)cmd-=weight*c.rescue_ankle;
                output[j]+=k[43]*(cmd-output[j]);
            }
            bound(.23);
        }
        if(side && tm>=0 && tm<90){
            int phase=std::clamp(dt>=0?160+dt:std::min(158,71+tm),0,309);
            const auto& ref_rate=onset[side][std::clamp(tm,0,64)];
            double angle=theta-std::asin(std::clamp(guide[side][phase][28],-1.,1.));
            double yaw=sensors[2]-ref_rate[2];yaw-=std::clamp(yaw,-.85,.85);
            double gate=ease((tm+1)/6.)*ease(remain/12.);
            double yaw_goal=std::clamp(-k[47]*yaw,-.34,.34)*gate;
            c.yaw_bias+=std::clamp(yaw_goal-c.yaw_bias,-.035,.035);
            output[0]+=c.yaw_bias;
            double forecast=angle+.13*(sensors[1]-ref_rate[1]);
            double goal=std::min(k[49],k[48]*std::clamp(forecast-.035,0.,.5))*gate;
            c.capture_mm+=std::clamp(goal-c.capture_mm,-2.,2.);
            if(c.capture_mm>.2){
                auto foot=sole(output,g,1,false);
                double a=.016*.016,b=0,d=a;
                for(int j=2;j<5;j++){
                    a+=foot.forward[j]*foot.forward[j];
                    b+=foot.forward[j]*foot.jac[j];
                    d+=foot.jac[j]*foot.jac[j];
                }
                double scale=.001*c.capture_mm/(a*d-b*b);
                for(int j=2;j<5;j++)
                    output[9+j]+=std::clamp(scale*(foot.forward[j]*d-foot.jac[j]*b),-.32,.32);
            }
            output[4]+=k[50]*std::clamp(forecast-std::clamp(forecast,-.08,.08),-.23,.23)*gate;
            bound(.28);
        }
    } else std::copy_n(joy,14,output);
    if(!finite(output,14))return 4;
    phases[0]=c.off;phases[1]=c.handoff;phases[2]=c.aborted;phases[3]=c.hold;
    c.age++;saved=c;return 0;
}
