// Two-dimensional adaptation of Oh et al., IROS 2021, IV-B.
// Generates one raw record (8 double coordinates, 1 double path index) per step.
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <vector>

using V = Eigen::Vector2d;
using M = Eigen::Matrix2d;
using Path = std::vector<V>;
constexpr double step = .012, clearance = .065, initial = .068, desired = .072;
constexpr int K = 16; // number of intervals of the Gauss-Newton path
static std::mt19937 rng;
double draw(double lo=0, double hi=1) {
    return lo + (hi-lo)*std::generate_canonical<double,53>(rng);
}
// Name each draw explicitly so compiler argument evaluation order cannot
// alter which scalar corresponds to which axis.
V draw_xy(double xmin, double xmax, double ymin, double ymax) {
    double y=draw(ymin,ymax);
    double x=draw(xmin,xmax);
    return V(x,y);
}
bool inside(const V &p) {
    return p.minCoeff() >= 0 && p.maxCoeff() <= .5;
}
double segdist(const V &a, const V &b, const V &o) {
    V v=b-a;
    double t=std::clamp((o-a).dot(v)/std::max(1e-25,v.squaredNorm()),0.,1.);
    return (a+t*v-o).norm();
}
// Goal-biased RRT. For blocked chords choose a consistent obstacle side.
// Reject crossings of the opposite radial ray from the disk centre.
Path rrt(V s, V g, V o) {
    V dir=(g-s).normalized(), side(dir.y(),-dir.x());
    if (side.dot(o-s)>0) side=-side;
    auto free_edge=[&](V p, V q) {
        if (segdist(p,q,o)<initial) return false;
        double a=(p-o).dot(dir), b=(q-o).dot(dir);
        if (a*b>0 || std::abs(a-b)<1e-12) return true;
        return side.dot((p-o)+(q-p)*(a/(a-b)))>=0;
    };
    Path nodes={s};
    std::vector<int> parents={-1};
    if (free_edge(s,g)) return {s,g};
    for(int iter=0;iter<600;++iter) {
        double r=draw();
        V aim;
        if (r<.25) aim=g;
        else if (r<.45) {
            double along=draw(-.04,.04);
            double across=draw(.085,.12);
            aim=o+side*across+dir*along;
        }
        else aim=draw_xy(0,.5,0,.5);
        int best=0;
        for (int j=1;j<int(nodes.size());++j)
            if((nodes[j]-aim).squaredNorm()<(nodes[best]-aim).squaredNorm()) best=j;
        V d=aim-nodes[best];
        if(d.norm()<1e-9) continue;
        V p=nodes[best]+d*std::min(1.,.048/d.norm());
        if(!free_edge(nodes[best],p)) continue;
        nodes.push_back(p); parents.push_back(best);
        if(!free_edge(p,g)) continue;
        Path result={g,p};
        for(int j=best;j>=0;j=parents[j]) result.push_back(nodes[j]);
        std::reverse(result.begin(),result.end());
        return result;
    }
    return {};
}

// Parameterise the polygon by arc length, sampling uniformly for optimization
// or at the controller's spatial step for deployment. Endpoints stay fixed.
Path resample(const Path &p, bool uniform) {
    std::vector<double> t{0};
    for(size_t i=1;i<p.size();++i) t.push_back(t.back()+(p[i]-p[i-1]).norm());
    int n=uniform ? K : std::max(1,int(std::ceil(t.back()/step-1.e-10)));
    Path out{p.front()};
    size_t j=1;
    for(int i=1;i<n;++i) {
        double u=uniform ? i*t.back()/n : i*step;
        while(t[j]<u) ++j;
        out.push_back(p[j-1]+(p[j]-p[j-1])*((u-t[j-1])/(t[j]-t[j-1])));
    }
    out.push_back(p.back());
    return out;
}
constexpr double penalty=60.;
double objective(const Path &p, V o) {
    double f=0.;
    for(int i=1;i<=K;++i) {
        double h=std::max(0.,desired-(p[i]-o).norm());
        f+=(p[i]-p[i-1]).squaredNorm()+penalty*h*h;
    }
    return f;
}
Path optimize(const Path &raw, V o) {
    Path p=resample(raw,true);
    for (int k=0;k<20;++k) {
        // Residuals are consecutive displacements and sqrt(w)*max(0,R-d).
        // J'J has 2x2 blocks with -I off-diagonals. Solve by block elimination.
        M inv[K]; V change[K+1];
        inv[0].setZero();
        change[0].setZero(); change[K].setZero();
        for (int i=1;i<K;++i) {
            M h=(2.+1e-4)*M::Identity();
            V r=p[i-1]+p[i+1]-2*p[i];
            V u=p[i]-o;
            double d=u.norm();
            if(d<desired) {
                if(d<1e-9) return {};
                u/=d;
                h+=penalty*u*u.transpose();
                r+=penalty*(desired-d)*u;
            }
            inv[i]=(h-inv[i-1]).inverse();
            change[i]=inv[i]*(r+change[i-1]);
        }
        double maxstep=0;
        for(int i=K-1;i>0;--i) {
            change[i]+=inv[i]*change[i+1];
            maxstep=std::max(maxstep,change[i].norm());
        }
        if(maxstep<1.e-7) break;
        double base=objective(p,o);
        bool ok=false;
        for(double a=1.;a>=1./128;a*=.5) {
            Path z=p;
            for(int i=1;i<K;++i) z[i]+=a*change[i];
            if(objective(z,o)<base) { p=std::move(z);ok=true;break; }
        }
        if(!ok) break;
    }
    return resample(p,false);
}
int main(int argc, char **argv) {
    if(argc!=4) return 1;
    int count=std::stoi(argv[1]); rng.seed(std::stoul(argv[2]));
    std::ofstream file(argv[3],std::ios::binary|std::ios::trunc);
    int n=0, rejected=0, detours=0;
    while(n<count && rejected<1000+count) {
        V o=draw_xy(.19,.31,.18,.30);
        V g=V(.085+.165*(n%3),.455)+draw_xy(-.015,.015,-.015,.015);
        V s;
        double mode=draw();
        do {
            if(mode<.50) s=draw_xy(.195,.305,.025,.065);
            else if(mode<.75) s=draw_xy(.02,.48,.02,.43);
            else {
                double a=draw(-M_PI,M_PI);
                V u(std::cos(a),std::sin(a));
                if(mode<.90) s=o+draw(.076,.15)*u;
                else s=g+draw(.013,.095)*u;
            }
        } while(!inside(s) || (s-g).norm()<.013 || (s-o).norm()<.076);
        Path raw=rrt(s,g,o);
        if(raw.empty()) { ++rejected;continue; }
        Path p=optimize(raw,o);
        bool valid=!p.empty();
        for(size_t j=1;j<p.size();++j)
            valid &= inside(p[j]) && segdist(p[j-1],p[j],o)>=clearance;
        if(!valid) { ++rejected;continue; }
        detours+=(raw.size()>2);
        for(size_t j=1;j<p.size();++j) {
            V a=p[j]-p[j-1];
            double row[]={p[j-1].x(),p[j-1].y(),g.x(),g.y(),o.x(),o.y(),a.x(),a.y(),double(n)};
            file.write(reinterpret_cast<const char*>(row),sizeof(row));
        }
        ++n;
    }
    file.close();
    std::cout<<"{\"rrt_detours\":"<<detours<<",\"rejected\":"<<rejected<<"}\n";
    return (!file || n!=count) ? 2 : 0;
}
