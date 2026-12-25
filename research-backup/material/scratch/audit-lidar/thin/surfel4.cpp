#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <Eigen/Eigenvalues>
#include <unordered_map>
#include <cstdint>
#include <vector>
#include <cmath>
namespace py=pybind11;
using namespace Eigen;
using V=Vector3d;
using M=Matrix3d;
using K=uint64_t;
using Cloud=Matrix<double,Dynamic,3,RowMajor>;
using Vec6=Matrix<double,6,1>;
struct Cell {
    V mean=V::Zero(), n=V::Zero();
    M cov=M::Zero();
    double lambda=0,weight=0; V vs=V::Zero();
    int count=0; bool refresh=false;
    void put(const V& p){
        if(count>=480)return;
        ++count;
        V v=p-mean;
        mean+=v/count;
        cov.noalias()+=v*(p-mean).transpose();
        if(count<=24 || count%16==0)refresh=true;
    }
    void plane(){
        if(!refresh || count<6)return;
        refresh=false;
        SelfAdjointEigenSolver<M> eg;
        eg.computeDirect(cov);
        V a=eg.eigenvalues()/count;
        n=eg.eigenvectors().col(0);
        lambda=std::max(0.,a(0)); if(n.dot(vs)<0)n=-n;
        weight=(a(1)>4e-5 && a(0)<.32*a(1) && a(0)<.0012)?
            std::min(1.,a(1)/.0004)*std::min(1.,(a(1)-a(0))/(a(0)+1.e-8)*.18)/(1+lambda/.00045):0;
    }
};
static K key(int i,int j,int k){
    return (K(i+524288)<<40)+(K(j+524288)<<20)+K(k+524288);
}
struct Hash {size_t operator()(uint64_t x) const {x^=x>>30;x*=0xbf58476d1ce4e5b9UL;x^=x>>27;x*=0x94d049bb133111ebUL;return x^(x>>31);}};
struct LocalMap {
    std::unordered_map<K,Cell,Hash> cells;
    double size,inv;
    LocalMap(double resolution):size(resolution),inv(1/resolution){cells.reserve(80000);}
    void add(const Cloud& xyz){ add_from(xyz,V::Constant(1e30)); }
    void add_from(const Cloud& xyz,const V& o){
        const bool side=o(0)<1e29; const K twin=K(1)<<63;
        for(int k=0;k<xyz.rows();k++){
            V p=xyz.row(k); Vector3i j=(p*inv).array().floor().cast<int>(); K q=key(j(0),j(1),j(2)); Cell*c=&cells[q];
            if(side){V u=(o-p).normalized(); c->plane(); if(c->weight>0 && c->n.dot(u)<-.05) c=&cells[q|twin]; if(c->count<480)c->vs+=u;}
            c->put(p);
        }
    }
    py::tuple solve(const Cloud& xyz, const M& R,const V& t,double radius,double noise,double prior){
        Matrix<double,6,6> H=Matrix<double,6,6>::Zero();
        Vec6 b=Vec6::Zero(),J;
        int matched=0,good=0;double ss=0.,ws=0.;
        for(int j=0;j<xyz.rows();j++){
            V r=R*xyz.row(j).transpose(),p=r+t;
            V grid=p*inv;
            Vector3i c=grid.array().floor().cast<int>();
            double score=radius*radius;
            double e=0;
            Cell *hit=nullptr;
            // Search the adjacent 3x3x3 cells. A narrow residual also has to be spatially near.
            for(int ix=-1;ix<=1;ix++){
             double dx=std::max(0.,std::abs(c(0)+ix+.5-grid(0))-.5)*size;
             if(dx*dx>=score)continue;
             for(int iy=-1;iy<=1;iy++){
              double dy=std::max(0.,std::abs(c(1)+iy+.5-grid(1))-.5)*size;
              if(dx*dx+dy*dy>=score)continue;
              for(int iz=-1;iz<=1;iz++){
               double dz=std::max(0.,std::abs(c(2)+iz+.5-grid(2))-.5)*size;
               if(dx*dx+dy*dy+dz*dz>=score)continue;
               auto it=cells.find(key(c(0)+ix,c(1)+iy,c(2)+iz));
               if(it==cells.end())continue;
               Cell &a=it->second;
               a.plane(); if(a.weight<=0)continue;
               V v=p-a.mean;double err=a.n.dot(v);
               double cost=v.squaredNorm()+2.*err*err;
               if(cost<score){score=cost;hit=&a;e=err;}
              }
             }
            }
            if(!hit)continue;
            ++matched;
            if(std::abs(e)<.04)++good;
            double w=hit->weight/(1.+e*e/(noise*noise));
            J.head<3>()=r.cross(hit->n);
            J.tail<3>()=hit->n;
            H.noalias()+=w*(J*J.transpose());
            b.noalias()-=(w*e)*J;
            ss+=w*e*e;ws+=w;
        }
        H.diagonal().head<3>().array()+=prior*20.+1.e-8;
        H.diagonal().tail<3>().array()+=prior+1.e-8;
        Vec6 delta=H.ldlt().solve(b);
        return py::make_tuple(delta,matched,good,sqrt(ss/std::max(ws,.001)),H.diagonal().eval());
    }
    py::tuple linearize(const Cloud& xyz, const M& R,const V& t,double radius,double noise){
        Matrix<double,6,6> H=Matrix<double,6,6>::Zero();
        Vec6 b=Vec6::Zero(),J;
        int matched=0,good=0;double ss=0.,ws=0.;
        for(int j=0;j<xyz.rows();j++){
            V r=R*xyz.row(j).transpose(),p=r+t;
            V grid=p*inv;
            Vector3i c=grid.array().floor().cast<int>();
            double score=radius*radius;
            double e=0;
            Cell *hit=nullptr;
            // Search the adjacent 3x3x3 cells. A narrow residual also has to be spatially near.
            for(int ix=-1;ix<=1;ix++){
             double dx=std::max(0.,std::abs(c(0)+ix+.5-grid(0))-.5)*size;
             if(dx*dx>=score)continue;
             for(int iy=-1;iy<=1;iy++){
              double dy=std::max(0.,std::abs(c(1)+iy+.5-grid(1))-.5)*size;
              if(dx*dx+dy*dy>=score)continue;
              for(int iz=-1;iz<=1;iz++){
               double dz=std::max(0.,std::abs(c(2)+iz+.5-grid(2))-.5)*size;
               if(dx*dx+dy*dy+dz*dz>=score)continue;
               auto it=cells.find(key(c(0)+ix,c(1)+iy,c(2)+iz));
               if(it==cells.end())continue;
               Cell &a=it->second;
               a.plane(); if(a.weight<=0)continue;
               V v=p-a.mean;double err=a.n.dot(v);
               double cost=v.squaredNorm()+2.*err*err;
               if(cost<score){score=cost;hit=&a;e=err;}
              }
             }
            }
            if(!hit)continue;
            ++matched;
            if(std::abs(e)<.04)++good;
            double w=hit->weight/(1.+e*e/(noise*noise));
            J.head<3>()=r.cross(hit->n);
            J.tail<3>()=hit->n;
            H.noalias()+=w*(J*J.transpose());
            b.noalias()-=(w*e)*J;
            ss+=w*e*e;ws+=w;
        }
        return py::make_tuple(H,b,matched,good,sqrt(ss/std::max(ws,.001)),ws);
    }
    py::tuple linearize_side(const Cloud& xyz, const M& R,const V& t,double radius,double noise){
        Matrix<double,6,6> H=Matrix<double,6,6>::Zero();
        Vec6 b=Vec6::Zero(),J;
        int matched=0,good=0;double ss=0.,ws=0.;
        for(int j=0;j<xyz.rows();j++){
            V r=R*xyz.row(j).transpose(),p=r+t;
            V grid=p*inv;
            Vector3i c=grid.array().floor().cast<int>();
            double score=radius*radius;
            double e=0;
            Cell *hit=nullptr;
            // Search the adjacent 3x3x3 cells. A narrow residual also has to be spatially near.
            for(int ix=-1;ix<=1;ix++){
             double dx=std::max(0.,std::abs(c(0)+ix+.5-grid(0))-.5)*size;
             if(dx*dx>=score)continue;
             for(int iy=-1;iy<=1;iy++){
              double dy=std::max(0.,std::abs(c(1)+iy+.5-grid(1))-.5)*size;
              if(dx*dx+dy*dy>=score)continue;
              for(int iz=-1;iz<=1;iz++){
               double dz=std::max(0.,std::abs(c(2)+iz+.5-grid(2))-.5)*size;
               if(dx*dx+dy*dy+dz*dz>=score)continue;
               for(int tw=0;tw<2;tw++){
               auto it=cells.find(key(c(0)+ix,c(1)+iy,c(2)+iz)|(K(tw)<<63));
               if(it==cells.end())continue;
               Cell &a=it->second;
               a.plane(); if(a.weight<=0)continue; if(a.n.dot(r)>0)continue;
               V v=p-a.mean;double err=a.n.dot(v);
               double cost=v.squaredNorm()+2.*err*err;
               if(cost<score){score=cost;hit=&a;e=err;}
               }
              }
             }
            }
            if(!hit)continue;
            ++matched;
            if(std::abs(e)<.04)++good;
            double w=hit->weight/(1.+e*e/(noise*noise));
            J.head<3>()=r.cross(hit->n);
            J.tail<3>()=hit->n;
            H.noalias()+=w*(J*J.transpose());
            b.noalias()-=(w*e)*J;
            ss+=w*e*e;ws+=w;
        }
        return py::make_tuple(H,b,matched,good,sqrt(ss/std::max(ws,.001)),ws);
    }
    py::array_t<double> dump() const{
        std::vector<ssize_t> sh{(ssize_t)cells.size(),12}; py::array_t<double> o(sh); auto r=o.mutable_unchecked<2>(); size_t i=0;
        for(const auto&kv:cells){const Cell&c=kv.second; for(int k=0;k<3;k++){r(i,k)=c.mean(k);r(i,3+k)=c.n(k);} r(i,6)=c.lambda;r(i,7)=c.weight;r(i,8)=c.count;r(i,9)=double(kv.first>>40)-524288.;r(i,10)=double((kv.first>>20)&1048575)-524288.;r(i,11)=double(kv.first&1048575)-524288.;++i;}
        return o;
    }
    size_t buckets() const{return cells.bucket_count();}
    size_t count() const{return cells.size();}
};

// A separate voxel accumulator for export. Count unique scan IDs in time order,
// so repeated samples in one scan do not qualify as temporal support.
using XYZI=Matrix<double,Dynamic,4,RowMajor>;
struct Bucket{
    double x=0,y=0,z=0,sum=0;
    int n=0,nscan=0,first=-1,last=-1;
};
struct Aggregate {
    std::unordered_map<K,Bucket,Hash> cells;
    double inv;
    explicit Aggregate(double res):inv(1/res){cells.reserve(3600000);}
    void add(const XYZI& pts,int id){
        for(int j=0;j<pts.rows();j++){
            double x=pts(j,0),y=pts(j,1),z=pts(j,2);
            auto &a=cells[key(int(floor(x*inv)),int(floor(y*inv)),int(floor(z*inv)))];
            a.x+=x;a.y+=y;a.z+=z;a.sum+=pts(j,3);++a.n;
            if(a.first<0)a.first=id;
            if(a.last!=id){++a.nscan;a.last=id;}
        }
    }
    Matrix<float,Dynamic,8,RowMajor> get() const{
        Matrix<float,Dynamic,8,RowMajor> out(cells.size(),8);
        size_t i=0;
        for(const auto &kv:cells){
            const auto &a=kv.second;
            out.row(i++)<<a.x/a.n,a.y/a.n,a.z/a.n,a.sum/a.n,a.n,a.nscan,a.first,a.last;
        }
        return out;
    }
    size_t count() const{return cells.size();}
};
PYBIND11_MODULE(surfel4,m) {
    m.attr("sizeof_cell")=sizeof(Cell); m.attr("sizeof_bucket")=sizeof(Bucket);
    py::class_<Aggregate>(m,"Aggregate",py::module_local()).def(py::init<double>()).def("add",&Aggregate::add).def("get",&Aggregate::get).def("count",&Aggregate::count);
    py::class_<LocalMap>(m,"Map",py::module_local()).def(py::init<double>()).def("add",&LocalMap::add).def("solve",&LocalMap::solve).def("linearize",&LocalMap::linearize).def("linearize_side",&LocalMap::linearize_side).def("add_from",&LocalMap::add_from).def("dump",&LocalMap::dump).def("buckets",&LocalMap::buckets).def("count",&LocalMap::count);
}
