// OBB ray caster with per-ray pose interpolation (synthetic data only)
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <vector>
#include <cmath>
#include <cstdint>
namespace py=pybind11;
using A=py::array_t<double,py::array::c_style|py::array::forcecast>;
// boxes: N x 7 (cx cy cz hx hy hz yaw). origins/dirs M x 3 world. returns range (inf when none) and box id
py::tuple cast(A boxes,A O,A D,double tmin,double tmax){
    auto b=boxes.unchecked<2>(); auto o=O.unchecked<2>(); auto d=D.unchecked<2>(); int N=b.shape(0),M=o.shape(0);
    std::vector<double> c(N),s(N); for(int i=0;i<N;i++){c[i]=std::cos(b(i,6));s[i]=std::sin(b(i,6));}
    py::array_t<double> R(M); py::array_t<int> I(M); auto r=R.mutable_unchecked<1>(); auto id=I.mutable_unchecked<1>();
    for(int m=0;m<M;m++){
        double best=tmax;int bi=-1;
        for(int i=0;i<N;i++){
            double px=o(m,0)-b(i,0),py_=o(m,1)-b(i,1),pz=o(m,2)-b(i,2);
            double x=c[i]*px+s[i]*py_,y=-s[i]*px+c[i]*py_,u=c[i]*d(m,0)+s[i]*d(m,1),v=-s[i]*d(m,0)+c[i]*d(m,1),w=d(m,2);
            double lo=-1e300,hi=1e300; const double P[3]={x,y,pz},Q[3]={u,v,w}; bool ok=true;
            for(int k=0;k<3;k++){
                double h=b(i,3+k);
                if(std::fabs(Q[k])<1e-12){ if(std::fabs(P[k])>h){ok=false;break;} continue; }
                double a=(-h-P[k])/Q[k],e=(h-P[k])/Q[k]; if(a>e)std::swap(a,e); if(a>lo)lo=a; if(e<hi)hi=e; if(lo>hi||hi<tmin||lo>best){ok=false;break;}
            }
            if(!ok)continue; double t=lo>tmin?lo:hi; if(t>tmin&&t<best){best=t;bi=i;}
        }
        r(m)=bi<0?INFINITY:best; id(m)=bi;
    }
    return py::make_tuple(R,I);
}
PYBIND11_MODULE(raycast,m){m.def("cast",&cast);}
