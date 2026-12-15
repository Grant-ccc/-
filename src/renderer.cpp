#include "renderer.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace lr {
Renderer::Renderer(int w,int h):image(h,w,CV_8UC3),width(w),height(h),depth(w*h) {}
void Renderer::begin(float yaw,bool top) {
    for(int y=0;y<height;++y) {
        float t=1.f-float(y)/height;
        image.row(y).setTo(cv::Scalar(30+18*t,21+14*t,13+7*t));
    }
    std::fill(depth.begin(),depth.end(),std::numeric_limits<float>::infinity());
    eye=top?V3(0,22,.001f):V3(19*std::sin(yaw),17,19*std::cos(yaw));
    const V3 target(0,0,0), forward=(target-eye).normalized();
    const V3 right=forward.cross(V3(0,1,0)).normalized(), up=right.cross(forward);
    Eigen::Matrix4f view=Eigen::Matrix4f::Identity();
    view.block<1,3>(0,0)=right.transpose();view(0,3)=-right.dot(eye);
    view.block<1,3>(1,0)=up.transpose();view(1,3)=-up.dot(eye);
    view.block<1,3>(2,0)=-forward.transpose();view(2,3)=forward.dot(eye);
    Eigen::Matrix4f projection=Eigen::Matrix4f::Zero();
    const float aspect=float(width)/height;
    if(top) {
        const float half=5.95f;
        projection(0,0)=1/(half*aspect);projection(1,1)=1/half;
        projection(2,2)=-2.f/79.9f;projection(2,3)=-80.1f/79.9f;projection(3,3)=1;
    } else {
        const float f=1/std::tan(40.f*3.14159265f/360);
        projection(0,0)=f/aspect;projection(1,1)=f;
        projection(2,2)=-80.1f/79.9f;projection(2,3)=-16.f/79.9f;projection(3,2)=-1;
    }
    vp=projection*view;
}
cv::Point Renderer::project(V3 p) const {
    Eigen::Vector4f q=vp*Eigen::Vector4f(p.x(),p.y(),p.z(),1);
    if(q.w()<=0) return {-10000,-10000};
    return {int((q.x()/q.w()+1)*width*.5f),int((1-q.y()/q.w())*height*.5f)};
}
void Renderer::triangle(V3 a,V3 b,V3 c,V3 color,bool emissive) {
    V3 n=(b-a).cross(c-a);
    if(n.squaredNorm()<1e-12f) return;
    n.normalize();
    std::vector<Vertex> polygon;
    for(const auto& p:{a,b,c}) polygon.push_back({vp*Eigen::Vector4f(p.x(),p.y(),p.z(),1),p});
    // Sutherland-Hodgman clipping in homogeneous coordinates, all six planes.
    for(int plane=0;plane<6 && !polygon.empty();++plane) {
        auto distance=[plane](const Vertex& v) {return v.clip.w()+(plane%2?-v.clip[plane/2]:v.clip[plane/2]);};
        std::vector<Vertex> output;
        Vertex prev=polygon.back();float dp=distance(prev);
        for(const auto& current:polygon) {
            const float dc=distance(current);
            if((dp>=0)!=(dc>=0)) {
                const float t=dp/(dp-dc);
                output.push_back({prev.clip+t*(current.clip-prev.clip),prev.world+t*(current.world-prev.world)});
            }
            if(dc>=0) output.push_back(current);
            prev=current;dp=dc;
        }
        polygon=std::move(output);
    }
    for(size_t k=1;k+1<polygon.size();++k) raster(polygon[0],polygon[k],polygon[k+1],color,n,emissive);
}
void Renderer::raster(const Vertex& a,const Vertex& b,const Vertex& c,V3 color,V3 normal,bool emissive) {
    const Vertex v[]={a,b,c};
    V3 screen[3];
    for(int i=0;i<3;++i) {
        if(v[i].clip.w()<=1e-8f) return;
        V3 ndc=v[i].clip.head<3>()/v[i].clip.w();
        screen[i]={(ndc.x()+1)*width*.5f,(1-ndc.y())*height*.5f,ndc.z()};
    }
    auto edge=[](const V3& p,const V3& q,float x,float y) {return (q.x()-p.x())*(y-p.y())-(q.y()-p.y())*(x-p.x());};
    const float area=edge(screen[0],screen[1],screen[2].x(),screen[2].y());
    if(std::abs(area)<1e-7f) return;
    const int x0=std::max(0,int(std::floor(std::min({screen[0].x(),screen[1].x(),screen[2].x()}))));
    const int x1=std::min(width-1,int(std::ceil(std::max({screen[0].x(),screen[1].x(),screen[2].x()}))));
    const int y0=std::max(0,int(std::floor(std::min({screen[0].y(),screen[1].y(),screen[2].y()}))));
    const int y1=std::min(height-1,int(std::ceil(std::max({screen[0].y(),screen[1].y(),screen[2].y()}))));
    // Flat Blinn-Phong per face: simple geometry, no textures or external assets.
    // Directional light and one viewing direction per frame keep coplanar
    // triangles identically shaded. This avoids an artificial diagonal seam.
    const V3 light=V3(-5,12,6).normalized(), view=eye.normalized();
    if(normal.dot(view)<0) normal=-normal;
    const float diffuse=std::max(0.f,normal.dot(light));
    const V3 half=(light+view).normalized();
    const float spec=diffuse>0?std::pow(std::max(0.f,normal.dot(half)),40.f)*.22f:0;
    V3 shaded=emissive?color:color*(.32f+.68f*diffuse)+V3::Constant(spec);
    shaded=shaded.cwiseMax(0).cwiseMin(1)*255;
    const cv::Vec3b pixel{uchar(shaded.z()),uchar(shaded.y()),uchar(shaded.x())};
    for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
        const float wa=edge(screen[1],screen[2],x+.5f,y+.5f)/area;
        const float wb=edge(screen[2],screen[0],x+.5f,y+.5f)/area, wc=1-wa-wb;
        if(wa< -1e-6f || wb< -1e-6f || wc< -1e-6f) continue;
        const float z=wa*screen[0].z()+wb*screen[1].z()+wc*screen[2].z();
        auto& stored=depth[y*width+x];
        if(z<stored) {stored=z;image.at<cv::Vec3b>(y,x)=pixel;}
    }
}
void Renderer::box(V3 center,V3 size,V3 color,float angle,bool emissive) {
    V3 p[8];
    const Eigen::AngleAxisf rotation(-angle,V3::UnitY());
    for(int i=0;i<8;++i) p[i]=center+rotation*V3((i&1?.5f:-.5f)*size.x(),(i&2?.5f:-.5f)*size.y(),(i&4?.5f:-.5f)*size.z());
    const int faces[6][4]={{0,4,6,2},{1,3,7,5},{0,1,5,4},{2,6,7,3},{0,2,3,1},{4,5,7,6}};
    for(auto& f:faces) {triangle(p[f[0]],p[f[1]],p[f[2]],color,emissive);triangle(p[f[0]],p[f[2]],p[f[3]],color,emissive);}
}
void Renderer::rod(V3 a,V3 b,float radius,V3 color,bool emissive) {
    V3 delta=b-a;
    if(delta.norm()<1e-6f) return;
    const V3 axis=delta.normalized();
    const V3 u=axis.unitOrthogonal()*radius, v=axis.cross(u);
    for(int i=0;i<8;++i) {
        const float t=i*6.2831853f/8, next=(i+1)*6.2831853f/8;
        const V3 p=u*std::cos(t)+v*std::sin(t),q=u*std::cos(next)+v*std::sin(next);
        triangle(a+p,b+p,b+q,color,emissive);triangle(a+p,b+q,a+q,color,emissive);
        triangle(a,a+q,a+p,color,emissive);triangle(b,b+p,b+q,color,emissive);
    }
}
}
