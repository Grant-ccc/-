#pragma once
#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <vector>

namespace lr {
using V3=Eigen::Vector3f;
struct Vertex { Eigen::Vector4f clip; V3 world; };
class Renderer {
public:
    Renderer(int width,int height);
    void begin(float yaw,bool top);
    void triangle(V3 a,V3 b,V3 c,V3 color,bool emissive=false);
    void box(V3 center,V3 size,V3 color,float angle=0,bool emissive=false);
    void rod(V3 a,V3 b,float radius,V3 color,bool emissive=false);
    cv::Point project(V3 p) const;
    cv::Mat image;
private:
    int width,height;
    std::vector<float> depth;
    Eigen::Matrix4f vp;
    V3 eye;
    void raster(const Vertex& a,const Vertex& b,const Vertex& c,V3 color,V3 normal,bool emissive);
};
}
