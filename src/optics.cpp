#include "optics.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace lr {
double cross(const V2& a, const V2& b) { return a.x()*b.y()-a.y()*b.x(); }
double radians(double d) { return d*PI/180.; }
double wrapAngle(double a) { a=std::fmod(a,180.); return a<0?a+180.:a; }
V2 reflect(const V2& d, const V2& n) { return d-2*d.dot(n)*n; }
Segment Mirror::segment() const {
    V2 tangent(std::cos(radians(angle)),std::sin(radians(angle)));
    return {center-tangent*length/2,center+tangent*length/2};
}
V2 Mirror::normal() const { return {-std::sin(radians(angle)), std::cos(radians(angle))}; }

// Solve o+t*d = a+u*(b-a) using 2D cross products.
// Parallel / collinear grazing rays have no unique crossing and are ignored.
std::optional<Hit> intersectSegment(const V2& o, const V2& d, const Segment& s) {
    const V2 e=s.b-s.a;
    const double det=cross(d,e);
    if(std::abs(det)<EPS) return std::nullopt;
    const double t=cross(s.a-o,e)/det, u=cross(s.a-o,d)/det;
    if(t<=EPS || u < -EPS || u>1+EPS) return std::nullopt;
    return Hit{t,o+t*d};
}
std::optional<Hit> intersectCircle(const V2& o, const V2& d, const Receiver& c) {
    const V2 delta=o-c.center;
    const double a=d.squaredNorm(), b=delta.dot(d), q=delta.squaredNorm()-c.radius*c.radius;
    if(a<EPS*EPS) return std::nullopt;
    const double discriminant=b*b-a*q;
    if(discriminant < -EPS) return std::nullopt;
    const double root=std::sqrt(std::max(0.,discriminant));
    double t=(-b-root)/a;
    if(t<=EPS) t=(-b+root)/a;
    if(t<=EPS) return std::nullopt;
    return Hit{t,o+t*d};
}
Trace trace(const Level& level, int maxReflections) {
    if(level.direction.norm()<EPS || maxReflections<0) throw std::invalid_argument("Invalid ray or bounce limit");
    Trace result;
    V2 origin=level.source, direction=level.direction.normalized();
    for(;;) {
        double closest=std::numeric_limits<double>::infinity();
        int mirror=-1;
        enum Kind { None, Wall, Glass, Target } kind=None;
        V2 point=origin;
        // Walls win coincident intersections: a target cannot receive through a wall.
        for(const auto& wall:level.walls) {
            auto h=intersectSegment(origin,direction,wall);
            if(h && h->distance<closest-EPS) {closest=h->distance; point=h->point;kind=Wall;}
        }
        for(size_t i=0;i<level.mirrors.size();++i) {
            auto h=intersectSegment(origin,direction,level.mirrors[i].segment());
            if(h && h->distance<closest-EPS) {closest=h->distance;point=h->point;kind=Glass;mirror=int(i);}
        }
        auto h=intersectCircle(origin,direction,level.receiver);
        if(h && h->distance<closest-EPS) {point=h->point;kind=Target;}
        if(kind==None) {result.stop="ESCAPED";return result;}
        RayPart part{origin,point,-1,direction,V2::Zero(),0};
        if(kind==Glass) {
            part.mirror=mirror;
            part.normal=level.mirrors[mirror].normal();
            if(direction.dot(part.normal)>0) part.normal=-part.normal;
            part.incidence=std::acos(std::clamp(-direction.dot(part.normal),0.,1.))*180/PI;
        }
        result.parts.push_back(part);
        if(kind==Target) {result.solved=true;result.stop="TARGET LIT";return result;}
        if(kind==Wall) {result.stop="WALL";return result;}
        if(result.reflections>=maxReflections) {result.stop="BOUNCE LIMIT";return result;}
        direction=reflect(direction,part.normal).normalized();
        // Offset the next origin to prevent hitting the same surface at t=0.
        origin=point+direction*(EPS*8);
        ++result.reflections;
    }
}
std::vector<Level> makeLevels() {
    const std::vector<Segment> boundary={{{-8,-5},{8,-5}},{{8,-5},{8,5}},{{8,5},{-8,5}},{{-8,5},{-8,-5}}};
    std::vector<Level> levels={
        {"FIRST REFLECTION","Turn M1 to send the beam towards the receiver.",{-7,0},{1,0},
         {{{-1,0},15}},boundary,{{-1,3.8},.45},{45}},
        {"TWO MIRRORS","Guide light up, then right. Both mirrors matter.",{-7,-3},{1,0},
         {{{-3,-3},20},{{-3,2},110}},boundary,{{5,2},.45},{45,45}},
        {"AROUND THE WALL","Route the beam around the central barrier.",{-7,-3},{1,0},
         {{{-3,-3},10},{{-3,2},80},{{3,2},150}},boundary,{{3,-3.8},.45},{45,45,135}}
    };
    levels[2].walls.push_back({{-1,-4.2},{-1,.5}});
    return levels;
}
}
