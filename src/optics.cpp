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
// Snell's law. n points into the incident medium; eta = n_in / n_out.
std::optional<V2> refract(V2 d,V2 n,double eta) {
    const double cosI=std::clamp(-d.dot(n),0.,1.);
    const double k=1-eta*eta*(1-cosI*cosI);
    if(k < -EPS) return std::nullopt; // total internal reflection
    V2 out=eta*d+(eta*cosI-std::sqrt(std::max(0.,k)))*n;
    return out.normalized();
}
static double angleToNormal(const V2& d,const V2& n) {
    return std::acos(std::clamp(std::abs(d.dot(n)),0.,1.))*180/PI;
}
Trace trace(const Level& level, int maxReflections) {
    if(level.direction.norm()<EPS || maxReflections<0) throw std::invalid_argument("Invalid ray or bounce limit");
    Trace result;
    // Only the first encounter with the beam splitter creates a second ray.
    // Both branches use the same nearest-hit rule and have independent budgets.
    struct Ray { V2 origin, direction; int branch, bounces; bool inside; };
    std::vector<Ray> pending={{level.source,level.direction.normalized(),0,0,false}};
    while(!pending.empty()) {
        Ray ray=pending.back();
        pending.pop_back();
        auto& origin=ray.origin;
        auto& direction=ray.direction;
        for(;;) {
            double closest=std::numeric_limits<double>::infinity();
            int mirror=-1;
            enum Kind { None, Wall, Surface, Split, Slab, A, B } kind=None;
            V2 point=origin;
            auto consider=[&](std::optional<Hit> h,Kind type,int id=-1) {
                if(h && h->distance<closest-EPS) {
                    closest=h->distance; point=h->point; kind=type; mirror=id;
                }
            };
            for(const auto& wall:level.walls) consider(intersectSegment(origin,direction,wall),Wall);
            for(size_t i=0;i<level.mirrors.size();++i)
                consider(intersectSegment(origin,direction,level.mirrors[i].segment()),Surface,int(i));
            consider(intersectCircle(origin,direction,level.receiver),A);
            if(level.split) {
                const auto& room=*level.split;
                if(ray.branch==0) consider(intersectSegment(origin,direction,room.splitter.segment()),Split);
                for(double z:{room.nearZ,room.farZ})
                    consider(intersectSegment(origin,direction,{{-8,z},{8,z}}),Slab);
                consider(intersectCircle(origin,direction,room.second),B);
            }
            if(kind==None) {result.stop="ESCAPED";break;}
            result.parts.push_back({origin,point,mirror,direction,V2::Zero(),0,ray.branch,kind==Slab});
            auto& part=result.parts.back();
            if(kind==A || kind==B) {
                if(kind==A) result.litA=true;
                else result.litB=true;
                result.stop="TARGET LIT"; break;
            }
            if(kind==Wall) {result.stop="WALL";break;}
            if(kind==Surface) part.normal=level.mirrors[mirror].normal();
            if(kind==Split) part.normal=level.split->splitter.normal();
            if(kind==Slab) part.normal=V2(0,1);
            if(direction.dot(part.normal)>0) part.normal=-part.normal;
            part.incidence=angleToNormal(direction,part.normal);
            bool bounce=true;
            if(kind==Split) {
                pending.push_back({point+direction*(EPS*8),direction,2,ray.bounces,false});
                ray.branch=1;
            } else if(kind==Slab) {
                double index=level.split->index;
                auto transmitted=refract(direction,part.normal,ray.inside?index:1/index);
                if(transmitted) {
                    if(!ray.inside && result.entryAngle<0) {
                        result.entryAngle=part.incidence;
                        result.glassAngle=angleToNormal(*transmitted,part.normal);
                    }
                    direction=*transmitted;
                    ray.inside=!ray.inside;
                    ++result.crossings;
                    bounce=false;
                }
            }
            if(bounce) {
                if(ray.bounces>=maxReflections) {result.stop="BOUNCE LIMIT";break;}
                direction=reflect(direction,part.normal).normalized();
                ++ray.bounces;
                ++result.reflections;
            }
            origin=point+direction*(EPS*8);
        }
    }
    result.solved=result.litA && (!level.split || result.litB);
    if(level.split) result.stop=result.solved?"BOTH LIT":(result.litA||result.litB?"ONE LIT":"DARK");
    return result;
}
std::vector<Level> makeLevels() {
    const std::vector<Segment> boundary={{{-8,-5},{8,-5}},{{8,-5},{8,5}},{{8,5},{-8,5}},{{-8,5},{-8,-5}}};
    std::vector<Level> levels={
        {"FIRST REFLECTION","Turn M1 to send the beam towards the receiver.",{-7,0},{1,0},
         {{{-1,0},15}},boundary,{{-1,3.8},.45},{45}},
        {"TWO MIRRORS","Guide light down, then right. Both mirrors matter.",{-7,-3},{1,0},
         {{{-3,-3},20},{{-3,2},110}},boundary,{{5,2},.45},{45,45}},
        {"AROUND THE WALL","Route the beam around the central barrier.",{-7,-3},{1,0},
         {{{-3,-3},10},{{-3,2},80},{{3,2},150}},boundary,{{3,-3.8},.45},{45,45,135}}
    };
    levels[2].walls.push_back({{-1,-4.2},{-1,.5}});
    levels.push_back({"SPLIT SIGNAL","Light A and B together. G switches the slab between glass and air.",
        {-7,0},{1,0},{{{-4,3},35},{{0,0},138}},boundary,{{4,3},.40},{45,150},SplitRoom{}});
    return levels;
}
}
