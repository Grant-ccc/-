#include "optics.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace lr;
int checks=0;
void check(bool ok,const char* name) {++checks;if(!ok) throw std::runtime_error(name);}
int main() {
    try {
        auto h=intersectSegment({0,0},{1,0},{{2,-1},{2,1}});
        check(h && std::abs(h->distance-2)<EPS,"forward segment intersection");
        check(!intersectSegment({0,0},{1,0},{{-2,-1},{-2,1}}),"ignore behind ray");
        check(!intersectSegment({0,0},{1,0},{{0,1},{2,1}}),"parallel ray");
        check(!intersectSegment({0,0},{1,0},{{1,0},{2,0}}),"collinear grazing ray");
        check(bool(intersectSegment({0,0},{1,0},{{2,0},{2,1}})),"endpoint intersection");
        check(!intersectSegment({0,0},{1,0},{{0,-1},{0,1}}),"exclude self intersection");
        check(!intersectSegment({0,0},{1,0},{{2,2},{2,3}}),"finite segment bounds");
        check((reflect({1,0},Mirror{{0,0},45}.normal())-V2(0,1)).norm()<EPS,"45-degree reflection");
        for(int a=0;a<180;++a) {
            const V2 n=Mirror{{0,0},double(a)}.normal(),d=V2(.3,.7).normalized(),r=reflect(d,n);
            check(std::abs(r.norm()-1)<EPS,"reflection preserves unit length");
            check(std::abs(d.dot(n)+r.dot(n))<EPS,"equal angles");
            check((reflect(r,n)-d).norm()<EPS,"reflection is involution");
        }
        h=intersectCircle({0,0},{1,0},{{3,0},.5});
        check(h && std::abs(h->distance-2.5)<EPS,"receiver entry");
        check(!intersectCircle({0,0},{1,0},{{3,2},.5}),"receiver miss");
        check(bool(intersectCircle({0,0},{1,0},{{3,.5},.5})),"receiver tangent");
        check(!intersectCircle({0,0},{1,0},{{-3,0},.5}),"receiver behind source");
        auto levels=makeLevels();
        for(size_t i=0;i<levels.size();++i) {
            check(!trace(levels[i]).solved,"initial puzzle must be unsolved");
            for(size_t j=0;j<levels[i].mirrors.size();++j) levels[i].mirrors[j].angle=levels[i].solution[j];
            auto t=trace(levels[i]);
            check(t.solved,"known solution reaches receiver");
            check(t.reflections==int(i)+1,"expected number of reflections");
            for(const auto& p:t.parts) check((p.to-p.from).norm()>EPS,"nonzero path lengths");
            check(!trace(levels[i],int(i)).solved,"bounce limit stops before target");
        }
        auto blocked=levels[0];blocked.walls.push_back({{-4,-1},{-4,1}});
        check(!trace(blocked).solved,"nearest wall blocks mirror and target");
        auto loop=levels[0];loop.source={0,0};loop.direction={1,0};
        loop.mirrors={{{2,0},90},{{-2,0},90}};loop.receiver={{0,4},.2};
        auto t=trace(loop,16);
        check(!t.solved && t.reflections==16 && t.stop=="BOUNCE LIMIT","two-mirror cycle terminates");
        check(wrapAngle(-45)==135 && wrapAngle(225)==45,"angle wrapping");
        std::cout<<"PASS: "<<checks<<" checks, including all level solutions and a reflection cycle.\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
