#include "optics.hpp"
#include "renderer.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sys/stat.h>
#include <cerrno>
#include <system_error>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {
void makeDir(const std::string& path) {
    if(::mkdir(path.c_str(),0755)!=0 && errno!=EEXIST)
        throw std::system_error(errno,std::generic_category(),path);
}
using namespace lr;
const cv::Scalar ink(225,231,230), muted(145,156,161), cyan(213,223,80), gold(87,195,243);
const cv::Rect viewport(28,188,880,520);
const char* windowName="Light Room";
std::string number(double v,int digits=1) {std::ostringstream s;s<<std::fixed<<std::setprecision(digits)<<v;return s.str();}
void text(cv::Mat& im,const std::string& s,int x,int y,double scale=.5,cv::Scalar color=ink,int weight=1) {
    cv::putText(im,s,{x,y},cv::FONT_HERSHEY_SIMPLEX,scale,color,weight,cv::LINE_AA);
}
void line(cv::Mat& im,int x,int y,int w) {cv::line(im,{x,y},{x+w,y},{60,55,48},1,cv::LINE_AA);}
void button(cv::Mat& im,cv::Rect rect,const std::string& label,bool active=false) {
    cv::rectangle(im,rect,active?cv::Scalar(65,74,42):cv::Scalar(40,37,32),cv::FILLED);
    cv::rectangle(im,rect,active?cyan:cv::Scalar(72,68,60),1);
    text(im,label,rect.x+12,rect.y+25,.48,active?cyan:ink);
}
V3 world(const V2& p,float h=.85f) {return {float(p.x()),h,float(p.y())};}
struct App {
    std::vector<Level> originals=makeLevels();
    Level level=originals[0];
    Trace result=trace(level);
    Renderer renderer{viewport.width,viewport.height};
    int current=0, selected=0;
    bool top=false, normals=false, drag=false, dirty=true, solutionShown=false;
    float yaw=.35f, door=0;
    int lastX=0;
    std::string notice="Click a mirror, then drag or press A / D.";
    std::vector<cv::Point> mirrorPoints;
    cv::Mat frame;
    std::string output="screenshots";
    void refresh() {result=trace(level);dirty=true;}
    void load(int index) {
        drag=false;current=index;level=originals[index];selected=0;door=0;solutionShown=false;
        notice=level.hint;refresh();
    }
    void rotate(double angle) {
        level.mirrors[selected].angle=wrapAngle(level.mirrors[selected].angle+angle);
        solutionShown=false;notice="Adjust the mirrors to illuminate the receiver.";refresh();
    }
    void solve() {
        for(size_t i=0;i<level.mirrors.size();++i) level.mirrors[i].angle=level.solution[i];
        if(level.split) level.split->index=1.5;
        solutionShown=true;notice="Reference solution loaded. R resets this level.";refresh();
    }
    void toggleGlass() {
        if(!level.split) return;
        auto& n=level.split->index;
        n=n==1 ? 1.5 : 1;
        notice=n==1?"Air: the beam crosses both boundaries without bending.":"Glass: compare the entry and exit directions.";
        solutionShown=false;
        refresh();
    }
    void receiver(const Receiver& target,bool lit,V3 idle) {
        const V3 color=lit?V3(.38f,1,.62f):idle;
        const float r=float(target.radius);
        renderer.rod(world(target.center,.05f),world(target.center,1.15f),r,{.16f,.21f,.28f});
        renderer.rod(world(target.center,.72f),world(target.center,1.f),r+.015f,color,true);
        renderer.rod(world(target.center,1.15f),world(target.center,1.18f),r,color,true);
        renderer.rod(world(target.center,1.18f),world(target.center,1.2f),r*.64f,{.06f,.12f,.17f},true);
        renderer.rod(world(target.center,1.2f),world(target.center,1.22f),r*.35f,color,true);
    }
    void scene() {
        renderer.begin(yaw,top);
        renderer.box({0,-.3f,0},{16.5f,.6f,10.5f},{.13f,.19f,.22f});
        for(int z=-5;z<5;++z) for(int x=-8;x<8;++x)
            renderer.box({x+.5f,.008f,z+.5f},{.97f,.015f,.97f},(x+z)%2?V3(.16f,.23f,.26f):V3(.18f,.25f,.28f));
        // Low perimeter walls preserve visibility of the horizontal light path.
        for(size_t i=0;i<level.walls.size();++i) {
            const auto& w=level.walls[i];V2 mid=(w.a+w.b)/2,delta=w.b-w.a;
            const float h=i<4?.35f:1.35f;
            renderer.box(world(mid,h/2),{float(delta.norm()),h,.18f},{.28f,.35f,.39f},float(std::atan2(delta.y(),delta.x())));
        }
        // A separate exit gate rises when the receiver is illuminated.
        renderer.box({6.3f,1.35f,-4.9f},{2.2f,2.7f,.25f},{.19f,.28f,.31f});
        renderer.box({6.3f,1.2f+door*2.5f,-4.72f},{1.7f,2.3f,.16f},result.solved?V3(.32f,.74f,.57f):V3(.34f,.39f,.41f));
        renderer.box(world(level.source,.45f),{.9f,.9f,.8f},{.36f,.43f,.45f});
        renderer.rod(world(level.source),world(level.source+level.direction*.65),.18f,{.4f,.9f,.94f},true);
        receiver(level.receiver,result.litA,{1,.67f,.22f});
        if(level.split) {
            const auto& room=*level.split;
            receiver(room.second,result.litB,{1,.67f,.22f});
            auto piece=room.splitter;
            renderer.box(world(piece.center),{float(piece.length),1.30f,.12f},{.81f,.6f,1.f},float(radians(piece.angle)),true);
            for(double z:{room.nearZ,room.farZ}) {
                V3 color=room.index==1 ? V3(.35f,.42f,.47f) : V3(.44f,.69f,1.f);
                renderer.rod(world({-8,z},.07f),world({8,z},.07f),.025f,color,true);
                for(float x:{-7.85f,7.85f}) renderer.box({x,.47f,float(z)},{.10f,.92f,.1f},color,0,true);
            }
        }
        mirrorPoints.clear();
        for(size_t i=0;i<level.mirrors.size();++i) {
            const auto& m=level.mirrors[i];
            const float angle=float(radians(m.angle));
            renderer.box(world(m.center,.09f),{1.f,.18f,1.f},int(i)==selected?V3(.83f,.65f,.3f):V3(.3f,.38f,.41f));
            renderer.box(world(m.center),{float(m.length+.12),1.3f,.17f},{.34f,.48f,.51f},angle);
            renderer.box(world(m.center),{float(m.length),1.13f,.185f},int(i)==selected?V3(.61f,.94f,.95f):V3(.38f,.7f,.76f),angle);
            mirrorPoints.push_back(renderer.project(world(m.center,1.65f))+viewport.tl()+cv::Point(-22,-16));
        }
        for(const auto& part:result.parts) {
            renderer.rod(world(part.from),world(part.to),.04f,part.branch==2?V3(1,.53f,.26f):V3(.43f,1,.97f),true);
            if(normals && (part.mirror>=0 || part.interfaceHit)) {
                renderer.rod(world(part.to-part.normal*.9),world(part.to+part.normal*1.4),.018f,{1,.76f,.32f},true);
                renderer.rod(world(part.to,.81f),world(part.to,.91f),.09f,{1,.76f,.32f},true);
                // Angle arc: from the facing normal towards the incoming-ray origin.
                double start=std::atan2(part.normal.y(),part.normal.x());
                double end=std::atan2(-part.incoming.y(),-part.incoming.x()), delta=end-start;
                while(delta>PI) delta-=2*PI;
                while(delta< -PI) delta+=2*PI;
                for(int j=0;j<16;++j) {
                    double a=start+delta*j/16, b=start+delta*(j+1)/16;
                    renderer.rod(world(part.to+V2(std::cos(a),std::sin(a))*.65,.88f),
                        world(part.to+V2(std::cos(b),std::sin(b))*.65,.88f),.012f,{1,.76f,.32f},true);
                }
            }
        }
    }
    void render() {
        scene();
        frame=cv::Mat(800,1280,CV_8UC3,cv::Scalar(30,21,15));
        text(frame,"LIGHT ROOM",28,52,1.15,ink,2);
        text(frame,"OPTICS LAB     /     BEAM ROUTING",30,80,.42,muted);
        text(frame,result.solved?"EXIT UNLOCKED":"EXIT LOCKED",990,46,.60,result.solved?cyan:gold);
        text(frame,"CHAMBER   0"+std::to_string(current+1)+"   /   04",990,73,.43,muted);
        line(frame,28,99,1220);
        for(int i=0;i<4;++i) button(frame,{28+i*225,116,205,44},std::to_string(i+1)+"   "+originals[i].title,current==i);
        // A small screen-space halo only around bright emissive geometry.
        cv::Mat mask,glow;
        cv::inRange(renderer.image,cv::Scalar(210,234,60),cv::Scalar(255,255,155),mask);
        cv::GaussianBlur(mask,glow,cv::Size(15,15),4);
        cv::Mat halo,quarter=glow/4;
        cv::merge(std::vector<cv::Mat>{glow,glow,quarter},halo);
        cv::addWeighted(renderer.image,1,halo,.55,0,frame(viewport));
        if(level.split) {
            const auto& room=*level.split;
            auto label=[&](V2 pos,std::string tag,cv::Scalar color) {
                auto p=renderer.project(world(pos,1.25f))+viewport.tl();
                if(viewport.contains(p)) text(frame,tag,p.x+22,p.y+(tag=="S"?-14:5),.47,color,1);
            };
            label(level.receiver.center,"A",result.litA?cyan:gold);
            label(room.second.center,"B",result.litB?cyan:gold);
            label({-7,-2},room.index==1?"AIR":"GLASS",ink);
            label(room.splitter.center,"S",cv::Scalar(255,170,214));
        }
        cv::rectangle(frame,viewport,{66,62,52},1);
        text(frame,top?"TOP VIEW / ORTHOGRAPHIC":"SCENE VIEW / PERSPECTIVE",viewport.x+16,viewport.y+26,.42,muted);
        for(size_t i=0;i<mirrorPoints.size();++i) {
            auto p=mirrorPoints[i];
            if(viewport.contains(p)) {
                cv::circle(frame,p,13,cv::Scalar(30,21,15),cv::FILLED,cv::LINE_AA);
                cv::circle(frame,p,13,int(i)==selected?gold:muted,1,cv::LINE_AA);
                text(frame,std::to_string(i+1),p.x-5,p.y+5,.4,int(i)==selected?gold:ink);
            }
        }
        text(frame,"OPTICAL CONTROL",940,151,.57,ink);
        line(frame,940,166,306);
        text(frame,"SELECTED MIRROR",940,200,.4,muted);
        text(frame,"M"+std::to_string(selected+1),940,247,1.2,cyan,2);
        text(frame,number(level.mirrors[selected].angle)+" deg",1030,245,.8,ink);
        button(frame,{940,264,92,38},"A   -1");button(frame,{1040,264,92,38},"D   +1");
        button(frame,{1140,264,106,38},"TAB Next");
        if(level.split) {
            text(frame,"A   "+std::string(result.litA?"ON":"OFF"),940,338,.56,result.litA?cyan:gold);
            text(frame,"B   "+std::string(result.litB?"ON":"OFF"),1084,338,.56,result.litB?cyan:gold);
            button(frame,{940,350,306,38},level.split->index==1?"G    Air         n = 1.00":"G    Glass     n = 1.50",level.split->index>1);
            text(frame,"REFRACTION   /   FIRST ENTRY",940,411,.40,muted);
            text(frame,result.entryAngle<0?"No entry":number(result.entryAngle)+" deg   ->   "+number(result.glassAngle)+" deg",940,436,.5,ink);
        } else {
            text(frame,"BEAM STATUS",940,339,.4,muted);
            text(frame,result.solved?"RECEIVER ONLINE":"SEEKING RECEIVER",940,371,.59,result.solved?cyan:gold);
            text(frame,"Reflections    "+std::to_string(result.reflections),940,402,.49,ink);
            text(frame,"Stopped at     "+result.stop,940,430,.44,muted);
        }
        line(frame,940,450,306);
        text(frame,"REFLECTION LAW",940,478,.4,muted);
        text(frame,"r = d - 2(d . n)n",940,512,.65,ink);
        bool found=false;
        for(const auto& p:result.parts) if(p.mirror==selected) {
            text(frame,"Incidence   "+number(p.incidence)+" deg",940,542,.46,gold);
            const auto out=reflect(p.incoming,p.normal);
            const double reflected=std::acos(std::clamp(out.dot(p.normal),0.,1.))*180/PI;
            text(frame,"Reflection  "+number(reflected)+" deg",940,568,.46,gold);found=true;break;
        }
        if(!found) text(frame,"Selected mirror is not hit.",940,544,.43,muted);
        button(frame,{940,595,146,38},"V  "+std::string(top?"3D scene":"Top view"),top);
        button(frame,{1098,595,148,38},"N  Normals",normals);
        button(frame,{940,643,146,38},"R  Reset");button(frame,{1098,643,148,38},"H  Solution",solutionShown);
        text(frame,notice,28,742,.48,result.solved?cyan:ink);
        text(frame,"Drag mirror: rotate   Q/E: fine tune   J/L: orbit camera   S: save image   Esc: exit",28,778,.43,muted);
        button(frame,{1052,715,193,38},current<3?"Space   Next room":"Space   Restart",result.solved);
        dirty=false;
    }
    void save() {
        makeDir(output);
        const auto now=std::chrono::system_clock::now().time_since_epoch();
        const auto name=output+"/"+("level-"+std::to_string(current+1)+"-"+std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(now).count())+".png");
        if(!cv::imwrite(name,frame)) throw std::runtime_error("Could not save screenshot");
        notice="Screenshot saved in screenshots/.";dirty=true;std::cout<<name<<'\n';
    }
    void mouse(int event,int x,int y) {
        if(event==cv::EVENT_LBUTTONUP) drag=false;
        if(event==cv::EVENT_MOUSEMOVE && drag) {rotate((x-lastX)*.35);lastX=x;return;}
        if(event!=cv::EVENT_LBUTTONDOWN) return;
        for(int i=0;i<4;++i) if(cv::Rect(28+i*225,116,205,44).contains({x,y})) {load(i);return;}
        if(cv::Rect(1052,715,193,38).contains({x,y})) {load((current+1)%4);return;}
        if(cv::Rect(940,350,306,38).contains({x,y})) {toggleGlass();return;}
        if(cv::Rect(940,264,92,38).contains({x,y})) {rotate(-1);return;}
        if(cv::Rect(1040,264,92,38).contains({x,y})) {rotate(1);return;}
        if(cv::Rect(1140,264,106,38).contains({x,y})) {selected=(selected+1)%level.mirrors.size();dirty=true;return;}
        if(cv::Rect(940,595,146,38).contains({x,y})) {top=!top;dirty=true;return;}
        if(cv::Rect(1098,595,148,38).contains({x,y})) {normals=!normals;dirty=true;return;}
        if(cv::Rect(940,643,146,38).contains({x,y})) {load(current);return;}
        if(cv::Rect(1098,643,148,38).contains({x,y})) {solve();return;}
        if(viewport.contains({x,y})) {
            double nearest=55;
            for(size_t i=0;i<mirrorPoints.size();++i) {
                double d=cv::norm(mirrorPoints[i]-cv::Point(x,y));
                auto body=renderer.project(world(level.mirrors[i].center))+viewport.tl();
                d=std::min(d,cv::norm(body-cv::Point(x,y)));
                if(d<nearest) {nearest=d;selected=int(i);drag=true;lastX=x;dirty=true;}
            }
        }
    }
    void key(int key) {
        if(key>='1' && key<='4') load(key-'1');
        else switch(key) {
            case ' ':load((current+1)%4);break;
            case 'g':toggleGlass();break;
            case 'a':rotate(-1);break;case 'd':rotate(1);break;
            case 'q':rotate(-.1);break;case 'e':rotate(.1);break;
            case 9:selected=(selected+1)%level.mirrors.size();dirty=true;break;
            case 'v':top=!top;dirty=true;break;case 'n':normals=!normals;dirty=true;break;
            case 'j':yaw-=.08f;dirty=true;break;case 'l':yaw+=.08f;dirty=true;break;
            case 'h':solve();break;case 'r':load(current);break;case 's':save();break;
            default:break;
        }
    }
};
}
int main(int argc,char** argv) {
    try {
        App app;
        if(argc>1 && std::string(argv[1])=="--help") {
            std::cout<<"LightRoom [--render output_dir | --frames dir | --smoke]\n"
                <<"1/2/3/4 levels; G glass/air; Space next; A/D rotate; Q/E fine; Tab mirror; V view; N normals; H solution; R reset; J/L camera; S screenshot; Esc quit.\n";return 0;
        }
        if(argc>1 && std::string(argv[1])=="--render") {
            const std::string out=argc>2?argv[2]:"results";
            makeDir(out);
            for(int i=0;i<4;++i) for(int solved=0;solved<2;++solved) for(int top=0;top<2;++top) {
                app.load(i);app.top=top;app.normals=solved;
                if(solved) {app.solve();app.door=1;}
                app.render();
                const auto path=out+"/"+("level"+std::to_string(i+1)+(solved?"-solved":"-initial")+(top?"-top":"-3d")+".png");
                if(!cv::imwrite(path,app.frame)) throw std::runtime_error("Image write failed");
                std::cout<<path<<" | reflections="<<app.result.reflections<<" | "<<app.result.stop<<'\n';
            }
            app.load(3);app.top=true;app.normals=true;app.solve();app.toggleGlass();app.render();
            if(!cv::imwrite(out+"/level4-air.png",app.frame)) throw std::runtime_error("Air image write failed");
            return 0;
        }
        if(argc==3 && std::string(argv[1])=="--frames") {
            const std::string dir=argv[2];
            makeDir(dir);
            int i=0;
            auto frame=[&](){
                const float goal=app.result.solved?1.f:0.f;
                app.door+=std::clamp(goal-app.door,-.1f,.1f);
                app.render();
                auto path=dir+"/"+std::to_string(1000+i++)+".png";
                if(!cv::imwrite(path,app.frame)) throw std::runtime_error("Frame write failed");
            };
            auto hold=[&](int count){while(count--)frame();};
            app.top=true;app.normals=true;frame();
            for(int j=0;j<30;++j){app.key('d');frame();}
            hold(10);
            for(int j=0;j<8;++j){app.key('a');frame();}
            hold(10);
            app.key('2');app.key('h');hold(10);
            app.key('3');app.key('h');hold(10);
            app.key('v');app.key('n');
            for(int j=0;j<36;++j){app.yaw=.75f-j*.036f;frame();}
            app.key('4');app.key('v');frame();
            for(int j=0;j<10;++j){app.key('d');frame();}
            app.key(9);
            for(int j=0;j<12;++j){app.key('d');frame();}
            hold(10);
            app.key('n');app.key('g');hold(10);
            app.key('g');hold(10);
            app.key('v');app.key('n');
            for(int j=0;j<30;++j){app.yaw=-.55f+j*.035f;frame();}
            std::cout<<i<<" simulation frames saved.\n";
            return 0;
        }
        const bool smoke=argc>1 && std::string(argv[1])=="--smoke";
        if(argc>1 && !smoke) throw std::runtime_error("Unknown option; use --help");
        cv::namedWindow(windowName,cv::WINDOW_NORMAL | cv::WINDOW_GUI_NORMAL);
        cv::resizeWindow(windowName,960,600);
        cv::setMouseCallback(windowName,[](int event,int x,int y,int,void* ptr){static_cast<App*>(ptr)->mouse(event,x,y);},&app);
        std::cout<<"Light Room ready. Press H for a reference solution, V for top view.\n";
        int ticks=0;
        auto previous=std::chrono::steady_clock::now();
        while(true) {
            const auto now=std::chrono::steady_clock::now();
            const float dt=std::min(.1f,std::chrono::duration<float>(now-previous).count());previous=now;
            const float target=app.result.solved?1.f:0.f;
            if(std::abs(app.door-target)>.001f) {
                app.door+=std::clamp(target-app.door,-dt*1.2f,dt*1.2f);app.dirty=true;
            }
            if(app.dirty) {app.render();cv::imshow(windowName,app.frame);}
            const int key=cv::waitKey(16);
            if(key==27) break;
#if CV_VERSION_MAJOR >= 4
            if(cv::getWindowProperty(windowName,cv::WND_PROP_VISIBLE)<1) break;
#endif
            if(key>=0) app.key(key&255);
            if(smoke) {
                if(ticks==2) {app.load(3);app.solve();}
                if(ticks==4) {app.top=!app.top;app.normals=true;app.dirty=true;}
                if(ticks++>8) break;
            }
        }
        cv::destroyAllWindows();return 0;
    } catch(const std::exception& e) {std::cerr<<"LightRoom: "<<e.what()<<'\n';return 1;}
}
