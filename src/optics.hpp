#pragma once
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

namespace lr {
using V2 = Eigen::Vector2d; // World plane: (x, z). Height is fixed at 0.85.
constexpr double PI = 3.14159265358979323846;
constexpr double EPS = 1e-7;
double cross(const V2& a, const V2& b);
double radians(double degrees);
double wrapAngle(double degrees);
V2 reflect(const V2& direction, const V2& unitNormal);
struct Segment { V2 a, b; };
struct Mirror {
    V2 center;
    double angle; // Tangent angle in degrees, measured from +x towards +z.
    double length = 2.2;
    Segment segment() const;
    V2 normal() const;
};
struct Receiver { V2 center; double radius = .45; };
struct Level {
    std::string title, hint;
    V2 source, direction;
    std::vector<Mirror> mirrors;
    std::vector<Segment> walls;
    Receiver receiver;
    std::vector<double> solution;
};
struct Hit { double distance; V2 point; };
std::optional<Hit> intersectSegment(const V2& origin, const V2& direction, const Segment& s);
std::optional<Hit> intersectCircle(const V2& origin, const V2& direction, const Receiver& c);
struct RayPart { V2 from, to; int mirror = -1; V2 incoming, normal; double incidence = 0; };
struct Trace {
    std::vector<RayPart> parts;
    bool solved = false;
    int reflections = 0;
    std::string stop;
};
Trace trace(const Level& level, int maxReflections = 16);
std::vector<Level> makeLevels();
}
