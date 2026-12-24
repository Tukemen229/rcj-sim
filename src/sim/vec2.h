// 2 次元ベクトルと角度の小道具
#pragma once
#include <cmath>

namespace rcj {

constexpr double kPi = 3.14159265358979323846;

inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

// 0〜360 に丸める
inline double wrap360(double d) {
    d = std::fmod(d, 360.0);
    if (d < 0) d += 360.0;
    return d;
}
// -180〜180 に丸める
inline double wrap180(double d) {
    d = wrap360(d);
    if (d > 180.0) d -= 360.0;
    return d;
}

struct Vec2 {
    double x = 0, y = 0;
    Vec2 operator+(Vec2 o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(Vec2 o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    Vec2 operator/(double s) const { return {x / s, y / s}; }
    Vec2& operator+=(Vec2 o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(Vec2 o) { x -= o.x; y -= o.y; return *this; }
    double dot(Vec2 o) const { return x * o.x + y * o.y; }
    double len() const { return std::sqrt(x * x + y * y); }
    Vec2 normalized() const { double l = len(); return l > 1e-12 ? Vec2{x / l, y / l} : Vec2{0, 0}; }
};

struct Segment {
    Vec2 a, b;
};

// 線分 s 上で点 p に一番近い点
inline Vec2 closestOnSegment(Vec2 p, const Segment& s) {
    Vec2 ab = s.b - s.a;
    double l2 = ab.dot(ab);
    double t = l2 > 1e-12 ? (p - s.a).dot(ab) / l2 : 0.0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return s.a + ab * t;
}

}  // namespace rcj
