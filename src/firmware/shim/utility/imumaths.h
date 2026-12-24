#pragma once
namespace imu {
template <int N>
class Vector {
public:
    Vector() { for (int i = 0; i < N; i++) v[i] = 0; }
    double& x() { return v[0]; }
    double& y() { return v[1]; }
    double& z() { return v[2]; }
    double& operator[](int i) { return v[i]; }

private:
    double v[N];
};
}  // namespace imu
