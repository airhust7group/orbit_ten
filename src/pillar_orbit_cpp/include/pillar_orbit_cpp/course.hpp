#pragma once
#include <cmath>
#include <string>

namespace orbit {
constexpr double pi = 3.14159265358979323846;
constexpr double tau = 2 * pi;

// 方向以世界坐标系俯视为准，+1 为逆时针，-1 为顺时针。
struct Config {
    int laps = 10, direction = 1;
    double height = 0.8, radius = 1.2, speed = 1.8;
    double acceleration = 1.25, radial_gain = 2.0, feedforward = 1.0;
    std::string yaw_mode = "fixed";
    double spin_rate = 2.0;
    void validate() const;
};

// ENU 世界系反馈。z 是相对起飞时模型原点的高度。
struct Sample {
    double x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0;
};

// 每次重新创建指令，防止上一阶段的加速度残留到降落阶段。
struct Command {
    double vx = 0, vy = 0, vz = 0, ax = 0, ay = 0, yaw = 0, yaw_rate = 0;
};

// 离地和触地都以地板接触传感器的时间为准。
struct Clock {
    double last_touch = -1, release = -1, start = -1, finish = -1;
    void contact(double time, bool touching);
    void confirm(double height);
};

enum class Phase { Climb, Orbit, Brake, Land };
const char* name(Phase phase);

// 课程状态只随仿真采样推进。圈数依据绕柱方位角，独立于机体偏航角。
class Course {
public:
    explicit Course(Config cfg);
    Command update(double dt, const Sample& s, double cx, double cy);
    double turns() const { return angle_ / tau; }
    Phase phase() const { return phase_; }
private:
    void heading(Command& output, double theta, double omega, double dt);
    Config cfg_;
    Phase phase_ = Phase::Climb;
    double previous_ = 0, angle_ = 0, speed_ = 0, yaw_ = 0;
    double hold_x_ = 0, hold_y_ = 0, stable_ = 0;
    double vertical_bias_ = 0, orbit_time_ = 0;
};
}  // namespace orbit
