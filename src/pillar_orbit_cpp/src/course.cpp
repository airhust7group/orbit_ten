#include "pillar_orbit_cpp/course.hpp"

#include <algorithm>
#include <stdexcept>

namespace orbit {
namespace {
// 对正、负两个方向对称限幅。角度统一到 [-π, π]，跨越边界时不会跳圈。
double limit(double value, double maximum) {
    return std::clamp(value, -maximum, maximum);
}
double wrap(double a) { return std::remainder(a, tau); }
}  // namespace

// 1. 限制仿真练习的有效参数范围，避免错误配置在起飞后才被发现。
void Config::validate() const {
    if (laps < 1 || (direction != 1 && direction != -1) ||
        !(height >= 0.4 && height <= 1.3 && radius >= 0.9 && radius <= 3.0 &&
          speed >= 0.2 && speed <= 3.0 && acceleration >= 0.1 && acceleration <= 3 &&
          radial_gain > 0 && radial_gain <= 6 && feedforward >= 0 && feedforward <= 1.5 &&
          std::abs(spin_rate) <= 3.0)) {
        throw std::invalid_argument("检查 orbit.yaml 的圈数、方向、高度、半径和控制参数");
    }
    if (yaw_mode != "fixed" && yaw_mode != "center" && yaw_mode != "tangent" && yaw_mode != "spin")
        throw std::invalid_argument("未知 yaw_mode");
}

Course::Course(Config cfg) : cfg_(cfg) { cfg_.validate(); }

const char* name(Phase phase) {
    switch (phase) {
        case Phase::Climb: return "CLIMB";
        case Phase::Orbit: return "ORBIT";
        case Phase::Brake: return "BRAKE";
        case Phase::Land:  return "LAND";
    }
    return "UNKNOWN";
}

// 2. 保留离地首帧，离地高度超过 4 cm 才确认，剔除静止时的接触闪断。
// 第一次重新接触地面就锁定成绩，不计入等待飞控上锁的时间。
void Clock::contact(double time, bool touching) {
    if (touching) {
        last_touch = time;
        release = -1;
        if (start >= 0 && finish < 0 && time >= start) finish = time;
    } else if (last_touch >= 0 && release < 0) {
        release = time;
    }
}
void Clock::confirm(double height) {
    if (start < 0 && release >= 0 && height > 0.04) start = release;
}

// 3. 机头偏航与机身内倾分别控制。固定机头时，PX4 仍可组合横滚和俯仰实现内倾。
void Course::heading(Command& cmd, double theta, double omega, double dt) {
    double target = 0;
    if (cfg_.yaw_mode == "spin") {
        cmd.yaw_rate = cfg_.spin_rate;
    } else if (cfg_.yaw_mode != "fixed") {
        target = theta + (cfg_.yaw_mode == "center" ? pi : cfg_.direction * pi / 2);
        // 沿最短角度转到期望航向，避免首次切向转头时突变。
        cmd.yaw_rate = limit(omega + 4.0 * wrap(target - yaw_), 2.6);
    }
    yaw_ = wrap(yaw_ + cmd.yaw_rate * dt);
    cmd.yaw = yaw_;
}

// 4. 只处理新位姿样本，时间和所有距离都来自仿真世界系。
Command Course::update(double dt, const Sample& s, double cx, double cy) {
    if (!(dt > 0 && dt < 0.5) || !std::isfinite(s.x+s.y+s.z+s.vx+s.vy+s.vz+cx+cy))
        throw std::runtime_error("时间或位姿数据异常");
    const double dx = s.x - cx, dy = s.y - cy, r = std::hypot(dx, dy);
    if (r < 0.80 || r > 3.90 || s.z > 1.8) throw std::runtime_error("超出仿真场地范围");
    const double theta = std::atan2(dy, dx);
    Command cmd;
    cmd.yaw = yaw_;
    // 高度误差决定上升速度，垂向速度反馈抑制振荡。只在绕飞时积分，
    // 抵消持续内倾造成的定高偏差。限制积分项，避免起飞时长期累积。
    const double dz = cfg_.height - s.z;
    if (phase_ == Phase::Orbit)
        vertical_bias_ = limit(vertical_bias_ + 0.85 * dz * dt, 0.12);
    cmd.vz = limit(4.8 * dz - 0.40 * s.vz + vertical_bias_, 1.65);

    // 5. 先从 H 点竖直爬升，到达指定高度后才初始化计圈角度。
    if (phase_ == Phase::Climb) {
        // 爬升段接近目标高度时再减速，补偿起飞推力建立阶段的速度误差。
        cmd.vz = limit(7.0 * dz - 0.60 * s.vz + 0.72, 1.65);
        // 抑制离地时的水平漂移，尽量从 H 正上方切入第一圈。
        cmd.vx = limit(-3.6*s.x - 0.45*s.vx, 0.5);
        cmd.vy = limit(-3.6*s.y - 0.45*s.vy, 0.5);
        if (s.z >= cfg_.height && std::abs(s.vz) < 0.65) {
            phase_ = Phase::Orbit;
            previous_ = theta;
        }
        return cmd;
    }

    if (phase_ == Phase::Orbit) {
        // 从爬升平滑过渡到定高，逐渐释放爬升时的补偿，避免第一圈短时掉高。
        orbit_time_ += dt;
        cmd.vz += 0.48 * std::exp(-1.6 * orbit_time_);
        // 6. 对实际方位角解卷绕。反向移动扣减进度，机身自转不会增加圈数。
        const double delta = wrap(theta - previous_);
        if (std::abs(delta) > pi / 2) throw std::runtime_error("方位角跳变");
        angle_ += cfg_.direction * delta;
        previous_ = theta;
        // 给刹停和落地时的回摆预留约 7.4°，实际累积转角始终按原值记录。
        const double remaining = cfg_.laps * tau + 0.13 - angle_;
        if (remaining > 0) {
            // 7. 连续十圈仅起步和终点变速。v²=2as 给出剩余弧长允许的刹车速度。
            // 预留部分弧长给速度环跟踪滞后，避免到第十圈终点仍有较大水平速度。
            const double braking = std::sqrt(2 * 0.77 * cfg_.acceleration * r * remaining);
            const double goal = std::min(cfg_.speed, std::max(0.16, braking));
            const double dv = limit(goal - speed_, cfg_.acceleration * dt);
            speed_ += dv;

            // 8. 径向单位向量 e 从柱心指向飞机，切向单位向量 t 指向绕行方向。
            const double ex = dx/r, ey = dy/r;
            const double tx = -cfg_.direction*ey, ty = cfg_.direction*ex;
            const double vr = s.vx*ex + s.vy*ey;
            const double vt = s.vx*tx + s.vy*ty;
            const double correction = limit(cfg_.radial_gain*(cfg_.radius-r) - 0.35*vr, 0.65);
            cmd.vx = speed_*tx + correction*ex;
            cmd.vy = speed_*ty + correction*ey;

            // 9. 内倾的来源：速度方向连续转动，水平加速度必须指向柱心。
            // 采用实际切向速度计算 v²/r，切向前馈 dv/dt 负责起步和末圈减速。
            // 横向合加速度限幅，留出高度控制余量。姿态和推力交给 PX4 求解。
            const double along = dv/dt;
            // 估计姿态响应滞后期间的速度变化。减速时提前卸掉部分内倾，
            // 避免速度已经下降，机身仍压向柱心。提前量由本场景轨迹估算。
            const double predicted = std::max(0.0, vt + 0.23 * along);
            const double inward = cfg_.feedforward * predicted*predicted / r;
            // 高角速度时修正实际切向速度偏差，抑制过弯时越飞越快。
            // 向心矢量随公转旋转，补偿飞控响应滞后引入的切向分量。
            const double tangent = along + 2.3 * (speed_-vt) - 0.075 * vt/r * inward;
            // 末圈机身逐渐回正时，提前补偿仿真中观测到的短时掉高。
            if (along < 0) cmd.vz += 0.48 * std::clamp(speed_/cfg_.speed, 0.0, 1.0);
            const double scale = 10.8 / std::max(10.8, std::hypot(inward, tangent));
            cmd.ax = scale * (tangent*tx - inward*ex);
            cmd.ay = scale * (tangent*ty - inward*ey);
            heading(cmd, theta, cfg_.direction * vt/r, dt);
            return cmd;
        }
        // 10. 只有越过第十圈的终点才允许退出。记录当前位置，避免回到其他点。
        phase_ = Phase::Brake;
        hold_x_ = s.x;
        hold_y_ = s.y;
    }

    // 11. 低速稳定后由节点请求 AUTO.LAND，不再施加向心前馈。
    if (phase_ == Phase::Brake) {
        cmd.vx = limit(hold_x_ - s.x, 0.25);
        cmd.vy = limit(hold_y_ - s.y, 0.25);
        stable_ = std::hypot(s.vx,s.vy) < 0.16 ? stable_+dt : 0;
        if (stable_ >= 0.12) phase_ = Phase::Land;
    }
    return cmd;
}
}  // namespace orbit
