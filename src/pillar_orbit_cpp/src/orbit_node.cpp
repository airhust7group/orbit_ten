// Gazebo Classic 专用：读取模型真值，以 MAVROS 速度和加速度指令驱动 PX4 SITL。
#include "pillar_orbit_cpp/course.hpp"
#include <gazebo_msgs/ContactsState.h>
#include <gazebo_msgs/ModelStates.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <ros/ros.h>
#include <algorithm>
#include <clocale>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace orbit {
using Target = mavros_msgs::PositionTarget;
using Contacts = gazebo_msgs::ContactsState;
using Models = gazebo_msgs::ModelStates;
double now() { return ros::Time::now().toSec(); }

// 从私有命名空间读入 YAML。缺项直接报错，避免误用其他任务的配置。
Config readConfig() {
    ros::NodeHandle p("~");
    Config c;
    if (!p.getParam("laps", c.laps) || !p.getParam("direction", c.direction) ||
        !p.getParam("height", c.height) || !p.getParam("radius", c.radius) ||
        !p.getParam("speed", c.speed) || !p.getParam("acceleration", c.acceleration) ||
        !p.getParam("radial_gain", c.radial_gain) || !p.getParam("feedforward", c.feedforward) ||
        !p.getParam("yaw_mode", c.yaw_mode) || !p.getParam("spin_rate", c.spin_rate))
        throw std::runtime_error("orbit.yaml 参数缺失或类型不符");
    c.validate();
    return c;
}

class Node {
    // 所有回调都由 spinOnce 在主线程执行，保证每次计算使用同一帧输入。
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_, pose_sub_, ground_sub_, pillar_sub_;
    ros::Publisher target_pub_;
    ros::ServiceClient mode_client_, arm_client_;
    mavros_msgs::State state_;
    Config cfg_ = readConfig();
    Course course_{cfg_};
    Clock clock_;
    Sample sample_;
    double cx_=0, cy_=0, z0_=0, tilt_=0;
    double pose_time_=-10, ground_time_=-10, pillar_time_=-10, state_time_=-10;
    bool strike_=false;
    std::string path_;
    std::ofstream csv_;

    // 1. 订阅模型真值，按名称定位模型，不能假定 Gazebo 模型顺序固定。
    void pose(const Models::ConstPtr& msg) {
        auto index = [&](const std::string& id) {
            return static_cast<size_t>(std::find(msg->name.begin(), msg->name.end(), id)-msg->name.begin());
        };
        const auto i = index("iris"), j = index("square_pillar");
        if (i >= msg->pose.size() || j >= msg->pose.size() || i >= msg->twist.size()) return;
        cx_ = msg->pose[j].position.x;
        cy_ = msg->pose[j].position.y;
        const auto& p = msg->pose[i].position;
        const auto& v = msg->twist[i].linear;
        sample_ = {p.x,p.y,p.z-z0_,v.x,v.y,v.z};
        pose_time_ = now();

        // 将机身向上的单位轴投影到水平方向，再取它朝向柱心的分量。
        // 正角表示内倾，负角表示外倾。这个测量与机头偏航方向无关。
        const auto& q = msg->pose[i].orientation;
        const double ux = 2*(q.x*q.z + q.w*q.y), uy = 2*(q.y*q.z - q.w*q.x);
        const double uz = 1 - 2*(q.x*q.x + q.y*q.y);
        const double r = std::max(1e-6, std::hypot(cx_-p.x, cy_-p.y));
        tilt_ = std::atan2((ux*(cx_-p.x)+uy*(cy_-p.y))/r, uz)*180/pi;
    }

    // 2. 只统计 Iris 的碰撞，区分地板计时和柱体碰撞。
    static bool touching(const Contacts& msg) {
        for (const auto& s : msg.states)
            if (s.collision1_name.find("iris::") != std::string::npos ||
                s.collision2_name.find("iris::") != std::string::npos) return true;
        return false;
    }
    void ground(const Contacts::ConstPtr& msg) {
        ground_time_ = now();
        clock_.contact(msg->header.stamp.isZero() ? ground_time_ : msg->header.stamp.toSec(), touching(*msg));
    }
    void pillar(const Contacts::ConstPtr& msg) {
        pillar_time_ = now();
        strike_ |= touching(*msg);
    }
    void state(const mavros_msgs::State::ConstPtr& msg) {
        state_ = *msg;
        state_time_ = now();
    }
    bool fresh() const {
        return state_.connected && now()-state_time_ < 3 && now()-pose_time_ < 0.4 &&
               now()-std::min(ground_time_,pillar_time_) < 0.5;
    }

    // 3. MAVROS 负责 ENU 到 NED 转换。仅忽略位置，明确启用速度、加速度和偏航。
    // 不设置 FORCE 位，acceleration_or_force 的单位为 m/s²。
    void publish(const Command& cmd) {
        Target sp;
        sp.header.stamp = ros::Time::now();
        sp.coordinate_frame = Target::FRAME_LOCAL_NED;
        sp.type_mask = Target::IGNORE_PX | Target::IGNORE_PY | Target::IGNORE_PZ;
        sp.velocity.x = cmd.vx;
        sp.velocity.y = cmd.vy;
        sp.velocity.z = cmd.vz;
        sp.acceleration_or_force.x = cmd.ax;
        sp.acceleration_or_force.y = cmd.ay;
        sp.acceleration_or_force.z = 0;
        sp.yaw = cmd.yaw;
        sp.yaw_rate = cmd.yaw_rate;
        target_pub_.publish(sp);
    }
    void mode(const std::string& requested) {
        mavros_msgs::SetMode srv;
        srv.request.custom_mode = requested;
        if (!mode_client_.call(srv) || !srv.response.mode_sent)
            ROS_WARN_STREAM("等待模式切换 " << requested);
    }

    // 4. 新建独立的轨迹文件，保留旧版比赛记录。速度、加速度、内倾角可用于复盘。
    void record(const Command& cmd, const char* phase) {
        const auto& s = sample_;
        csv_ << pose_time_ << ',' << phase << ',' << s.x << ',' << s.y << ',' << s.z
             << ',' << std::hypot(s.x-cx_,s.y-cy_) << ',' << course_.turns()
             << ',' << s.vx << ',' << s.vy << ',' << s.vz << ',' << tilt_
             << ',' << cmd.ax << ',' << cmd.ay << ',' << cmd.yaw << '\n';
    }

    // 5. 确认场景和地面接触，锁定起飞高度。预热后持续发送指令并等待模式回报。
    void prepare() {
        ros::Rate rate(50);
        const double start = now();
        while (ros::ok()) {
            ros::spinOnce();
            if (fresh() && clock_.last_touch >= 0 && now()-clock_.last_touch < 0.15) break;
            if (now()-start > 90) throw std::runtime_error("等待 Gazebo 或 MAVROS 超时");
            rate.sleep();
        }
        if (!ros::ok() || state_.armed || strike_ || std::hypot(sample_.x,sample_.y)>0.08 ||
            std::hypot(cx_-1.2,cy_)>0.01) throw std::runtime_error("场地或起始状态不符");
        z0_ = sample_.z;
        sample_.z = 0;
        double request = now()+2;
        while (ros::ok()) {
            ros::spinOnce();
            if (!fresh() || now()-start > 165) throw std::runtime_error("信号中断或等待解锁超时");
            publish({});
            if (state_.mode=="OFFBOARD" && state_.armed) return;
            if (now() >= request) {
                request = now()+2;
                if (state_.mode != "OFFBOARD") mode("OFFBOARD");
                else {
                    mavros_msgs::CommandBool srv;
                    srv.request.value = true;
                    if (!arm_client_.call(srv) || !srv.response.success) ROS_WARN("等待仿真解锁");
                }
            }
            rate.sleep();
        }
        throw std::runtime_error("仿真已停止");
    }

    // 6. 用实际采样时间推进控制器。重复帧只续发上一指令，不重复积分。
    void fly() {
        ros::Rate rate(50);
        const double start = now(), timeout = 45+2.5*cfg_.laps*tau*cfg_.radius/cfg_.speed;
        double last = pose_time_;
        int lap = 0;
        Command cmd;
        while (ros::ok()) {
            rate.sleep();
            ros::spinOnce();
            if (!fresh() || state_.mode!="OFFBOARD" || !state_.armed || strike_)
                throw std::runtime_error("信号中断、飞控退出或触柱");
            if (now()-start > timeout || (course_.phase()==Phase::Climb && now()-start>20))
                throw std::runtime_error("任务超时");
            if (pose_time_<=last) { publish(cmd); continue; }
            clock_.confirm(sample_.z);
            if (clock_.finish>=0 || (sample_.z>0.25 && clock_.start<0))
                throw std::runtime_error("提前触地或未检测到离地");
            auto old = course_.phase();
            cmd = course_.update(pose_time_-last,sample_,cx_,cy_);
            last = pose_time_;
            publish(cmd);
            record(cmd,name(course_.phase()));
            if (old!=course_.phase() || course_.turns()>=lap+1) {
                lap = static_cast<int>(course_.turns());
                ROS_INFO("%s | %.3f 圈 | 半径 %.3f m | 高度 %.3f m | 内倾 %.1f 度",
                         name(course_.phase()),course_.turns(),std::hypot(sample_.x-cx_,sample_.y-cy_),
                         sample_.z,tilt_);
                csv_.flush();
            }
            if (course_.phase()==Phase::Land) return;
        }
        throw std::runtime_error("仿真已停止");
    }

    // 7. 等待 AUTO.LAND 自动上锁。中途被接管时不抢回控制权。
    void land() {
        ros::Rate rate(50);
        const double start = now();
        double request = start;
        while (ros::ok() && state_.armed && now()-start < 30) {
            ros::spinOnce();
            if (state_.mode=="OFFBOARD") {
                publish({});
                if (now()>=request) { request=now()+1; mode("AUTO.LAND"); }
            }
            record({},"LAND");
            rate.sleep();
        }
        csv_.flush();
    }

public:
    Node() {
        if (!ros::Time::isSimTime()) throw std::runtime_error("仅支持 Gazebo 仿真时钟");
        const char* home = std::getenv("HOME");
        if (!home) throw std::runtime_error("未设置 HOME");
        const std::string dir = std::string(home)+"/.ros/pillar_orbit_cpp/";
        std::filesystem::create_directories(dir);
        path_ = dir+"orbit_"+std::to_string(ros::WallTime::now().toNSec());
        csv_.open(path_+".csv");
        if (!csv_) throw std::runtime_error("无法创建轨迹文件");
        csv_ << std::setprecision(10)
             << "sim_time,phase,x,y,relative_z,radius,turns,vx,vy,vz,inward_deg,ax_cmd,ay_cmd,yaw_cmd\n";

        // 8. 集中注册各话题和服务，避免在控制循环里重复建立连接。
        state_sub_ = nh_.subscribe("/mavros/state",2,&Node::state,this);
        pose_sub_ = nh_.subscribe("/gazebo/model_states",1,&Node::pose,this);
        ground_sub_ = nh_.subscribe("/orbit/ground",30,&Node::ground,this);
        pillar_sub_ = nh_.subscribe("/orbit/pillar",30,&Node::pillar,this);
        target_pub_ = nh_.advertise<Target>("/mavros/setpoint_raw/local",1);
        mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
        arm_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
        ROS_INFO_STREAM("等待仿真就绪，轨迹文件 " << path_ << ".csv");
    }

    // 9. 只有十圈完成、接触计时完整且未碰柱才生成成绩文件。
    void run() {
        if (!ros::Time::waitForValid(ros::WallDuration(90)))
            throw std::runtime_error("等待仿真时钟超时");
        prepare();
        try { fly(); }
        catch (...) { land(); throw; }
        land();
        if (state_.armed || strike_ || clock_.start<0 || clock_.finish<=clock_.start ||
            course_.turns()<cfg_.laps) throw std::runtime_error("触柱或未完成降落计时");
        std::ostringstream out;
        out << std::fixed << std::setprecision(3) << "完成 " << cfg_.laps << " 圈 | 离地 "
            << clock_.start << " s | 触地 " << clock_.finish << " s | 总用时 "
            << clock_.finish-clock_.start << " 仿真秒";
        std::ofstream(path_+".txt") << out.str() << '\n';
        ROS_INFO_STREAM(out.str());
    }
};
}  // namespace orbit

// 程序入口，异常时返回非零退出码，防止失败试次被当作有效成绩。
int main(int argc, char** argv) {
    std::setlocale(LC_ALL, "");
    ros::init(argc, argv, "pillar_orbit");
    try {
        orbit::Node node;
        node.run();
    } catch (const std::exception& e) {
        ROS_ERROR_STREAM("本次无成绩，" << e.what());
        return 1;
    }
    return 0;
}
