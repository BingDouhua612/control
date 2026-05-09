/**
 * @file mission_controller_node.cpp
 * @brief 无人机自主任务状态机控制节点
 *
 * 状态机流转:
 *   WAIT_GCS -> TAKEOFF -> CRUISE_TO_DROP -> HOVER_AND_DROP -> CRUISE_TO_LAND -> AUTO_LAND
 *
 * 坐标系约定：
 *   - 所有坐标均为局部坐标系 (local position)，相对于起飞点
 *   - X: 前, Y: 左, Z: 上
 *
 * 投掷点: (1.6, 0, 0.8)
 * 降落点: (1.6, -1.6, 0.8)
 */

#include <ros/ros.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Bool.h>
#include <cmath>
#include <boost/optional.hpp>

/* ========================================================================== */
/*  飞行状态枚举                                                              */
/* ========================================================================== */
enum class FlightState
{
    WAIT_GCS,        // 等待地面站启动信号
    TAKEOFF,         // 起飞：切换Offboard + 解锁，爬升至0.8m
    CRUISE_TO_DROP,  // 巡航至投掷点 (1.6, 0, 0.8)
    HOVER_AND_DROP,  // 悬停并触发投掷
    CRUISE_TO_LAND,  // 巡航至降落点 (1.6, -1.6, 0.8)
    AUTO_LAND        // 切换AUTO.LAND模式，让飞控自主降落
};

/* ========================================================================== */
/*  MissionController 类                                                      */
/* ========================================================================== */
class MissionController
{
public:
    /**
     * @brief 构造函数：初始化 ROS 句柄、订阅、发布、服务客户端与定时器
     * @param nh       ros::NodeHandle（不管理生命周期）
     */
    explicit MissionController(ros::NodeHandle* nh)
      : current_state_(FlightState::WAIT_GCS)
      , pose_received_(false)
      , state_received_(false)
      , gcs_start_(false)
      , stm32_ack_(false)
      , drop_triggered_(false)
      , state_enter_time_(ros::Time::now())
    {
        // ---- 订阅器 ----
        state_sub_ = nh->subscribe(
            "/mavros/state", 10, &MissionController::stateCallback, this);

        pose_sub_ = nh->subscribe(
            "/mavros/local_position/pose", 10,
            &MissionController::poseCallback, this);

        gcs_start_sub_ = nh->subscribe(
            "/e_flight/gcs_start", 10,
            &MissionController::gcsStartCallback, this);

        stm32_ack_sub_ = nh->subscribe(
            "/e_flight/stm32_ack", 10,
            &MissionController::stm32AckCallback, this);

        // ---- 发布器 ----
        setpoint_pub_ = nh->advertise<geometry_msgs::PoseStamped>(
            "/mavros/setpoint_position/local", 10);

        drop_trigger_pub_ = nh->advertise<std_msgs::Bool>(
            "/e_flight/drop_trigger", 10);

        // ---- 服务客户端 ----
        arming_client_ = nh->serviceClient<mavros_msgs::CommandBool>(
            "/mavros/cmd/arming");

        set_mode_client_ = nh->serviceClient<mavros_msgs::SetMode>(
            "/mavros/set_mode");

        // ---- 20Hz 定时器，驱动状态机 ----
        control_timer_ = nh->createTimer(
            ros::Duration(1.0 / 20.0), &MissionController::controlLoop, this);
    }

    /* ================================================================== */
    /*  回调函数                                                           */
    /* ================================================================== */

    /** @brief mavros 状态回调（连接、模式、解锁） */
    void stateCallback(const mavros_msgs::State::ConstPtr& msg)
    {
        current_mavros_state_ = *msg;
        state_received_ = true;
    }

    /** @brief 局部位置回调 */
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
        current_pose_ = msg->pose;
        pose_received_ = true;
    }

    /** @brief 地面站一键启动信号 */
    void gcsStartCallback(const std_msgs::Bool::ConstPtr& msg)
    {
        gcs_start_ = msg->data;
    }

    /** @brief STM32 投掷完成确认 */
    void stm32AckCallback(const std_msgs::Bool::ConstPtr& msg)
    {
        stm32_ack_ = msg->data;
    }

    /* ================================================================== */
    /*  状态机控制主循环（20Hz 定时器触发）                                 */
    /* ================================================================== */

    void controlLoop(const ros::TimerEvent& event)
    {
        // 未收到位置或状态数据时不执行
        if (!pose_received_ || !state_received_)
        {
            ROS_WARN_THROTTLE(5, "[MissionController] Waiting for flight controller data...");
            return;
        }

        switch (current_state_)
        {
            case FlightState::WAIT_GCS:
                handleWaitGcs();
                break;

            case FlightState::TAKEOFF:
                handleTakeoff();
                break;

            case FlightState::CRUISE_TO_DROP:
                handleCruiseToDrop();
                break;

            case FlightState::HOVER_AND_DROP:
                handleHoverAndDrop();
                break;

            case FlightState::CRUISE_TO_LAND:
                handleCruiseToLand();
                break;

            case FlightState::AUTO_LAND:
                handleAutoLand();
                break;
        }
    }

private:
    /* ================================================================== */
    /*  状态处理函数（私有）                                               */
    /* ================================================================== */

    // ---------- WAIT_GCS ----------
    void handleWaitGcs()
    {
        // 持续发布当前位置，保持悬停
        publishSetpoint(current_pose_.position.x,
                        current_pose_.position.y,
                        current_pose_.position.z);

        ROS_INFO_THROTTLE(3, "[WAIT_GCS] Waiting for GCS start signal... "
                          "gcs_start=%d", gcs_start_);

        if (gcs_start_)
        {
            ROS_INFO("[WAIT_GCS] Received GCS start signal! Switching to TAKEOFF");
            transitionTo(FlightState::TAKEOFF);
        }
    }

    // ---------- TAKEOFF ----------
    void handleTakeoff()
    {
        // 1) 请求 OFFBOARD 模式
        if (current_mavros_state_.mode != "OFFBOARD")
        {
            callSetMode("OFFBOARD");
        }

        // 2) 请求解锁
        if (!current_mavros_state_.armed)
        {
            callArm(true);
        }

        // 3) 持续发布目标高度 (0, 0, 0.8)
        constexpr double target_x = 0.0;
        constexpr double target_y = 0.0;
        constexpr double target_z = 0.8;
        publishSetpoint(target_x, target_y, target_z);

        // 4) 判断是否到达目标高度
        double dz = std::fabs(current_pose_.position.z - target_z);
        ROS_INFO_THROTTLE(1, "[TAKEOFF] Current altitude z=%.2f, target altitude z=%.2f, "
                          "error dz=%.3f", current_pose_.position.z, target_z, dz);

        if (current_mavros_state_.armed &&
            current_mavros_state_.mode == "OFFBOARD" &&
            dz <= 0.1)
        {
            // 到达高度，记录进入悬停时间
            if (!reach_height_time_)
            {
                reach_height_time_ = ros::Time::now();
                ROS_INFO("[TAKEOFF] Reached target altitude, starting 3-second hover countdown");
            }

            double elapsed = (ros::Time::now() - *reach_height_time_).toSec();
            if (elapsed >= 3.0)
            {
                ROS_INFO("[TAKEOFF] Hover 3 seconds complete! Switching to CRUISE_TO_DROP");
                transitionTo(FlightState::CRUISE_TO_DROP);
            }
        }
        else
        {
            // 未到达，重置计时
            reach_height_time_.reset();
        }
    }

    // ---------- CRUISE_TO_DROP ----------
    void handleCruiseToDrop()
    {
        // 投掷点坐标
        constexpr double target_x = 1.6;
        constexpr double target_y = 0.0;
        constexpr double target_z = 0.8;

        // 持续发布目标点
        publishSetpoint(target_x, target_y, target_z);

        // 计算平面欧氏距离
        double dx = current_pose_.position.x - target_x;
        double dy = current_pose_.position.y - target_y;
        double dist = std::sqrt(dx * dx + dy * dy);

        ROS_INFO_THROTTLE(1, "[CRUISE_TO_DROP] Distance to drop point: %.3f m", dist);

        if (dist <= 0.1)
        {
            ROS_INFO("[CRUISE_TO_DROP] Reached drop point! Switching to HOVER_AND_DROP");
            transitionTo(FlightState::HOVER_AND_DROP);
        }
    }

    // ---------- HOVER_AND_DROP ----------
    void handleHoverAndDrop()
    {
        // 持续发布投掷点坐标保持悬停
        constexpr double target_x = 1.6;
        constexpr double target_y = 0.0;
        constexpr double target_z = 0.8;
        publishSetpoint(target_x, target_y, target_z);

        // 仅在进入此状态时触发一次投掷指令
        if (!drop_triggered_)
        {
            std_msgs::Bool trigger_msg;
            trigger_msg.data = true;
            drop_trigger_pub_.publish(trigger_msg);
            drop_triggered_ = true;
            ROS_INFO("[HOVER_AND_DROP] Published drop trigger signal (drop_trigger=true)");
        }

        double elapsed = (ros::Time::now() - state_enter_time_).toSec();
        ROS_INFO_THROTTLE(1, "[HOVER_AND_DROP] Hovering %.1f / 3.0 seconds | "
                          "stm32_ack=%d", elapsed, stm32_ack_);

        // 满足以下两个条件才继续：
        //   1) 悬停 >= 3 秒
        //   2) 收到 STM32 投掷完成确认
        if (elapsed >= 3.0 && stm32_ack_)
        {
            ROS_INFO("[HOVER_AND_DROP] Drop complete confirmation! Switching to CRUISE_TO_LAND");
            transitionTo(FlightState::CRUISE_TO_LAND);
        }
    }

    // ---------- CRUISE_TO_LAND ----------
    void handleCruiseToLand()
    {
        // 降落点坐标
        constexpr double target_x = 1.6;
        constexpr double target_y = -1.6;
        constexpr double target_z = 0.8;

        publishSetpoint(target_x, target_y, target_z);

        double dx = current_pose_.position.x - target_x;
        double dy = current_pose_.position.y - target_y;
        double dist = std::sqrt(dx * dx + dy * dy);

        ROS_INFO_THROTTLE(1, "[CRUISE_TO_LAND] Distance to landing point: %.3f m", dist);

        if (dist <= 0.1)
        {
            ROS_INFO("[CRUISE_TO_LAND] Reached landing point! Switching to AUTO_LAND");
            transitionTo(FlightState::AUTO_LAND);
        }
    }

    // ---------- AUTO_LAND ----------
    void handleAutoLand()
    {
        // 切换到 AUTO.LAND 模式，飞控接管降落
        if (current_mavros_state_.mode != "AUTO.LAND")
        {
            bool ok = callSetMode("AUTO.LAND");
            if (ok)
            {
                ROS_INFO("[AUTO_LAND] Switched to AUTO.LAND mode, flight controller landing autonomously...");
            }
        }
        else
        {
            ROS_INFO_THROTTLE(3, "[AUTO_LAND] AUTO.LAND mode activated, waiting for landing to complete");
        }

        // 检测是否已落地（z 接近 0）
        if (current_pose_.position.z < 0.05)
        {
            ROS_INFO("[AUTO_LAND] Drone has landed, mission complete!");
            // 任务结束，不再执行进一步操作
        }
    }

    /* ================================================================== */
    /*  辅助方法                                                           */
    /* ================================================================== */

    /**
     * @brief 状态切换时统一执行的操作
     * @param new_state 新状态
     */
    void transitionTo(FlightState new_state)
    {
        current_state_ = new_state;
        state_enter_time_ = ros::Time::now();

        // 状态特定重置
        switch (new_state)
        {
            case FlightState::TAKEOFF:
                reach_height_time_.reset();
                break;

            case FlightState::HOVER_AND_DROP:
                drop_triggered_ = false;
                // 重置 stm32_ack，防止来自上一轮的残留信号
                stm32_ack_ = false;
                break;

            case FlightState::CRUISE_TO_LAND:
                // 无需特殊重置
                break;

            case FlightState::AUTO_LAND:
                break;

            default:
                break;
        }

        ROS_INFO("[Transition] State transition: %s -> %s",
                 stateToString(prevState(new_state)).c_str(),
                 stateToString(new_state).c_str());
    }

    /**
     * @brief 发布目标位置 setpoint
     * @param x  X 坐标
     * @param y  Y 坐标
     * @param z  Z 坐标
     */
    void publishSetpoint(double x, double y, double z)
    {
        geometry_msgs::PoseStamped sp;
        sp.header.stamp = ros::Time::now();
        sp.header.frame_id = "map";  // 局部坐标系

        sp.pose.position.x = x;
        sp.pose.position.y = y;
        sp.pose.position.z = z;

        // 保持当前偏航角，不做旋转
        sp.pose.orientation.x = 0.0;
        sp.pose.orientation.y = 0.0;
        sp.pose.orientation.z = 0.0;
        sp.pose.orientation.w = 1.0;

        setpoint_pub_.publish(sp);
    }

    /**
     * @brief 调用 /mavros/set_mode 服务切换模式
     * @param mode 目标模式字符串（如 "OFFBOARD", "AUTO.LAND"）
     * @return true 调用成功且返回成功标志
     */
    bool callSetMode(const std::string& mode)
    {
        mavros_msgs::SetMode srv;
        srv.request.custom_mode = mode;

        if (set_mode_client_.call(srv) && srv.response.mode_sent)
        {
            ROS_INFO("[SetMode] Successfully set mode: %s", mode.c_str());
            return true;
        }
        else
        {
            ROS_WARN("[SetMode] Failed to set mode %s", mode.c_str());
            return false;
        }
    }

    /**
     * @brief 调用 /mavros/cmd/arming 服务解锁/加锁
     * @param arm true 解锁, false 加锁
     * @return true 调用成功
     */
    bool callArm(bool arm)
    {
        mavros_msgs::CommandBool srv;
        srv.request.value = arm;

        if (arming_client_.call(srv) && srv.response.success)
        {
            ROS_INFO("[Arm] %s succeeded", arm ? "Arm" : "Disarm");
            return true;
        }
        else
        {
            ROS_WARN("[Arm] %s failed", arm ? "Arm" : "Disarm");
            return false;
        }
    }

    /* ================================================================== */
    /*  工具方法                                                           */
    /* ================================================================== */

    /** @brief 获取当前状态的上一状态（仅用于日志显示） */
    static FlightState prevState(FlightState s)
    {
        switch (s)
        {
            case FlightState::WAIT_GCS:        return FlightState::WAIT_GCS;
            case FlightState::TAKEOFF:          return FlightState::WAIT_GCS;
            case FlightState::CRUISE_TO_DROP:   return FlightState::TAKEOFF;
            case FlightState::HOVER_AND_DROP:   return FlightState::CRUISE_TO_DROP;
            case FlightState::CRUISE_TO_LAND:   return FlightState::HOVER_AND_DROP;
            case FlightState::AUTO_LAND:        return FlightState::CRUISE_TO_LAND;
        }
        return FlightState::WAIT_GCS;
    }

    /** @brief 将状态枚举转为可读字符串 */
    static std::string stateToString(FlightState s)
    {
        switch (s)
        {
            case FlightState::WAIT_GCS:        return "WAIT_GCS";
            case FlightState::TAKEOFF:          return "TAKEOFF";
            case FlightState::CRUISE_TO_DROP:   return "CRUISE_TO_DROP";
            case FlightState::HOVER_AND_DROP:   return "HOVER_AND_DROP";
            case FlightState::CRUISE_TO_LAND:   return "CRUISE_TO_LAND";
            case FlightState::AUTO_LAND:        return "AUTO_LAND";
        }
        return "UNKNOWN";
    }

    /* ================================================================== */
    /*  成员变量                                                           */
    /* ================================================================== */

    // ---- ROS 通信对象 ----
    ros::Subscriber                     state_sub_;
    ros::Subscriber                     pose_sub_;
    ros::Subscriber                     gcs_start_sub_;
    ros::Subscriber                     stm32_ack_sub_;

    ros::Publisher                      setpoint_pub_;
    ros::Publisher                      drop_trigger_pub_;

    ros::ServiceClient                  arming_client_;
    ros::ServiceClient                  set_mode_client_;

    ros::Timer                          control_timer_;

    // ---- 状态机 ----
    FlightState                         current_state_;
    ros::Time                           state_enter_time_;      // 进入当前状态的时间

    // ---- 传感器 / 状态数据 ----
    mavros_msgs::State                  current_mavros_state_;
    geometry_msgs::Pose                 current_pose_;

    bool                                pose_received_;
    bool                                state_received_;

    // ---- 外部信号 ----
    bool                                gcs_start_;             // 地面站启动
    bool                                stm32_ack_;             // STM32 投掷确认

    // ---- 状态内部变量 ----
    bool                                drop_triggered_;        // 是否已发送投掷信号
    boost::optional<ros::Time>          reach_height_time_;     // 到达起飞高度的时间
};

/* ========================================================================== */
/*  main                                                                      */
/* ========================================================================== */

int main(int argc, char** argv)
{
    ros::init(argc, argv, "mission_controller_node");
    ros::NodeHandle nh;

    ROS_INFO("=== mission_controller_node started ===");

    // 创建 MissionController 实例
    MissionController controller(&nh);

    // 进入 ROS 事件循环（回调由多线程 Spinner 或默认单线程处理）
    // 20Hz 定时器驱动状态机，此处阻塞等待回调
    ros::spin();

    return 0;
}