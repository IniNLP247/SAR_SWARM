#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <cmath>
#include <chrono>

using namespace std::chrono_literals;

class EVBridgeNode : public rclcpp::Node {
public:
    // contrcutor
    EVBridgeNode() : Node("ev_bridge_cpp") {
        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto px4_qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 10), qos_profile);
        px4_qos.best_effort();
        px4_qos.durability_volatile();

        auto slam_qos = rclcpp::QoS(10);
        slam_qos.reliable();
        slam_qos.durability_volatile();

        sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/kiss/odometry", slam_qos,
            std::bind(&EVBridgeNode::odom_callback, this, std::placeholders::_1));

        pub_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
            "/fmu/in/vehicle_visual_odometry", px4_qos);

        timer_ = this->create_wall_timer(
            100ms, std::bind(&EVBridgeNode::timer_callback, this));
            
        RCLCPP_INFO(this->get_logger(), "C++ EV Bridge initialized.");
    }

private:
    // CALLBACK INITIALIZATION (RECEIVE SMART POINTER FROM MESSAGE TO AVOID COPY MEMORY)
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_odom_ = msg; //save pointer to calss variable
    }

    void timer_callback() {
        if (!last_odom_) return;
        //EMPTY PX4 MESSAGE CREATION
        auto ev_msg = px4_msgs::msg::VehicleOdometry();
        //RETRIEVE THE CURRENT UNIX TIME IN MICROSECONDS
        uint64_t current_time_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        ev_msg.timestamp = current_time_us;
        ev_msg.timestamp_sample = current_time_us;

        //SET FRAMES (NED POSITION, DISABLE VELOCITY)
        ev_msg.pose_frame = 1;
        ev_msg.velocity_frame = 0;
        
        //POSITION MAPPING FROM FLU(ROS) TO NED(PX4)
        ev_msg.position[0] = last_odom_->pose.pose.position.x;
        ev_msg.position[1] = -last_odom_->pose.pose.position.y;
        ev_msg.position[2] = -last_odom_->pose.pose.position.z;
        
        //QUARTENION MAPPING FLU(ROS) TO NED(PX4)
        ev_msg.q[0] = last_odom_->pose.pose.orientation.w;
        ev_msg.q[1] = last_odom_->pose.pose.orientation.x;
        ev_msg.q[2] = -last_odom_->pose.pose.orientation.y;
        ev_msg.q[3] = -last_odom_->pose.pose.orientation.z;
        
        //VELOCITY & VARIANCE SET TO NAN
        ev_msg.velocity[0] = NAN;
        ev_msg.velocity[1] = NAN;
        ev_msg.velocity[2] = NAN;
        ev_msg.angular_velocity[0] = NAN;
        ev_msg.angular_velocity[1] = NAN;
        ev_msg.angular_velocity[2] = NAN;

        ev_msg.position_variance[0] = NAN;
        ev_msg.position_variance[1] = NAN;
        ev_msg.position_variance[2] = NAN;
        ev_msg.orientation_variance[0] = NAN;
        ev_msg.orientation_variance[1] = NAN;
        ev_msg.orientation_variance[2] = NAN;
        ev_msg.velocity_variance[0] = NAN;
        ev_msg.velocity_variance[1] = NAN;
        ev_msg.velocity_variance[2] = NAN;
        
        //FINALLY PUBLISH EV_MSG
        pub_->publish(ev_msg);
    }
    // MEMBER VARIABLES (POINTERS TO ROS OBJECTS)
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    // STORE LAST RECEIVED MESSAGE AS A SHARED POINTER
    nav_msgs::msg::Odometry::SharedPtr last_odom_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EVBridgeNode>());
    rclcpp::shutdown();
    return 0;
}

// RESULTS
'''
1. Serialization & Inter-Process Latency: KISS-ICP computed poses externally, serialized nav_msgs::msg::Odometry over ROS 2 middleware, which ev_bridge deserialized, converted, and re-
  serialized as px4_msgs::msg::VehicleOdometry at a 10Hz timer tick. That added 15–30ms of pure latency.
  2. Loosely-Coupled Degeneracy: When LiDAR entered the open field, KISS-ICP had zero awareness of IMU kinematics, so its Hessian collapsed and it published erratic jumps.
  3. Noisy Velocity Rejection: Because ICP velocity was derived from discrete finite differences at 10Hz, it was too noisy for PX4, forcing us to overwrite velocity with NAN so PX4 had to
  reconstruct velocity blindly.
'''