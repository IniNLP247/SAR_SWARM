#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <cv_bridge/cv_bridge.hpp>

#include <sar_core/common.hpp>
#include <sar_core/imu_processor.hpp>
#include <sar_core/ieskf.hpp>
#include <sar_core/lidar_processor.hpp>
#include <sar_core/visual_processor.hpp>

#include <opencv2/core.hpp>
#include <mutex>
#include <thread>
#include <deque>
#include <condition_variable>
#include <atomic>
#include <chrono>


namespace sar_core {

    struct VIOFrame {
        double timestamp{0.0};
        builtin_interfaces::msg::Time ros_stamp;
        cv::Mat image;
    };


    class SarLivoNode : public rclcpp::Node {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    
        explicit SarLivoNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
            : Node("sar_livo_node", options) {
    
            // Declare ROS Parameters (using double for ROS 2 parameter compliance)
            this->declare_parameter<bool>("publish_velocity", false);
            this->declare_parameter<bool>("enable_vio", false);
            this->declare_parameter<double>("voxel_size", 0.2);
            this->declare_parameter<double>("lidar_cov", 0.001);
            this->declare_parameter<double>("local_map_box_size", 100.0);
    
            publish_velocity_ = this->get_parameter("publish_velocity").as_bool();
            enable_vio_ = this->get_parameter("enable_vio").as_bool();
    
            // Configure processors
            IMUConfig imu_cfg;
            imu_cfg.deskew_enabled = false;
            imu_cfg.synthesize_lidar_time = false; // Gazebo GPU LiDAR time synthesis
            imu_cfg.p_IL = Eigen::Vector3d(0.1, 0.0, -0.1); // Match physical mounting
            imu_processor_ = std::make_unique<IMUProcessor>(imu_cfg);
    
            LidarConfig lidar_cfg;
            lidar_cfg.p_IL = Eigen::Vector3d(0.1, 0.0, -0.1);
            lidar_cfg.voxel_size = static_cast<float>(this->get_parameter("voxel_size").as_double());
            lidar_cfg.lidar_cov = this->get_parameter("lidar_cov").as_double();
            lidar_cfg.local_map_box_size = static_cast<float>(this->get_parameter("local_map_box_size").as_double());
            lidar_processor_ = std::make_unique<LidarProcessor>(lidar_cfg);
    
            IESKFConfig ieskf_cfg;
            ieskf_cfg.max_iter = 6;
            ieskf_cfg.convergence_eps = 1e-3;
            ieskf_ = std::make_unique<IESKF>(ieskf_cfg);
    
            // QoS Profiles
            rmw_qos_profile_t qos_sensor = rmw_qos_profile_sensor_data;
            auto px4_qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_sensor.history, 10), qos_sensor);
            px4_qos.best_effort();
            px4_qos.durability_volatile();
    
            auto standard_qos = rclcpp::QoS(10).reliable().durability_volatile();
    
            // Configure visual processor (mono_cam (640x480, HFOV 1.74 rad) + downward mount p_IC=(0,0,0.10), pitch +pi/2)
            VisualConfig visual_cfg;
            visual_cfg.fx = 269.97;
            visual_cfg.fy = 269.97;
            visual_cfg.cx = 320.0;
            visual_cfg.cy = 240.0;
            visual_cfg.p_IC = Eigen::Vector3d(0.0, 0.0, 0.10);
            visual_cfg.R_IC << 0.0, -1.0,  0.0,
                            -1.0,  0.0,  0.0,
                            0.0,  0.0, -1.0;
            visual_processor_ = std::make_unique<VisualProcessor>(visual_cfg);

            // Subscriptions
            imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
                "/fmu/out/sensor_combined", px4_qos,
                std::bind(&SarLivoNode::imu_callback, this, std::placeholders::_1));
    
            lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "/x500/lidar/points", standard_qos,
                std::bind(&SarLivoNode::lidar_callback, this, std::placeholders::_1));

            if (enable_vio_) {
                image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                    "/camera_down/image_raw", standard_qos,
                    std::bind(&SarLivoNode::vio_callback, this, std::placeholders::_1));
            }
    
            // Publishers
        this->declare_parameter("publish_ev", true);
        publish_ev_ = this->get_parameter("publish_ev").as_bool();
            px4_ev_pub_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
                "/fmu/in/vehicle_visual_odometry", px4_qos);
    
            ros_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
                "/sar/lio/odometry", standard_qos);
    
            path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
                "/sar/lio/path", standard_qos);
    
            // Spawn high-priority worker thread
            running_ = true;
            worker_thread_ = std::thread(&SarLivoNode::process_loop, this);
    
            RCLCPP_INFO(this->get_logger(), "SAR-LIVO Node initialized. Awaiting sensor streams...");
        }
    
        ~SarLivoNode() override {
            running_ = false;
            cv_.notify_all();
            if (worker_thread_.joinable()) {
                worker_thread_.join();
            }
        }
    
    private:
        // Core filter components
        std::unique_ptr<IMUProcessor> imu_processor_;
        std::unique_ptr<LidarProcessor> lidar_processor_;
        std::unique_ptr<VisualProcessor> visual_processor_;
        std::unique_ptr<IESKF> ieskf_;
        State current_state_;
    
        // Queues and synchronization
        std::mutex mtx_buffer_;
        std::condition_variable cv_;
        std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> lidar_queue_;
        std::deque<VIOFrame> vio_queue_;
        double latest_imu_time_{-1.0};
        std::atomic<bool> running_{false};
        std::thread worker_thread_;
    
        // Config options
        bool publish_velocity_{false};
        bool enable_vio_{false};
        bool publish_ev_{true};
        nav_msgs::msg::Path path_msg_;

        // IMU sim-time clock anchored to /clock and driven by SensorCombined::gyro_integral_dt
        double imu_sim_time_{0.0};
        bool clock_initialized_{false};
    
        // ROS handles
        rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
        rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr px4_ev_pub_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ros_odom_pub_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    
        void imu_callback(const px4_msgs::msg::SensorCombined::SharedPtr msg) {
            const double ros_t = this->now().seconds();
            if (ros_t <= 0.0) {
                return; // Wait for /clock under use_sim_time
            }

            if (!clock_initialized_) {
                imu_sim_time_ = ros_t;
                clock_initialized_ = true;
                RCLCPP_INFO(this->get_logger(), "IMU clock anchored to ROS time %.3f s", imu_sim_time_);
            } else {
                // Use PX4's exact physics sampling period (immune to uXRCE timesync wall-vs-sim drift & DDS jitter)
                const double dt_imu = (msg->gyro_integral_dt > 0 && msg->gyro_integral_dt < 200000)
                    ? static_cast<double>(msg->gyro_integral_dt) * 1e-6
                    : 0.004;
                const double pred_t = imu_sim_time_ + dt_imu;
                const double err = ros_t - pred_t;

                if (std::abs(err) > 0.5) {
                    // Large clock jump (sim reset or long stall): re-anchor monotonically
                    imu_sim_time_ = std::max(ros_t, imu_sim_time_ + 1e-4);
                    RCLCPP_WARN(this->get_logger(), "IMU clock re-anchored (err=%.3f s -> t=%.3f s)", err, imu_sim_time_);
                } else {
                    // Gentle PLL correction keeps monotonic 4ms spacing without drifting from /clock
                    const double corr = std::clamp(0.01 * err, -0.5 * dt_imu, 0.5 * dt_imu);
                    imu_sim_time_ = pred_t + corr;
                }
            }

            IMUData data;
            data.timestamp = imu_sim_time_;
            data.acc = Eigen::Vector3d(msg->accelerometer_m_s2[0], -msg->accelerometer_m_s2[1], -msg->accelerometer_m_s2[2]);
            data.gyr = Eigen::Vector3d(msg->gyro_rad[0], -msg->gyro_rad[1], -msg->gyro_rad[2]);
    
            std::lock_guard<std::mutex> lock(mtx_buffer_);
            imu_processor_->push_imu(data);
            latest_imu_time_ = data.timestamp;
            cv_.notify_one();
        }
    
        void lidar_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mtx_buffer_);
            if (lidar_queue_.size() > 5) {
                lidar_queue_.pop_front(); // Bound queue to prevent latency accumulation
            }
            lidar_queue_.push_back(msg);
            cv_.notify_one();
        }

        void vio_callback(const sensor_msgs::msg::Image::SharedPtr msg){
            cv_bridge::CvImageConstPtr cv_ptr;
            try {
                cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8);
            } catch (const cv_bridge::Exception &e) {
                RCLCPP_ERROR(this->get_logger(), "CV bridge failed: %s", e.what());
                return;
            }

            VIOFrame frame;
            frame.timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
            frame.ros_stamp = msg->header.stamp;
            frame.image = cv_ptr->image.clone();

            {
                std::lock_guard<std::mutex> lock(mtx_buffer_);
                if (vio_queue_.size() > 10) {
                    vio_queue_.pop_front();
                }
                vio_queue_.push_back(frame);
            }

            cv_.notify_one();
        }

        void process_loop() {
                double last_processed_time = 0.0;
                bool need_visual_keyframe = true;

                while (running_) {
                    enum class EventType { NONE, VIO, LIDAR };
                    EventType next_type = EventType::NONE;
                    VIOFrame vio_frame;
                    sensor_msgs::msg::PointCloud2::SharedPtr scan_msg = nullptr;
                    double dbg_imu_t = 0.0;
                    size_t dbg_buf_n = 0;

                    {
                        std::unique_lock<std::mutex> lock(mtx_buffer_);
                        cv_.wait(lock, [this]() {
                            return !running_ || !lidar_queue_.empty() || !vio_queue_.empty();
                        });
                        if (!running_) break;

                        auto msg_time = [](const builtin_interfaces::msg::Time &t) {
                            return t.sec + t.nanosec * 1e-9;
                        };

                        const bool has_vio = !vio_queue_.empty();
                        const bool has_lidar = !lidar_queue_.empty();
                        const bool pick_vio = has_vio && (!has_lidar ||
                            vio_queue_.front().timestamp <= msg_time(lidar_queue_.front()->header.stamp));

                        const double target_time = pick_vio
                            ? vio_queue_.front().timestamp
                            : msg_time(lidar_queue_.front()->header.stamp);

                        if (latest_imu_time_ < target_time) {
                            lock.unlock();
                            std::this_thread::sleep_for(std::chrono::milliseconds(2));
                            continue;
                        }

                        if (pick_vio) {
                            vio_frame = std::move(vio_queue_.front());
                            vio_queue_.pop_front();
                            next_type = EventType::VIO;
                        } else {
                            dbg_imu_t = latest_imu_time_;
                            dbg_buf_n = imu_processor_->imu_buffer_size();
                            scan_msg = lidar_queue_.front();
                            lidar_queue_.pop_front();
                            next_type = EventType::LIDAR;
                        }
                    }

                    if (next_type == EventType::VIO) {
                        if (!imu_processor_->is_initialized() || !lidar_processor_->has_map() ||
                            vio_frame.timestamp <= last_processed_time) {
                            continue;
                        }

                        {
                            std::lock_guard<std::mutex> lock(mtx_buffer_);
                            imu_processor_->propagate_to_time(vio_frame.timestamp, current_state_);
                        }
                        last_processed_time = vio_frame.timestamp;

                        bool vio_ok = false;
                        if (!visual_processor_->host_points().empty()) {
                            State prior = current_state_;
                            auto visual_model = [this, &vio_frame](const State &state,
                                                                   Eigen::Matrix<double, 18, 18> &HTH,
                                                                   Eigen::Matrix<double, 18, 1> &HTz) -> bool {
                                return visual_processor_->evaluate_measurement_model(
                                    vio_frame.image, state, HTH, HTz);
                            };
                            State posterior = prior;
                            vio_ok = ieskf_->update(prior, visual_model, posterior);
                            if (vio_ok) {
                                current_state_ = posterior;
                                publish_odometry(vio_frame.ros_stamp, current_state_, false);
                            }
                        }

                        if (need_visual_keyframe || !vio_ok || visual_processor_->host_points().empty()) {
                            visual_processor_->select_hosts(
                                vio_frame.image, current_state_, lidar_processor_->last_cloud_W());
                            need_visual_keyframe = visual_processor_->host_points().empty();
                        }

                        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "VIO hosts=%zu %s", visual_processor_->host_points().size(),
                            vio_ok ? "OK" : "KEYFRAME/SKIP");
                        continue;
                    }

                    double scan_end_time = scan_msg->header.stamp.sec + scan_msg->header.stamp.nanosec * 1e-9;
                    double scan_start_time = scan_end_time - 0.1;

                    // Step 1: Initialize IMU gravity alignment before allocating clouds
                    if (!imu_processor_->is_initialized()) {
                        std::lock_guard<std::mutex> lock(mtx_buffer_);
                        if (imu_processor_->initialize(current_state_)) {
                            last_processed_time = scan_end_time;
                            RCLCPP_INFO(this->get_logger(), "IMU Coarse Alignment converged. Gravity locked.");
                        }
                        continue;
                    }

                    if (scan_end_time <= last_processed_time) {
                        continue;
                    }

                    // Convert ROS PointCloud2 to PCL
                    pcl::PointCloud<pcl::PointXYZI>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZI>());
                    pcl::fromROSMsg(*scan_msg, *raw_cloud);
    
                    PointCloudXYZIPtr cloud(new PointCloudXYZI());
                    cloud->points.resize(raw_cloud->size());
                    cloud->width = raw_cloud->width;
                    cloud->height = raw_cloud->height;
                    cloud->is_dense = raw_cloud->is_dense;
    
                    for (size_t i = 0; i < raw_cloud->size(); i++) {
                        cloud->points[i].x = raw_cloud->points[i].x;
                        cloud->points[i].y = raw_cloud->points[i].y;
                        cloud->points[i].z = raw_cloud->points[i].z;
                        cloud->points[i].intensity = 1.0f;
                        cloud->points[i].normal_x = 0.0f;
                        cloud->points[i].normal_y = 0.0f;
                        cloud->points[i].normal_z = 0.0f;
                        cloud->points[i].curvature = 0.0f;
                    }
    
                    // Step 2: Undistort cloud & forward propagate state prior to scan_end_time
                    {
                        std::lock_guard<std::mutex> lock(mtx_buffer_);
                        imu_processor_->process_pointcloud(cloud, scan_start_time, scan_end_time, current_state_);
                    }
                    last_processed_time = scan_end_time;
    
                    const size_t dbg_cache_n = imu_processor_->pose_cache_size();
    
                    // Step 3: Run IESKF Point-to-Plane Surfel Update
                    State state_post;
                    bool success = lidar_processor_->process_scan(cloud, current_state_, state_post, *ieskf_);
    
                    if (success) {
                        current_state_ = state_post;
                        need_visual_keyframe = true;
                    } else {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "IESKF scan update rejected. Relying on IMU nominal propagation.");
                    }

                    // Publish even when DEGEN so PX4 sees honest covariance growth instead of timing out
                    publish_odometry(scan_msg->header.stamp, current_state_, !success);

                    const int surf = lidar_processor_->last_valid_surfels();
                    const double trP = current_state_.cov.block<3,3>(3,3).trace();
                    const char *outcome = !success ? "DEGEN"
                        : (ieskf_->last_converged() ? "OK" : "MAX_IT");

                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                        "dt=%.3f imu_buf=%zu cache=%zu surf=%d trP=%.3e %s",
                        dbg_imu_t - scan_end_time, dbg_buf_n, dbg_cache_n, surf, trP, outcome);
                }
            }
    
        void publish_odometry(const builtin_interfaces::msg::Time &stamp, const State &state, bool is_degenerate) {
            double ros_scan_time = stamp.sec + stamp.nanosec * 1e-9;
            double ros_now = this->now().seconds();
            double scan_age_s = std::max(0.0, ros_now - ros_scan_time);
            uint64_t scan_age_us = static_cast<uint64_t>(scan_age_s * 1e6);

            // Use true Unix epoch microseconds for both fields so MicroXRCEAgent timesync applies identically
            uint64_t current_time_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            uint64_t sample_time_us = (current_time_us > scan_age_us) ? (current_time_us - scan_age_us) : 0;
    
            // 1. Publish to PX4 External Vision (/fmu/in/vehicle_visual_odometry)
            px4_msgs::msg::VehicleOdometry ev_msg;
            ev_msg.timestamp = current_time_us;
            ev_msg.timestamp_sample = sample_time_us;
            ev_msg.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
    
            // Position: Startup-FLU -> Startup-FRD
            ev_msg.position[0] = static_cast<float>(state.pos.x());
            ev_msg.position[1] = static_cast<float>(-state.pos.y());
            ev_msg.position[2] = static_cast<float>(-state.pos.z());
    
            // Attitude Quaternion: Startup-FLU -> Startup-FRD
            Eigen::Quaterniond q(state.rot);
            ev_msg.q[0] = static_cast<float>(q.w());
            ev_msg.q[1] = static_cast<float>(q.x());
            ev_msg.q[2] = static_cast<float>(-q.y());
            ev_msg.q[3] = static_cast<float>(-q.z());

            // Map 18x18 target covariance diagonals into PX4 EV variances (Var(-x) == Var(x))
            // Order in common.hpp: [0:2] dtheta, [3:5] dp, [6:8] dv
            auto safe_var = [](double v) -> double {
                return std::isfinite(v) ? std::max(1e-4, v) : 100.0;
            };

            ev_msg.quality = is_degenerate ? 25 : 100;
            ev_msg.orientation_variance[0] = safe_var(state.cov(0, 0));
            ev_msg.orientation_variance[1] = safe_var(state.cov(1, 1));
            ev_msg.orientation_variance[2] = safe_var(state.cov(2, 2));

            ev_msg.position_variance[0] = safe_var(state.cov(3, 3));
            ev_msg.position_variance[1] = safe_var(state.cov(4, 4));
            ev_msg.position_variance[2] = safe_var(state.cov(5, 5));

            if (publish_velocity_) {
                ev_msg.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_FRD;
                ev_msg.velocity[0] = static_cast<float>(state.vel.x());
                ev_msg.velocity[1] = static_cast<float>(-state.vel.y());
                ev_msg.velocity[2] = static_cast<float>(-state.vel.z());

                ev_msg.velocity_variance[0] = safe_var(state.cov(6, 6));
                ev_msg.velocity_variance[1] = safe_var(state.cov(7, 7));
                ev_msg.velocity_variance[2] = safe_var(state.cov(8, 8));
            } else {
                ev_msg.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_UNKNOWN;
                ev_msg.velocity[0] = ev_msg.velocity[1] = ev_msg.velocity[2] = NAN;
                ev_msg.velocity_variance[0] = ev_msg.velocity_variance[1] = ev_msg.velocity_variance[2] = NAN;
            }
    
            if (publish_ev_) {
                px4_ev_pub_->publish(ev_msg);
            }
    
            // 2. Publish standard ROS 2 Odometry for RViz (/sar/lio/odometry)
            nav_msgs::msg::Odometry odom_msg;
            odom_msg.header.stamp = stamp;
            odom_msg.header.frame_id = "odom";
            odom_msg.child_frame_id = "base_link";

            odom_msg.pose.pose.position.x = state.pos.x();
            odom_msg.pose.pose.position.y = state.pos.y();
            odom_msg.pose.pose.position.z = state.pos.z();
            odom_msg.pose.pose.orientation.w = q.w();
            odom_msg.pose.pose.orientation.x = q.x();
            odom_msg.pose.pose.orientation.y = q.y();
            odom_msg.pose.pose.orientation.z = q.z();

            odom_msg.twist.twist.linear.x = state.vel.x();
            odom_msg.twist.twist.linear.y = state.vel.y();
            odom_msg.twist.twist.linear.z = state.vel.z();
            
            // Pose covariance: [0:2]=xyz -> [3:5]=rpy tangent -> cov(0:2)
            odom_msg.pose.covariance[0] = safe_var(state.cov(3, 3));
            odom_msg.pose.covariance[7] = safe_var(state.cov(4, 4));
            odom_msg.pose.covariance[14] = safe_var(state.cov(5, 5));
            odom_msg.pose.covariance[21] = safe_var(state.cov(0, 0));
            odom_msg.pose.covariance[28] = safe_var(state.cov(1, 1));
            odom_msg.pose.covariance[35] = safe_var(state.cov(2, 2));

            // Twist linear covariance: [0:2]=vx,vy,vz -> cov(6:8); leave angular [21,28,35] at 0.0
            odom_msg.twist.covariance[0] = safe_var(state.cov(6, 6));
            odom_msg.twist.covariance[7] = safe_var(state.cov(7, 7));
            odom_msg.twist.covariance[14] = safe_var(state.cov(8, 8));
    
            ros_odom_pub_->publish(odom_msg);
    
            // 3. Publish Trajectory Path (/sar/lio/path)
            geometry_msgs::msg::PoseStamped pose_stamped;
            pose_stamped.header = odom_msg.header;
            pose_stamped.pose = odom_msg.pose.pose;
            path_msg_.header = odom_msg.header;
            path_msg_.poses.push_back(pose_stamped);
            path_pub_->publish(path_msg_);
        }
    };

} // namespace sar_core

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<sar_core::SarLivoNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
