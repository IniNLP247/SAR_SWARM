#pragma once

#include <sar_core/common.hpp>
#include <deque>
#include <vector>
#include <memory>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sar_core {

    // single IMU measurement sample
    struct IMUData {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        double timestamp{0.0};              // in seconds [HRT / wall-clock synced]
        Eigen::Vector3d acc{Eigen::Vector3d::Zero()}; // specific force in body frame [m/s^2]
        Eigen::Vector3d gyr{Eigen::Vector3d::Zero()}; // angular velocity in body frame [rad/s]
    };

    // continuous-time noise spectral densities & extrinsic params
    struct IMUConfig {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        double cov_gyr{1e-3};               // gyro continuous noise [rad / s / sqrt(Hz)]
        double cov_acc{1e-2};               // accel continuous noise [m / s^2 / sqrt(Hz)]
        double cov_bias_gyr{1e-4};          // gyro random walk bias [rad / s^2 / sqrt(Hz)]
        double cov_bias_acc{1e-4};          // accel random walk bias [m / s^3 / sqrt(Hz)]
        int init_sample_count{100};         // Number of stationary samples for g & gyro bias                                                                                                              
        double gravity_magnitude{9.80665};                                                                                                                                                               
        bool deskew_enabled{true};                                                                                                                                                                       
        bool synthesize_lidar_time{true};   // Fallback for Gazebo pointclouds lacking per-point time

        // extrinsics: LiDAR frame (L) to IMU/Body frame (I)
        Eigen::Matrix3d R_IL{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d p_IL{Eigen::Vector3d::Zero()};

        // extrinsics: Camera frame (C) to IMU/Body frame (I) [This part is for future VIO additions]
        Eigen::Matrix3d R_IC{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d p_IC{Eigen::Vector3d::Zero()};
    };

    class IMUProcessor {
        public:
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW
            explicit IMUProcessor(const IMUConfig &data);
            ~IMUProcessor() = default;

            // buffer incoming IMU measurements at 200Hz
            void push_imu(const IMUData &data);

            // static initialization: true once gravity and gyro biases finally converge
            bool initialize(State &state);

            // undistort point cloud and propagate state to LiDAR scan end-time
            void process_pointcloud(
                PointCloudXYZIPtr &cloud,
                double scan_start_time,
                double scan_end_time,
                State &state);

            // forward propagate state and covariance to an arbitrary timestamp (needed for future VIO camera trigger at t_cam)
            void propagate_to_time(double target_time, State &state);

            void reset();

            //accessors
            size_t imu_buffer_size() const { return imu_buf_.size(); }
            size_t pose_cache_size() const { return pose_cache_.size(); }
            bool is_initialized() const { return initialized_; }                                                                                                                                         
            const IMUConfig& config() const { return config_; }

        private:
            IMUConfig config_;
            bool initialized_{false};
            double last_prop_time_{-1.0};
            IMUData last_imu_;

            std::deque<IMUData> imu_buf_;                                                                                                                                                                
            std::vector<IMUData> init_buf_;
            
            struct PoseStamp{
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW                                                                                                                                                          
                double t{0.0};                                                                                                                                                                           
                Eigen::Matrix3d R{Eigen::Matrix3d::Identity()};                                                                                                                                          
                Eigen::Vector3d p{Eigen::Vector3d::Zero()};                                                                                                                                              
                Eigen::Vector3d v{Eigen::Vector3d::Zero()};                                                                                                                                              
                Eigen::Vector3d bg{Eigen::Vector3d::Zero()};                                                                                                                                             
                Eigen::Vector3d ba{Eigen::Vector3d::Zero()};
            };
            std::vector<PoseStamp> pose_cache_;

            void forward_propagate_single_step(
                const IMUData &imu_prev,
                const IMUData &imu_curr,
                State &state);

            // Motion compensation per point
            void deskew_pointcloud(
                PointCloudXYZIPtr &cloud,
                double scan_start_time,
                double scan_end_time);

    };
}