#include <sar_core/imu_processor.hpp>
#include <numeric>
#include <cmath>

namespace sar_core{

    IMUProcessor::IMUProcessor(const IMUConfig &config)
        : config_(config){
            reset();
    }

    void IMUProcessor::reset(){
        initialized_ = false;
        last_prop_time_ = -1.0;
        imu_buf_.clear();
        init_buf_.clear();
        init_buf_.reserve(config_.init_sample_count);
        pose_cache_.clear();
        pose_cache_.reserve(256);
    }

    void IMUProcessor::push_imu(const IMUData &data){
        if (last_prop_time_ > 0.0 && data.timestamp <= last_imu_.timestamp){
            return;
        }

        if (!initialized_){
            init_buf_.push_back(data);
        }
        imu_buf_.push_back(data);
        last_imu_ = data;
    }

    bool IMUProcessor::initialize(State &state){
        if (init_buf_.size() < static_cast<size_t>(config_.init_sample_count)) {                                                                                                                     
            return false;                                                                                                                                                                            
        }                                                                                                                                                                                            
                                                                                                                                                                                                     
        // 1. Mean acceleration and gyro measurements                                                                                                                                                
        Eigen::Vector3d mean_acc = Eigen::Vector3d::Zero();                                                                                                                                          
        Eigen::Vector3d mean_gyr = Eigen::Vector3d::Zero();                                                                                                                                          
                                                                                                                                                                                                     
        for (const auto &imu : init_buf_) {                                                                                                                                                          
            mean_acc += imu.acc;                                                                                                                                                                     
            mean_gyr += imu.gyr;                                                                                                                                                                     
        }                                                                                                                                                                                            
        mean_acc /= static_cast<double>(init_buf_.size());                                                                                                                                           
        mean_gyr /= static_cast<double>(init_buf_.size());                                                                                                                                           
                                                                                                                                                                                                     
        // 2. Gyro bias from static average; accel bias unobservable at rest                                                                                                                         
        state.bg = mean_gyr;                                                                                                                                                                         
        state.ba.setZero();                                                                                                                                                                          
                                                                                                                                                                                                     
        // 3. Align body frame with gravity (world +Z is UP)                                                                                                                                         
        Eigen::Quaterniond q0 = Eigen::Quaterniond::FromTwoVectors(                                                                                                                                  
            mean_acc.normalized(),                                                                                                                                                                   
            Eigen::Vector3d::UnitZ());                                                                                                                                                               
        state.rot = q0.toRotationMatrix();
  
        state.pos.setZero();
        state.vel.setZero();
        state.grav = Eigen::Vector3d(0.0, 0.0, -config_.gravity_magnitude);
  
        last_prop_time_ = init_buf_.back().timestamp;
        initialized_ = true;
  
        init_buf_.clear();
        init_buf_.shrink_to_fit(); // Release init memory
        return true;
    }

    void IMUProcessor::forward_propagate_single_step(
        const IMUData &prev,
        const IMUData &curr,
        State &state){
            double dt = curr.timestamp - prev.timestamp;
            if (dt <= 0.0 || dt > 0.2){
                return;
            }

            //unbiased midpoint IMU measurements
            Eigen::Vector3d w_mid = 0.5 * (prev.gyr + curr.gyr) - state.bg;
            Eigen::Vector3d a_mid = 0.5 * (prev.acc + curr.acc) - state.ba;


            //kinematic state propagation
            Eigen::Matrix3d R_prev = state.rot;
            Eigen::Vector3d a_world = R_prev * a_mid + state.grav;

            state.pos += state.vel * dt + 0.5 * a_world * dt * dt;
            state.vel += a_world * dt;
            state.rot = R_prev * math::exp_so3(w_mid * dt);

            //error-state transition matrix (phi = I + F_x * dt)
            Eigen::Matrix<double, 18, 18> Phi = Eigen::Matrix<double, 18, 18>::Identity();

            Phi.block<3, 3>(0, 0) = math::exp_so3(-w_mid * dt);
            Phi.block<3, 3>(0, 9) = -Eigen::Matrix3d::Identity() * dt;
            Phi.block<3, 3>(3, 6) = Eigen::Matrix3d::Identity() * dt;
            Phi.block<3, 3>(6, 0) = -R_prev * math::skew_symm(a_mid) * dt;
            Phi.block<3, 3>(6, 12) = -R_prev * dt;
            Phi.block<3, 3>(6, 15) = Eigen::Matrix3d::Identity() * dt;

            //discrete process noise covariance (Q_d = F_w * Q_c * F_w^T * dt)
            Eigen::Matrix<double, 18, 18> Qd = Eigen::Matrix<double, 18, 18>::Zero();
            Qd.block<3, 3>(0, 0).diagonal().setConstant(config_.cov_gyr * dt);
            Qd.block<3, 3>(6, 6).diagonal().setConstant(config_.cov_acc * dt);
            Qd.block<3, 3>(9, 9).diagonal().setConstant(config_.cov_bias_gyr * dt);
            Qd.block<3, 3>(12, 12).diagonal().setConstant(config_.cov_bias_acc * dt);

            //covariance propagation
            state.cov = Phi * state.cov * Phi.transpose() + Qd;
        }


        void IMUProcessor::propagate_to_time(double target_time, State &state){
            if (target_time <= last_prop_time_ || imu_buf_.empty()){
                return;
            }

            //drain all full IMU intervals where t_curr <= target_time
            while (imu_buf_.size() > 1 && imu_buf_[1].timestamp <= target_time){
                const auto &prev = imu_buf_[0];
                const auto &curr = imu_buf_[1];

                forward_propagate_single_step(prev, curr, state);

                PoseStamp stamp;
                stamp.t = curr.timestamp;
                stamp.R = state.rot;
                stamp.p = state.pos;
                stamp.v = state.vel;
                stamp.bg = state.bg;
                stamp.ba = state.ba;
                pose_cache_.push_back(stamp);

                imu_buf_.pop_front();
            }


            //handle fractional sub-interval between imu_buf_[0] and target_time
            if (imu_buf_.size() >= 1 && imu_buf_[0].timestamp < target_time){
                IMUData imu_target;
                imu_target.timestamp = target_time;

                if (imu_buf_.size() > 1){
                    //linear interpolation between the two bounding IMU samples
                    const auto &prev = imu_buf_[0];
                    const auto &next = imu_buf_[1];
                    double dt_total = next.timestamp - prev.timestamp;
                    double alpha = (dt_total > 1e-6) ? (target_time - prev.timestamp) / dt_total : 0.0;
                    alpha = std::clamp(alpha, 0.0, 1.0);

                    imu_target.acc = (1.0 - alpha) * prev.acc + alpha * next.acc;
                    imu_target.gyr = (1.0 - alpha) * prev.gyr + alpha * next.gyr;
                } else{
                    //zero-order hold if no subsequent sample is available yet
                    imu_target.acc = imu_buf_[0].acc;
                    imu_target.gyr = imu_buf_[0].gyr;
                }

                forward_propagate_single_step(imu_buf_[0], imu_target, state);

                PoseStamp stamp;
                stamp.t = imu_target.timestamp;
                stamp.R = state.rot;
                stamp.p = state.pos;
                stamp.v = state.vel;
                stamp.bg = state.bg;
                stamp.ba = state.ba;
                pose_cache_.push_back(stamp);

                //replace front with the interpolated boundary sample as next cycle anchor
                imu_buf_[0] = imu_target;
            }

            last_prop_time_ = target_time;
        }

        void IMUProcessor::deskew_pointcloud(                                                                                     
            PointCloudXYZIPtr &cloud,                                                                                             
            double scan_start_time,                                                                                               
            double scan_end_time) {                                                                                               
                                                                                                                                  
            if (!config_.deskew_enabled || cloud->empty() || pose_cache_.empty()) {                                               
                return;                                                                                                           
            }                                                                                                                     
                                                                                                                                  
            const auto &end_pose = pose_cache_.back();                                                                            
            const Eigen::Matrix3d &R_end = end_pose.R;                                                                            
            const Eigen::Vector3d &p_end = end_pose.p;                                                                            
                                                                                                                                  
            const Eigen::Matrix3d &R_IL = config_.R_IL;                                                                           
            const Eigen::Vector3d &p_IL = config_.p_IL;                                                                           
            const Eigen::Matrix3d R_IL_T = R_IL.transpose();                                                                      
            const Eigen::Matrix3d R_end_T = R_end.transpose();                                                                    
                                                                                                                                  
            double dt_scan = scan_end_time - scan_start_time;                                                                     
            if (dt_scan <= 1e-6) {                                                                                                
                return;                                                                                                           
            }                                                                                                                     
                                                                                                                                  
            size_t pose_idx = 0;                                                                                                  
            const size_t num_poses = pose_cache_.size();                                                                          
                                                                                                                                  
            for (auto &pt : cloud->points) {                                                                                      
                double dt_pt = 0.0;                                                                                               
                if (config_.synthesize_lidar_time) {                                                                              
                    // Spinning LiDAR: compute time offset from azimuth angle [-pi, pi]                                           
                    double yaw = std::atan2(pt.y, pt.x);                                                                          
                    double frac = (yaw + M_PI) / (2.0 * M_PI);                                                                    
                    dt_pt = frac * dt_scan;                                                                                       
                } else {                                                                                                          
                    dt_pt = pt.curvature; // Hardware-packed timestamp offset                                                     
                }                                                                                                                 
                                                                                                                                  
                double pt_time = scan_start_time + dt_pt;                                                                         
                                                                                                                                  
                // Advance forward-walking pointer                                                                                
                while (pose_idx + 1 < num_poses && pose_cache_[pose_idx + 1].t < pt_time) {                                       
                    pose_idx++;                                                                                                   
                }                                                                                                                 
                                                                                                                                  
                // Interpolate pose at pt_time                                                                                    
                Eigen::Vector3d p_j;                                                                                              
                Eigen::Matrix3d R_j;                                                                                              
                                                                                                                                  
                if (pose_idx + 1 < num_poses) {                                                                                   
                    const auto &p0 = pose_cache_[pose_idx];                                                                       
                    const auto &p1 = pose_cache_[pose_idx + 1];                                                                   
                    double dt_interval = p1.t - p0.t;                                                                             
                    double alpha = (dt_interval > 1e-6) ? (pt_time - p0.t) / dt_interval : 0.0;                                   
                    alpha = std::clamp(alpha, 0.0, 1.0);                                                                          
                                                                                                                                  
                    p_j = (1.0 - alpha) * p0.p + alpha * p1.p;                                                                    
                    R_j = p0.R * math::exp_so3(alpha * math::log_so3(p0.R.transpose() * p1.R));                                   
                } else {                                                                                                          
                    p_j = pose_cache_[pose_idx].p;                                                                                
                    R_j = pose_cache_[pose_idx].R;                                                                                
                }                                                                                                                 
                                                                                                                                  
                // Rigorous frame chain: L_j -> I_j -> World -> I_end -> L_end                                                    
                Eigen::Vector3d pt_L(pt.x, pt.y, pt.z);                                                                           
                Eigen::Vector3d pt_I = R_IL * pt_L + p_IL;                                                                        
                Eigen::Vector3d pt_W = R_j * pt_I + p_j;                                                                          
                Eigen::Vector3d pt_I_end = R_end_T * (pt_W - p_end);                                                              
                Eigen::Vector3d pt_L_end = R_IL_T * (pt_I_end - p_IL);                                                            
                                                                                                                                  
                pt.x = static_cast<float>(pt_L_end.x());                                                                          
                pt.y = static_cast<float>(pt_L_end.y());                                                                          
                pt.z = static_cast<float>(pt_L_end.z());                                                                          
            }                                                                                                                     
        }                                                                                                                         
      
        void IMUProcessor::process_pointcloud(
            PointCloudXYZIPtr &cloud,
            double scan_start_time,
            double scan_end_time,
            State &state) {
      
            pose_cache_.clear();
      
            // 1. Forward propagate state and covariance to scan end-time
            propagate_to_time(scan_end_time, state);
      
            // 2. Undistort points into the scan end-time frame
            deskew_pointcloud(cloud, scan_start_time, scan_end_time);
        }
}