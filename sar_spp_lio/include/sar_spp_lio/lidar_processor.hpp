#pragma once

#include <sar_spp_lio/common.hpp>
#include <sar_spp_lio/ivox.hpp>
#include <sar_spp_lio/ieskf.hpp>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <vector>
#include <memory>

namespace sar_spp_lio {
    struct LidarConfig{
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        // Extrinsics: LiDAR (L) to IMU Body (I)
        Eigen::Matrix3d R_IL{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d p_IL{Eigen::Vector3d::Zero()};

        // PCA 5-NN Surfel Criteria
        int k_nearest{5};
        double max_search_dist{1.5};        // meters
        double planar_eigen_ratio{0.15};    // lambda3 / lambda2 threshold
        double point_to_plane_thresh{0.1};  // max allowed distance to plane (meters)
        double lidar_cov{0.001};            // LiDAR measurement covariance (meters^2)
        int min_valid_surfels{10};          // minimum number of valid surfels to accept a LiDAR frame
    };

    class LidarProcessor {
        public:
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW

            explicit LidarProcessor(const LidarConfig& config = LidarConfig());
            ~LidarProcessor() = default;

            // Disallow copy to prevent accidental 55MB memcpy
            LidarProcessor(const LidarProcessor&) = delete;
            LidarProcessor& operator=(const LidarProcessor&) = delete;

            /**
             * @brief Initialize IVox map with the very first incoming scan.
             */

             void init_map(const PointCloudXYZIConstPtr &cloud, const State &init_state);

             /**
            * @brief Point-LIO Core: Processes a batch or micro-batch of points, 
            * evaluating point-to-plane residuals and updating the IESKF state.
            * 
            * @param cloud         Input point cloud
            * @param state_prior   IMU-propagated prior state
            * @param state_post    Updated posterior state
            * @param ieskf         IESKF filter instance
            * @return true         If update succeeded and converged
            */

            bool process_scan(
                const PointCloudXYZIConstPtr &cloud,
                const State &state_prior,
                State &state_post,
                IESKF &ieskf
            );

            // Accessors 
            bool has_map() const { return map_initialized_; }
            size_t map_size() const { return ivox_.active_voxels(); }
            int last_valid_surfels() const { return last_valid_surfels_; }
            const LidarConfig& config() const { return config_; }
        private:
            LidarConfig config_;
            IVox ivox_;
            bool map_initialized_{false};
            int last_valid_surfels_{0};

            /**
            * @brief Evaluates point-to-plane residual and Jacobian for a single point.
            * @return true if point forms a valid planar constraint.
            */

            bool compute_surfel_constraint(
                const PointType &pt_body,
                const State &state,
                Eigen::Matrix<double, 1, 18> &H_i,
                double &residual
            );    
    };
}