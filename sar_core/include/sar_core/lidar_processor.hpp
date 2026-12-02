#pragma once

#include <sar_core/common.hpp>
#include <sar_core/ikd_Tree.hpp>
#include <sar_core/ieskf.hpp>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <vector>
#include <memory>



namespace sar_core{

    struct LidarConfig{
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        // Extrinsics: LiDAR frame (L) to IMU/Body frame (I)
        Eigen::Matrix3d R_IL{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d p_IL{Eigen::Vector3d::Zero()};

        // Voxel downsampling filter resolution [m]
        float voxel_size{0.2f};

        // Surfel / PCA 5-NN parameters
        int k_nearest{5};
        float max_search_dist{2.0f};
        double planar_eigen_ratio{0.2};
        double plane_dist_thresh{0.1};
        double point_plane_thresh{0.3};
        double lidar_cov{0.001};
        int min_valid_surfels{15};

        // Sliding local map window [m]
        float local_map_box_size{100.0f};
    };

    class LidarProcessor{
        public:
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW

            explicit LidarProcessor(const LidarConfig &config = LidarConfig());
            ~LidarProcessor() = default;

            // Initialize ikd-tree with the very first deskewed scan
            void init_map(const PointCloudXYZIPtr &cloud, const State &state);

            // Downsample raw/deskewed cloud via voxel grid
            void downsample_cloud(const PointCloudXYZIPtr &in_cloud, PointCloudXYZIPtr &out_cloud);

            // Main measurement update: executes IESKF using PCA 5-NN surfels
            bool process_scan(
                const PointCloudXYZIPtr &deskewed_cloud,
                const State &state_prior,
                State &state_post,
                IESKF &ieskf
            );

            // Dynamic map maintenance: prune points outside sliding AABB box
            void trim_map(const Eigen::Vector3d &robot_pos);

            // Add newly aligned scan points into the ikd-tree
            void add_scan_to_map(const PointCloudXYZIPtr &deskewed_cloud, const State &state);

            // State accessors
            int last_valid_surfels() const { return last_valid_surfels_; }
            bool has_map() const { return map_initialized_; }
            int map_size() const { return ikd_tree_ ? ikd_tree_->size() : 0; }
            const LidarConfig& config() const { return config_; }
            const PointCloudXYZI& last_cloud_W() const { return last_cloud_W_; }
            
        private:
            LidarConfig config_;
            std::unique_ptr<KD_TREE> ikd_tree_{nullptr};
            bool map_initialized_{false};
            BoxPointType current_local_box_;
            int last_valid_surfels_{0};
            PointCloudXYZI last_cloud_W_;
            void cache_world_cloud(const PointVector &pts);

            // Internal IESKF MeasurementModel callback implementation
            bool evaluate_measurement_model(
                const PointCloudXYZIPtr &feats_down,
                const State &state_iter,
                Eigen::Matrix<double, 18, 18> &HTH,
                Eigen::Matrix<double, 18, 1> &HTz
        );
    };

}

