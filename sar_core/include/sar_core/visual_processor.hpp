#pragma once

#include <sar_core/common.hpp>
#include <sar_core/ikd_Tree.hpp>

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <vector>

namespace sar_core{

    struct VisualConfig{
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        // Camera-Inertial Extrinsics (Rotation Matrix and Position Vector)
        Eigen::Matrix3d R_IC{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d p_IC{Eigen::Vector3d::Zero()};

        // Camera initial intrinsics (pinhole mode)
        double fx{0.0};
        double fy{0.0};
        double cx{0.0};
        double cy{0.0};

        // Direct photometric alignment hyper-parameters
        int patch_size{8};
        double min_grad{20.0};
        double photo_cov{64.0}; // 8^2 grey levels^2 default
        int min_valid_pixels{10};
    };

    struct HostPoint {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d p_W{Eigen::Vector3d::Zero()};
        float I_ref{0.0f};
    };


class VisualProcessor {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    explicit VisualProcessor(const VisualConfig &config = VisualConfig());
    ~VisualProcessor() = default;

    // Non-owning. LidarProcessor owns the tree.
    void set_map(KD_TREE *map) { map_ptr_ = map; }

    bool evaluate_measurement_model(
        const cv::Mat &image,
        const State &state,
        Eigen::Matrix<double, 18, 18> &HTH,
        Eigen::Matrix<double, 18, 1> &HTz);
    
    void select_hosts(const cv::Mat &image, const State &state,
        const PointCloudXYZI &cloud_W);
    
    std::vector<HostPoint> &host_points() { return host_points_; }
    const std::vector<HostPoint> &host_points() const { return host_points_; }

private:
        VisualConfig config_;
        KD_TREE *map_ptr_{nullptr};
        std::vector<HostPoint> host_points_;

};

}