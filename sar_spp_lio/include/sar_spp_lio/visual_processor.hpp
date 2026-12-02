#pragma once

#include <sar_spp_lio/common.hpp>
#include <sar_spp_lio/ivo.hpp>
#include <sar_spp_lio/ieskf.hpp>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <vector>
#include <memory>
#include <string>

namespace sar_spp_lio {

    struct VisualConfig {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        // Extrinsics: Camera (C) to IMU (I) body
        Eigen::Matrix3d R_IC{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d p_IC{Eigen::Vector3d::Zero()};
    }

} // namespace sar_spp_lio