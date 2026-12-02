#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <vector>
#include <cmath>
#include <algorithm>

namespace sar_core{

    //PCL point types that will be used across ikd-tree and lio
    using PointType = pcl::PointXYZINormal;
    using PointCloudXYZI = pcl::PointCloud<PointType>;
    using PointCloudXYZIPtr = PointCloudXYZI::Ptr;
    using PointCloudXYZIConstPtr = PointCloudXYZI::ConstPtr;

    namespace math{
        inline Eigen::Matrix3d skew_symm(const Eigen::Vector3d &v){
            Eigen::Matrix3d m;
            m <<    0.0, -v.z(),  v.y(),
                  v.z(),    0.0, -v.x(),
                 -v.y(),  v.x(),    0.0;
            return m; 
        }
    
    
        inline Eigen::Matrix3d exp_so3(const Eigen::Vector3d &v){
            const double theta = v.norm();
            if (theta < 1e-7){
                return Eigen::Matrix3d::Identity() + skew_symm(v);
            }
            const Eigen::Matrix3d v_hat = skew_symm(v);
            const double theta2 = theta * theta;
            return Eigen::Matrix3d::Identity() +
                    (std::sin(theta) / theta) * v_hat +
                    ((1.0 - std::cos(theta)) / theta2) * (v_hat * v_hat);
        }
    
        inline Eigen::Vector3d log_so3(const Eigen::Matrix3d &R){
            const double tr = R.trace();
            const double cos_theta = std::clamp((tr - 1.0) * 0.5, -1.0, 1.0);
            const double theta = std::acos(cos_theta);
    
            if (theta < 1e-7){
                return 0.5 * Eigen::Vector3d(R(2,1) - R(1,2),
                                             R(0,2) - R(2,0),
                                             R(1,0) - R(0,1));
            }
            return (theta / (2.0 * std::sin(theta))) *
                    Eigen::Vector3d(R(2,1) - R(1,2),
                                    R(0,2) - R(2,0),
                                    R(1,0) - R(0,1));
        }
    
        inline Eigen::Matrix3d right_jacobian_so3(const Eigen::Vector3d &v){
            const double theta = v.norm();
            if (theta < 1e-7){
                return Eigen::Matrix3d::Identity() - 0.5 * skew_symm(v);
            }
            const Eigen::Matrix3d v_hat = skew_symm(v);
            const double theta2 = theta * theta;
            const double theta3 = theta2 * theta;
    
            return Eigen::Matrix3d::Identity() -
                    ((1.0 - std::cos(theta)) / theta2) * v_hat +
                    ((theta - std::sin(theta)) / theta3) * (v_hat * v_hat);
        }
    }


    struct State{
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Matrix3d rot{Eigen::Matrix3d::Identity()};
        Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
        Eigen::Vector3d vel{Eigen::Vector3d::Zero()};
        Eigen::Vector3d bg{Eigen::Vector3d::Zero()};
        Eigen::Vector3d ba{Eigen::Vector3d::Zero()};
        Eigen::Vector3d grav{0.0, 0.0, -9.80665};

        Eigen::Matrix<double, 18, 18> cov{Eigen::Matrix<double, 18, 18>::Identity() * 1e-3};

        State() = default;

        void boxplus(const Eigen::Matrix<double, 18, 1> &delta){
            rot  = rot * math::exp_so3(delta.segment<3>(0));
            pos  += delta.segment<3>(3);
            vel  += delta.segment<3>(6);
            bg   += delta.segment<3>(9);
            ba   += delta.segment<3>(12);
            grav += delta.segment<3>(15);
        }

        Eigen::Matrix<double, 18, 1> boxminus(const State &other) const{
            Eigen::Matrix<double, 18, 1> delta;
            delta.segment<3>(0)  = math::log_so3(other.rot.transpose() * rot);
            delta.segment<3>(3)  = pos - other.pos;
            delta.segment<3>(6)  = vel - other.vel;
            delta.segment<3>(9)  = bg - other.bg;
            delta.segment<3>(12) = ba - other.ba;
            delta.segment<3>(15) = grav - other.grav;
            return delta;
        }
    };
}



