#include <sar_spp_lio/lidar_processor.hpp>
#include <Eigen/Eigenvalues>
#include <cmath>
    
namespace sar_spp_lio {
    
LidarProcessor::LidarProcessor(const LidarConfig &config) : config_(config) {}
    
    void LidarProcessor::init_map(const PointCloudXYZIConstPtr &cloud, const State &init_state) {
        if (!cloud || cloud->empty()) return;
    
        for (const auto &pt_l : cloud->points) {
            // 1. Transform LiDAR point to IMU body frame
            Eigen::Vector3d p_L(pt_l.x, pt_l.y, pt_l.z);
            Eigen::Vector3d p_I = config_.R_IL * p_L + config_.p_IL;
    
            // 2. Transform IMU body point to World frame
            Eigen::Vector3d p_W = init_state.rot * p_I + init_state.pos;
    
            PointType pt_w = pt_l;
            pt_w.x = p_W.x();
            pt_w.y = p_W.y();
            pt_w.z = p_W.z();
    
            ivox_.add_point(pt_w);
        }
    
        map_initialized_ = true;
    }
    
    bool LidarProcessor::compute_surfel_constraint(
        const PointType &pt_body,
        const State &state,
        Eigen::Matrix<double, 1, 18> &H_i,
        double &residual
    ) {
        Eigen::Vector3d p_I(pt_body.x, pt_body.y, pt_body.z);
        Eigen::Vector3d p_W = state.rot * p_I + state.pos;
    
        PointType pt_w = pt_body;
        pt_w.x = p_W.x();
        pt_w.y = p_W.y();
        pt_w.z = p_W.z();
    
        // 1. Query 5-NN from IVox
        std::vector<PointType> neighbors;
        if (!ivox_.get_k_nearest(pt_w, config_.k_nearest, config_.max_search_dist, neighbors)) {
            return false;
        }
    
        // 2. Compute Centroid
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        for (const auto &nb : neighbors) {
            centroid += Eigen::Vector3d(nb.x, nb.y, nb.z);
        }
        centroid /= static_cast<double>(neighbors.size());
    
        // 3. Compute Covariance Matrix (M)
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto &nb : neighbors) {
            Eigen::Vector3d diff = Eigen::Vector3d(nb.x, nb.y, nb.z) - centroid;
            cov += diff * diff.transpose();
        }
        cov /= static_cast<double>(neighbors.size());
    
        // 4. Eigenvalue Decomposition
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        if (es.info() != Eigen::Success) return false;
    
        // Smallest eigenvalue is at index 0
        double lambda_min = es.eigenvalues()(0);
        double lambda_mid = es.eigenvalues()(1);
    
        if (lambda_mid < 1e-4) return false; // Avoid division by zero
        if ((lambda_min / lambda_mid) > config_.planar_eigen_ratio) {
            return false; // Not planar enough
        }
    
        // Normal vector is the eigenvector of the smallest eigenvalue
        Eigen::Vector3d normal = es.eigenvectors().col(0).normalized();
    
        // 5. Point-to-Plane Residual
        double dist = normal.dot(p_W - centroid);
        if (std::abs(dist) > config_.point_to_plane_thresh) {
            return false; // Outlier
        }
    
        residual = -dist;
    
        // 6. Measurement Jacobian H_i (1x18)
        H_i.setZero();
        // d(r)/d(theta) = -n^T * R * [p_I]_x
        H_i.segment<3>(0) = -normal.transpose() * state.rot * math::skew_symm(p_I);
        // d(r)/d(p) = n^T
        H_i.segment<3>(3) = normal.transpose();
    
        return true;
    }
    
    bool LidarProcessor::process_scan(
        const PointCloudXYZIConstPtr &cloud,
        const State &state_prior,
        State &state_post,
        IESKF &ieskf
    ) {
        if (!cloud || cloud->empty()) {
            state_post = state_prior;
            return false;
        }
    
        // Cold-start initialization
        if (!map_initialized_) {
            init_map(cloud, state_prior);
            state_post = state_prior;
            return true;
        }
    
        // 1. Transform raw LiDAR points to IMU body frame upfront (pre-allocated)
        std::vector<PointType> body_points;
        body_points.reserve(cloud->size());
    
        for (const auto &pt_l : cloud->points) {
            Eigen::Vector3d p_L(pt_l.x, pt_l.y, pt_l.z);
            // Discard extreme near-field blind-zone artifacts (< 0.5m)
            if (p_L.squaredNorm() < 0.25) continue;
    
            Eigen::Vector3d p_I = config_.R_IL * p_L + config_.p_IL;
            PointType pt_i = pt_l;
            pt_i.x = p_I.x();
            pt_i.y = p_I.y();
            pt_i.z = p_I.z();
            body_points.push_back(pt_i);
        }
    
        // 2. Define IESKF Measurement Callback
        const double inv_cov = 1.0 / config_.lidar_cov;
    
        MeasurementModel model = [&](
            const State &state_iter,
            Eigen::Matrix<double, 18, 18> &HTH,
            Eigen::Matrix<double, 18, 1> &HTz
        ) -> bool {
            HTH.setZero();
            HTz.setZero();
            int valid_surfels = 0;
    
            for (const auto &pt_b : body_points) {
                Eigen::Matrix<double, 1, 18> H_i;
                double res = 0.0;
    
                if (compute_surfel_constraint(pt_b, state_iter, H_i, res)) {
                    HTH.noalias() += inv_cov * (H_i.transpose() * H_i);
                    HTz.noalias() += inv_cov * (H_i.transpose() * res);
                    ++valid_surfels;
                }
            }
    
            last_valid_surfels_ = valid_surfels;
            return (valid_surfels >= config_.min_valid_surfels);
        };
    
        // 3. Solve IESKF update
        bool converged = ieskf.update(state_prior, model, state_post);
    
        // 4. If update succeeded, register points into IVox map
        if (converged) {
            for (const auto &pt_b : body_points) {
                Eigen::Vector3d p_I(pt_b.x, pt_b.y, pt_b.z);
                Eigen::Vector3d p_W = state_post.rot * p_I + state_post.pos;
    
                PointType pt_w = pt_b;
                pt_w.x = p_W.x();
                pt_w.y = p_W.y();
                pt_w.z = p_W.z();
                ivox_.add_point(pt_w);
            }
        }
    
        return converged;
    }

} // namespace sar_spp_lio