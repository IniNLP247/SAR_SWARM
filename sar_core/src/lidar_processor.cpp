#include <sar_core/lidar_processor.hpp>
#include <pcl/filters/voxel_grid.h>
#include <omp.h>

namespace sar_core{

    LidarProcessor::LidarProcessor(const LidarConfig &config)
        : config_(config){
            ikd_tree_ = std::make_unique<KD_TREE>(0.5f, 0.6f, config_.voxel_size);
        }

    void LidarProcessor::downsample_cloud(const PointCloudXYZIPtr &in_cloud, PointCloudXYZIPtr &out_cloud){
        if (!in_cloud || in_cloud->empty()){
            out_cloud->clear();
            return;
        }
        pcl::VoxelGrid<PointType> vg;
        vg.setInputCloud(in_cloud);
        vg.setLeafSize(config_.voxel_size, config_.voxel_size, config_.voxel_size);
        vg.filter(*out_cloud);
    }

    void LidarProcessor::init_map(const PointCloudXYZIPtr &cloud, const State &state){
        if (!cloud || cloud->empty()) return;

        PointVector init_points;
        init_points.reserve(cloud->size());

        const Eigen::Matrix3d R_WL = state.rot * config_.R_IL;
        const Eigen::Vector3d p_WL = state.rot * config_.p_IL + state.pos;

        for (const auto &pt : cloud->points){
            Eigen::Vector3d p_L(pt.x, pt.y, pt.z);
            Eigen::Vector3d p_W = R_WL * p_L + p_WL;

            PointType pt_W = pt;
            pt_W.x = static_cast<float>(p_W.x());
            pt_W.y = static_cast<float>(p_W.y());
            pt_W.z = static_cast<float>(p_W.z());
            init_points.push_back(pt_W);
        }

        cache_world_cloud(init_points);
        ikd_tree_->Build(init_points);
        map_initialized_ = true;

        // Initialize local sliding window bounding box around current position
        const float half_box = config_.local_map_box_size * 0.5f;
        current_local_box_.vertex_min[0] = static_cast<float>(state.pos.x()) - half_box;
        current_local_box_.vertex_max[0] = static_cast<float>(state.pos.x()) + half_box;
        current_local_box_.vertex_min[1] = static_cast<float>(state.pos.y()) - half_box;
        current_local_box_.vertex_max[1] = static_cast<float>(state.pos.y()) + half_box;
        current_local_box_.vertex_min[2] = static_cast<float>(state.pos.z()) - half_box;
        current_local_box_.vertex_max[2] = static_cast<float>(state.pos.z()) + half_box;
    }

    void LidarProcessor::cache_world_cloud(const PointVector &pts) {
        last_cloud_W_.points.assign(pts.begin(), pts.end());
        last_cloud_W_.width = static_cast<uint32_t>(last_cloud_W_.points.size());
        last_cloud_W_.height = 1;
        last_cloud_W_.is_dense = true;
    }

    bool LidarProcessor::evaluate_measurement_model(
        const PointCloudXYZIPtr &feats_down,
        const State &state_iter,
        Eigen::Matrix<double, 18, 18> &HTH,
        Eigen::Matrix<double, 18, 1> &HTz) {

        last_valid_surfels_ = 0;

        if (!feats_down || feats_down->empty() || !map_initialized_) {
            return false;
        }

        const int num_pts = static_cast<int>(feats_down->size());
        const double inv_var = 1.0 / config_.lidar_cov;
        const Eigen::Matrix3d R_k = state_iter.rot;
        const Eigen::Vector3d p_k = state_iter.pos;

        int total_valid_surfels = 0;

        #pragma omp parallel
        {
            // Thread-local accumulation buffers (zero heap allocation in hot loop)
            Eigen::Matrix<double, 6, 6> hth_local = Eigen::Matrix<double, 6, 6>::Zero();
            Eigen::Matrix<double, 6, 1> htz_local = Eigen::Matrix<double, 6, 1>::Zero();
            int valid_count_local = 0;

            PointVector nearest_pts;
            nearest_pts.reserve(config_.k_nearest);
            std::vector<float> nearest_dists;
            nearest_dists.reserve(config_.k_nearest);

            #pragma omp for schedule(guided)
            for (int i = 0; i < num_pts; ++i){
                const auto &pt_L = feats_down->points[i];
                if (!std::isfinite(pt_L.x) || !std::isfinite(pt_L.y) || !std::isfinite(pt_L.z)){
                    continue;
                }

                const Eigen::Vector3d p_L(pt_L.x, pt_L.y, pt_L.z);
                if (p_L.squaredNorm() < 0.25){ // match SDF range.min = 0.25m
                    continue;
                }

                const Eigen::Vector3d p_I = config_.R_IL * p_L + config_.p_IL;
                const Eigen::Vector3d p_W = R_k * p_I + p_k;

                PointType query_pt;
                query_pt.x = static_cast<float>(p_W.x());
                query_pt.y = static_cast<float>(p_W.y());
                query_pt.z = static_cast<float>(p_W.z());

                ikd_tree_->Nearest_Search(query_pt, config_.k_nearest, nearest_pts, nearest_dists, config_.max_search_dist);

                if (static_cast<int>(nearest_pts.size()) < config_.k_nearest){
                    continue;
                }

                if (nearest_dists.back() > config_.max_search_dist){
                    continue;
                }

                // Compute 5-NN Centroid
                Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
                for (const auto &np : nearest_pts){
                    centroid += Eigen::Vector3d(np.x, np.y, np.z);
                }
                centroid /= static_cast<double>(config_.k_nearest);

                // Compute 3x3 covariance matrix
                Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
                for (const auto &np : nearest_pts) {
                    Eigen::Vector3d diff = Eigen::Vector3d(np.x, np.y, np.z) - centroid;
                    cov += diff * diff.transpose();
                }
                cov /= static_cast<double>(config_.k_nearest);

                // PCA Eigen-decomposition
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
                const Eigen::Vector3d &eigenvalues = es.eigenvalues();

                if (es.info() != Eigen::Success || eigenvalues(1) < 1e-6){
                    continue;
                }

                // Planarity check: smallest eigenvalues vs second smallest
                if (eigenvalues(0) / eigenvalues(1) > config_.planar_eigen_ratio){
                    continue;
                }

                // Normal vector corresponds to smallest eigenvalues
                const Eigen::Vector3d normal = es.eigenvectors().col(0).normalized();

                // Verify all neighbor points lie within plane distance threshold
                bool valid_plane = true;
                for (const auto &np : nearest_pts){
                    Eigen::Vector3d diff = Eigen::Vector3d(np.x, np.y, np.z) - centroid;
                    if (std::abs(normal.dot(diff)) > config_.plane_dist_thresh){
                        valid_plane = false;
                        break;
                    }
                }
                if (!valid_plane) continue;

                // Point-to-plane residual: signed distance from query point to plane
                double residual = normal.dot(p_W - centroid);
                if (std::abs(residual) > config_.point_plane_thresh){
                    continue;
                }

                // 1x6 measurement jacobian: H = [-n^T * R_k * [p_I]_x, n^T]
                Eigen::Matrix<double, 1, 6> H6;
                H6.segment<3>(0) = -normal.transpose() * R_k * math::skew_symm(p_I);
                H6.segment<3>(3) = normal.transpose();

                // Accumulate into thread-local 6x6 blocks
                hth_local.noalias() += inv_var * (H6.transpose() * H6);
                htz_local.noalias() += inv_var * (H6.transpose() * residual);
                valid_count_local++;
            }

            #pragma omp critical
            {
                HTH.block<6, 6>(0, 0) += hth_local;
                HTz.segment<6>(0) += htz_local;
                total_valid_surfels += valid_count_local;
            }
        }
        
        last_valid_surfels_ = total_valid_surfels;
        return (total_valid_surfels >= config_.min_valid_surfels);
        
    }

    void LidarProcessor::add_scan_to_map(const PointCloudXYZIPtr &deskewed_cloud, const State &state) {
        if (!deskewed_cloud || deskewed_cloud->empty() || !ikd_tree_) return;
    
        PointVector points_to_add;
        points_to_add.reserve(deskewed_cloud->size());
    
        const Eigen::Matrix3d R_WL = state.rot * config_.R_IL;
        const Eigen::Vector3d p_WL = state.rot * config_.p_IL + state.pos;
    
        for (const auto &pt : deskewed_cloud->points) {
            Eigen::Vector3d p_L(pt.x, pt.y, pt.z);
            Eigen::Vector3d p_W = R_WL * p_L + p_WL;
    
            PointType pt_W = pt;
            pt_W.x = static_cast<float>(p_W.x());
            pt_W.y = static_cast<float>(p_W.y());
            pt_W.z = static_cast<float>(p_W.z());
            points_to_add.push_back(pt_W);
        }
        
        cache_world_cloud(points_to_add);
        ikd_tree_->Add_Points(points_to_add, true);
    }
    
    void LidarProcessor::trim_map(const Eigen::Vector3d &robot_pos) {
        if (!ikd_tree_ || !map_initialized_) return;
    
        const float half_box = config_.local_map_box_size * 0.5f;
        const float margin = half_box * 0.2f;
    
        bool need_shift = false;
        for (int i = 0; i < 3; ++i) {
            const float pos = static_cast<float>(robot_pos(i));
            if (pos - current_local_box_.vertex_min[i] < margin ||
                current_local_box_.vertex_max[i] - pos < margin) {
                need_shift = true;
                break;
            }
        }
    
        if (!need_shift) return;
    
        BoxPointType new_box;
        for (int i = 0; i < 3; ++i) {
            const float pos = static_cast<float>(robot_pos(i));
            new_box.vertex_min[i] = pos - half_box;
            new_box.vertex_max[i] = pos + half_box;
        }
    
        // Delete discarded boundary slabs across all 3 axes
        for (int i = 0; i < 3; ++i) {
            // Lower boundary slab
            if (new_box.vertex_min[i] > current_local_box_.vertex_min[i]) {
                BoxPointType del_box = current_local_box_;
                del_box.vertex_max[i] = new_box.vertex_min[i];
                ikd_tree_->Delete_Points_Box(del_box);
            }
            // Upper boundary slab
            if (new_box.vertex_max[i] < current_local_box_.vertex_max[i]) {
                BoxPointType del_box = current_local_box_;
                del_box.vertex_min[i] = new_box.vertex_max[i];
                ikd_tree_->Delete_Points_Box(del_box);
            }
        }
    
        current_local_box_ = new_box;
    }
    
    bool LidarProcessor::process_scan(
        const PointCloudXYZIPtr &deskewed_cloud,
        const State &state_prior,
        State &state_post,
        IESKF &ieskf) {
    
        if (!deskewed_cloud || deskewed_cloud->empty()) {
            state_post = state_prior;
            return false;
        }

        // Voxel downsample deskewed scan for matching
        PointCloudXYZIPtr feats_down(new PointCloudXYZI());
        downsample_cloud(deskewed_cloud, feats_down);

        if (feats_down->empty()) {
            state_post = state_prior;
            return false;
        }
    
        // Initialize map on first valid scan
        if (!map_initialized_) {
            init_map(deskewed_cloud, state_prior);
            state_post = state_prior;
            return true;
        }
    
        // Bind measurement model lambda for the IESKF Gauss-Newton iterations
        MeasurementModel model = [this, &feats_down](
            const State &state_iter,
            Eigen::Matrix<double, 18, 18> &HTH,
            Eigen::Matrix<double, 18, 1> &HTz) -> bool {
            return this->evaluate_measurement_model(feats_down, state_iter, HTH, HTz);
        };
    
        // Execute iterative measurement update
        bool converged = ieskf.update(state_prior, model, state_post);

        if (converged) {
            // Dynamic map trimming to maintain sliding bounding box
            trim_map(state_post.pos);

            // Add newly aligned scan points into the ikd-Tree
            add_scan_to_map(feats_down, state_post);
        }

        return converged;
    }

}