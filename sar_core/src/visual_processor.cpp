#include <sar_core/visual_processor.hpp>
#include <cmath>
#include <algorithm>




namespace {

    bool in_bounds(const cv::Mat &image, double u, double v) {
        return u >= 1.0 && v >= 1.0 &&
               u < static_cast<double>(image.cols) - 2.0 &&
               v < static_cast<double>(image.rows) - 2.0;
    }
    
    double sample_bilinear(const cv::Mat &image, double u, double v) {
        const int x0 = static_cast<int>(std::floor(u));
        const int y0 = static_cast<int>(std::floor(v));
        const double fu = u - static_cast<double>(x0);
        const double fv = v - static_cast<double>(y0);
        const double i00 = static_cast<double>(image.at<uint8_t>(y0,     x0));
        const double i10 = static_cast<double>(image.at<uint8_t>(y0,     x0 + 1));
        const double i01 = static_cast<double>(image.at<uint8_t>(y0 + 1, x0));
        const double i11 = static_cast<double>(image.at<uint8_t>(y0 + 1, x0 + 1));
        return (1.0 - fu) * (1.0 - fv) * i00 + fu * (1.0 - fv) * i10
             + (1.0 - fu) * fv * i01 + fu * fv * i11;
    }
    
}


namespace sar_core {

VisualProcessor::VisualProcessor(const VisualConfig &config) : config_(config){
    host_points_.reserve(2000);
}

void VisualProcessor::select_hosts(const cv::Mat &image, const State &state,
    const PointCloudXYZI &cloud_W) {
    host_points_.clear();
    if (image.empty() || image.type() != CV_8UC1 || cloud_W.empty() ||
        config_.fx == 0.0 || config_.fy == 0.0) {
        return;
    }

    const Eigen::Matrix3d R = state.rot;
    const Eigen::Vector3d p = state.pos;
    const Eigen::Matrix3d R_CI = config_.R_IC.transpose();
    const std::size_t cap = host_points_.capacity();
    const std::size_t n = cloud_W.size();
    const std::size_t stride = std::max<std::size_t>(1, n / cap);
    const double min_grad2 = config_.min_grad * config_.min_grad;

    for (std::size_t i = 0; i < n && host_points_.size() < cap; i += stride) {
        const auto &pt = cloud_W.points[i];
        const Eigen::Vector3d p_W(pt.x, pt.y, pt.z);
        const Eigen::Vector3d p_I = R.transpose() * (p_W - p);
        const Eigen::Vector3d p_C = R_CI * (p_I - config_.p_IC);
        if (p_C.z() < 1e-3) continue;

        const double invz = 1.0 / p_C.z();
        const double u = config_.fx * p_C.x() * invz + config_.cx;
        const double v = config_.fy * p_C.y() * invz + config_.cy;
        if (!in_bounds(image, u, v)) continue;

        const double Iu = 0.5 * (sample_bilinear(image, u + 1.0, v) -
                                 sample_bilinear(image, u - 1.0, v));
        const double Iv = 0.5 * (sample_bilinear(image, u, v + 1.0) -
                                 sample_bilinear(image, u, v - 1.0));
        if (Iu * Iu + Iv * Iv < min_grad2) continue;

        HostPoint hp;
        hp.p_W = p_W;
        hp.I_ref = static_cast<float>(sample_bilinear(image, u, v));
        host_points_.push_back(hp);
    }
}

bool VisualProcessor::evaluate_measurement_model(
    const cv::Mat &image,
    const State &state,
    Eigen::Matrix<double, 18, 18> &HTH,
    Eigen::Matrix<double, 18, 1> &HTz) {

    // Guard: ensure valid 8-bit mono frame, calibrated optics, and initialized host points
    if (image.empty() || image.type() != CV_8UC1 ||
        host_points_.empty() || config_.fx == 0.0) {
        return false;
    }

    const double inv_var = 1.0 / config_.photo_cov;
    const Eigen::Matrix3d R = state.rot;
    const Eigen::Vector3d p = state.pos;
    const Eigen::Matrix3d R_CI = config_.R_IC.transpose();

    Eigen::Matrix<double, 6, 6> hth = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> htz = Eigen::Matrix<double, 6, 1>::Zero();
    int valid = 0;

    for (const auto &hp : host_points_) {
        // Transform world point into camera optical frame
        const Eigen::Vector3d p_I = R.transpose() * (hp.p_W - p);
        const Eigen::Vector3d p_C = R_CI * (p_I - config_.p_IC);
        if (p_C.z() < 1e-3) continue;

        const double invz = 1.0 / p_C.z();
        const double u = config_.fx * p_C.x() * invz + config_.cx;
        const double v = config_.fy * p_C.y() * invz + config_.cy;

        if (!in_bounds(image, u, v)) continue;

        // Image intensity gradients via central difference using sample_bilinear
        const double Iu = 0.5 * (sample_bilinear(image, u + 1.0, v) - sample_bilinear(image, u - 1.0, v));
        const double Iv = 0.5 * (sample_bilinear(image, u, v + 1.0) - sample_bilinear(image, u, v - 1.0));
        if (Iu * Iu + Iv * Iv < config_.min_grad * config_.min_grad) continue;

        // Photometric residual: I(u,v) - I_ref
        const double r = sample_bilinear(image, u, v) - static_cast<double>(hp.I_ref);

        // Projection Jacobian (2x3)
        Eigen::Matrix<double, 2, 3> dpi;
        dpi << config_.fx * invz, 0.0, -config_.fx * p_C.x() * invz * invz,
               0.0, config_.fy * invz, -config_.fy * p_C.y() * invz * invz;

        // Kinematic perturbation Jacobian w.r.t [delta_theta, delta_p] (3x6)
        Eigen::Matrix<double, 3, 6> dpC;
        dpC.leftCols<3>()  = R_CI * math::skew_symm(p_I);
        dpC.rightCols<3>() = -R_CI * R.transpose();

        // Chain rule: (1x2) * (2x3) -> (1x3), then (1x3) * (3x6) -> (1x6)
        const Eigen::Matrix<double, 1, 3> J_pixel = (Eigen::Matrix<double, 1, 2>() << Iu, Iv).finished() * dpi;
        const Eigen::Matrix<double, 1, 6> H6 = J_pixel * dpC;

        // Huber M-Estimator IRLS weighting
        const double abs_r = std::abs(r);
        constexpr double huber_delta = 10.0;
        const double w = (abs_r < huber_delta) ? 1.0 : huber_delta / abs_r;

        hth.noalias() += (inv_var * w) * (H6.transpose() * H6);
        htz.noalias() += (inv_var * w) * (H6.transpose() * r);
        ++valid;
    }

    // Accumulate into top-left 6x6 block (Rotation [0..2], Position [3..5])
    HTH.block<6, 6>(0, 0) += hth;
    HTz.segment<6>(0) += htz;

    return valid >= config_.min_valid_pixels;
}

}