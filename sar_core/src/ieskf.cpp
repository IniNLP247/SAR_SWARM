#include <sar_core/ieskf.hpp>
#include <iostream>

namespace sar_core {
    IESKF::IESKF(const IESKFConfig &config) : config_(config) {}

    bool IESKF::update(const State& state_prior, const MeasurementModel &model, State &state_post) {
        // Start optimization from prior state
        State x_k = state_prior;

        // Invert prior covariance once via LDLT: Lambda_prior = P_prior^-1
        const Eigen::Matrix<double, 18, 18> I18 = Eigen::Matrix<double, 18, 18>::Identity();
        Eigen::Matrix<double, 18, 18> lambda_prior = state_prior.cov.ldlt().solve(I18);

        Eigen::Matrix<double, 18, 18> HTH = Eigen::Matrix<double, 18, 18>::Zero();
        Eigen::Matrix<double, 18, 18> HTH_k = Eigen::Matrix<double, 18, 18>::Zero();
        Eigen::Matrix<double, 18, 1> HTz_k = Eigen::Matrix<double, 18, 1>::Zero();

        last_converged_ = false;
        bool any_valid_step = false;

        for (int iter = 0; iter < config_.max_iter; ++iter) {
            HTH_k.setZero();
            HTz_k.setZero();

            // Evaluate measurement model at current linearization point
            if (!model(x_k, HTH_k, HTz_k)) {
                if (!any_valid_step) {
                    // Degenerate geometry (no surfels/features) -> reject update, keep IMU Prior
                    state_post = state_prior;
                    return false;
                }
                break; // Keep last valid x_k and HTH
            }

            // Compute error-state distance from the IMU prior
            // On iteration 0: x_k == state_prior -> delta_x_k == 0
            // On iteration >0: prior acts as a regularizing spring pulling x_k toward state_prior
            Eigen::Matrix<double, 18, 1> delta_x_k = x_k.boxminus(state_prior);

            // Form regularized normal equations:
            // (Lambda_prior + H^T R^-1 H) * Delta_x = - (H^T R^-1 z + Lambda_prior * delta_x_k)
            Eigen::Matrix<double, 18, 18> H_total = lambda_prior + HTH_k;
            Eigen::Matrix<double, 18, 1> b_total = -(HTz_k + lambda_prior * delta_x_k);

            // Solve for tangent-space increment using LDLT (robust Cholesky decomposition)
            Eigen::Matrix<double, 18, 1> delta_x = H_total.ldlt().solve(b_total);
            if (!delta_x.allFinite()) {
                if (!any_valid_step) {
                    state_post = state_prior;
                    return false;
                }
                break;
            }

            // Retract on the manifold
            x_k.boxplus(delta_x);
            HTH = HTH_k;
            any_valid_step = true;

            // Check convergence threshold
            if (delta_x.norm() < config_.convergence_eps) {
                last_converged_ = true;
                break;
            }
        }

        // Assign updated state
        state_post = x_k;

        // Compute posterior covariance: P_post = (Lambda_prior + H^T R^-1 H)^-1
        Eigen::Matrix<double, 18, 18> H_final = lambda_prior + HTH;
        state_post.cov = H_final.ldlt().solve(I18);
        state_post.cov = 0.5 * (state_post.cov + state_post.cov.transpose());

        return any_valid_step;
    }

}