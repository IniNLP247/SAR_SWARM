#include <sar_spp_lio/ieskf.hpp>
#include <iostream>

namespace sar_spp_lio {
    IESKF::IESKF(const IESKFConfig &config) : config_(config) {}

    bool IESKF::update(const State& state_prior, const MeasurementModel &model, State &state_post) {
        // Start optimization from prior state
        State x_k = state_prior;

        // Invert prior covariance once: Lambda_prior = P_prior^-1
        // Using robust pseudo-inverse or LDLT decomposition
        Eigen::Matrix<double, 18, 18> lambda_prior = state_prior.cov.inverse();
        
        Eigen::Matrix<double, 18, 18> HTH = Eigen::Matrix<double, 18, 18>::Zero();
        Eigen::Matrix<double, 18, 1> HTz = Eigen::Matrix<double, 18, 1>::Zero();

        bool converged = false;


        for (int iter = 0; iter < config_.max_iter; ++iter) {
            HTH.setZero();
            HTz.setZero();

            // Evaluate measurement model at current linearization point
            if (!model(x_k, HTH, HTz)) {
                // Degenerate geometry (no surfels/features) -> reject update, keep IMU Prior
                state_post = state_prior;
                return false;
            }

            // Compute error-state distance from the IMU prior
            // On iteration 0: x_k == state_prior -> delta_x_k == 0
            // On iteration >0: prior acts as a regularizing spring pulling x_k toward state_prior
            Eigen::Matrix<double, 18, 1> delta_x_k = x_k.boxminus(state_prior);

            // Form regularized normal equations:
            // (Lambda_prior + H^T R^-1 H) * Delta_x = - (H^T R^-1 z + Lambda_prior * delta_x_k)
            Eigen::Matrix<double, 18, 18> H_total = lambda_prior + HTH;
            Eigen::Matrix<double, 18, 1> b_total = -(HTz + lambda_prior * delta_x_k);

            // Solve for tangent-space increment using LDLT (robust Cholesky decomposition)
            Eigen::Matrix<double, 18, 1> delta_x = H_total.ldlt().solve(b_total);

            // Retract on the manifold
            x_k.boxplus(delta_x);

            // Check convergence threshold
            if (delta_x.norm() < config_.convergence_eps) {
                converged = true;
                break;
            }

        }

        // Assign converged state
        state_post = x_k;

        // Compute posterior covariance: P_post = (Lambda_prior + H^T R^-1 H)^-1
        // We solve against the 18x18 identity matrix using LDLT decomposition
        Eigen::Matrix<double, 18, 18> H_final = lambda_prior + HTH;
        state_post.cov = H_final.ldlt().solve(Eigen::Matrix<double, 18, 18>::Identity());

        return converged;  
         
    }

}