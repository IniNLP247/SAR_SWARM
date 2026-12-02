#pragma once

#include <sar_core/common.hpp>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <functional>


namespace sar_core {

    struct IESKFConfig {
        int max_iter{4};
        double convergence_eps{1e-3};
    };

        /**
         * @brief Measurement model callback signature.
         * Evaluates the measurement residual and Jacobian at the current operating point x_k.
         * 
         * @param state Current linearization state x_k
         * @param HTH   Output: Accumulated H^T * R^-1 * H (18x18)
         * @param HTz   Output: Accumulated H^T * R^-1 * z (18x1)
         * @return bool True if enough valid constraints (surfels/features) exist to proceed
         */

    using MeasurementModel = std::function<bool(
        const State& state,
        Eigen::Matrix<double, 18, 18> &HTH,
        Eigen::Matrix<double, 18, 1> &HTz
    )>;
    class IESKF {
        public:
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW

            explicit IESKF(const IESKFConfig &config = IESKFConfig());
            ~IESKF() = default;

            /**
             * @brief Executes the Iterated Error-State Gauss-Newton measurement update.
             * 
             * @param state_prior IMU forward-propagated state (\check{x}) with covariance \check{P}
             * @param model       Callback providing H^T R^-1 H and H^T R^-1 z evaluated at current iteration
             * @param state_post  Output: Updated posterior state and posterior covariance
             * @return bool       Convergence status
             */

            bool update(
                const State& state_prior,
                const MeasurementModel &model,
                State &state_post
            );

            const IESKFConfig& config() const { return config_; }
            bool last_converged() const { return last_converged_; }
            
        private:
            IESKFConfig config_;
            bool last_converged_{false};
    };
};