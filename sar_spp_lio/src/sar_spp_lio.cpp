#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <sar_spp_lio/common.hpp>
#include <sar_spp_lio/ieskf.hpp>

// 1. Force 128-bit vector alignment for all Eigen matrices in the state buffer
struct alignas(16) State {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double timestamp;
    Eigen::Matrix3d R;
    Eigen::Vector3d p, v, bg, ba;
    // ... covariance matrix ...
};

class PointMaxLivoNode : public rclcpp::Node {
    public:
        PointMaxLivoNode() : Node("pointmax_livo_node") {
            // Subscribers
            imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
                "/fmu/out/sensor_combined", rclcpp::SensorDataQoS(),
                std::bind(&PointMaxLivoNode::imu_callback, this, std::placeholders::_1));

            lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "/x500/lidar/points", rclcpp::SensorDataQoS(),
                std::bind(&PointMaxLivoNode::lidar_callback, this, std::placeholders::_1));

            image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                "/camera_down/image_raw", rclcpp::SensorDataQoS(),
                std::bind(&PointMaxLivoNode::image_callback, this, std::placeholders::_1));
                
            // Pre-reserve 500ms of delayed state buffer capacity (100kHz / 2 = 50,000 states) to prevent heap allocations
            state_history_.reserve(50000); 
        }
    
    private:
        void imu_callback(const px4_msgs::msg::SensorCombined::SharedPtr msg) {
            // Apply the robust Wall-to-Sim time filter here
            // Push to preintegrator buffer
        }
    
        void lidar_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            // 1. Point-by-point execution loop
            // 2. Fetch point timestamp
            // 3. IESKF Update against ivox
            // 4. Push updated state to state_history_ buffer
        }
    
        void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
            // WARNING: NVMM Zero-Copy enforcement starts here.
            // 1. Map msg data to TensorRT input binding (zero heap copy)
            // 2. Execute SuperPoint + LightGlue TensorRT Engine (async)
            // 3. Rewind state_history_ to msg->header.stamp
            // 4. Apply geometric reprojection Jacobian (H)
            // 5. Re-integrate state_history_ back to t_now
        }
    
        // High-frequency sliding window buffer using manifold State from common.hpp
        std::vector<sar_spp_lio::State> state_history_;
        
        // Subscriptions
        rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    };
    
    int main(int argc, char **argv) {
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<PointMaxLivoNode>());
        rclcpp::shutdown();
        return 0;
    }