#pragma once

#include <sar_core/common.hpp>
#include <vector>
#include <queue>
#include <memory>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <limits>
#include <Eigen/Core>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

namespace sar_core{

// Vector of PointType with Eigen 16-byte memory alignment    
using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;
using PointVectorPtr = std::shared_ptr<PointVector>;

/**
 * @brief 3D Axis-Aligned Bounding Box (AABB) used for box-wide point deletion and spatial range queries
*/
struct BoxPointType {
    float vertex_min[3]{0.0f, 0.0f, 0.0f}; // [min_x, min_y, min_z]
    float vertex_max[3]{0.0f, 0.0f, 0.0f}; // [max_x, max_y, max_z]
};

struct KD_TREE_NODE {
    PointType point;                        // The 3D point stored at this node 
    uint8_t division_axis{0};               // 0 means X-axis, while 1 and 2 are Y and Z axis respectively
    int TreeSize{1};                        // Number of valid points in this subtree
    int invalid_point_num{0};               // Number of deleted points in this subtree
    int downsample_size{0};                 // Downsample count for voxel aggregation
    bool point_deleted{false};              // Lazy deletion flag for this point
    bool tree_deleted{false};               // Lazy deletion flag for the full subtree
    bool need_push_down_to_left{false};     // Delayed update propagation flag
    bool need_push_down_to_right{false};    // Delayed update propagation flag


    // Subtree axis-aligned bounding box [min, max]
    float node_range_x[2]{0.0f, 0.0f};
    float node_range_y[2]{0.0f, 0.0f};
    float node_range_z[2]{0.0f, 0.0f};

    KD_TREE_NODE *left_child_ptr{nullptr};
    KD_TREE_NODE *right_child_ptr{nullptr};
    KD_TREE_NODE *father_ptr{nullptr};

    // Constructor
    KD_TREE_NODE() = default;
};
 /**                                                                                                                                                                                              
 * @brief Incremental K-D Tree class for real-time dynamic point-cloud mapping                                                                                                                   
 */
class KD_TREE{
    public:
        // Custom comparator for k-NN priority queue (stores distance and point pointer)
        struct PointType_with_dist{
            PointType point;
            float dist{0.0f};

            PointType_with_dist() = default;
            PointType_with_dist(const PointType &p, float d) : point(p), dist(d) {}

            bool operator<(const PointType_with_dist &other) const {
                return dist < other.dist; // Max-heap: largest distance at top
            }
        };

        KD_TREE(float delete_param = 0.5f, float balance_param = 0.6f, float box_length = 0.2f);
        ~KD_TREE();

        // Primary Publication API
        void Build(PointVector &point_cloud);
        void Nearest_Search(const PointType &point, int k_nearest,
                            PointVector &Nearest_Points,
                            std::vector<float> &Point_Distance,
                            double max_dist = std::numeric_limits<double>::max());
        int Add_Points(PointVector &point_cloud, bool downsample_search =  false);
        void Delete_Points_Box(BoxPointType &Box_range);
        void flatten(KD_TREE_NODE *root, PointVector &Storage, bool delete_flag = false);

        // Status & Metrics
        int size() const { return valid_num_; };
        bool empty() const { return valid_num_ == 0; };
        void clear();

    private:
        // Memory & Tree managements
        KD_TREE_NODE *root_{nullptr};
        int valid_num_{0};
        float delete_param_{0.5f};
        float balance_param_{0.6f};
        float downsample_size_{0.2f};

        // Internal recursive helpers (implemented in ikd_Tree.cpp)
        void BuildTree(KD_TREE_NODE **root, int l, int r, PointVector &Storage);
        void Update(KD_TREE_NODE *root);
        void Push_Down(KD_TREE_NODE *root);
        void Search(KD_TREE_NODE *root, int k_nearest, const PointType &point,
                    std::priority_queue<PointType_with_dist> &q, double max_dist);
        void Rebalance(KD_TREE_NODE **root);
        void Delete_by_range(KD_TREE_NODE **root, BoxPointType &box, bool allow_rebuild);
        void Add_by_point(KD_TREE_NODE **root, const PointType &point, bool allow_rebuild, int father_axis);
        bool Box_overlap(const BoxPointType &box1, const BoxPointType &box2);
        bool Box_inside(const BoxPointType &box1, const BoxPointType &box2);
        void Delete_tree_nodes(KD_TREE_NODE **root);
    };
}