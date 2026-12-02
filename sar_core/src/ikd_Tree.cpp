#include <sar_core/ikd_Tree.hpp>
#include <algorithm>
#include <cmath>

namespace sar_core{

    KD_TREE::KD_TREE(float delete_param, float balance_param, float box_length)
        : delete_param_(delete_param),
          balance_param_(balance_param),
          downsample_size_(box_length){
        root_ = nullptr;
        valid_num_ = 0;
    }
    
    KD_TREE::~KD_TREE(){
        clear();
    }

    void KD_TREE::clear(){
        Delete_tree_nodes(&root_);
        valid_num_ = 0;
    }

    void KD_TREE::Delete_tree_nodes(KD_TREE_NODE **root){
        if (*root == nullptr) return;

        // Post-order traversal: delete childresn before deleting parent
        if ((*root)->left_child_ptr != nullptr){
            Delete_tree_nodes(&((*root)->left_child_ptr));
        }
        if ((*root)->right_child_ptr != nullptr){
            Delete_tree_nodes(&((*root)->right_child_ptr));
        }
        delete *root;
        *root = nullptr;
    }

    void KD_TREE::Update(KD_TREE_NODE *root){
        if (root == nullptr) return;

        KD_TREE_NODE *left = root->left_child_ptr;
        KD_TREE_NODE *right = root->right_child_ptr;


        // Reset bounding vox to this node's point coordination
        root->node_range_x[0] = root->point.x;
        root->node_range_x[1] = root->point.x;
        root->node_range_y[0] = root->point.y;
        root->node_range_y[1] = root->point.y;
        root->node_range_z[0] = root->point.z;
        root->node_range_z[1] = root->point.z;

        // Envelope left child's AABB
        if (left != nullptr){
            root->node_range_x[0] = std::min(root->node_range_x[0], left->node_range_x[0]);
            root->node_range_x[1] = std::max(root->node_range_x[1], left->node_range_x[1]);
            root->node_range_y[0] = std::min(root->node_range_y[0], left->node_range_y[0]);
            root->node_range_y[1] = std::max(root->node_range_y[1], left->node_range_y[1]);
            root->node_range_z[0] = std::min(root->node_range_z[0], left->node_range_z[0]);
            root->node_range_z[1] = std::max(root->node_range_z[1], left->node_range_z[1]);
        }

        // Envelope right child's AABB
        if (right != nullptr){
            root->node_range_x[0] = std::min(root->node_range_x[0], right->node_range_x[0]);
            root->node_range_x[1] = std::max(root->node_range_x[1], right->node_range_x[1]);
            root->node_range_y[0] = std::min(root->node_range_y[0], right->node_range_y[0]);
            root->node_range_y[1] = std::max(root->node_range_y[1], right->node_range_y[1]);
            root->node_range_z[0] = std::min(root->node_range_z[0], right->node_range_z[0]);
            root->node_range_z[1] = std::max(root->node_range_z[1], right->node_range_z[1]);
        }

        //Accumulate subtree sizes and metrics
        int left_size = (left != nullptr) ? left->TreeSize : 0;
        int right_size = (right != nullptr) ? right->TreeSize : 0;
        root->TreeSize = 1 + left_size + right_size;

        int left_invalid = (left != nullptr) ? left->invalid_point_num : 0;
        int right_invalid = (right != nullptr) ? right->invalid_point_num : 0;
        root->invalid_point_num = (root->point_deleted ? 1 : 0) + left_invalid + right_invalid;

        int left_downsample = (left != nullptr) ? left->downsample_size : 0;
        int right_downsample = (right != nullptr) ? right->downsample_size : 0;
        root->downsample_size = 1 + left_downsample + right_downsample;
    }

    void KD_TREE::Push_Down(KD_TREE_NODE *root){
        if (root == nullptr) return;

        if (root->need_push_down_to_left && root->left_child_ptr != nullptr){
            root->left_child_ptr->point_deleted = true;
            root->left_child_ptr->tree_deleted = true;
            root->left_child_ptr->invalid_point_num = root->left_child_ptr->TreeSize;
            root->left_child_ptr->need_push_down_to_left = true;
            root->left_child_ptr->need_push_down_to_right = true;
            root->need_push_down_to_left = false;
        }

        if (root->need_push_down_to_right && root->right_child_ptr != nullptr){
            root->right_child_ptr->point_deleted = true;
            root->right_child_ptr->tree_deleted = true;
            root->right_child_ptr->invalid_point_num = root->right_child_ptr->TreeSize;
            root->right_child_ptr->need_push_down_to_left = true;
            root->right_child_ptr->need_push_down_to_right = true;
            root->need_push_down_to_right = false;
        }
    }

    void KD_TREE::Build(PointVector &point_cloud){
        clear();
        if (point_cloud.empty()) return;

        BuildTree(&root_, 0, static_cast<int>(point_cloud.size()) - 1, point_cloud);
        valid_num_ = (root_ != nullptr) ? root_->TreeSize : 0; 
    }

    void KD_TREE::BuildTree(KD_TREE_NODE **root, int l, int r, PointVector &Storage){
        if (l > r){
            *root = nullptr;
            return;
        }

        *root = new KD_TREE_NODE();

        if (l == r){
            (*root)->point = Storage[l];
            Update(*root);
            return;
        }
        // Find the axis of maximum spatial variance (X=0, Y=1, Z=2)
        float min_x = Storage[l].x, max_x = Storage[l].x;
        float min_y = Storage[l].y, max_y = Storage[l].y;
        float min_z = Storage[l].z, max_z = Storage[l].z;

        for (int i = l + 1; i <= r; ++i){
            min_x = std::min(min_x, Storage[i].x);
            max_x = std::max(max_x, Storage[i].x);
            min_y = std::min(min_y, Storage[i].y);
            max_y = std::max(max_y, Storage[i].y);
            min_z = std::min(min_z, Storage[i].z);
            max_z = std::max(max_z, Storage[i].z);
        }

        float span_x = max_x - min_x;
        float span_y = max_y - min_y;
        float span_z = max_z - min_z;

        uint8_t div_axis = 0;
        if (span_y >= span_x && span_y >= span_z){
            div_axis = 1;
        } else if (span_z >= span_x && span_z >= span_y){
            div_axis = 2;
        }
        (*root)->division_axis = div_axis;

        // Find the median and partition in O(N) time
        int mid = l + (r - l) / 2;

        if (div_axis == 0){
            std::nth_element(Storage.begin() + l, Storage.begin() + mid, Storage.begin() + r + 1,
                             [](const PointType &a, const PointType &b) {return a.x < b.x; });
        } else if (div_axis == 1){
            std::nth_element(Storage.begin() + l, Storage.begin() + mid, Storage.begin() + r + 1,
                             [](const PointType &a, const PointType &b) {return a.y < b.y; });
        } else {
            std::nth_element(Storage.begin() + l, Storage.begin() + mid, Storage.begin() + r + 1,
                             [](const PointType &a, const PointType &b) {return a.z < b.z; });
        }

        (*root)->point = Storage[mid];

        // Recursively build left and right subtree
        BuildTree(&((*root)->left_child_ptr), l, mid - 1, Storage);
        if ((*root)->left_child_ptr != nullptr){
            (*root)->left_child_ptr->father_ptr = *root;
        }

        BuildTree(&((*root)->right_child_ptr), mid + 1, r, Storage);
        if ((*root)->right_child_ptr != nullptr){
            (*root)->right_child_ptr->father_ptr = *root;
        }

        // Updated AABB (Axis-Aligned Bounding Box) bounds and metrics
        Update(*root);
    }

    // Helper: Minimum Euclidean distance from a query point to a 3D AABB bounding box
    static inline float calc_box_dist_sq(KD_TREE_NODE *node, const PointType &point){
        if (node == nullptr) return std::numeric_limits<float>::max();
        float dx = 0.0f, dy = 0.0f, dz = 0.0f;

        if (point.x < node->node_range_x[0]) dx = node->node_range_x[0] - point.x;
        else if (point.x > node->node_range_x[1]) dx = point.x - node->node_range_x[1];

        if (point.y < node->node_range_y[0]) dy = node->node_range_y[0] - point.y;
        else if (point.y > node->node_range_y[1]) dy = point.y - node->node_range_y[1];

        if (point.z < node->node_range_z[0]) dz = node->node_range_z[0] - point.z;
        else if (point.z > node->node_range_z[1]) dz = point.z - node->node_range_z[1];

        return dx * dx + dy * dy + dz * dz;
    }

    void KD_TREE::Nearest_Search(const PointType &point, int k_nearest,
                                PointVector &Nearest_Points,
                                std::vector<float> &Point_Distance,
                                double max_dist){
        Nearest_Points.clear();
        Point_Distance.clear();
        if (root_ == nullptr || valid_num_ == 0 || k_nearest <= 0 || max_dist < 0.0) return;

        constexpr double kMaxSafeDist = 1e18; // Guard against FLT_MAX overflow on squaring
        const float max_dist_sq = (max_dist >= kMaxSafeDist) ? std::numeric_limits<float>::max() : static_cast<float>(max_dist * max_dist);

        if (calc_box_dist_sq(root_, point) > max_dist_sq) return; // Early exit if root's AABB is too far

        thread_local std::vector<PointType_with_dist> heap;
        heap.clear();
        if (static_cast<int>(heap.capacity()) < k_nearest) {
            heap.reserve(static_cast<size_t>(k_nearest));
        }
        Search(root_, k_nearest, point, heap, max_dist_sq);

        std::sort_heap(heap.begin(), heap.end());
        const int num = static_cast<int>(heap.size());
        Nearest_Points.resize(num);
        Point_Distance.resize(num);

        // Max-heap stores largest distance at the top; pop backwards to sort nearest-first
        for (int i = 0; i < num; ++i){
            Nearest_Points[i] = heap[i].point;
            Point_Distance[i] = std::sqrt(heap[i].dist);
        }
    }

    void KD_TREE::Search(KD_TREE_NODE *root, int k_nearest, const PointType &point,
                        std::vector<PointType_with_dist> &heap, float max_dist_sq){
        if (root == nullptr || root->tree_deleted) return;
        Push_Down(root);

        if (!root->point_deleted){
            const float dx = point.x - root->point.x;
            const float dy = point.y - root->point.y;
            const float dz = point.z - root->point.z;
            const float dist_sq = dx * dx + dy * dy + dz * dz;

            if (dist_sq <= max_dist_sq){
                if (static_cast<int>(heap.size()) < k_nearest){
                    heap.emplace_back(root->point, dist_sq);
                    std::push_heap(heap.begin(), heap.end());
                } else if (dist_sq < heap.front().dist){
                    std::pop_heap(heap.begin(), heap.end());
                    heap.back() = PointType_with_dist(root->point, dist_sq);
                    std::push_heap(heap.begin(), heap.end());
                }
            }
        }

        float axis_dist = 0.0f;
        if (root->division_axis == 0) axis_dist = point.x - root->point.x;
        else if (root->division_axis == 1) axis_dist = point.y - root->point.y;
        else axis_dist = point.z - root->point.z;

        KD_TREE_NODE *first_child = (axis_dist < 0.0f) ? root->left_child_ptr : root->right_child_ptr;
        KD_TREE_NODE *second_child = (axis_dist < 0.0f) ? root->right_child_ptr : root->left_child_ptr;
        
        const float first_box_sq = calc_box_dist_sq(first_child, point);
        if (first_box_sq <= max_dist_sq && (static_cast<int>(heap.size()) < k_nearest || first_box_sq < heap.front().dist)){
            Search(first_child, k_nearest, point, heap, max_dist_sq);
        }

        const float second_box_sq = calc_box_dist_sq(second_child, point);
        if (second_box_sq <= max_dist_sq && (static_cast<int>(heap.size()) < k_nearest || second_box_sq < heap.front().dist)){
            Search(second_child, k_nearest, point, heap, max_dist_sq);
        }
    }

    void KD_TREE::flatten(KD_TREE_NODE *root, PointVector &Storage, bool delete_flag){
        if (root == nullptr) return;

        Push_Down(root);

        if (root->left_child_ptr != nullptr){
            flatten(root->left_child_ptr, Storage, delete_flag);
        }

        if (!root->point_deleted){
            Storage.push_back(root->point);
        }

        if (root->right_child_ptr != nullptr){
            flatten(root->right_child_ptr, Storage, delete_flag);
        }

        if (delete_flag){
            delete root;
        }
    }

    void KD_TREE::Rebalance(KD_TREE_NODE **root){
        if (*root == nullptr) return;

        //checks that invalid/deleted point ratio exceeds alpha_del (0.5) and that left or right child size exceeds alpha_bal (0.6) * total size
        int total_size = (*root)->TreeSize;
        if (total_size < 10) return; // Skip rebalancing for small subtrees
        int invalid_size = (*root)->invalid_point_num;

        bool need_rebalance = false;

        if (static_cast<float>(invalid_size) / static_cast<float>(total_size) > delete_param_){
            need_rebalance = true;
        } else {
            int left_size = ((*root)->left_child_ptr != nullptr) ? (*root)->left_child_ptr->TreeSize : 0;
            int right_size = ((*root)->right_child_ptr != nullptr) ? (*root)->right_child_ptr->TreeSize : 0;

            if (static_cast<float>(left_size) > balance_param_ * static_cast<float>(total_size) ||
                static_cast<float>(right_size) > balance_param_ * static_cast<float>(total_size)){
                    need_rebalance = true;
            }
        }

        if (need_rebalance){
            PointVector storage;
            storage.reserve(total_size - invalid_size);

            // Flatten valid points and free old heap nodes
            flatten(*root, storage, true);
            *root = nullptr;

            // Rebuild a balanced subtree in place
            if (!storage.empty()){
                BuildTree(root, 0, static_cast<int>(storage.size()) - 1, storage);
            }
        }
    }

    void KD_TREE::Add_by_point(KD_TREE_NODE **root, const PointType &point, bool allow_rebuild, int father_axis) {                                                                                   
        if (*root == nullptr) {                                                                                                                                                                      
            *root = new KD_TREE_NODE();                                                                                                                                                              
            (*root)->point = point;                                                                                                                                                                  
            (*root)->division_axis = (father_axis + 1) % 3;                                                                                                                                          
            Update(*root);                                                                                                                                                                           
            return;                                                                                                                                                                                  
        }                                                                                                                                                                                            
                                                                                                                                                                                                     
        Push_Down(*root);                                                                                                                                                                            
                                                                                                                                                                                                     
        float diff = 0.0f;                                                                                                                                                                           
        if ((*root)->division_axis == 0) diff = point.x - (*root)->point.x;                                                                                                                          
        else if ((*root)->division_axis == 1) diff = point.y - (*root)->point.y;                                                                                                                     
        else diff = point.z - (*root)->point.z;                                                                                                                                                      
                                                                                                                                                                                                     
        if (diff < 0.0f) {                                                                                                                                                                           
            Add_by_point(&((*root)->left_child_ptr), point, allow_rebuild, (*root)->division_axis);                                                                                                  
            if ((*root)->left_child_ptr != nullptr) (*root)->left_child_ptr->father_ptr = *root;                                                                                                     
        } else {                                                                                                                                                                                     
            Add_by_point(&((*root)->right_child_ptr), point, allow_rebuild, (*root)->division_axis);                                                                                                 
            if ((*root)->right_child_ptr != nullptr) (*root)->right_child_ptr->father_ptr = *root;                                                                                                   
        }                                                                                                                                                                                            
                                                                                                                                                                                                     
        Update(*root);                                                                                                                                                                               
                                                                                                                                                                                                     
        if (allow_rebuild) {                                                                                                                                                                         
            Rebalance(root);                                                                                                                                                                         
        }                                                                                                                                                                                            
    }                                                                                                                                                                                                
                                                                                                                                                                                                     
    int KD_TREE::Add_Points(PointVector &point_cloud, bool downsample_search) {
        if (point_cloud.empty()) return 0;                                                                                             
        int initial_valid = valid_num_;                                                                                                                                                              
                                                                                                                                                                                                     
        const float min_sep = 0.5f * downsample_size_;
        PointVector nearest_pts;
        std::vector<float> nearest_dists;
        nearest_pts.reserve(1);
        nearest_dists.reserve(1);
        
        for (size_t i = 0; i < point_cloud.size(); ++i) {
            const auto &pt = point_cloud[i];
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
                continue; // Skip invalid points
            }
            if (downsample_search && root_ != nullptr) {
                Nearest_Search(pt, 1, nearest_pts, nearest_dists, min_sep);
                if (!nearest_pts.empty() && nearest_dists[0] < min_sep) {
                    continue; // Skip point if too close to existing point
                }
            }
            Add_by_point(&root_, pt, true, 0);
        }
        valid_num_ = (root_ != nullptr) ? (root_->TreeSize - root_->invalid_point_num) : 0;
        return valid_num_ - initial_valid; // Return number of new valid points added
    }                                                                                                                                                                                                
                                                                                                                                                                                                     
    bool KD_TREE::Box_overlap(const BoxPointType &box1, const BoxPointType &box2) {                                                                                                                  
        if (box1.vertex_max[0] < box2.vertex_min[0] || box1.vertex_min[0] > box2.vertex_max[0]) return false;                                                                                        
        if (box1.vertex_max[1] < box2.vertex_min[1] || box1.vertex_min[1] > box2.vertex_max[1]) return false;                                                                                        
        if (box1.vertex_max[2] < box2.vertex_min[2] || box1.vertex_min[2] > box2.vertex_max[2]) return false;                                                                                        
        return true;                                                                                                                                                                                 
    }                                                                                                                                                                                                
                                                                                                                                                                                                     
    bool KD_TREE::Box_inside(const BoxPointType &box1, const BoxPointType &box2) {                                                                                                                   
        return (box1.vertex_min[0] >= box2.vertex_min[0] && box1.vertex_max[0] <= box2.vertex_max[0] &&                                                                                              
                box1.vertex_min[1] >= box2.vertex_min[1] && box1.vertex_max[1] <= box2.vertex_max[1] &&                                                                                              
                box1.vertex_min[2] >= box2.vertex_min[2] && box1.vertex_max[2] <= box2.vertex_max[2]);                                                                                               
    }                                                                                                                                                                                                
                                                                                                                                                                                                     
    void KD_TREE::Delete_by_range(KD_TREE_NODE **root, BoxPointType &box, bool allow_rebuild) {                                                                                                      
        if (*root == nullptr || (*root)->tree_deleted) return;                                                                                                                                       
                                                                                                                                                                                                     
        Push_Down(*root);                                                                                                                                                                            
                                                                                                                                                                                                     
        BoxPointType node_box;                                                                                                                                                                       
        node_box.vertex_min[0] = (*root)->node_range_x[0];                                                                                                                                           
        node_box.vertex_max[0] = (*root)->node_range_x[1];                                                                                                                                           
        node_box.vertex_min[1] = (*root)->node_range_y[0];                                                                                                                                           
        node_box.vertex_max[1] = (*root)->node_range_y[1];                                                                                                                                           
        node_box.vertex_min[2] = (*root)->node_range_z[0];                                                                                                                                           
        node_box.vertex_max[2] = (*root)->node_range_z[1];                                                                                                                                           
                                                                                                                                                                                                     
        if (!Box_overlap(node_box, box)) return;                                                                                                                                                     
                                                                                                                                                                                                     
        if (Box_inside(node_box, box)) {                                                                                                                                                             
            (*root)->point_deleted = true;                                                                                                                                                           
            (*root)->tree_deleted = true;                                                                                                                                                            
            (*root)->invalid_point_num = (*root)->TreeSize;                                                                                                                                          
            (*root)->need_push_down_to_left = true;                                                                                                                                                  
            (*root)->need_push_down_to_right = true;                                                                                                                                                 
            return;                                                                                                                                                                                  
        }                                                                                                                                                                                            
                                                                                                                                                                                                     
        if (!(*root)->point_deleted) {                                                                                                                                                               
            if ((*root)->point.x >= box.vertex_min[0] && (*root)->point.x <= box.vertex_max[0] &&                                                                                                    
                (*root)->point.y >= box.vertex_min[1] && (*root)->point.y <= box.vertex_max[1] &&                                                                                                    
                (*root)->point.z >= box.vertex_min[2] && (*root)->point.z <= box.vertex_max[2]) {                                                                                                    
                (*root)->point_deleted = true;
            }
        }
  
        if ((*root)->left_child_ptr != nullptr) Delete_by_range(&((*root)->left_child_ptr), box, allow_rebuild);
        if ((*root)->right_child_ptr != nullptr) Delete_by_range(&((*root)->right_child_ptr), box, allow_rebuild);
  
        Update(*root);
  
        if (allow_rebuild) {
            Rebalance(root);
        }
    }
  
    void KD_TREE::Delete_Points_Box(BoxPointType &Box_range) {
        if (root_ == nullptr) return;
        Delete_by_range(&root_, Box_range, true);
        valid_num_ = (root_ != nullptr) ? (root_->TreeSize - root_->invalid_point_num) : 0;
    }
}