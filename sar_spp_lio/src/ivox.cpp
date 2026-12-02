#include <sar_spp_lio/ivox.hpp>
#include <queue>

namespace sar_spp_lio {

    IVox::IVox() {
        hash_table_.assign(IVOX_HASH_CAPACITY, -1);
        voxel_pool_.resize(IVOX_POOL_CAPACITY);
        pool_size_ = 0;
        access_counter_ = 0;
    }

    void IVox::clear() {
        std::fill(hash_table_.begin(), hash_table_.end(), -1);
        pool_size_ = 0;
        access_counter_ = 0;
    }

    int32_t IVox::find_voxel_index(const VoxelKey& key) const {
        size_t hash = hasher_(key);

        for (size_t probe = 0; probe < MAX_PROBE_DEPTH; ++probe) {
            size_t slot = (hash + probe) & IVOX_HASH_MASK;
            int32_t pool_idx = hash_table_[slot];

            // empty bucket -> key does not exist
            if (pool_idx == -1) {
                return -1;
            }

            // check key equality in the pool
            if (pool_idx >= 0 && pool_idx < static_cast<int32_t>(pool_size_)) {
                if (voxel_pool_[pool_idx].key == key) {
                    return pool_idx;
                }
            }
        }
        return -1; // max probe depth reached, key not found
    }

    int32_t IVox::allocate_voxel(const VoxelKey& key) {
        size_t hash = hasher_(key);
        size_t target_slot = hash & IVOX_HASH_MASK;
        bool slot_found = false;

        // Find an empty bucket or lowest-priority collision slot
        for (size_t probe = 0; probe < MAX_PROBE_DEPTH; ++probe){
            size_t slot = (hash + probe) & IVOX_HASH_MASK;
            if (hash_table_[slot] == -1){
                target_slot = slot;
                slot_found = true;
                break;
            }
        }

        // if probing saturated, overwrite the last probe slot (LRU eviction)
        if (!slot_found) {
            target_slot = (hash + MAX_PROBE_DEPTH - 1) & IVOX_HASH_MASK;
        }

        // Allocate from contiguous voxel pool
        int32_t pool_idx;
        if (pool_size_ < IVOX_POOL_CAPACITY) {
            pool_idx = static_cast<int32_t>(pool_size_++);
        } else {
            // Pool saturation fallback: circular overwrite to prevent memory growth
            pool_idx = static_cast<int32_t>(access_counter_ % IVOX_POOL_CAPACITY);

            // Invalidate stale hash bucket of the overwritten voxel
            size_t old_hash = hasher_(voxel_pool_[pool_idx].key);
            for (size_t probe = 0; probe < MAX_PROBE_DEPTH; ++probe){
                size_t slot = (old_hash + probe) & IVOX_HASH_MASK;
                if (hash_table_[slot] == pool_idx){
                    hash_table_[slot] = -1;
                    break;
                }
            }
        }

        // Initialize voxel
        Voxel& v = voxel_pool_[pool_idx];
        v.key = key;
        v.size = 0;
        v.head = 0;
        v.last_accessed = ++access_counter_;

        hash_table_[target_slot] = pool_idx;
        return pool_idx;
    }

    void IVox::add_point(const PointType& pt) {
        VoxelKey key(pt.x, pt.y, pt.z);
        int32_t idx = find_voxel_index(key);

        if (idx == -1) {
            idx = allocate_voxel(key);
        }
        
        if (idx >= 0) {
            voxel_pool_[idx].add_point(pt);
            voxel_pool_[idx].last_accessed = ++access_counter_;
        }
    }

    bool IVox::get_k_nearest(
        const PointType& pt,
        int k,
        double mas_dist,
        std::vector<PointType>& out_points
    ) {
        out_points.clear();
        const double max_dist_sq = mas_dist * mas_dist;
        const VoxelKey center_key(pt.x, pt.y, pt.z);

        // Max-heap stores pairs of (distance squared, PointType)
        // the point with the largest distance is at the top


        auto cmp = [](const std::pair<double, PointType>& a, const std::pair<double, PointType>& b) {
            return a.first < b.first; // max-heap
        };
        std::priority_queue<std::pair<double, PointType>, std::vector<std::pair<double, PointType>>, decltype(cmp)> knn_queue(cmp);

        // stencil traversal: 27 surrounding voxels (-1, 0, 1)
        for (int32_t dx = -1; dx <= 1; ++dx){
            for (int32_t dy = -1; dy <= 1; ++dy){
                for (int32_t dz = -1; dz <= 1; ++dz){
                    VoxelKey neighbor_key;
                    neighbor_key.x = center_key.x + dx;
                    neighbor_key.y = center_key.y + dy;
                    neighbor_key.z = center_key.z + dz;

                    int32_t idx = find_voxel_index(neighbor_key);
                    if (idx == -1) continue;

                    const Voxel& v = voxel_pool_[idx];
                    for (uint32_t p = 0; p < v.size; ++p){
                        const PointType& candidate = v.points[p];
                        const double d2 = (candidate.x - pt.x) * (candidate.x - pt.x) +
                                          (candidate.y - pt.y) * (candidate.y - pt.y) +
                                          (candidate.z - pt.z) * (candidate.z - pt.z);
                        if (d2 <= max_dist_sq) {
                            if (static_cast<int>(knn_queue.size()) < k) {
                                knn_queue.emplace(d2, candidate);
                            } else if (d2 < knn_queue.top().first) {
                                knn_queue.pop();
                                knn_queue.emplace(d2, candidate);
                            }
                        }
                    }
                }
            }
        }
        if (static_cast<int>(knn_queue.size()) < k) {
            return false; // Not enough neighbors found
        }

        out_points.reserve(k);
        while (!knn_queue.empty()){
            out_points.push_back(knn_queue.top().second);
            knn_queue.pop();
        }
        return true;
    }
}