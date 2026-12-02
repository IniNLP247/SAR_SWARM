#pragma once

#include <sar_spp_lio/common.hpp>
#include <cstdint>
#include <cmath>
#include <vector>
#include <algorithm>

namespace sar_spp_lio {

// Capacity & memory bounds (compile-time)
constexpr size_t IVOX_HASH_CAPACITY     = 1048576; // 2^20 buckets (4.19 MB index)
constexpr size_t IVOX_HASH_MASK         = IVOX_HASH_CAPACITY - 1; // 0x000FFFFF    
constexpr size_t IVOX_POOL_CAPACITY     = 32768;   // 2^15 voxels (around 51 MB pool)
constexpr size_t MAX_POINTS_PER_VOXEL   = 32;      // 32 points per voxel (around 6.5 MB pool)
constexpr size_t MAX_POINTS_MASK        = MAX_POINTS_PER_VOXEL - 1; // 0x0000001F
constexpr size_t MAX_PROBE_DEPTH        = 8; // 8 probes per hash bucket (around 0.5 MB pool)

// Spatial Resolution (Tuned for Livox MID360 point density)
constexpr double VOXEL_RESOLUTION       = 0.5; // 50M voxel resolution
constexpr double INVERSE_RESOLUTION     = 1.0 / VOXEL_RESOLUTION;


struct VoxelKey {
    int32_t x{0}, y{0}, z{0};

    VoxelKey() = default;
    VoxelKey(double px, double py, double pz) {
        x = static_cast<int32_t>(std::floor(px * INVERSE_RESOLUTION));
        y = static_cast<int32_t>(std::floor(py * INVERSE_RESOLUTION));
        z = static_cast<int32_t>(std::floor(pz * INVERSE_RESOLUTION));
    }

    bool operator==(const VoxelKey& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};


struct Voxel {
    VoxelKey key;
    PointType points[MAX_POINTS_PER_VOXEL];
    uint32_t size{0};
    uint32_t head{0};
    uint64_t last_accessed{0};

    void add_point(const PointType& pt) {
        points[head] = pt;
        head = (head + 1) & MAX_POINTS_MASK; // Circular buffer
        if (size < MAX_POINTS_PER_VOXEL) {
            ++size;
        }
    }
};


struct SpatialHash {
    size_t operator()(const VoxelKey& key) const {
        // high-entropy 64-bit primes
        constexpr size_t p1 = 73856093;
        constexpr size_t p2 = 19349669;
        constexpr size_t p3 = 83492791;

        size_t hash = (static_cast<size_t>(key.x) * p1) ^
                      (static_cast<size_t>(key.y) * p2) ^
                      (static_cast<size_t>(key.z) * p3);

        return hash & IVOX_HASH_MASK; // Ensure within capacity
    }
};


class IVox {
    public:
        IVox();
        ~IVox() = default;

        // Disallow copy to prevent accidental 55MB memcpy
        IVox(const IVox&) = delete;
        IVox& operator=(const IVox&) = delete;

        /**
         * @brief Insert a point into the spatial voxel pool (O(1)).
         */
        void add_point(const PointType& pt);

        /**
         * @brief 27-neighborhood search: finds the K closest points within max_dist.
         * @return True if at least k neighbors were successfully found.
         */
        bool get_k_nearest(
            const PointType& pt,
            int k,
            double max_dist,
            std::vector<PointType>& out_points
        );

        /**
         * @brief Clears the hash table and resets the voxel pool without deallocating RAM.
         */
        void clear();

        size_t active_voxels() const { return pool_size_; }

    private:
        int32_t find_voxel_index(const VoxelKey& key) const;
        int32_t allocate_voxel(const VoxelKey& key);

        // 4.19MB Indirection table: hash_dx -> pool_idx
        std::vector<int32_t> hash_table_;
        // 51MB contiguous voxel buffer
        std::vector<Voxel> voxel_pool_;
        uint32_t pool_size_{0};

        SpatialHash hasher_;
        uint64_t access_counter_{0}; // For LRU eviction
};



} // namespace sar_spp_lio