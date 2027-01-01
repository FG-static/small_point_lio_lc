#ifndef SMALL_POINT_LIO_MAP_TOOLS__TSDF_BLOCK_HASH_HPP_
#define SMALL_POINT_LIO_MAP_TOOLS__TSDF_BLOCK_HASH_HPP_

#include <array>
#include <cstddef>
#include <unordered_map>
#include <utility>

namespace small_point_lio_map_tools {

// 以 odom 原点为网格原点。每个轴的索引 i 覆盖 [i*r, (i+1)*r)，r 是体素边长。
struct VoxelKey {
    int x;
    int y;
    int z;
    bool operator==(const VoxelKey & other) const noexcept;
};

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey & key) const noexcept;
};

// 一个体素里融合后的截断有符号距离。distance > 0 表示中心在表面前方。
struct TsdfVoxel {
    float distance{0.0F};
    float weight{0.0F};
};

// 一块里每条边有 8 个体素，整块共 8*8*8 = 512 个。
constexpr int kTsdfBlockSide = 8;
constexpr int kTsdfBlockVolume = kTsdfBlockSide * kTsdfBlockSide * kTsdfBlockSide;

struct BlockKey {
    int x;
    int y;
    int z;
    bool operator==(const BlockKey & other) const noexcept {
        
        return x == other.x && y == other.y && z == other.z;
    }
};

struct BlockKeyHash {
    std::size_t operator()(const BlockKey & key) const noexcept {
        
        std::size_t h = static_cast<std::size_t>(key.x) * 7385603u;
        h ^= static_cast<std::size_t>(key.y) * 19349663u;
        h ^= static_cast<std::size_t>(key.z) * 83492791u;
        return h;
    }
};

// 负数也向下取整。体素 -1 属于块 -1，局部坐标 7；不能用朝 0 截断的整数除法。
inline int floorDiv(int value, int divisor) {
    
    int quotient = value / divisor;
    const int remainder = value % divisor;
    if (remainder < 0) --quotient;
    return quotient;
}

inline BlockKey blockKeyOf(const VoxelKey & voxel) {
    
    // 全局体素坐标 -> 所属块坐标：逐轴向下取整除以块边长。
    return {
        floorDiv(voxel.x, kTsdfBlockSide),
        floorDiv(voxel.y, kTsdfBlockSide),
        floorDiv(voxel.z, kTsdfBlockSide)};
}

inline int localIndexOf(int voxel_index, int block_index) {
    
    // 全局体素坐标 -> 块内局部坐标，范围 [0, kTsdfBlockSide)。
    return voxel_index - block_index * kTsdfBlockSide;
}

inline int linearIndex(int local_x, int local_y, int local_z) {
    
    // 块内三维局部坐标 -> 一维数组下标，范围 [0, 512)。
    return local_x + kTsdfBlockSide * (local_y + kTsdfBlockSide * local_z);
}

struct TsdfBlock {
    std::array<TsdfVoxel, kTsdfBlockVolume> voxels{};
    // 与 voxels 共用下标。true 表示该位置曾被 touch()，实际观测还要看 weight。
    std::array<bool, kTsdfBlockVolume> occupied{};
};

// 用块坐标做哈希。访问某个格子时，先找到它所属的块，再改块内对应体素。
class TsdfBlockHash {
public:
    TsdfVoxel & touch(const VoxelKey & key) {
        
        const BlockKey block = blockKeyOf(key);
        TsdfBlock & data = blocks_[block];
        const int index = indexInBlock(key, block);
        if (!data.occupied[index]) {
            
            data.occupied[index] = true;
            ++voxel_count_;
        }
        return data.voxels[index];
    }

    // 以全局体素索引查询邻居。即使当前格在块的最右侧，x+1 也会自动定位到下一块。
    // 查询缺失位置时不能调用 touch()，否则会边遍历边创建空块，甚至使迭代器失效。
    [[nodiscard]] const TsdfVoxel * find(const VoxelKey & key) const {
        
        const BlockKey block = blockKeyOf(key);
        const auto it = blocks_.find(block);
        if (it == blocks_.end()) return nullptr;

        const TsdfBlock & data = it->second;
        const int index = indexInBlock(key, block);
        return data.occupied[index] ? &data.voxels[index] : nullptr;
    }

    [[nodiscard]] std::size_t blockCount() const { return blocks_.size(); }
    [[nodiscard]] std::size_t voxelCount() const { return voxel_count_; }

    template <typename Fn>
    void forEachVoxel(Fn && fn) const {
        
        for (const auto & entry : blocks_) {
            
            const BlockKey & block = entry.first;
            const TsdfBlock & data = entry.second;
            for (int local_z = 0; local_z < kTsdfBlockSide; ++local_z) {
                
                for (int local_y = 0; local_y < kTsdfBlockSide; ++local_y) {
                    
                    for (int local_x = 0; local_x < kTsdfBlockSide; ++local_x) {
                        
                        const int index = linearIndex(local_x, local_y, local_z);
                        if (!data.occupied[index]) continue;
                        const TsdfVoxel & voxel = data.voxels[index];
                        const VoxelKey key{
                            block.x * kTsdfBlockSide + local_x,
                            block.y * kTsdfBlockSide + local_y,
                            block.z * kTsdfBlockSide + local_z};
                        fn(key, voxel);
                    }
                }
            }
        }
    }

private:
    // 读写共用同一个地址计算，把全局坐标转换成块内数组下标。
    static int indexInBlock(const VoxelKey & key, const BlockKey & block) {
        return linearIndex(
            localIndexOf(key.x, block.x),
            localIndexOf(key.y, block.y),
            localIndexOf(key.z, block.z));
    }

    std::unordered_map<BlockKey, TsdfBlock, BlockKeyHash> blocks_;
    std::size_t voxel_count_{0};
};

}  // namespace small_point_lio_map_tools

#endif  // SMALL_POINT_LIO_MAP_TOOLS__TSDF_BLOCK_HASH_HPP_
