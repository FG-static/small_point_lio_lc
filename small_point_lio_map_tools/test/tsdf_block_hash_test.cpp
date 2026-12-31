#include "small_point_lio_map_tools/tsdf_block_hash.hpp"

#include <gtest/gtest.h>

namespace small_point_lio_map_tools {
namespace {

TEST(TsdfBlockHash, NegativeVoxelUsesFloorBlockIndex) {
    EXPECT_EQ(floorDiv(-1, 8), -1);
    EXPECT_EQ(floorDiv(-8, 8), -1);
    EXPECT_EQ(floorDiv(-9, 8), -2);
    EXPECT_EQ(localIndexOf(-1, -1), 7);
    EXPECT_EQ(localIndexOf(-9, -2), 7);
}

TEST(TsdfBlockHash, NearbyVoxelsShareOneBlock) {
    TsdfBlockHash map;
    map.touch({0, 0, 0}).weight = 1.0F;
    map.touch({7, 7, 7}).weight = 1.0F;
    map.touch({8, 0, 0}).weight = 1.0F;

    EXPECT_EQ(map.blockCount(), 2u);
    EXPECT_EQ(map.voxelCount(), 3u);
}

TEST(TsdfBlockHash, NegativeVoxelsShareAndSplitBlocks) {
    TsdfBlockHash map;
    map.touch({-1, 0, 0}).weight = 1.0F;
    map.touch({-8, 0, 0}).weight = 1.0F;
    map.touch({-9, 0, 0}).weight = 1.0F;

    EXPECT_EQ(map.blockCount(), 2u);
    EXPECT_EQ(map.voxelCount(), 3u);

    int seen = 0;
    map.forEachVoxel([&](const VoxelKey & key, const TsdfVoxel &) {
        EXPECT_TRUE(key.x == -1 || key.x == -8 || key.x == -9);
        ++seen;
    });
    EXPECT_EQ(seen, 3);
}

TEST(TsdfBlockHash, TouchingSameVoxelDoesNotIncreaseCounts) {
    TsdfBlockHash map;
    TsdfVoxel & first = map.touch({1, 2, 3});
    first.distance = 0.1F;
    first.weight = 2.0F;
    map.touch({1, 2, 3}).weight = 2.0F;

    EXPECT_EQ(map.blockCount(), 1u);
    EXPECT_EQ(map.voxelCount(), 1u);

    int seen = 0;
    map.forEachVoxel([&](const VoxelKey & key, const TsdfVoxel & voxel) {
        EXPECT_EQ(key.x, 1);
        EXPECT_EQ(key.y, 2);
        EXPECT_EQ(key.z, 3);
        EXPECT_FLOAT_EQ(voxel.distance, 0.1F);
        ++seen;
    });
    EXPECT_EQ(seen, 1);
}

}  // namespace
}  // namespace small_point_lio_map_tools
