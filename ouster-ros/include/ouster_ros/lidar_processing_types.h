/**
 * @file lidar_processing_types.h
 * @brief Common types and structures for lidar processing
 */

#pragma once

#include <array>
#include <vector>

namespace ouster_ros {

// Point cloud processing types
typedef std::array<float, 3> LidarPoint;
typedef std::vector<LidarPoint> LidarPointCloud;
typedef std::vector<std::vector<LidarPoint>> LidarGrid;

struct LidarBox {
    double x_min;
    double x_max;
    double y_min;
    double y_max;
    double z_min;
    double z_max;
};

struct LidarViewBounds {
    LidarBox outer_box;
    LidarBox inner_box;
};

struct LidarRansacParams {
    int maxIterations;
    float distanceThreshold;
    float groundPlaneHeightTolerance;
};

struct LidarClusterParams {
    float clusterTolerance;
    int minClusterSize;
    int maxClusterSize;
};

struct LidarConeFilterParams {
    float cone_height;
    float cone_radius;
    float big_cone_height;
    float big_cone_radius;
    float mse_threshold;
    float lin_threshold;
    float IOUThreshold;
};

}  // namespace ouster_ros
