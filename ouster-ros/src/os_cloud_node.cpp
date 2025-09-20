/**
 * Copyright (c) 2018-2023, Ouster, Inc.
 * All rights reserved.
 *
 * @file os_cloud_node.cpp
 * @brief A node to publish point clouds and imu topics
 */

// prevent clang-format from altering the location of "ouster_ros/os_ros.h", the
// header file needs to be the first include due to PCL_NO_PRECOMPILE flag
// clang-format off
#include "ouster_ros/os_ros.h"
// clang-format on

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <optional>

#include "ouster_sensor_msgs/msg/packet_msg.hpp"
#include "ouster_ros/os_processing_node_base.h"
#include "ouster_ros/visibility_control.h"

#include "os_static_transforms_broadcaster.h"
#include "imu_packet_handler.h"
#include "lidar_packet_handler.h"
#include "point_cloud_processor.h"
#include "laser_scan_processor.h"
#include "point_cloud_processor_factory.h"

// Lidar processing includes
#include "../../perception/include/filter.hpp"
#include "../../perception/include/clusterer.hpp"
#include "../../perception/include/cone_filter.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <utfr_msgs/msg/heartbeat.hpp>
#include <utfr_common/topics.hpp>

namespace ouster_ros {

namespace sensor = ouster::sensor;
using ouster_sensor_msgs::msg::PacketMsg;

class OusterCloud : public OusterProcessingNodeBase {
   public:
    OUSTER_ROS_PUBLIC
    explicit OusterCloud(const rclcpp::NodeOptions& options)
        : OusterProcessingNodeBase("os_cloud", options), tf_bcast(this) {
        on_init();
    }

   private:
    bool is_arg_set(const std::string& arg) {
        return arg.find_first_not_of(' ') != std::string::npos;
    }

    void on_init() {
        declare_parameters();
        tf_bcast.parse_parameters();
        create_metadata_subscriber(
            [this](const auto& msg) { metadata_handler(msg); });
        
        // Initialize lidar processing
        init_lidar_processing();
        
        RCLCPP_INFO(get_logger(), "OusterCloud: node initialized!");
    }

    void declare_parameters() {
        tf_bcast.declare_parameters();
        declare_parameter("timestamp_mode", "");
        declare_parameter("ptp_utc_tai_offset", -37.0);
        declare_parameter("proc_mask", "IMU|PCL|SCAN");
        declare_parameter("use_system_default_qos", false);
        declare_parameter("scan_ring", 0);
        declare_parameter("point_type", "original");
        
        // Lidar processing parameters
        declare_parameter("enable_lidar_processing", false);
        declare_parameter("lidar_processing.visualize", false);
        declare_parameter("lidar_processing.debug", false);
        declare_parameter("lidar_processing.lidar_frame", "os_sensor");
        
        // View filter parameters
        declare_parameter("lidar_processing.view_filter.outer_box.xmin", -10.0);
        declare_parameter("lidar_processing.view_filter.outer_box.xmax", 10.0);
        declare_parameter("lidar_processing.view_filter.outer_box.ymin", -10.0);
        declare_parameter("lidar_processing.view_filter.outer_box.ymax", 10.0);
        declare_parameter("lidar_processing.view_filter.outer_box.zmin", -2.0);
        declare_parameter("lidar_processing.view_filter.outer_box.zmax", 2.0);
        declare_parameter("lidar_processing.view_filter.inner_box.xmin", -0.5);
        declare_parameter("lidar_processing.view_filter.inner_box.xmax", 0.5);
        declare_parameter("lidar_processing.view_filter.inner_box.ymin", -0.5);
        declare_parameter("lidar_processing.view_filter.inner_box.ymax", 0.5);
        declare_parameter("lidar_processing.view_filter.grid_size_x", 100);
        declare_parameter("lidar_processing.view_filter.grid_size_y", 100);
        
        // Ground RANSAC parameters
        declare_parameter("lidar_processing.ground_ransac.max_iterations", 100);
        declare_parameter("lidar_processing.ground_ransac.distance_threshold", 0.05);
        declare_parameter("lidar_processing.ground_ransac.ground_plane_height_tolerance", 0.5);
        
        // Clustering parameters
        declare_parameter("lidar_processing.clustering.cluster_tolerance", 0.5);
        declare_parameter("lidar_processing.clustering.min_cluster_size", 10);
        declare_parameter("lidar_processing.clustering.max_cluster_size", 1000);
        declare_parameter("lidar_processing.clustering.reconstruct_radius", 0.7);
        
        // Cone filter parameters
        declare_parameter("lidar_processing.cone_filter.cone_height", 0.3);
        declare_parameter("lidar_processing.cone_filter.cone_radius", 0.15);
        declare_parameter("lidar_processing.cone_filter.big_cone_height", 0.5);
        declare_parameter("lidar_processing.cone_filter.big_cone_radius", 0.25);
        declare_parameter("lidar_processing.cone_filter.mse_threshold", 0.01);
        declare_parameter("lidar_processing.cone_filter.lin_threshold", 0.01);
        declare_parameter("lidar_processing.cone_filter.IOUThreshold", 0.5);
    }

    void metadata_handler(
        const std_msgs::msg::String::ConstSharedPtr& metadata_msg) {
        RCLCPP_INFO(get_logger(),
                    "OusterCloud: retrieved new sensor metadata!");
        info = sensor::parse_metadata(metadata_msg->data);
        tf_bcast.broadcast_transforms(info);
        create_publishers_subscriptions(info);
    }

    void create_publishers_subscriptions(const sensor::sensor_info& info) {
        auto timestamp_mode = get_parameter("timestamp_mode").as_string();
        auto ptp_utc_tai_offset =
            get_parameter("ptp_utc_tai_offset").as_double();

        bool use_system_default_qos =
            get_parameter("use_system_default_qos").as_bool();
        rclcpp::QoS system_default_qos = rclcpp::SystemDefaultsQoS();
        rclcpp::QoS sensor_data_qos = rclcpp::SensorDataQoS();
        auto selected_qos =
            use_system_default_qos ? system_default_qos : sensor_data_qos;

        auto proc_mask = get_parameter("proc_mask").as_string();
        auto tokens = impl::parse_tokens(proc_mask, '|');

        if (impl::check_token(tokens, "IMU")) {
            imu_pub =
                create_publisher<sensor_msgs::msg::Imu>("imu", selected_qos);
            imu_packet_handler = ImuPacketHandler::create_handler(
                info, tf_bcast.imu_frame_id(), timestamp_mode,
                static_cast<int64_t>(ptp_utc_tai_offset * 1e+9));
            imu_packet_sub = create_subscription<PacketMsg>(
                "imu_packets", selected_qos,
                [this](const PacketMsg::ConstSharedPtr msg) {
                    auto imu_msg = imu_packet_handler(msg->buf.data());
                    imu_pub->publish(imu_msg);
                });
        }

        int num_returns = get_n_returns(info);

        std::vector<LidarScanProcessor> processors;
        if (impl::check_token(tokens, "PCL")) {
            lidar_pubs.resize(num_returns);
            for (int i = 0; i < num_returns; ++i) {
                lidar_pubs[i] = create_publisher<sensor_msgs::msg::PointCloud2>(
                    topic_for_return("points", i), selected_qos);
            }

            auto point_type = get_parameter("point_type").as_string();
            processors.push_back(
                PointCloudProcessorFactory::create_point_cloud_processor(point_type, info,
                    tf_bcast.point_cloud_frame_id(), tf_bcast.apply_lidar_to_sensor_transform(),
                    [this](PointCloudProcessor_OutputType msgs) {
                        for (size_t i = 0; i < msgs.size(); ++i) {
                            // Publish original point cloud (existing functionality)
                            lidar_pubs[i]->publish(*msgs[i]);
                            
                            // Process lidar data for cone detection (new functionality)
                            process_lidar_data(msgs[i]);
                        }
                    }
                )
            );

            // warn about profile incompatibility
            if (PointCloudProcessorFactory::point_type_requires_intensity(point_type) &&
                !PointCloudProcessorFactory::profile_has_intensity(info.format.udp_profile_lidar)) {
                RCLCPP_WARN_STREAM(
                    get_logger(),
                    "selected point type '" << point_type
                    << "' is not compatible with the udp profile: "
                    << to_string(info.format.udp_profile_lidar));
            }
        }

        if (impl::check_token(tokens, "SCAN")) {
            scan_pubs.resize(num_returns);
            for (int i = 0; i < num_returns; ++i) {
                scan_pubs[i] = create_publisher<sensor_msgs::msg::LaserScan>(
                    topic_for_return("scan", i), selected_qos);
            }
            // TODO: avoid this duplication in os_cloud_node
            int beams_count = static_cast<int>(get_beams_count(info));
            int scan_ring = get_parameter("scan_ring").as_int();
            scan_ring = std::min(std::max(scan_ring, 0), beams_count - 1);
            if (scan_ring != get_parameter("scan_ring").as_int()) {
                RCLCPP_WARN_STREAM(get_logger(),
                    "scan ring is set to a value that exceeds available range"
                    "please choose a value between [0, " << beams_count << "], "
                    "ring value clamped to: " << scan_ring);
            }

            processors.push_back(LaserScanProcessor::create(
                info, tf_bcast.lidar_frame_id(), scan_ring,
                [this](LaserScanProcessor::OutputType msgs) {
                    for (size_t i = 0; i < msgs.size(); ++i) scan_pubs[i]->publish(*msgs[i]);
                }));
        }

        if (impl::check_token(tokens, "PCL") || impl::check_token(tokens, "SCAN")) {
            lidar_packet_handler = LidarPacketHandler::create_handler(
                info, processors, timestamp_mode,
                static_cast<int64_t>(ptp_utc_tai_offset * 1e+9));
            lidar_packet_sub = create_subscription<PacketMsg>(
                "lidar_packets", selected_qos,
                [this](const PacketMsg::ConstSharedPtr msg) {
                    lidar_packet_handler(msg->buf.data());
                });
        }
    }

    void init_lidar_processing() {
        // Get parameters
        enable_lidar_processing_ = get_parameter("enable_lidar_processing").as_bool();
        visualize_ = get_parameter("lidar_processing.visualize").as_bool();
        debug_ = get_parameter("lidar_processing.debug").as_bool();
        lidar_frame_ = get_parameter("lidar_processing.lidar_frame").as_string();
        
        if (!enable_lidar_processing_) {
            return;
        }
        
        // Initialize TF2 components
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        
        // Initialize processing components
        init_lidar_filter();
        init_lidar_clusterer();
        init_lidar_cone_filter();
        
        // Initialize publishers
        init_lidar_publishers();
        
        // Initialize heartbeat
        heartbeat_.status = utfr_msgs::msg::Heartbeat::READY;
        heartbeat_.update_rate = 33.33;
        
        RCLCPP_INFO(get_logger(), "Lidar processing initialized");
    }
    
    void init_lidar_filter() {
        // Get view filter parameters
        double outer_xmin = get_parameter("lidar_processing.view_filter.outer_box.xmin").as_double();
        double outer_xmax = get_parameter("lidar_processing.view_filter.outer_box.xmax").as_double();
        double outer_ymin = get_parameter("lidar_processing.view_filter.outer_box.ymin").as_double();
        double outer_ymax = get_parameter("lidar_processing.view_filter.outer_box.ymax").as_double();
        double outer_zmin = get_parameter("lidar_processing.view_filter.outer_box.zmin").as_double();
        double outer_zmax = get_parameter("lidar_processing.view_filter.outer_box.zmax").as_double();
        
        double inner_xmin = get_parameter("lidar_processing.view_filter.inner_box.xmin").as_double();
        double inner_xmax = get_parameter("lidar_processing.view_filter.inner_box.xmax").as_double();
        double inner_ymin = get_parameter("lidar_processing.view_filter.inner_box.ymin").as_double();
        double inner_ymax = get_parameter("lidar_processing.view_filter.inner_box.ymax").as_double();
        
        int grid_size_x = get_parameter("lidar_processing.view_filter.grid_size_x").as_int();
        int grid_size_y = get_parameter("lidar_processing.view_filter.grid_size_y").as_int();
        
        ViewBounds bounds = {
            {outer_xmin, outer_xmax, outer_ymin, outer_ymax, outer_zmin, outer_zmax},
            {inner_xmin, inner_xmax, inner_ymin, inner_ymax, 0.0, 0.0}
        };
        
        lidar_filter_ = std::make_unique<Filter>(bounds, grid_size_x, grid_size_y);
    }
    
    void init_lidar_clusterer() {
        // Get RANSAC parameters
        int max_iterations = get_parameter("lidar_processing.ground_ransac.max_iterations").as_int();
        double distance_threshold = get_parameter("lidar_processing.ground_ransac.distance_threshold").as_double();
        double ground_plane_height_tolerance = get_parameter("lidar_processing.ground_ransac.ground_plane_height_tolerance").as_double();
        
        // Get clustering parameters
        double cluster_tolerance = get_parameter("lidar_processing.clustering.cluster_tolerance").as_double();
        int min_cluster_size = get_parameter("lidar_processing.clustering.min_cluster_size").as_int();
        int max_cluster_size = get_parameter("lidar_processing.clustering.max_cluster_size").as_int();
        double reconstruct_radius = get_parameter("lidar_processing.clustering.reconstruct_radius").as_double();
        
        RansacParams ransac_params = {
            max_iterations,
            static_cast<float>(distance_threshold),
            static_cast<float>(ground_plane_height_tolerance)
        };
        
        ClusterParams cluster_params = {
            static_cast<float>(cluster_tolerance),
            min_cluster_size,
            max_cluster_size
        };
        
        lidar_clusterer_ = std::make_unique<Clusterer>(ransac_params, cluster_params, static_cast<float>(reconstruct_radius));
    }
    
    void init_lidar_cone_filter() {
        // Get cone filter parameters
        double cone_height = get_parameter("lidar_processing.cone_filter.cone_height").as_double();
        double cone_radius = get_parameter("lidar_processing.cone_filter.cone_radius").as_double();
        double big_cone_height = get_parameter("lidar_processing.cone_filter.big_cone_height").as_double();
        double big_cone_radius = get_parameter("lidar_processing.cone_filter.big_cone_radius").as_double();
        double mse_threshold = get_parameter("lidar_processing.cone_filter.mse_threshold").as_double();
        double lin_threshold = get_parameter("lidar_processing.cone_filter.lin_threshold").as_double();
        double IOUThreshold = get_parameter("lidar_processing.cone_filter.IOUThreshold").as_double();
        
        ConeLRFilterParams params = {
            static_cast<float>(cone_height),
            static_cast<float>(cone_radius),
            static_cast<float>(big_cone_height),
            static_cast<float>(big_cone_radius),
            static_cast<float>(mse_threshold),
            static_cast<float>(lin_threshold),
            static_cast<float>(IOUThreshold)
        };
        
        lidar_cone_filter_ = std::make_unique<ConeLRFilter>(params);
    }
    
    void init_lidar_publishers() {
        auto qos = rclcpp::SensorDataQoS();
        
        pub_filtered_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            topics::kFiltered, qos);
        pub_no_ground_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            topics::kNoGround, qos);
        pub_clustered_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            topics::kClustered, qos);
        pub_lidar_detected_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            topics::kDetected, qos);
        heartbeat_publisher_ = create_publisher<utfr_msgs::msg::Heartbeat>(
            topics::kLidarProcHeartbeat, qos);
    }

    // Lidar processing helper methods
    void process_lidar_data(const sensor_msgs::msg::PointCloud2::SharedPtr point_cloud_msg) {
        if (!enable_lidar_processing_) {
            return;
        }
        
        // Convert PointCloud2 to custom PointCloud format
        PointCloud filtered_cloud = filterAndConvertToCustomPointCloud(point_cloud_msg);
        
        if (filtered_cloud.empty()) {
            return;
        }
        
        // Apply processing pipeline (same as LidarProcNode::pointCloudCallback)
        Grid min_points_grid = lidar_filter_->ground_grid(filtered_cloud);
        
        if (visualize_) {
            publishPointCloud(filtered_cloud, pub_filtered_, point_cloud_msg->header.stamp);
        }
        
        // Clustering and reconstruction
        std::tuple<PointCloud, std::vector<PointCloud>> cluster_results =
            lidar_clusterer_->clean_and_cluster(filtered_cloud, min_points_grid);
        
        PointCloud no_ground_cloud = std::get<0>(cluster_results);
        std::vector<PointCloud> reconstructed_clusters = std::get<1>(cluster_results);
        
        if (reconstructed_clusters.empty()) {
            return;
        }
        
        if (visualize_) {
            publishPointCloud(no_ground_cloud, pub_no_ground_, point_cloud_msg->header.stamp);
            
            // Combine all clusters
            PointCloud combined_clusters;
            for (const auto& cluster : reconstructed_clusters) {
                for (const auto& point : cluster) {
                    combined_clusters.push_back(point);
                }
            }
            publishPointCloud(combined_clusters, pub_clustered_, point_cloud_msg->header.stamp);
        }
        
        // Filter clusters to find cones
        PointCloud cluster_centers = lidar_cone_filter_->filter_clusters(reconstructed_clusters);
        
        if (!cluster_centers.empty()) {
            publishPointCloud(cluster_centers, pub_lidar_detected_, point_cloud_msg->header.stamp);
        }
        
        // Publish heartbeat
        heartbeat_.status = utfr_msgs::msg::Heartbeat::ACTIVE;
        heartbeat_.header.stamp = point_cloud_msg->header.stamp;
        heartbeat_publisher_->publish(heartbeat_);
    }
    
    PointCloud filterAndConvertToCustomPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr &input) {
        PointCloud custom_cloud;
        custom_cloud.reserve(10000);
        
        // Get field offsets
        int x_offset = input->fields[0].offset;
        int y_offset = input->fields[1].offset;
        int z_offset = input->fields[2].offset;
        ViewBounds bound = lidar_filter_->getBounds();
        
        int data_size = input->height * input->row_step;
        for (uint32_t i = 0; i < data_size; i += input->point_step) {
            Point pt;
            pt[0] = *reinterpret_cast<const float *>(&input->data[i + x_offset]);
            pt[1] = *reinterpret_cast<const float *>(&input->data[i + y_offset]);
            pt[2] = *reinterpret_cast<const float *>(&input->data[i + z_offset]);
            
            if (debug_) {
                custom_cloud.push_back(pt);
            } else {
                // Check if point is within outer box
                if (pt[0] >= bound.outer_box.x_min && pt[0] <= bound.outer_box.x_max &&
                    pt[1] >= bound.outer_box.y_min && pt[1] <= bound.outer_box.y_max &&
                    pt[2] >= bound.outer_box.z_min && pt[2] <= bound.outer_box.z_max) {
                    // Check if point is outside inner box
                    if (!(pt[0] >= bound.inner_box.x_min && pt[0] <= bound.inner_box.x_max &&
                          pt[1] >= bound.inner_box.y_min && pt[1] <= bound.inner_box.y_max)) {
                        custom_cloud.push_back(pt);
                    }
                }
            }
        }
        return custom_cloud;
    }
    
    void publishPointCloud(const PointCloud &cloud, 
                          const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub,
                          std::optional<rclcpp::Time> stamp = {}) {
        sensor_msgs::msg::PointCloud2::SharedPtr output = convertToPointCloud2(cloud, lidar_frame_);
        
        sensor_msgs::msg::PointCloud2 output_tfed;
        
        if (lidar_frame_ == "ground") {
            output_tfed = *output;
        } else {
            geometry_msgs::msg::TransformStamped transform_stamped;
            try {
                transform_stamped = tf_buffer_->lookupTransform("ground", output->header.frame_id, tf2::TimePointZero);
            } catch (tf2::TransformException &ex) {
                RCLCPP_WARN(get_logger(), "Could not transform %s to ground frame: %s",
                            output->header.frame_id.c_str(), ex.what());
                return;
            }
            tf2::doTransform(*output, output_tfed, transform_stamped);
        }
        
        output_tfed.header.stamp = stamp.value_or(this->get_clock()->now());
        pub->publish(output_tfed);
    }
    
    sensor_msgs::msg::PointCloud2::SharedPtr convertToPointCloud2(const std::vector<std::array<float, 3>> &points,
                                                                 const std::string &frame_id) {
        sensor_msgs::msg::PointCloud2::SharedPtr output = std::make_shared<sensor_msgs::msg::PointCloud2>();
        output->header.frame_id = frame_id;
        output->height = 1;
        output->width = points.size();
        output->is_bigendian = false;
        output->is_dense = false;
        
        // Set up point fields
        output->fields.resize(3);
        output->fields[0].name = "x";
        output->fields[0].offset = 0;
        output->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
        output->fields[0].count = 1;
        
        output->fields[1].name = "y";
        output->fields[1].offset = 4;
        output->fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
        output->fields[1].count = 1;
        
        output->fields[2].name = "z";
        output->fields[2].offset = 8;
        output->fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
        output->fields[2].count = 1;
        
        output->point_step = 12;
        output->row_step = output->point_step * output->width;
        output->data.resize(output->row_step * output->height);
        
        // Fill data
        for (size_t i = 0; i < points.size(); ++i) {
            size_t offset = i * output->point_step;
            std::memcpy(&output->data[offset + 0], &points[i][0], sizeof(float));
            std::memcpy(&output->data[offset + 4], &points[i][1], sizeof(float));
            std::memcpy(&output->data[offset + 8], &points[i][2], sizeof(float));
        }
        
        return output;
    }

   private:
    rclcpp::Subscription<PacketMsg>::SharedPtr imu_packet_sub;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;

    rclcpp::Subscription<PacketMsg>::SharedPtr lidar_packet_sub;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr>
        lidar_pubs;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr>
        scan_pubs;

    OusterStaticTransformsBroadcaster<rclcpp::Node> tf_bcast;

    ImuPacketHandler::HandlerType imu_packet_handler;
    LidarPacketHandler::HandlerType lidar_packet_handler;

    // Lidar processing components
    std::unique_ptr<Filter> lidar_filter_;
    std::unique_ptr<Clusterer> lidar_clusterer_;
    std::unique_ptr<ConeLRFilter> lidar_cone_filter_;
    
    // TF2 components for lidar processing
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // Publishers for processed data
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_filtered_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_no_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_clustered_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lidar_detected_;
    rclcpp::Publisher<utfr_msgs::msg::Heartbeat>::SharedPtr heartbeat_publisher_;
    
    // Heartbeat message
    utfr_msgs::msg::Heartbeat heartbeat_;
    
    // Lidar processing parameters
    bool enable_lidar_processing_;
    bool visualize_;
    bool debug_;
    std::string lidar_frame_;
};

}  // namespace ouster_ros

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(ouster_ros::OusterCloud)
