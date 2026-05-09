/**
 * ROG-Map Terrain Adapter Node
 * Replaces terrain_analysis / terrain_analysis_ext by publishing
 * occupancy data from ROG-Map as PointCloud2 on terrain_map / terrain_map_ext.
 *
 * Output format is compatible with pb_nav2_costmap_2d::IntensityVoxelLayer.
 * OCCUPIED cells → intensity = 1.0 (obstacle mark)
 * KNOWN_FREE cells → intensity = 0.0 (obstacle clear)
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>

#include <rog_map/prob_map.h>

using namespace rog_map;

class ROGTerrainAdapter : public rclcpp::Node {
public:
    ROGTerrainAdapter() : Node("rog_terrain_adapter") {
        // --- Declare all parameters (these must match the YAML file) ---
        declare_parameter<double>("scanVoxelSize", 0.1);
        declare_parameter<double>("decayTime", 0.2);
        declare_parameter<double>("noDecayDis", 0.0);
        declare_parameter<double>("clearingDis", 20.0);
        declare_parameter<bool>("useSorting", true);
        declare_parameter<double>("quantileZ", 0.2);
        declare_parameter<double>("vehicleHeight", 1.0);
        declare_parameter<int>("voxelPointUpdateThre", 100);
        declare_parameter<double>("voxelTimeUpdateThre", 2.0);
        declare_parameter<double>("lowerBoundZ", -1.5);
        declare_parameter<double>("upperBoundZ", 0.5);
        declare_parameter<double>("disRatioZ", 0.2);
        declare_parameter<bool>("checkTerrainConn", false);
        declare_parameter<double>("terrainUnderVehicle", -0.75);
        declare_parameter<double>("terrainConnThre", 0.5);
        declare_parameter<double>("ceilingFilteringThre", 2.0);
        declare_parameter<double>("localTerrainMapRadius", 4.0);
        // use_sim_time is typically declared by launch
        declare_parameter<bool>("use_sim_time", true);

        // ROG-Map specific params
        declare_parameter<double>("rog_map.resolution", 0.1);
        declare_parameter<double>("rog_map.inflation_resolution", 0.1);
        declare_parameter<int>("rog_map.inflation_step", 1);
        declare_parameter<std::vector<double>>(
            "rog_map.map_size",
            std::vector<double>{10.0, 10.0, 2.0});
        declare_parameter<bool>("rog_map.map_sliding.enable", true);
        declare_parameter<double>("rog_map.map_sliding.threshold", -1.0);
        declare_parameter<std::vector<double>>(
            "rog_map.fix_map_origin",
            std::vector<double>{0.0, 0.0, 0.0});
        declare_parameter<bool>("rog_map.raycasting.enable", true);
        declare_parameter<std::vector<double>>(
            "rog_map.raycasting.ray_range",
            std::vector<double>{0.3, 10.0});
        declare_parameter<std::vector<double>>(
            "rog_map.raycasting.local_update_box",
            std::vector<double>{10.0, 10.0, 2.0});
        declare_parameter<int>("rog_map.point_filt_num", 1);
        declare_parameter<int>("rog_map.raycasting.batch_update_size", 1);
        declare_parameter<double>("rog_map.visualization.time_rate", 0.0);
        declare_parameter<int>("rog_map.visualization.frame_rate", 0);
        declare_parameter<bool>("rog_map.esdf.enable", false);
        declare_parameter<bool>("rog_map.frontier_extraction_en", false);
        declare_parameter<bool>("rog_map.visualization.enable", false);

        // Load ROG-Map config
        if (!cfg_.initFromROS2(shared_from_this(), "rog_map")) {
            RCLCPP_ERROR(get_logger(), "Failed to init ROG config!");
            rclcpp::shutdown();
            return;
        }

        // Init ProbMap
        prob_map_ = std::make_shared<ProbMap>();
        prob_map_->initSlidingMap(
            cfg_.half_map_size_i, cfg_.resolution,
            cfg_.map_sliding_en, cfg_.map_sliding_thresh,
            cfg_.fix_map_origin);
        prob_map_->initProbMap();

        // Publishers — match terrain_analysis topic names
        pub_terrain_map_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "terrain_map", rclcpp::SensorDataQoS());
        pub_terrain_map_ext_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "terrain_map_ext", rclcpp::SensorDataQoS());

        // Subscribers
        using std::placeholders::_1;
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "lidar_odometry", rclcpp::SensorDataQoS(),
            std::bind(&ROGTerrainAdapter::odomCallback, this, _1));
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "registered_scan", rclcpp::SensorDataQoS(),
            std::bind(&ROGTerrainAdapter::cloudCallback, this, _1));

        // Processing timer — 50 Hz (20ms), adjustable
        double proc_rate = 50.0;
        proc_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / proc_rate)),
            std::bind(&ROGTerrainAdapter::processCallback, this));

        RCLCPP_INFO(get_logger(),
                    "ROG Terrain Adapter initialized. "
                    "Resolution: %.3f, Map: [%.1f x %.1f x %.1f] m",
                    cfg_.resolution,
                    cfg_.map_size_d.x(), cfg_.map_size_d.y(),
                    cfg_.map_size_d.z());
    }

private:
    Config cfg_;
    ProbMap::Ptr prob_map_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_terrain_map_, pub_terrain_map_ext_;
    rclcpp::TimerBase::SharedPtr proc_timer_;

    Pose current_pose_;
    bool pose_received_{false};
    bool cloud_received_{false};
    PointCloud current_cloud_;
    std::mutex data_mutex_;

    void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_pose_.first = Vec3f(msg->pose.pose.position.x,
                                    msg->pose.pose.position.y,
                                    msg->pose.pose.position.z);
        current_pose_.second =
            Eigen::Quaterniond(msg->pose.pose.orientation.w,
                               msg->pose.pose.orientation.x,
                               msg->pose.pose.orientation.y,
                               msg->pose.pose.orientation.z);
        pose_received_ = true;
    }

    void cloudCallback(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        pcl::fromROSMsg(*msg, current_cloud_);
        cloud_received_ = true;
    }

    void processCallback() {
        if (!pose_received_ || !cloud_received_) return;

        Pose pose;
        PointCloud cloud;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            pose = current_pose_;
            cloud = current_cloud_;
            cloud_received_ = false;
        }

        // Update ROG probabilistic map
        prob_map_->updateProbMap(cloud, pose);

        // --- Publish terrain_map (local, for local costmap) ---
        publishTerrainMap(pub_terrain_map_, "odom",
                          cfg_.raycast_range_max * 0.7);

        // --- Publish terrain_map_ext (global, for global costmap) ---
        publishTerrainMap(pub_terrain_map_ext_, "odom",
                          cfg_.raycast_range_max);
    }

    void publishTerrainMap(
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub,
        const std::string &frame_id,
        double range) {
        if (pub->get_subscription_count() == 0) return;

        Vec3f odom = Vec3f(current_pose_.first.x(),
                           current_pose_.first.y(),
                           current_pose_.first.z());

        Vec3f box_min = odom - Vec3f(range, range, range);
        Vec3f box_max = odom + Vec3f(range, range, range);

        // Clamp to local map bounds
        Vec3f map_min, map_max;
        prob_map_->boundBoxByLocalMap(map_min, map_max);
        box_min = box_min.cwiseMax(map_min);
        box_max = box_max.cwiseMin(map_max);

        // Get occupied cells
        vec_E<Vec3f> occ_points;
        prob_map_->boxSearch(box_min, box_max, GridType::OCCUPIED,
                             occ_points);

        // Get known-free cells for clearing
        vec_E<Vec3f> free_points;
        prob_map_->boxSearch(box_min, box_max, GridType::KNOWN_FREE,
                             free_points);

        // Build output point cloud
        pcl::PointCloud<pcl::PointXYZI> out_cloud;
        out_cloud.reserve(occ_points.size() + free_points.size());

        // Occupied → intensity 1.0 (triggers obstacle marking)
        for (const auto &p : occ_points) {
            pcl::PointXYZI pt;
            pt.x = p.x();
            pt.y = p.y();
            pt.z = p.z();
            pt.intensity = 1.0f;
            out_cloud.push_back(pt);
        }

        // Known free → intensity 0.0 (triggers obstacle clearing)
        // Only include points within clearing range to limit size
        double clear_range = range * 0.5;
        for (const auto &p : free_points) {
            if ((Vec3f(p.x(), p.y(), p.z()) - odom).norm() > clear_range)
                continue;
            pcl::PointXYZI pt;
            pt.x = p.x();
            pt.y = p.y();
            pt.z = p.z();
            pt.intensity = 0.0f;
            out_cloud.push_back(pt);
        }

        if (out_cloud.empty()) return;

        // Downsample for efficiency
        pcl::VoxelGrid<pcl::PointXYZI> voxel_filter;
        voxel_filter.setLeafSize(cfg_.resolution, cfg_.resolution,
                                 cfg_.resolution);
        pcl::PointCloud<pcl::PointXYZI> filtered;
        voxel_filter.setInputCloud(out_cloud.makeShared());
        voxel_filter.filter(filtered);

        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(filtered, msg);
        msg.header.frame_id = frame_id;
        msg.header.stamp = get_clock()->now();
        pub->publish(msg);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ROGTerrainAdapter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
