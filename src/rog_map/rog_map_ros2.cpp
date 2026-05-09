/**
 * ROG-Map ROS2 Wrapper Node
 * Ported from original ROS1 rog_map.cpp
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>

#include <rog_map/prob_map.h>

using namespace rog_map;

class ROGMapNode : public rclcpp::Node {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ROGMapNode() : Node("rog_map_node") {
        // Load config from ROS2 parameters
        if (!cfg_.initFromROS2(shared_from_this(), "rog_map")) {
            RCLCPP_ERROR(get_logger(), "Failed to load ROG-Map config!");
            rclcpp::shutdown();
            return;
        }

        // Initialize ProbMap
        prob_map_ = std::make_shared<ProbMap>();
        prob_map_->initSlidingMap(
            cfg_.half_map_size_i, cfg_.resolution,
            cfg_.map_sliding_en, cfg_.map_sliding_thresh,
            cfg_.fix_map_origin);
        prob_map_->initProbMap();

        // If load PCD, do it here
        if (cfg_.load_pcd_en) {
            RCLCPP_INFO(get_logger(),
                        "Loading pre-built map from PCD: %s",
                        cfg_.pcd_name.c_str());
            // Load PCD and insert into prob_map
            PointCloud pc;
            if (pcl::io::loadPCDFile<PclPoint>(cfg_.pcd_name, pc) == 0) {
                prob_map_->updateOccPointCloud(pc);
                RCLCPP_INFO(get_logger(),
                            "Loaded %zu points from PCD", pc.size());
            } else {
                RCLCPP_ERROR(get_logger(),
                             "Failed to load PCD: %s",
                             cfg_.pcd_name.c_str());
            }
        }

        // ROS2 subscribers
        using std::placeholders::_1;
        cb_.odom_sub = create_subscription<nav_msgs::msg::Odometry>(
            cfg_.odom_topic, rclcpp::SensorDataQoS(),
            std::bind(&ROGMapNode::odomCallback, this, _1));
        cb_.cloud_sub = create_subscription<sensor_msgs::msg::PointCloud2>(
            cfg_.cloud_topic, rclcpp::SensorDataQoS(),
            std::bind(&ROGMapNode::cloudCallback, this, _1));

        // Update timer (~100Hz)
        update_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&ROGMapNode::updateCallback, this));

        // Visualization (optional)
        if (cfg_.visualization_en) {
            occ_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                "rog_map/occupied", 1);
            if (cfg_.pub_unknown_map_en) {
                unknown_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                    "rog_map/unknown", 1);
            }
            mkr_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
                "rog_map/markers", 1);

            viz_timer_ = create_wall_timer(
                std::chrono::milliseconds(static_cast<int>(
                    1000.0 / (cfg_.viz_frame_rate > 0
                                  ? cfg_.viz_frame_rate : 5.0))),
                std::bind(&ROGMapNode::vizCallback, this));
        }

        tf_broadcaster_ =
            std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        RCLCPP_INFO(get_logger(),
                    "ROG-Map ROS2 node initialized. Resolution: %.3f, "
                    "Map size: [%.1f, %.1f, %.1f]",
                    cfg_.resolution,
                    cfg_.map_size_d.x(), cfg_.map_size_d.y(),
                    cfg_.map_size_d.z());
    }

    ProbMap::Ptr getProbMap() { return prob_map_; }
    const Config &getConfig() const { return cfg_; }

private:
    Config cfg_;
    ProbMap::Ptr prob_map_;

    struct CallbackData {
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
            cloud_sub;
        int unfinished_frame_cnt{0};
        Pose pc_pose;
        PointCloud pc;
        std::mutex update_lock;
    } cb_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        occ_pub_, unknown_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mkr_pub_;
    rclcpp::TimerBase::SharedPtr viz_timer_, update_timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    nav_msgs::msg::Odometry last_odom_;
    bool odom_received_{false};

    void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg) {
        cb_.pc_pose.first =
            Vec3f(msg->pose.pose.position.x,
                  msg->pose.pose.position.y,
                  msg->pose.pose.position.z);
        cb_.pc_pose.second =
            Eigen::Quaterniond(msg->pose.pose.orientation.w,
                               msg->pose.pose.orientation.x,
                               msg->pose.pose.orientation.y,
                               msg->pose.pose.orientation.z);
        last_odom_ = *msg;
        odom_received_ = true;
    }

    void cloudCallback(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
        if (!odom_received_) return;

        std::lock_guard<std::mutex> lock(cb_.update_lock);
        pcl::fromROSMsg(*msg, cb_.pc);
        cb_.unfinished_frame_cnt++;
    }

    void updateCallback() {
        if (!odom_received_) return;

        std::lock_guard<std::mutex> lock(cb_.update_lock);
        if (cb_.unfinished_frame_cnt == 0) return;

        prob_map_->updateProbMap(cb_.pc, cb_.pc_pose);
        cb_.unfinished_frame_cnt = 0;
    }

    void vizCallback() {
        if (!cfg_.visualization_en) return;

        // Publish occupied cells
        vec_E<Vec3f> occ_points;
        Vec3f box_min, box_max;
        prob_map_->boundBoxByLocalMap(box_min, box_max);
        prob_map_->boxSearch(box_min, box_max, GridType::OCCUPIED,
                             occ_points);

        if (occ_pub_ && occ_pub_->get_subscription_count() > 0) {
            sensor_msgs::msg::PointCloud2 occ_cloud;
            vecEVec3fToPC2(occ_points, occ_cloud);
            occ_cloud.header.frame_id = cfg_.frame_id;
            occ_cloud.header.stamp = get_clock()->now();
            occ_pub_->publish(occ_cloud);
        }

        // Publish unknown cells (optional)
        if (unknown_pub_ &&
            unknown_pub_->get_subscription_count() > 0) {
            vec_E<Vec3f> unk_points;
            prob_map_->boxSearch(box_min, box_max, GridType::UNKNOWN,
                                 unk_points);
            sensor_msgs::msg::PointCloud2 unk_cloud;
            vecEVec3fToPC2(unk_points, unk_cloud);
            unk_cloud.header.frame_id = cfg_.frame_id;
            unk_cloud.header.stamp = get_clock()->now();
            unknown_pub_->publish(unk_cloud);
        }
    }

    static void vecEVec3fToPC2(const vec_E<Vec3f> &points,
                               sensor_msgs::msg::PointCloud2 &cloud) {
        pcl::PointCloud<pcl::PointXYZ> pc;
        pc.points.reserve(points.size());
        for (const auto &p : points) {
            pc.points.emplace_back(p.x(), p.y(), p.z());
        }
        pcl::toROSMsg(pc, cloud);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ROGMapNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
