/**
* ROG-Map config.hpp — ROS2 port
* Original Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong
*/

#pragma once

#include <utils/common_lib.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rog_map {

#define RM_UNKNOWN_FLAG (-99999)

class Config {
public:
    Config() = default;

    /// Populate Config from a ROS2 Node's parameters.
    /// The node should have all parameters declared beforehand (e.g. via YAML).
    bool initFromROS2(rclcpp::Node::SharedPtr node,
                      const std::string &name_space = "rog_map") {
        node_ = node;

        loadParam(node_, name_space + "/esdf/resolution", esdf_resolution, 0.2);
        loadParam(node_, name_space + "/esdf/enable", esdf_en, false);
        std::vector<double> temp_esdf_update_box;
        loadParam(node_, name_space + "/esdf/local_update_box",
                  temp_esdf_update_box, temp_esdf_update_box);
        if (esdf_en) {
            if (temp_esdf_update_box.size() != 3) {
                RCLCPP_ERROR(node_->get_logger(), "Fix map origin size is not 3!");
                return false;
            }
            esdf_local_update_box = Vec3f(temp_esdf_update_box[0],
                                          temp_esdf_update_box[1],
                                          temp_esdf_update_box[2]);
        }

        loadParam(node_, name_space + "/load_pcd_en", load_pcd_en, false);
        if (load_pcd_en) {
            loadParam(node_, name_space + "/pcd_name", pcd_name,
                      std::string("map.pcd"));
        }

        loadParam(node_, name_space + "/map_sliding/enable", map_sliding_en, true);
        loadParam(node_, name_space + "/map_sliding/threshold", map_sliding_thresh,
                  -1.0);

        std::vector<double> temp_fix_origin;
        loadParam(node_, name_space + "/fix_map_origin", temp_fix_origin,
                  std::vector<double>{0, 0, 0});
        if (temp_fix_origin.size() != 3) {
            RCLCPP_ERROR(node_->get_logger(), "Fix map origin size is not 3!");
            return false;
        }
        fix_map_origin = Vec3f(temp_fix_origin[0], temp_fix_origin[1],
                              temp_fix_origin[2]);

        loadParam(node_, name_space + "/frontier_extraction_en",
                  frontier_extraction_en, false);

        loadParam(node_, name_space + "/ros_callback/enable",
                  ros_callback_en, false);
        loadParam(node_, name_space + "/ros_callback/cloud_topic",
                  cloud_topic, std::string("/cloud_registered"));
        loadParam(node_, name_space + "/ros_callback/odom_topic",
                  odom_topic, std::string("/lidar_slam/odom"));
        loadParam(node_, name_space + "/ros_callback/odom_timeout",
                  odom_timeout, 0.05);

        loadParam(node_, name_space + "/visualization/enable",
                  visualization_en, false);
        loadParam(node_, name_space + "/visualization/use_dynamic_reconfigure",
                  use_dynamic_reconfigure, false);
        loadParam(node_, name_space + "/visualization/pub_unknown_map_en",
                  pub_unknown_map_en, false);
        loadParam(node_, name_space + "/visualization/frame_id",
                  frame_id, std::string("world"));
        loadParam(node_, name_space + "/visualization/time_rate",
                  viz_time_rate, 0.0);
        loadParam(node_, name_space + "/visualization/frame_rate",
                  viz_frame_rate, 0);

        std::vector<double> temp_vis_range;
        loadParam(node_, name_space + "/visualization/range", temp_vis_range,
                  std::vector<double>{0, 0, 0});
        if (temp_vis_range.size() != 3) {
            RCLCPP_ERROR(node_->get_logger(),
                          "Visualization range size is not 3!");
            return false;
        }
        visualization_range = Vec3f(temp_vis_range[0], temp_vis_range[1],
                                    temp_vis_range[2]);
        if (visualization_range.minCoeff() <= 0) {
            std::cout << YELLOW
                      << " -- [ROG] Visualization range is not set,"
                         " visualization is disabled"
                      << RESET << std::endl;
            visualization_en = false;
        }

        loadParam(node_, name_space + "/resolution", resolution, 0.1);
        loadParam(node_, name_space + "/inflation_resolution", inflation_resolution,
                  0.1);
        if (resolution > inflation_resolution) {
            RCLCPP_ERROR(node_->get_logger(),
                          "The inflation resolution should be equal or"
                          " larger than the resolution!");
            return false;
        }

        loadParam(node_, name_space + "/unk_inflation_en", unk_inflation_en,
                  false);
        loadParam(node_, name_space + "/unk_inflation_step", unk_inflation_step, 1);
        loadParam(node_, name_space + "/inflation_step", inflation_step, 1);
        loadParam(node_, name_space + "/intensity_thresh", intensity_thresh, -1);

        std::vector<double> temp_map_size;
        loadParam(node_, name_space + "/map_size", temp_map_size,
                  std::vector<double>{10, 10, 0});
        if (temp_map_size.size() != 3) {
            RCLCPP_ERROR(node_->get_logger(), "Map size dimension is not 3!");
            return false;
        }
        map_size_d = Vec3f(temp_map_size[0], temp_map_size[1],
                           temp_map_size[2]);

        loadParam(node_, name_space + "/point_filt_num", point_filt_num, 2);
        if (point_filt_num <= 0) {
            std::cout << RED
                      << " -- [ROG] point_filt_num should be >= 1,"
                         " set to 1 now."
                      << RESET << std::endl;
            point_filt_num = 1;
        }

        // Raycasting
        loadParam(node_, name_space + "/raycasting/enable", raycasting_en, true);
        loadParam(node_, name_space + "/raycasting/batch_update_size",
                  batch_update_size, 1);
        if (batch_update_size <= 0) {
            std::cout << RED
                      << " -- [ROG] batch_update_size should be >= 1,"
                         " set to 1 now."
                      << RESET << std::endl;
            batch_update_size = 1;
        }
        loadParam(node_, name_space + "/raycasting/unk_thresh", unk_thresh, 0.70);
        loadParam(node_, name_space + "/raycasting/p_hit", p_hit, 0.70f);
        loadParam(node_, name_space + "/raycasting/p_miss", p_miss, 0.70f);
        loadParam(node_, name_space + "/raycasting/p_min", p_min, 0.12f);
        loadParam(node_, name_space + "/raycasting/p_max", p_max, 0.97f);
        loadParam(node_, name_space + "/raycasting/p_occ", p_occ, 0.80f);
        loadParam(node_, name_space + "/raycasting/p_free", p_free, 0.30f);

        std::vector<double> temp_ray_range;
        loadParam(node_, name_space + "/raycasting/ray_range", temp_ray_range,
                  std::vector<double>{0.3, 10});
        if (temp_ray_range.size() != 2) {
            RCLCPP_ERROR(node_->get_logger(), "Ray range size is not 2!");
            return false;
        }
        raycast_range_min = temp_ray_range[0];
        raycast_range_max = temp_ray_range[1];
        sqr_raycast_range_max = raycast_range_max * raycast_range_max;
        sqr_raycast_range_min = raycast_range_min * raycast_range_min;

        std::vector<double> update_box;
        loadParam(node_, name_space + "/raycasting/local_update_box",
                  update_box, std::vector<double>{999, 999, 999});
        if (update_box.size() != 3) {
            RCLCPP_ERROR(node_->get_logger(), "Update box size is not 3!");
            return false;
        }
        local_update_box_d = Vec3f(update_box[0], update_box[1],
                                   update_box[2]);

        loadParam(node_, name_space + "/virtual_ground_height",
                  virtual_ground_height, -0.1);
        loadParam(node_, name_space + "/virtual_ceil_height",
                  virtual_ceil_height, -0.1);

        resetMapSize();

        // Probabilistic Update logit
#define logit(x) (log((x) / (1 - (x))))
        l_hit = logit(p_hit);
        l_miss = logit(p_miss);
        l_min = logit(p_min);
        l_max = logit(p_max);
        l_occ = logit(p_occ);
        l_free = logit(p_free);

        int n_free = ceil(l_free / l_miss);
        int n_occ = ceil(l_occ / l_hit);

        std::cout << BLUE << "\t[ROG] n_free: " << n_free << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] n_occ: " << n_occ << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] l_hit: " << l_hit << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] l_miss: " << l_miss << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] l_min: " << l_min << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] l_max: " << l_max << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] l_occ: " << l_occ << RESET << std::endl;
        std::cout << BLUE << "\t[ROG] l_free: " << l_free << RESET << std::endl;

        // init spherical neighbor for inflation
        initSphericalNeighbor();

        return true;
    }

    // --- Members (same as ROS1 version) ---

    bool esdf_en{false};
    Vec3f esdf_local_update_box;
    double esdf_resolution;

    bool load_pcd_en{false};
    bool use_dynamic_reconfigure{false};
    std::string pcd_name{"map.pcd"};

    double resolution, inflation_resolution;
    int inflation_step;
    Vec3f local_update_box_d, half_local_update_box_d;
    Vec3i local_update_box_i, half_local_update_box_i;
    Vec3f map_size_d, half_map_size_d;
    Vec3i inf_half_map_size_i, half_map_size_i, fro_half_map_size_i;
    double virtual_ceil_height, virtual_ground_height;
    int virtual_ceil_height_id_g, virtual_ground_height_id_g;

    bool visualization_en{false}, frontier_extraction_en{false},
         raycasting_en{true}, ros_callback_en{false}, pub_unknown_map_en{false};

    std::vector<Vec3i> spherical_neighbor;
    std::vector<Vec3i> unk_spherical_neighbor;

    int intensity_thresh;
    std::string frame_id;
    bool map_sliding_en{true};
    Vec3f fix_map_origin;
    std::string odom_topic, cloud_topic;
    double raycast_range_min, raycast_range_max;
    double sqr_raycast_range_min, sqr_raycast_range_max;
    int point_filt_num, batch_update_size;
    float p_hit, p_miss, p_min, p_max, p_occ, p_free;
    float l_hit, l_miss, l_min, l_max, l_occ, l_free;

    bool unk_inflation_en{false};
    int unk_inflation_step{0};

    double odom_timeout;
    Vec3f visualization_range;
    double viz_time_rate;
    int viz_frame_rate;

    double unk_thresh;
    double map_sliding_thresh;

private:
    rclcpp::Node::SharedPtr node_;

    template<class T>
    bool loadParam(rclcpp::Node::SharedPtr node,
                   const std::string &param_name,
                   T &param_value,
                   T default_value = T{},
                   bool required = false) {
        // Try to get parameter from node (must be pre-declared)
        if (node->has_parameter(param_name)) {
            node->get_parameter(param_name, param_value);
            printf("\033[0;32m Load param %s success: \033[0;0m",
                   param_name.c_str());
            std::cout << param_value << std::endl;
            return true;
        } else {
            printf("\033[0;33m Load param %s failed,"
                   " use default value: \033[0;0m",
                   param_name.c_str());
            param_value = default_value;
            std::cout << param_value << std::endl;
            if (required) {
                throw std::invalid_argument(
                    "Required param " + param_name + " not found");
            }
            return false;
        }
    }

    template<class T>
    bool loadParam(rclcpp::Node::SharedPtr node,
                   const std::string &param_name,
                   std::vector<T> &param_value,
                   std::vector<T> default_value = std::vector<T>{},
                   bool required = false) {
        if (node->has_parameter(param_name)) {
            node->get_parameter(param_name, param_value);
            printf("\033[0;32m Load param %s success: \033[0;0m",
                   param_name.c_str());
            for (size_t i = 0; i < param_value.size(); i++) {
                std::cout << param_value[i] << " ";
            }
            std::cout << std::endl;
            return true;
        } else {
            printf("\033[0;33m Load param %s failed,"
                   " use default value: \033[0;0m",
                   param_name.c_str());
            param_value = default_value;
            for (size_t i = 0; i < param_value.size(); i++) {
                std::cout << param_value[i] << " ";
            }
            std::cout << std::endl;
            if (required) {
                throw std::invalid_argument(
                    "Required param " + param_name + " not found");
            }
            return false;
        }
    }

    void initSphericalNeighbor() {
        spherical_neighbor.clear();
        for (int dx = -inflation_step; dx <= inflation_step; dx++) {
            for (int dy = -inflation_step; dy <= inflation_step; dy++) {
                for (int dz = -inflation_step; dz <= inflation_step; dz++) {
                    if (inflation_step == 1 ||
                        dx * dx + dy * dy + dz * dz <=
                            inflation_step * inflation_step) {
                        spherical_neighbor.emplace_back(dx, dy, dz);
                    }
                }
            }
        }
        std::sort(spherical_neighbor.begin(), spherical_neighbor.end(),
                  [](const Vec3i &a, const Vec3i &b) {
                      return a.norm() < b.norm();
                  });

        if (unk_inflation_en) {
            unk_spherical_neighbor.clear();
            for (int dx = -unk_inflation_step; dx <= unk_inflation_step; dx++) {
                for (int dy = -unk_inflation_step; dy <= unk_inflation_step; dy++) {
                    for (int dz = -unk_inflation_step; dz <= unk_inflation_step;
                         dz++) {
                        if (unk_inflation_step == 1 ||
                            dx * dx + dy * dy + dz * dz <=
                                unk_inflation_step * unk_inflation_step) {
                            unk_spherical_neighbor.emplace_back(dx, dy, dz);
                        }
                    }
                }
            }
            std::sort(unk_spherical_neighbor.begin(),
                      unk_spherical_neighbor.end(),
                      [](const Vec3i &a, const Vec3i &b) {
                          return a.norm() < b.norm();
                      });
        }
    }

    void resetMapSize() {
        int inflation_ratio = ceil(inflation_resolution / resolution);

#ifdef ORIGIN_AT_CENTER
        if (inflation_ratio % 2 == 0) {
            inflation_ratio += 1;
        }
        std::cout << RED << " -- [RM-Config] inflation_ratio: "
                  << inflation_ratio << std::endl;
#endif

        inflation_resolution = resolution * inflation_ratio;
        std::cout << GREEN << " -- [RM-Config] inflation_resolution: "
                  << inflation_resolution << std::endl;

        half_map_size_d = map_size_d / 2;

        int max_step = 0;
        if (!unk_inflation_en) {
            max_step = inflation_step;
        } else {
            max_step = std::max(inflation_step, unk_inflation_step);
        }
        inf_half_map_size_i = (half_map_size_d / inflation_resolution)
                                  .cast<int>() +
                              (max_step + 1) * Vec3i::Ones();

        half_map_size_i =
            (inf_half_map_size_i - (max_step + 1) * Vec3i::Ones()) *
            inflation_ratio;

        if (frontier_extraction_en) {
            fro_half_map_size_i = half_map_size_i + Vec3i::Constant(1);
        }

        map_size_d =
            (half_map_size_i * 2 + Vec3i::Constant(1)).cast<double>() *
            resolution;
        half_map_size_d = map_size_d / 2;

        half_local_update_box_d = local_update_box_d / 2;
        half_local_update_box_i =
            (half_local_update_box_d / resolution).cast<int>();
        local_update_box_i =
            half_local_update_box_i * 2 + Vec3i::Constant(1);
        local_update_box_d =
            local_update_box_i.cast<double>() * resolution;
    }
};

}  // namespace rog_map
