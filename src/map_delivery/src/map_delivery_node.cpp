#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <mqtt/async_client.h>
#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "map_delivery.pb.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

// 这个类的功能是监听ros2 中/map话题，获取地图信息，并将地图信息发送给制定的MQTT的Broker中
class MapDeliveryNode : public rclcpp::Node {
 public:
  MapDeliveryNode() : Node("map_delivery_node") {
    RCLCPP_INFO(this->get_logger(), "Map Delivery Node has been started.");

    // 定义消息发送的MQTT话题，默认是robot/map和robot/pose
    init_device_no();
    mqtt_topic_ = "robot/" + device_no + "/slam/occupancy_grid";
    mqtt_pose_topic_ = "robot/" + device_no + "/slam/robot_localization_pose";
    map_version_ = this->declare_parameter<std::string>("map_version", "1.0.0");
    mqtt_broker_address_ = this->declare_parameter<std::string>("mqtt_broker_address", "tcp://0.0.0.0:1883");
    pose_topic_ = this->declare_parameter<std::string>("pose_topic", "/robot_pose");
    debug_ = this->declare_parameter<bool>("debug", true);

    // 订阅/map话题获取地图信息，使用transient_local和reliable QoS确保能获取到最新的地图数据
    map_subscription_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
        std::bind(&MapDeliveryNode::mapCallback, this, std::placeholders::_1));
    pose_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic_, rclcpp::QoS(10), std::bind(&MapDeliveryNode::poseCallback, this, std::placeholders::_1));
    // 同时订阅 /amcl_pose 作为备用位姿来源（PoseWithCovarianceStamped 类型），统一推送到 robot_localization_pose
    amcl_pose_subscription_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", rclcpp::QoS(10), std::bind(&MapDeliveryNode::amclPoseCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Subscribed to /map, %s and /amcl_pose. MQTT broker: %s, map topic: %s, pose topic: %s",
                pose_topic_.c_str(), mqtt_broker_address_.c_str(), mqtt_topic_.c_str(), mqtt_pose_topic_.c_str());

    // 初始化 paho-mqttpp 异步客户端并连接 MQTT Broker
    try {
      const std::string client_id = "map_delivery_" + device_no;
      mqtt_client_ = std::make_unique<mqtt::async_client>(mqtt_broker_address_, client_id);
      mqtt::connect_options conn_opts;
      conn_opts.set_clean_session(false);  // 使用持久会话，配合 retain 消息
      conn_opts.set_automatic_reconnect(true);  // 自动重连
      mqtt_client_->connect(conn_opts)->wait();
      RCLCPP_INFO(this->get_logger(), "Connected to MQTT broker: %s with client_id: %s",
                  mqtt_broker_address_.c_str(), client_id.c_str());
    } catch (const mqtt::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to connect to MQTT broker %s: %s",
                   mqtt_broker_address_.c_str(), e.what());
    }
  }

 private:
  void init_device_no() {
    std::string net_card = this->declare_parameter<std::string>("net_card", "wlan0");
    device_no = getMacAddress(net_card);
    if (device_no.empty()) {
      RCLCPP_WARN(this->get_logger(), "Failed to get MAC address for net card %s, using default device_no 'robot_001'",
                  net_card.c_str());
      device_no = "robot_001";
    } else {
      RCLCPP_INFO(this->get_logger(), "Device no set to %s based on MAC address of net card %s", device_no.c_str(),
                  net_card.c_str());
    }
  }

  const std::string getMacAddress(const std::string& iface) {
    const std::string path = "/sys/class/net/" + iface + "/address";
    std::ifstream file(path);
    if (!file.is_open()) {
      return "";
    }

    std::string mac;
    std::getline(file, mac);
    return mac;
  }

  static void appendVarint(std::string& buffer, std::uint32_t value) {
    while (value >= 0x80U) {
      buffer.push_back(static_cast<char>((value & 0x7FU) | 0x80U));
      value >>= 7;
    }
    buffer.push_back(static_cast<char>(value));
  }

  static std::string encodeGridDataRle(const std::vector<int8_t>& grid_data) {
    std::string encoded;
    if (grid_data.empty()) {
      return encoded;
    }

    encoded.reserve(grid_data.size());
    std::size_t index = 0;
    while (index < grid_data.size()) {
      const int8_t cell_value = grid_data[index];
      std::uint32_t run_length = 1;

      while (index + run_length < grid_data.size() && grid_data[index + run_length] == cell_value) {
        ++run_length;
      }

      encoded.push_back(static_cast<char>(cell_value));
      appendVarint(encoded, run_length);
      index += run_length;
    }

    return encoded;
  }

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map_msg) {
    latest_map_info_ = map_msg->info;
    latest_map_frame_id_ = map_msg->header.frame_id;
    has_map_ = true;

    MapData payload_proto;
    payload_proto.set_map_id(map_msg->header.frame_id);
    payload_proto.set_version(map_version_);
    // 时间戳保留到毫秒
    payload_proto.set_timestamp(static_cast<std::int64_t>(map_msg->header.stamp.sec) * 1000LL +
                                static_cast<std::int64_t>(map_msg->header.stamp.nanosec) / 1000000LL);

    MapMeta* metadata = payload_proto.mutable_metadata();
    metadata->set_width(static_cast<std::int32_t>(map_msg->info.width));
    metadata->set_height(static_cast<std::int32_t>(map_msg->info.height));
    metadata->set_resolution(map_msg->info.resolution);
    metadata->add_origin(map_msg->info.origin.position.x);
    metadata->add_origin(map_msg->info.origin.position.y);
    metadata->add_origin(0.0);

    if (!map_msg->data.empty()) {
      // map_msg->data.data() 数据使用RLE(run-length encoding)压缩后发送，
      const std::string compressed_grid_data = encodeGridDataRle(map_msg->data);
      payload_proto.set_grid_data(compressed_grid_data);
    }

    std::string payload;
    if (!payload_proto.SerializeToString(&payload)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to serialize map payload protobuf.");
      return;
    }

    RCLCPP_INFO(this->get_logger(), "[MAP] frame_id: %s, resolution: %.4f m/px, size: %dx%d, origin: (%.3f, %.3f)",
                map_msg->header.frame_id.c_str(), map_msg->info.resolution,
                map_msg->info.width, map_msg->info.height,
                map_msg->info.origin.position.x, map_msg->info.origin.position.y);
    RCLCPP_INFO(this->get_logger(), "Received map message, forwarding to MQTT topic %s", mqtt_topic_.c_str());
    publishToMqtt(mqtt_topic_, payload);

    if (has_pose_) {
      publishRobotPose();
    }
  }

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr pose_msg) {
    latest_robot_pose_ = pose_msg->pose;
    latest_pose_timestamp_ms_ = static_cast<std::int64_t>(pose_msg->header.stamp.sec) * 1000LL +
                                static_cast<std::int64_t>(pose_msg->header.stamp.nanosec) / 1000000LL;
    has_pose_ = true;

    RCLCPP_INFO(this->get_logger(), "[POSE] frame_id: %s, position: (%.3f, %.3f, %.3f), orientation: (%.4f, %.4f, %.4f, %.4f)",
                pose_msg->header.frame_id.c_str(),
                pose_msg->pose.position.x, pose_msg->pose.position.y, pose_msg->pose.position.z,
                pose_msg->pose.orientation.x, pose_msg->pose.orientation.y,
                pose_msg->pose.orientation.z, pose_msg->pose.orientation.w);

    if (!has_map_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Received robot pose but map metadata is not available yet.");
      return;
    }

    publishRobotPose();
  }

  void amclPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr amcl_msg) {
    latest_robot_pose_ = amcl_msg->pose.pose;
    latest_pose_timestamp_ms_ = static_cast<std::int64_t>(amcl_msg->header.stamp.sec) * 1000LL +
                                static_cast<std::int64_t>(amcl_msg->header.stamp.nanosec) / 1000000LL;
    has_pose_ = true;

    RCLCPP_INFO(this->get_logger(),
                "[AMCL_POSE] frame_id: %s, position: (%.3f, %.3f, %.3f), orientation: (%.4f, %.4f, %.4f, %.4f)",
                amcl_msg->header.frame_id.c_str(),
                amcl_msg->pose.pose.position.x, amcl_msg->pose.pose.position.y, amcl_msg->pose.pose.position.z,
                amcl_msg->pose.pose.orientation.x, amcl_msg->pose.pose.orientation.y,
                amcl_msg->pose.pose.orientation.z, amcl_msg->pose.pose.orientation.w);

    if (!has_map_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Received amcl pose but map metadata is not available yet.");
      return;
    }

    publishRobotPose();
  }

  void publishRobotPose() {
    const double world_x = latest_robot_pose_.position.x;
    const double world_y = latest_robot_pose_.position.y;
    const double resolution = latest_map_info_.resolution;
    const double siny_cosp = 2.0 * (latest_robot_pose_.orientation.w * latest_robot_pose_.orientation.z +
                                    latest_robot_pose_.orientation.x * latest_robot_pose_.orientation.y);
    const double cosy_cosp = 1.0 - 2.0 * (latest_robot_pose_.orientation.y * latest_robot_pose_.orientation.y +
                                          latest_robot_pose_.orientation.z * latest_robot_pose_.orientation.z);
    const double theta = std::atan2(siny_cosp, cosy_cosp);

    if (resolution <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "Map resolution is invalid, skip robot pose MQTT publish.");
      return;
    }

    const int grid_x = static_cast<int>(std::floor((world_x - latest_map_info_.origin.position.x) / resolution));
    const int grid_y = static_cast<int>(std::floor((world_y - latest_map_info_.origin.position.y) / resolution));

    const bool in_map = !(grid_x < 0 || grid_y < 0 || grid_x >= static_cast<int>(latest_map_info_.width) ||
                          grid_y >= static_cast<int>(latest_map_info_.height));

    if (!in_map) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                           "Robot pose is outside current map bounds: (%d, %d)", grid_x, grid_y);
    }

    nlohmann::json payload_json = {
        {"timestamp", latest_pose_timestamp_ms_},
        {"world_pose",
         {
             {"x", world_x},
             {"y", world_y},
             {"theta", theta},
         }},
        {"grid_pose",
         {
             {"row", grid_y},
             {"col", grid_x},
         }},
    };

    if (debug_) {
      RCLCPP_INFO(this->get_logger(),
                  "Publishing robot pose to MQTT: world (%.2f, %.2f, %.2f), grid (row: %d, col: %d)", world_x, world_y,
                  theta, grid_y, grid_x);
    }

    publishToMqtt(mqtt_pose_topic_, payload_json.dump());
  }

  void publishToMqtt(const std::string& topic, const std::string& payload) {
    if (!mqtt_client_ || !mqtt_client_->is_connected()) {
      RCLCPP_WARN(this->get_logger(), "MQTT client not connected, skip publishing to topic %s", topic.c_str());
      return;
    }

    try {
      auto msg = mqtt::make_message(topic, payload);
      msg->set_qos(1);        // QoS 1: 至少一次送达
      msg->set_retained(true); // retain = true, 使新订阅者能收到最后一条消息
      mqtt_client_->publish(msg);

      if (debug_) {
        RCLCPP_INFO(this->get_logger(), "MQTT published to broker %s, topic: %s, payload_size: %zu bytes (retained)",
                    mqtt_broker_address_.c_str(), topic.c_str(), payload.size());
      }
    } catch (const mqtt::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to publish MQTT message to topic %s: %s", topic.c_str(), e.what());
    }
  }

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_subscription_;
  nav_msgs::msg::MapMetaData latest_map_info_;
  geometry_msgs::msg::Pose latest_robot_pose_;
  std::string latest_map_frame_id_;
  std::string mqtt_broker_address_;
  std::string mqtt_topic_;
  std::string mqtt_pose_topic_;
  std::string map_version_;
  std::string pose_topic_;
  std::int64_t latest_pose_timestamp_ms_{0};
  bool has_map_{false};
  bool has_pose_{false};
  bool debug_{true};
  std::string device_no = "";  // 通过获取网卡wlan0的MAC地址来设置唯一的设备编号
  std::unique_ptr<mqtt::async_client> mqtt_client_;  // paho-mqttpp 异步客户端
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MapDeliveryNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}