#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class PointFrameSaver : public rclcpp::Node
{
public:
  PointFrameSaver()
  : Node("point_frame"), frame_index_(0), save_only_one_frame_(true)
  {
    topic_name_ = this->declare_parameter<std::string>("topic_name", "/points_raw");
    output_dir_ = this->declare_parameter<std::string>("output_dir", "output");
    file_prefix_ = this->declare_parameter<std::string>("file_prefix", "radar");
    save_only_one_frame_ = this->declare_parameter<bool>("save_only_one_frame", true);

    std::filesystem::create_directories(output_dir_);

    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      topic_name_,
      rclcpp::SensorDataQoS(),
      std::bind(&PointFrameSaver::pointCloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "Start saving point frames from topic '%s' to '%s' (prefix='%s').",
      topic_name_.c_str(), output_dir_.c_str(), file_prefix_.c_str());
    
    if (save_only_one_frame_) {
      RCLCPP_INFO(this->get_logger(), "模式: 只保存第一帧后自动退出");
    } else {
      RCLCPP_INFO(this->get_logger(), "模式: 持续保存所有帧");
    }
  }

private:
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*msg, cloud);

    std::ostringstream filename;
    filename << output_dir_ << "/" << file_prefix_ << "_"
             << std::setw(6) << std::setfill('0') << frame_index_ << ".bin";

    std::ofstream output_file(filename.str(), std::ios::binary);
    if (!output_file.is_open()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open '%s'.", filename.str().c_str());
      return;
    }

    std::vector<float> buffer;
    buffer.reserve(cloud.points.size() * 4);

    size_t valid_points = 0;
    for (const auto & point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      buffer.push_back(point.x);
      buffer.push_back(point.y);
      buffer.push_back(point.z);
      buffer.push_back(point.intensity);
      ++valid_points;
    }

    output_file.write(
      reinterpret_cast<const char *>(buffer.data()),
      static_cast<std::streamsize>(buffer.size() * sizeof(float)));

    if (!output_file.good()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to write '%s'.", filename.str().c_str());
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Saved point frame %zu: %s (points=%zu, width=%u, height=%u, stamp=%u.%u)",
      frame_index_,
      filename.str().c_str(),
      valid_points,
      msg->width,
      msg->height,
      msg->header.stamp.sec,
      msg->header.stamp.nanosec);

    ++frame_index_;

    // 如果只保存一帧，保存后取消订阅并退出
    if (save_only_one_frame_) {
      RCLCPP_INFO(this->get_logger(), "已成功保存一帧，准备退出...");
      subscription_.reset();  // 取消订阅
      rclcpp::shutdown();     // 关闭ROS2
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  std::string topic_name_;
  std::string output_dir_;
  std::string file_prefix_;
  size_t frame_index_;
  bool save_only_one_frame_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PointFrameSaver>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}