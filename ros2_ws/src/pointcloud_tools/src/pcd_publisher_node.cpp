#include <chrono>
#include <filesystem>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/PCLPointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class PcdPublisherNode : public rclcpp::Node
{
public:
  PcdPublisherNode()
  : Node("pcd_publisher_node")
  {
    file_path_ = declare_parameter<std::string>("file_path", "");
    frame_id_ = declare_parameter<std::string>("frame_id", "unilidar_lidar");
    topic_ = declare_parameter<std::string>("topic", "pcd/cloud");
    rate_ = declare_parameter<double>("rate", 1.0);
    publish_once_ = declare_parameter<bool>("publish_once", false);

    if (file_path_.empty()) {
      RCLCPP_ERROR(get_logger(), "The 'file_path' parameter is required.");
      rclcpp::shutdown();
      return;
    }

    if (!std::filesystem::exists(file_path_)) {
      RCLCPP_ERROR(get_logger(), "PCD file does not exist: %s", file_path_.c_str());
      rclcpp::shutdown();
      return;
    }

    pcl::PCLPointCloud2 cloud_blob;
    if (pcl::io::loadPCDFile(file_path_, cloud_blob) == -1) {
      RCLCPP_ERROR(get_logger(), "Failed to load PCD file: %s", file_path_.c_str());
      rclcpp::shutdown();
      return;
    }

    pcl_conversions::fromPCL(cloud_blob, cloud_msg_);
    cloud_msg_.header.frame_id = frame_id_;

    RCLCPP_INFO(
      get_logger(), "Loaded %s: %u points, publishing on %s",
      file_path_.c_str(), cloud_msg_.width * cloud_msg_.height, topic_.c_str());

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_, qos);

    if (rate_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "Invalid rate %f, using 1.0 Hz", rate_);
      rate_ = 1.0;
    }

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_));
    timer_ = create_wall_timer(period, std::bind(&PcdPublisherNode::publish, this));
  }

private:
  void publish()
  {
    cloud_msg_.header.stamp = now();
    publisher_->publish(cloud_msg_);

    if (publish_once_) {
      RCLCPP_INFO(get_logger(), "Published one frame; shutting down.");
      rclcpp::shutdown();
    }
  }

  std::string file_path_;
  std::string frame_id_;
  std::string topic_;
  double rate_;
  bool publish_once_;

  sensor_msgs::msg::PointCloud2 cloud_msg_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PcdPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
