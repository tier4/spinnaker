// Copyright 2020 Apex.AI, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SPINNAKER_CAMERA_NODES__SPINNAKER_CAMERA_NODE_HPP_
#define SPINNAKER_CAMERA_NODES__SPINNAKER_CAMERA_NODE_HPP_

#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <spinnaker_camera_driver/system_wrapper.hpp>
#include <spinnaker_camera_nodes/visibility_control.hpp>

#include <memory>
#include <string>
#include <vector>
#include <mutex>

namespace autoware
{
namespace drivers
{
namespace camera
{

class SPINNAKER_CAMERA_NODES_PUBLIC SpinnakerCameraNode : public ::rclcpp::Node
{
public:
  /// ROS 2 parameter contructor.
  /// \param[in] node_options Node options for this node.
  explicit SpinnakerCameraNode(
    const rclcpp::NodeOptions & node_options);

private:
  /// A wrapper around a publisher that handles proper multithreading protection.
  class SPINNAKER_CAMERA_NODES_LOCAL ProtectedPublisher;

  /// This funciton is called to publish an image.
  SPINNAKER_CAMERA_NODES_LOCAL void publish_image(
    std::uint32_t camera_index,
    std::unique_ptr<sensor_msgs::msg::Image> image);

  /// Helper function to parse camera-related params and create cameras from them.
  SPINNAKER_CAMERA_NODES_LOCAL spinnaker::CameraListWrapper & create_cameras_from_params(
    spinnaker::SystemWrapper * spinnaker_wrapper);

  /// Helper function to create publishers.
  SPINNAKER_CAMERA_NODES_LOCAL std::vector<ProtectedPublisher> create_publishers(
    ::rclcpp::Node * node,
    size_t number_of_cameras,
    bool use_publisher_per_camera);

  std::unique_ptr<spinnaker::SystemWrapper> m_spinnaker_wrapper{};
  std::vector<spinnaker::CameraSettings> m_settings{};
  std::vector<ProtectedPublisher> m_publishers{};
  bool m_use_publisher_per_camera{};
  bool m_use_camera_timestamp{};
  bool m_use_image_transport{};
};

class SpinnakerCameraNode::ProtectedPublisher
{
  using PublisherT = image_transport::CameraPublisher;
  using RawPublisher = rclcpp::Publisher<sensor_msgs::msg::Image>;
  using CalibPublisher = rclcpp::Publisher<sensor_msgs::msg::CameraInfo>;
  using InfoManagerT = camera_info_manager::CameraInfoManager;

public:
  /// Co-share ownership of a rclcpp publisher.
  void set_publisher(std::shared_ptr<PublisherT> publisher);

  /// Co-share ownership of a raw publisher.
  void set_raw_publisher(std::shared_ptr<RawPublisher> raw_publisher, std::shared_ptr<CalibPublisher> calib_publisher);

  /// Set camera info manager.
  void set_camera_info_manager(std::shared_ptr<InfoManagerT> camera_info_manager);

  /// Set configuration
  void set_image_transport_usage_flag(bool use_image_transport) {
    m_use_image_transport = use_image_transport;
  }

  /// Publish an image.
  void publish(std::unique_ptr<sensor_msgs::msg::Image> image);

private:
  std::mutex m_publish_mutex{};
  std::shared_ptr<PublisherT> m_publisher{};
  std::shared_ptr<RawPublisher> m_raw_publisher{};
  std::shared_ptr<CalibPublisher> m_calib_publisher{};
  std::shared_ptr<InfoManagerT> m_camera_info_manager{};
  bool m_use_image_transport{}; // Default to camera publisher if both are set
};

}  // namespace camera
}  // namespace drivers
}  // namespace autoware

#endif  // SPINNAKER_CAMERA_NODES__SPINNAKER_CAMERA_NODE_HPP_
