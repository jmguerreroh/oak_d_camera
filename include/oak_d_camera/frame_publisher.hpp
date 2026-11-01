// MIT License. Copyright (c) 2024 José Miguel Guerrero Hernández

#ifndef OAK_D_CAMERA__FRAME_PUBLISHER_HPP_
#define OAK_D_CAMERA__FRAME_PUBLISHER_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include "camera_info_manager/camera_info_manager.hpp"
#include "depthai/device/DataQueue.hpp"
#include "image_transport/image_transport.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace oak_d_camera
{

/**
 * Publishes the frames of a DepthAI output queue as ROS messages.
 *
 * Compared with depthai_bridge::BridgePublisher:
 *  - the converter returns the message by value and it is published with std::move: no extra
 *    copies of the (large) image,
 *  - subscribers of any image_transport plugin (e.g. compressed) are counted, so the frame is
 *    converted only when somebody needs it,
 *  - the DepthAI callback is removed on destruction, so it can never run on destroyed objects.
 *
 * Images (sensor_msgs/Image) go through image_transport; any other message type uses a plain
 * publisher. If `cameraName` is not empty, `<cameraName>/camera_info` is also published.
 */
template<class RosMsg, class DaiMsg>
class FramePublisher
{
public:
  using Converter = std::function<RosMsg(const std::shared_ptr<DaiMsg> &)>;

  FramePublisher(
    std::shared_ptr<dai::DataOutputQueue> queue, std::shared_ptr<rclcpp::Node> node,
    const std::string & topic, Converter converter, size_t depth,
    const std::string & cameraName = "",
    const sensor_msgs::msg::CameraInfo & cameraInfo = sensor_msgs::msg::CameraInfo())
  : queue_(std::move(queue)), node_(std::move(node)), converter_(std::move(converter))
  {
    if constexpr (std::is_same_v<RosMsg, sensor_msgs::msg::Image>) {
      transport_ = std::make_unique<image_transport::ImageTransport>(node_);
      imagePub_ = transport_->advertise(topic, depth);
      subscribers_ = [this]() {return imagePub_.getNumSubscribers();};
      publish_ = [this](std::unique_ptr<RosMsg> msg) {imagePub_.publish(std::move(msg));};
    } else {
      pub_ = node_->create_publisher<RosMsg>(topic, depth);
      subscribers_ = [this]() {return pub_->get_subscription_count();};
      publish_ = [this](std::unique_ptr<RosMsg> msg) {pub_->publish(std::move(msg));};
    }

    if (!cameraName.empty()) {
      infoManager_ = std::make_unique<camera_info_manager::CameraInfoManager>(
        node_.get(), cameraName, "");
      infoManager_->setCameraInfo(cameraInfo);
      infoPub_ = node_->create_publisher<sensor_msgs::msg::CameraInfo>(
        cameraName + "/camera_info", depth);
    }

    callbackId_ = queue_->addCallback(
      [this](std::shared_ptr<dai::ADatatype> data) {
        onFrame(std::dynamic_pointer_cast<DaiMsg>(data));
      });
  }

  // Seconds since the last frame arrived from the camera (since construction if none yet),
  // whether or not somebody is subscribed.
  double secondsSinceLastFrame() const
  {
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    return std::chrono::duration<double>(
      std::chrono::steady_clock::duration(now - lastFrame_.load())).count();
  }

  FramePublisher(const FramePublisher &) = delete;
  FramePublisher & operator=(const FramePublisher &) = delete;

  ~FramePublisher()
  {
    try {
      queue_->removeCallback(callbackId_);
    } catch (...) {
    }
  }

private:
  void onFrame(const std::shared_ptr<DaiMsg> & frame)
  {
    if (!frame) {
      return;
    }
    lastFrame_ = std::chrono::steady_clock::now().time_since_epoch().count();
    const size_t mainSubs = subscribers_();
    const size_t infoSubs = infoPub_ ? infoPub_->get_subscription_count() : 0;
    if (mainSubs == 0 && infoSubs == 0) {
      return;
    }

    try {
      auto msg = std::make_unique<RosMsg>(converter_(frame));
      if (infoSubs > 0) {
        auto info = infoManager_->getCameraInfo();
        info.header = msg->header;
        infoPub_->publish(info);
      }
      if (mainSubs > 0) {
        publish_(std::move(msg));
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000, "Error converting a frame: %s", e.what());
    }
  }

  std::shared_ptr<dai::DataOutputQueue> queue_;
  std::shared_ptr<rclcpp::Node> node_;
  Converter converter_;
  std::function<size_t()> subscribers_;
  std::function<void(std::unique_ptr<RosMsg>)> publish_;

  std::unique_ptr<image_transport::ImageTransport> transport_;
  image_transport::Publisher imagePub_;
  typename rclcpp::Publisher<RosMsg>::SharedPtr pub_;

  std::unique_ptr<camera_info_manager::CameraInfoManager> infoManager_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr infoPub_;

  dai::DataOutputQueue::CallbackId callbackId_{-1};
  std::atomic<std::chrono::steady_clock::rep> lastFrame_{
    std::chrono::steady_clock::now().time_since_epoch().count()};
};

}  // namespace oak_d_camera

#endif  // OAK_D_CAMERA__FRAME_PUBLISHER_HPP_
