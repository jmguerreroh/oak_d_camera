// MIT License. Copyright (c) 2024 José Miguel Guerrero Hernández

#ifndef OAK_D_CAMERA__COLOR_CONVERTER_HPP_
#define OAK_D_CAMERA__COLOR_CONVERTER_HPP_

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai_bridge/ImageConverter.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace oak_d_camera
{

/**
 * Converts the NV12 frames of the color camera into a bgr8 ROS image, writing the pixels directly
 * into the message (depthai_bridge converts into a temporary image and copies it afterwards).
 * Any other frame type is delegated to depthai_bridge. Timestamps are computed like
 * depthai_bridge does (steady clock of the host mapped to ROS time at construction).
 */
class ColorConverter
{
public:
  explicit ColorConverter(const std::string & frameName)
  : frameName_(frameName), fallback_(frameName, false),
    steadyBase_(std::chrono::steady_clock::now()), rosBase_(rclcpp::Clock().now())
  {
  }

  sensor_msgs::msg::Image convert(const std::shared_ptr<dai::ImgFrame> & frame)
  {
    if (frame->getType() != dai::RawImgFrame::Type::NV12) {
      return fallback_.toRosMsgRawPtr(frame);
    }

    const int width = frame->getWidth();
    const int height = frame->getHeight();
    auto & data = frame->getData();
    if (data.size() < static_cast<size_t>(width) * height * 3 / 2) {
      throw std::runtime_error("NV12 frame smaller than expected");
    }

    sensor_msgs::msg::Image msg;
    const auto elapsed = frame->getTimestamp() - steadyBase_;
    msg.header.frame_id = frameName_;
    msg.header.stamp = rosBase_ + rclcpp::Duration(
      std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed));
    msg.height = height;
    msg.width = width;
    msg.encoding = "bgr8";
    msg.is_bigendian = false;
    msg.step = width * 3;
    msg.data.resize(static_cast<size_t>(msg.step) * height);

    cv::Mat yuv(height * 3 / 2, width, CV_8UC1, data.data());
    cv::Mat bgr(height, width, CV_8UC3, msg.data.data());
    cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_NV12);
    return msg;
  }

private:
  std::string frameName_;
  dai::rosBridge::ImageConverter fallback_;
  std::chrono::time_point<std::chrono::steady_clock> steadyBase_;
  rclcpp::Time rosBase_;
};

}  // namespace oak_d_camera

#endif  // OAK_D_CAMERA__COLOR_CONVERTER_HPP_
