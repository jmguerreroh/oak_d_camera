/*
MIT License

Copyright (c) 2024 José Miguel Guerrero Hernández

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera_info_manager/camera_info_manager.hpp"
#include "rclcpp/contexts/default_context.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "stereo_msgs/msg/disparity_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"

// Includes DepthAI libraries needed to work with the OAK-D device and pipeline
#include "depthai/device/DataQueue.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/ColorCamera.hpp"
#include "depthai/pipeline/node/IMU.hpp"
#include "depthai/pipeline/node/MonoCamera.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "depthai/pipeline/node/XLinkOut.hpp"
#include "depthai_bridge/BridgePublisher.hpp"
#include "depthai_bridge/DisparityConverter.hpp"
#include "depthai_bridge/ImageConverter.hpp"
#include "depthai_bridge/ImuConverter.hpp"

#include "oak_d_camera/color_converter.hpp"
#include "oak_d_camera/frame_publisher.hpp"

namespace
{

const char * const kUsbSpeeds[] = {"UNKNOWN", "LOW", "FULL", "HIGH", "SUPER", "SUPER_PLUS"};

// Host queue size for image streams. Frames are consumed by a callback, so a short queue is enough
// and avoids retaining dozens of frames in RAM.
constexpr unsigned int kImageQueueSize = 4;
constexpr unsigned int kImuQueueSize = 30;
// History depth of the published topics (QoS Reliable, so any standard subscriber connects)
constexpr size_t kImagePublishDepth = 5;
constexpr size_t kImuPublishDepth = 30;

// Interval of the check that detects a lost camera (USB unplugged, camera crashed...)
constexpr std::chrono::seconds kWatchdogPeriod(1);
// A running stream that delivers no frame for this long is considered lost
constexpr double kStreamTimeout = 5.0;

// Color resolution presets. The camera always captures 1080p; the ISP scales it down on the device
// (num/den), so smaller presets also reduce USB traffic, host CPU and the depth/point cloud size.
struct ColorPreset
{
  const char * name;
  int num;
  int den;
  int width;
  int height;
};
constexpr ColorPreset kColorPresets[] = {
  {"1080p", 1, 1, 1920, 1080},
  {"720p", 2, 3, 1280, 720},
  {"540p", 1, 2, 960, 540},
  {"360p", 1, 3, 640, 360},
};

const ColorPreset & findColorPreset(const std::string & name)
{
  for (const auto & preset : kColorPresets) {
    if (name == preset.name) {
      return preset;
    }
  }
  throw std::runtime_error(
    "Invalid color_resolution '" + name + "'. Valid values: 1080p, 720p, 540p, 360p");
}

// Node configuration (ROS parameters). The default values are in config/camera_params.yaml: the
// node requires every parameter, so there is a single place to change them.
struct Config
{
  std::string tfPrefix;
  bool use_color, use_depth, use_raw, use_rect, use_disparity, use_imu;
  std::string colorResolution;
  int fps;
  bool lr_check, extended_disparity, subpixel, fix_disparity;
  int confidence_threshold, lr_check_threshold;

  // Stereo processing (rectification, disparity, depth) is only needed for these streams
  bool needsStereo() const {return use_depth || use_disparity || use_rect;}
  bool needsMono() const {return needsStereo() || use_raw;}
  // The depth is aligned to the color camera when it is enabled, to the right camera otherwise
  bool alignToColor() const {return use_color;}
};

template<typename T>
T requiredParameter(
  rclcpp::Node & node, const std::string & name, rclcpp::ParameterType type,
  std::vector<std::string> & missing)
{
  node.declare_parameter(name, type);
  rclcpp::Parameter parameter;
  if (!node.get_parameter(name, parameter) || parameter.get_type() == rclcpp::PARAMETER_NOT_SET) {
    missing.push_back(name);
    return T();
  }
  return parameter.get_value<T>();
}

void checkRange(const std::string & name, int value, int min, int max)
{
  if (value < min || value > max) {
    throw std::runtime_error(
      "Invalid " + name + " " + std::to_string(value) + ": it must be between " +
      std::to_string(min) + " and " + std::to_string(max));
  }
}

Config readConfig(rclcpp::Node & node)
{
  using rclcpp::ParameterType;
  Config c;
  std::vector<std::string> missing;
  auto flag = [&](const char * n) {
      return requiredParameter<bool>(node, n, ParameterType::PARAMETER_BOOL, missing);
    };
  auto integer = [&](const char * n) {
      return static_cast<int>(
        requiredParameter<int64_t>(node, n, ParameterType::PARAMETER_INTEGER, missing));
    };
  auto text = [&](const char * n) {
      return requiredParameter<std::string>(node, n, ParameterType::PARAMETER_STRING, missing);
    };

  c.use_color = flag("use_color");
  c.use_depth = flag("use_depth");
  c.use_raw = flag("use_raw");
  c.use_rect = flag("use_rect");
  c.use_disparity = flag("use_disparity");
  c.use_imu = flag("use_imu");
  c.colorResolution = text("color_resolution");
  c.fps = integer("fps");
  c.lr_check = flag("lr_check");
  c.extended_disparity = flag("extended_disparity");
  c.subpixel = flag("subpixel");
  c.fix_disparity = flag("fix_disparity");
  c.confidence_threshold = integer("confidence_threshold");
  c.lr_check_threshold = integer("lr_check_threshold");
  c.tfPrefix = text("tf_prefix");

  if (!missing.empty()) {
    std::string list;
    for (const auto & name : missing) {
      list += (list.empty() ? "" : ", ") + name;
    }
    throw std::runtime_error(
      "Missing parameters: " + list + ". Start the node with camera.launch.py or with "
      "--ros-args --params-file <path>/camera_params.yaml");
  }

  // Invalid combinations and values are errors, not silently corrected
  findColorPreset(c.colorResolution);
  checkRange("fps", c.fps, 1, 60);
  checkRange("confidence_threshold", c.confidence_threshold, 0, 255);
  checkRange("lr_check_threshold", c.lr_check_threshold, 0, 255);
  if (c.extended_disparity && c.subpixel) {
    throw std::runtime_error("extended_disparity and subpixel cannot be enabled together");
  }
  if (!c.use_color && !c.needsMono() && !c.use_imu) {
    throw std::runtime_error("No stream is enabled: nothing to publish");
  }
  return c;
}

// Makes an XLinkOut non-blocking with a short queue: if the USB link is congested the oldest frame
// is dropped instead of stalling the producer node (and every other output sharing it).
std::shared_ptr<dai::node::XLinkOut> createXLinkOut(dai::Pipeline & pipeline, const char * name)
{
  auto xout = pipeline.create<dai::node::XLinkOut>();
  xout->setStreamName(name);
  xout->input.setBlocking(false);
  xout->input.setQueueSize(2);
  return xout;
}

// Function to configure and create the DepthAI pipeline. Only the nodes and streams that are
// enabled are created, so unused data does not travel through the USB.
dai::Pipeline createPipeline(const Config & c)
{
  dai::Pipeline pipeline;

  // Disables chunk size for XLink transfer
  pipeline.setXLinkChunkSize(0);

  // IMU
  if (c.use_imu) {
    auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 500);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_RAW, 400);
    imu->setBatchReportThreshold(5);  // Packets are sent in batches of up to 20 reports
    imu->setMaxBatchReports(20);
    imu->out.link(createXLinkOut(pipeline, "imu")->input);
  }

  // Color camera
  const ColorPreset & preset = findColorPreset(c.colorResolution);
  if (c.use_color) {
    auto colorCam = pipeline.create<dai::node::ColorCamera>();
    colorCam->setBoardSocket(dai::CameraBoardSocket::CAM_A);
    colorCam->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
    colorCam->setColorOrder(dai::ColorCameraProperties::ColorOrder::BGR);
    colorCam->setIspScale(preset.num, preset.den);
    colorCam->setFps(c.fps);
    colorCam->video.link(createXLinkOut(pipeline, "color")->input);
  }

  // Mono cameras and stereo depth
  std::shared_ptr<dai::node::MonoCamera> monoLeft, monoRight;
  if (c.needsMono()) {
    monoLeft = pipeline.create<dai::node::MonoCamera>();
    monoRight = pipeline.create<dai::node::MonoCamera>();

    // Same FPS as the color camera so frames can be paired
    monoLeft->setResolution(dai::node::MonoCamera::Properties::SensorResolution::THE_480_P);
    monoLeft->setBoardSocket(dai::CameraBoardSocket::CAM_B);
    monoLeft->setFps(c.fps);
    monoRight->setResolution(dai::node::MonoCamera::Properties::SensorResolution::THE_480_P);
    monoRight->setBoardSocket(dai::CameraBoardSocket::CAM_C);
    monoRight->setFps(c.fps);

    // Unrectified images straight from the mono cameras (no stereo node needed)
    if (c.use_raw) {
      monoLeft->out.link(createXLinkOut(pipeline, "left")->input);
      monoRight->out.link(createXLinkOut(pipeline, "right")->input);
    }
  }

  if (c.needsStereo()) {
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    stereo->initialConfig.setConfidenceThreshold(c.confidence_threshold);
    stereo->setRectifyEdgeFillColor(0);  // Black edge fill color for better cropping view
    stereo->initialConfig.setLeftRightCheckThreshold(c.lr_check_threshold);
    stereo->setLeftRightCheck(c.lr_check);
    stereo->setExtendedDisparity(c.extended_disparity);
    stereo->setSubpixel(c.subpixel);
    if (c.subpixel && c.fix_disparity) {
      // 5 fractional bits: the disparity converter of depthai_bridge divides by 32
      // (DepthAI uses 3 by default, which makes the published disparity 4 times too small)
      stereo->setSubpixelFractionalBits(5);
    }
    // Depth must be aligned to the same camera whose frame_id/camera_info is published with it:
    // color camera when it is enabled, right rectified camera otherwise.
    if (c.alignToColor()) {
      stereo->setDepthAlign(dai::CameraBoardSocket::CAM_A);
      // Depth has the same size as the color image (matches the color camera_info)
      stereo->setOutputSize(preset.width, preset.height);
    } else {
      stereo->setDepthAlign(dai::StereoDepthProperties::DepthAlign::RECTIFIED_RIGHT);
    }

    monoLeft->out.link(stereo->left);
    monoRight->out.link(stereo->right);

    if (c.use_rect) {
      stereo->rectifiedLeft.link(createXLinkOut(pipeline, "left_rect")->input);
      stereo->rectifiedRight.link(createXLinkOut(pipeline, "right_rect")->input);
    }
    if (c.use_depth) {
      stereo->depth.link(createXLinkOut(pipeline, "depth")->input);
    }
    if (c.use_disparity) {
      stereo->disparity.link(createXLinkOut(pipeline, "disparity")->input);
    }
  }
  return pipeline;
}

// Closes the DepthAI output queues. Closing a queue joins its reading thread, so no callback can
// run afterwards. It is done in two places: before the ROS context is invalidated (otherwise the
// callbacks keep publishing and fail with "context is invalid") and on destruction, which must
// happen before the converters/publishers used by the callbacks are destroyed (declare it after
// them).
struct QueueCloser
{
  using Queues = std::vector<std::shared_ptr<dai::DataOutputQueue>>;
  std::shared_ptr<Queues> queues = std::make_shared<Queues>();

  static void closeAll(const std::shared_ptr<Queues> & queues)
  {
    for (auto & q : *queues) {
      try {
        q->close();
      } catch (...) {
      }
    }
  }
  ~QueueCloser() {closeAll(queues);}
};

using ImagePublisher = oak_d_camera::FramePublisher<sensor_msgs::msg::Image, dai::ImgFrame>;
using DisparityPublisher =
  oak_d_camera::FramePublisher<stereo_msgs::msg::DisparityImage, dai::ImgFrame>;
using ImuPublisher = dai::rosBridge::BridgePublisher<sensor_msgs::msg::Imu, dai::IMUData>;

// Returns 0 on a normal exit, 1 on a start-up error and 2 if the camera is lost while running
int run(const std::shared_ptr<rclcpp::Node> & node)
{
  const auto logger = node->get_logger();
  const Config cfg = readConfig(*node);
  const ColorPreset & preset = findColorPreset(cfg.colorResolution);
  const int monoWidth = 640, monoHeight = 480;

  dai::Pipeline pipeline = createPipeline(cfg);

  // Looks for a camera
  auto deviceInfo = dai::Device::getAnyAvailableDevice();
  if (!std::get<0>(deviceInfo)) {
    RCLCPP_ERROR(logger,
      "No OAK camera found. Check the USB cable/port (use a USB 3 port), that the camera is not "
      "used by another process and that the Luxonis udev rules are installed.");
    return 1;
  }
  RCLCPP_INFO(logger, "Camera detected");

  // Creates a DepthAI device with the pipeline and device information
  std::unique_ptr<dai::Device> devicePtr;
  try {
    devicePtr = std::make_unique<dai::Device>(pipeline, std::get<1>(deviceInfo));
  } catch (const std::exception & e) {
    if (std::string(e.what()).find("ALREADY_IN_USE") != std::string::npos) {
      RCLCPP_ERROR(logger,
        "The camera is in use by another process (another camera_node or a DepthAI program). "
        "Close it and try again.");
      return 1;
    }
    throw;
  }
  dai::Device & device = *devicePtr;

  // Reads calibration data from the device
  auto calibrationHandler = device.readCalibration();

  // Show configuration
  const auto usbSpeed = device.getUsbSpeed();
  RCLCPP_INFO(logger, "-------------------------------");
  RCLCPP_INFO(logger, "System Information:");
  RCLCPP_INFO(logger, "- Device Name: %s", calibrationHandler.getEepromData().boardName.c_str());
  RCLCPP_INFO(logger, "- Device MxID : %s", device.getMxId().c_str());
  RCLCPP_INFO(logger, "- Device USB status: %s", kUsbSpeeds[static_cast<int32_t>(usbSpeed)]);
  if (usbSpeed != dai::UsbSpeed::SUPER && usbSpeed != dai::UsbSpeed::SUPER_PLUS) {
    RCLCPP_WARN(logger,
      "The camera is not connected at USB 3 speed: expect dropped frames with several streams "
      "enabled. Use a USB 3 port/cable or disable streams.");
  }
  if (cfg.use_color) {
    RCLCPP_INFO(logger, "- Color camera activated (%dx%d, %d fps)", preset.width, preset.height,
      cfg.fps);
  }
  if (cfg.needsMono()) {
    RCLCPP_INFO(logger, "- Stereo cameras activated (%dx%d, %d fps)", monoWidth, monoHeight, cfg.fps);
  }
  if (cfg.use_raw) {RCLCPP_INFO(logger, "- Left and right raw images activated");}
  if (cfg.use_rect) {RCLCPP_INFO(logger, "- Left and right rectified images activated");}
  if (cfg.use_depth) {RCLCPP_INFO(logger, "- Depth images activated");}
  if (cfg.use_disparity) {
    RCLCPP_INFO(logger, "- Disparity images activated (%s)",
      cfg.fix_disparity ? "calibrated focal length and baseline" :
      "depthai_bridge default values, they are NOT correct");
  }
  if (cfg.use_imu) {RCLCPP_INFO(logger, "- IMU activated");}
  if (cfg.use_depth) {
    RCLCPP_INFO(logger, "- Depth aligned to the %s camera",
      cfg.alignToColor() ? "color" : "right");
  }
  RCLCPP_INFO(logger, "-------------------------------");

  // Converters (declared before the publishers that use them, so they outlive them)
  const std::string colorFrame = cfg.tfPrefix + "_rgb_camera_optical_frame";
  const std::string leftFrame = cfg.tfPrefix + "_left_camera_optical_frame";
  const std::string rightFrame = cfg.tfPrefix + "_right_camera_optical_frame";
  oak_d_camera::ColorConverter colorConverter(colorFrame);
  dai::rosBridge::ImageConverter colorInfoConverter(colorFrame, false);  // only for camera_info
  dai::rosBridge::ImageConverter leftConverter(leftFrame, true);
  dai::rosBridge::ImageConverter rightConverter(rightFrame, true);
  dai::rosBridge::ImageConverter depthConverter(cfg.alignToColor() ? colorFrame : rightFrame, true);


  // Camera info
  auto colorCameraInfo = colorInfoConverter.calibrationToCameraInfo(
    calibrationHandler, dai::CameraBoardSocket::CAM_A, preset.width, preset.height);
  auto leftCameraInfo = leftConverter.calibrationToCameraInfo(
    calibrationHandler, dai::CameraBoardSocket::CAM_B, monoWidth, monoHeight);
  auto rightCameraInfo = rightConverter.calibrationToCameraInfo(
    calibrationHandler, dai::CameraBoardSocket::CAM_C, monoWidth, monoHeight);
  // Disparity message. fix_disparity false: depthai_bridge as it is (focal 880 px, baseline 7.5 cm,
  // 20-2000 cm), which publishes wrong values: the baseline is divided twice (t is 100 times too
  // small), the focal length is not the one of this camera and the subpixel scale does not match.
  // fix_disparity true: focal length (pixels) and baseline (m) of this unit from its calibration,
  // written over the message after the conversion.
  const float disparityFocal = rightCameraInfo.p[0];
  const float disparityBaseline = calibrationHandler.getBaselineDistance(
    dai::CameraBoardSocket::CAM_C, dai::CameraBoardSocket::CAM_B, false) / 100.0f;
  constexpr float kMinDepth = 0.2f, kMaxDepth = 20.0f;  // m
  dai::rosBridge::DisparityConverter dispConverter(rightFrame, 880, 7.5, 20, 2000);
  const bool fixDisparity = cfg.fix_disparity;
  auto depthCameraInfo = cfg.alignToColor() ? colorCameraInfo : rightCameraInfo;

  // Publishers (one independent topic per stream)
  std::vector<std::unique_ptr<ImagePublisher>> imagePublishers;
  std::unique_ptr<DisparityPublisher> disparityPublisher;
  std::unique_ptr<ImuPublisher> imuPublisher;
  std::unique_ptr<dai::rosBridge::ImuConverter> imuConverter;

  auto addImage = [&](
    const char * queue, const std::string & topic, ImagePublisher::Converter converter,
    const sensor_msgs::msg::CameraInfo & info, const std::string & cameraName) {
      imagePublishers.push_back(std::make_unique<ImagePublisher>(
        device.getOutputQueue(queue, kImageQueueSize, false), node, topic, std::move(converter),
        kImagePublishDepth, cameraName, info));
    };
  auto bridge = [](dai::rosBridge::ImageConverter & converter) -> ImagePublisher::Converter {
      return [&converter](const std::shared_ptr<dai::ImgFrame> & f) {
               return converter.toRosMsgRawPtr(f);
             };
    };

  if (cfg.use_color) {
    addImage("color", "color/image",
      [&colorConverter](const std::shared_ptr<dai::ImgFrame> & f) {
        return colorConverter.convert(f);
      }, colorCameraInfo, "color");
  }
  if (cfg.use_raw) {
    addImage("left", "left/image", bridge(leftConverter), leftCameraInfo, "left");
    addImage("right", "right/image", bridge(rightConverter), rightCameraInfo, "right");
  }
  if (cfg.use_rect) {
    addImage("left_rect", "left_rect/image", bridge(leftConverter), leftCameraInfo, "left_rect");
    addImage("right_rect", "right_rect/image", bridge(rightConverter), rightCameraInfo,
      "right_rect");
  }
  if (cfg.use_depth) {
    addImage("depth", "stereo/depth", bridge(depthConverter), depthCameraInfo, "stereo");
  }
  if (cfg.use_disparity) {
    disparityPublisher = std::make_unique<DisparityPublisher>(
      device.getOutputQueue("disparity", kImageQueueSize, false), node, "stereo/disparity",
      [&dispConverter, fixDisparity, disparityFocal, disparityBaseline](
        const std::shared_ptr<dai::ImgFrame> & f) {
        std::deque<stereo_msgs::msg::DisparityImage> msgs;
        dispConverter.toRosMsg(f, msgs);
        auto msg = std::move(msgs.front());
        if (fixDisparity) {
          msg.f = disparityFocal;
          msg.t = disparityBaseline;
          msg.min_disparity = disparityFocal * disparityBaseline / kMaxDepth;
          msg.max_disparity = disparityFocal * disparityBaseline / kMinDepth;
        }
        return msg;
      }, kImagePublishDepth, "disparity", rightCameraInfo);
  }
  if (cfg.use_imu) {
    imuConverter = std::make_unique<dai::rosBridge::ImuConverter>(
      cfg.tfPrefix + "_imu_frame", dai::ros::ImuSyncMethod::LINEAR_INTERPOLATE_GYRO, 0.0, 0.02);
    imuPublisher = std::make_unique<ImuPublisher>(
      device.getOutputQueue("imu", kImuQueueSize, false), node, std::string("imu"),
      std::bind(&dai::rosBridge::ImuConverter::toRosMsg, imuConverter.get(),
        std::placeholders::_1, std::placeholders::_2),
      kImuPublishDepth, "", "imu");
    imuPublisher->addPublisherCallback();
  }

  // Declared after every converter/publisher so it is destroyed first: it stops the DepthAI
  // reading threads before the objects used by their callbacks disappear.
  QueueCloser queueCloser;
  for (const auto & name : device.getOutputQueueNames()) {
    queueCloser.queues->push_back(device.getOutputQueue(name));
  }
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
    [queues = queueCloser.queues]() {QueueCloser::closeAll(queues);});

  // Watchdog: if the camera is lost (USB unplugged, firmware crash...) DepthAI closes the device
  // and the queues stop producing frames. Report it and exit instead of staying silent.
  bool cameraLost = false;
  auto watchdog = node->create_wall_timer(kWatchdogPeriod, [&]() {
        bool lost = device.isClosed();
        for (const auto & pub : imagePublishers) {
          lost = lost || pub->secondsSinceLastFrame() > kStreamTimeout;
        }
        if (disparityPublisher) {
          lost = lost || disparityPublisher->secondsSinceLastFrame() > kStreamTimeout;
        }
        if (lost) {
          RCLCPP_FATAL(logger,
            "Connection with the camera lost (USB unplugged, camera error or no frames for %.0f s). "
            "Exiting.", kStreamTimeout);
          cameraLost = true;
          rclcpp::shutdown();
        }
      });

  // Spins the node. Publishing is done by the DepthAI callback threads.
  rclcpp::spin(node);

  return cameraLost ? 2 : 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("camera_node");

  int ret = 0;
  try {
    ret = run(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "Camera node failed: %s", e.what());
    ret = 1;
  }
  rclcpp::shutdown();
  return ret;
}
