// Copyright (C) 2020 LP-Research Inc.
// ROS 2 port for the tracked snow robot. SPDX-License-Identifier: MIT

#include <OpenZen.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kEarthGravity = 9.81;
constexpr double kMicroTeslaToTesla = 1.0e-6;

template<typename CovarianceT>
void set_diagonal(CovarianceT & covariance, const std::vector<double> & diagonal)
{
  covariance.fill(0.0);
  covariance[0] = diagonal.at(0);
  covariance[4] = diagonal.at(1);
  covariance[8] = diagonal.at(2);
}
}  // namespace

class OpenZenNode : public rclcpp::Node
{
public:
  OpenZenNode()
  : Node("openzen_node")
  {
    sensor_name_ = declare_parameter<std::string>("sensor_name", "");
    sensor_interface_ = declare_parameter<std::string>("sensor_interface", "LinuxDevice");
    baudrate_ = declare_parameter<int>("baudrate", 0);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    frame_id_gnss_ = declare_parameter<std::string>("frame_id_gnss", "gnss_link");
    openzen_verbose_ = declare_parameter<bool>("openzen_verbose", false);
    discovery_timeout_sec_ = declare_parameter<double>("discovery_timeout_sec", 10.0);

    orientation_covariance_ = covariance_parameter(
      "orientation_covariance_diagonal", {0.0025, 0.0025, 0.0009});
    angular_velocity_covariance_ = covariance_parameter(
      "angular_velocity_covariance_diagonal", {0.0004, 0.0004, 0.0001});
    linear_acceleration_covariance_ = covariance_parameter(
      "linear_acceleration_covariance_diagonal", {0.01, 0.01, 0.01});

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("data", rclcpp::QoS(20));
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("mag", rclcpp::QoS(20));
    autocalibration_status_pub_ = create_publisher<std_msgs::msg::Bool>(
      "is_autocalibration_active", rclcpp::QoS(1).transient_local().reliable());

    autocalibration_service_ = create_service<std_srvs::srv::SetBool>(
      "enable_gyro_autocalibration",
      std::bind(
        &OpenZenNode::set_autocalibration, this, std::placeholders::_1,
        std::placeholders::_2));
    gyrocalibration_service_ = create_service<std_srvs::srv::Trigger>(
      "calibrate_gyroscope",
      std::bind(
        &OpenZenNode::calibrate_gyroscope, this, std::placeholders::_1,
        std::placeholders::_2));
    reset_heading_service_ = create_service<std_srvs::srv::Trigger>(
      "reset_heading",
      std::bind(
        &OpenZenNode::reset_heading, this, std::placeholders::_1,
        std::placeholders::_2));

    if (!connect_sensor()) {
      throw std::runtime_error("OpenZen sensor initialization failed");
    }

    event_timer_ = create_wall_timer(
      std::chrono::milliseconds(1), std::bind(&OpenZenNode::poll_events, this));
    RCLCPP_INFO(get_logger(), "OpenZen data streaming started");
  }

private:
  enum class DefaultGyro { Gyro1, Gyro2 };

  std::array<double, 9> covariance_parameter(
    const std::string & name, const std::vector<double> & default_value)
  {
    const auto values = declare_parameter<std::vector<double>>(name, default_value);
    if (values.size() != 3 || values[0] < 0.0 || values[1] < 0.0 || values[2] < 0.0) {
      throw std::invalid_argument(name + " must contain three non-negative variances");
    }
    std::array<double, 9> covariance{};
    set_diagonal(covariance, values);
    return covariance;
  }

  bool connect_sensor()
  {
    auto client_pair = zen::make_client();
    if (client_pair.first != ZenError_None) {
      RCLCPP_ERROR(get_logger(), "Cannot start OpenZen (error %d)", client_pair.first);
      return false;
    }
    zen_client_ = std::make_unique<zen::ZenClient>(std::move(client_pair.second));
    ZenSetLogLevel(openzen_verbose_ ? ZenLogLevel_Debug : ZenLogLevel_Off);

    if (sensor_name_.empty()) {
      if (!connect_discovered_sensor()) {
        return false;
      }
    } else {
      RCLCPP_INFO(
        get_logger(), "Connecting directly to %s through %s", sensor_name_.c_str(),
        sensor_interface_.c_str());
      auto sensor_pair = zen_client_->obtainSensorByName(
        sensor_interface_, sensor_name_, static_cast<uint32_t>(std::max(baudrate_, 0)));
      if (sensor_pair.first != ZenSensorInitError_None) {
        RCLCPP_ERROR(
          get_logger(), "Cannot connect directly to OpenZen sensor (error %d). "
          "Check the device path and serial-device permissions.", sensor_pair.first);
        return false;
      }
      zen_sensor_ = std::make_unique<zen::ZenSensor>(std::move(sensor_pair.second));
    }

    configure_device_convention();
    return configure_components();
  }

  bool connect_discovered_sensor()
  {
    RCLCPP_INFO(get_logger(), "Discovering OpenZen sensors");
    if (zen_client_->listSensorsAsync() != ZenError_None) {
      RCLCPP_ERROR(get_logger(), "OpenZen could not start sensor discovery");
      return false;
    }

    bool listing_done = false;
    bool sensor_found = false;
    ZenSensorDesc first_sensor{};
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(discovery_timeout_sec_);

    while (rclcpp::ok() && !listing_done && std::chrono::steady_clock::now() < deadline) {
      auto event = zen_client_->waitForNextEventFor(std::chrono::milliseconds(200));
      if (!event || event->component.handle) {
        continue;
      }
      if (event->eventType == ZenEventType_SensorFound) {
        if (!sensor_found) {
          first_sensor = event->data.sensorFound;
          sensor_found = true;
        }
        RCLCPP_INFO(
          get_logger(), "Found OpenZen sensor %s on %s",
          event->data.sensorFound.serialNumber, event->data.sensorFound.ioType);
      } else if (
        event->eventType == ZenEventType_SensorListingProgress &&
        event->data.sensorListingProgress.progress >= 1.0f)
      {
        listing_done = true;
      }
    }

    if (!sensor_found) {
      RCLCPP_ERROR(
        get_logger(), "No OpenZen sensor found within %.1f seconds", discovery_timeout_sec_);
      return false;
    }

    if (baudrate_ > 0) {
      first_sensor.baudRate = static_cast<uint32_t>(baudrate_);
    }
    RCLCPP_INFO(
      get_logger(), "Connecting to discovered sensor %s on %s", first_sensor.serialNumber,
      first_sensor.ioType);
    auto sensor_pair = zen_client_->obtainSensor(first_sensor);
    if (sensor_pair.first != ZenSensorInitError_None) {
      RCLCPP_ERROR(
        get_logger(), "Cannot connect to discovered OpenZen sensor (error %d). "
        "Check serial-device permissions.", sensor_pair.first);
      return false;
    }
    zen_sensor_ = std::make_unique<zen::ZenSensor>(std::move(sensor_pair.second));
    return true;
  }

  void configure_device_convention()
  {
    const std::string device_name = zen_sensor_->deviceName();
    RCLCPP_INFO(get_logger(), "Connected OpenZen device: %s", device_name.c_str());

    if (
      device_name.find("CURS3") != std::string::npos ||
      device_name.find("CU3") != std::string::npos ||
      device_name.find("URS3") != std::string::npos ||
      device_name.find("UTTL3") != std::string::npos ||
      device_name.find("BE") != std::string::npos)
    {
      default_gyro_ = DefaultGyro::Gyro2;
    }

    convert_lpms_convention_ =
      device_name.find("LPMS-IG1") != std::string::npos ||
      device_name.find("LPMS-BE") != std::string::npos;
  }

  bool configure_components()
  {
    if (sensor_interface_ == "TestSensor") {
      imu_component_handle_.handle = 1;
    }

    auto imu_component = zen_sensor_->getAnyComponentOfType(g_zenSensorType_Imu);
    if (imu_component) {
      zen_imu_ = std::make_unique<zen::ZenSensorComponent>(std::move(*imu_component));
      imu_component_handle_ = zen_imu_->component();
      RCLCPP_INFO(get_logger(), "IMU component found");
      publish_autocalibration_status();
    } else if (sensor_interface_ == "TestSensor") {
      RCLCPP_INFO(get_logger(), "Using the OpenZen virtual IMU component");
    } else {
      RCLCPP_ERROR(get_logger(), "Connected sensor has no IMU component");
      return false;
    }

    auto gnss_component = zen_sensor_->getAnyComponentOfType(g_zenSensorType_Gnss);
    if (gnss_component) {
      zen_gnss_ = std::make_unique<zen::ZenSensorComponent>(std::move(*gnss_component));
      gnss_component_handle_ = zen_gnss_->component();
      nav_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("nav", rclcpp::QoS(10));
      RCLCPP_INFO(get_logger(), "GNSS component found");
    }
    return true;
  }

  void poll_events()
  {
    // Drain a bounded number per callback so other ROS callbacks remain responsive.
    for (int count = 0; count < 64; ++count) {
      auto event = zen_client_->pollNextEvent();
      if (!event) {
        return;
      }
      handle_event(*event);
    }
  }

  void handle_event(const ZenEvent & event)
  {
    if (!event.component.handle) {
      if (event.eventType == ZenEventType_SensorDisconnected) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "OpenZen sensor disconnected");
      }
      return;
    }
    if (event.component == imu_component_handle_ && event.eventType == ZenEventType_ImuData) {
      publish_imu(event.data.imuData);
    } else if (
      event.component == gnss_component_handle_ && event.eventType == ZenEventType_GnssData)
    {
      publish_gnss(event.data.gnssData);
    }
  }

  void publish_imu(const ZenImuData & data)
  {
    sensor_msgs::msg::Imu imu;
    sensor_msgs::msg::MagneticField mag;
    const auto stamp = now();
    imu.header.stamp = stamp;
    imu.header.frame_id = frame_id_;

    imu.orientation.w = data.q[0];
    const double quaternion_sign = convert_lpms_convention_ ? -1.0 : 1.0;
    imu.orientation.x = quaternion_sign * data.q[1];
    imu.orientation.y = quaternion_sign * data.q[2];
    imu.orientation.z = quaternion_sign * data.q[3];

    const float * gyro = default_gyro_ == DefaultGyro::Gyro2 ? data.g2 : data.g1;
    imu.angular_velocity.x = gyro[0] * kDegToRad;
    imu.angular_velocity.y = gyro[1] * kDegToRad;
    imu.angular_velocity.z = gyro[2] * kDegToRad;

    const double acceleration_sign = convert_lpms_convention_ ? -1.0 : 1.0;
    imu.linear_acceleration.x = acceleration_sign * data.a[0] * kEarthGravity;
    imu.linear_acceleration.y = acceleration_sign * data.a[1] * kEarthGravity;
    imu.linear_acceleration.z = acceleration_sign * data.a[2] * kEarthGravity;
    imu.orientation_covariance = orientation_covariance_;
    imu.angular_velocity_covariance = angular_velocity_covariance_;
    imu.linear_acceleration_covariance = linear_acceleration_covariance_;

    mag.header.stamp = stamp;
    mag.header.frame_id = frame_id_;
    mag.magnetic_field.x = data.b[0] * kMicroTeslaToTesla;
    mag.magnetic_field.y = data.b[1] * kMicroTeslaToTesla;
    mag.magnetic_field.z = data.b[2] * kMicroTeslaToTesla;

    imu_pub_->publish(imu);
    mag_pub_->publish(mag);
  }

  void publish_gnss(const ZenGnssData & data)
  {
    if (!nav_pub_) {
      return;
    }
    sensor_msgs::msg::NavSatFix nav;
    nav.header.stamp = now();
    nav.header.frame_id = frame_id_gnss_;
    nav.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    if (
      data.fixType == ZenGnssFixType_2dFix || data.fixType == ZenGnssFixType_3dFix ||
      data.fixType == ZenGnssFixType_GnssAndDeadReckoning)
    {
      nav.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    }
    if (
      data.carrierPhaseSolution == ZenGnssFixCarrierPhaseSolution_FloatAmbiguities ||
      data.carrierPhaseSolution == ZenGnssFixCarrierPhaseSolution_FixedAmbiguities)
    {
      nav.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    }
    nav.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    nav.latitude = data.latitude;
    nav.longitude = data.longitude;
    nav.altitude = data.height;
    nav.position_covariance.fill(0.0);
    nav.position_covariance[0] = std::pow(data.horizontalAccuracy, 2);
    nav.position_covariance[4] = std::pow(data.horizontalAccuracy, 2);
    nav.position_covariance[8] = std::pow(data.verticalAccuracy, 2);
    nav.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    nav_pub_->publish(nav);
  }

  void publish_autocalibration_status()
  {
    if (!zen_imu_) {
      return;
    }
    auto result = zen_imu_->getBoolProperty(ZenImuProperty_GyrUseAutoCalibration);
    if (result.first != ZenError_None) {
      RCLCPP_WARN(get_logger(), "Could not read gyroscope autocalibration state");
      return;
    }
    std_msgs::msg::Bool status;
    status.data = result.second;
    autocalibration_status_pub_->publish(status);
  }

  void set_autocalibration(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response)
  {
    if (!zen_imu_) {
      response->success = false;
      response->message = "No controllable IMU component is available";
      return;
    }
    const auto error = zen_imu_->setBoolProperty(
      ZenImuProperty_GyrUseAutoCalibration, request->data);
    response->success = error == ZenError_None;
    response->message = response->success ?
      "Gyroscope autocalibration state updated" : "Failed to update autocalibration state";
    publish_autocalibration_status();
  }

  void calibrate_gyroscope(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (!zen_imu_) {
      response->success = false;
      response->message = "No controllable IMU component is available";
      return;
    }
    RCLCPP_INFO(get_logger(), "Keep the sensor stationary during gyroscope calibration");
    const auto error = zen_imu_->executeProperty(ZenImuProperty_CalibrateGyro);
    response->success = error == ZenError_None;
    response->message = response->success ?
      "Gyroscope calibration started; keep the sensor stationary for 4 seconds" :
      "Gyroscope calibration command failed";
  }

  void reset_heading(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (!zen_imu_) {
      response->success = false;
      response->message = "No controllable IMU component is available";
      return;
    }
    const auto error = zen_imu_->setInt32Property(ZenImuProperty_OrientationOffsetMode, 1);
    response->success = error == ZenError_None;
    response->message = response->success ? "Heading reset" : "Heading reset failed";
  }

  std::string sensor_name_;
  std::string sensor_interface_;
  std::string frame_id_;
  std::string frame_id_gnss_;
  int baudrate_{0};
  bool openzen_verbose_{false};
  double discovery_timeout_sec_{10.0};
  DefaultGyro default_gyro_{DefaultGyro::Gyro1};
  bool convert_lpms_convention_{false};

  std::array<double, 9> orientation_covariance_{};
  std::array<double, 9> angular_velocity_covariance_{};
  std::array<double, 9> linear_acceleration_covariance_{};

  std::unique_ptr<zen::ZenClient> zen_client_;
  std::unique_ptr<zen::ZenSensor> zen_sensor_;
  std::unique_ptr<zen::ZenSensorComponent> zen_imu_;
  std::unique_ptr<zen::ZenSensorComponent> zen_gnss_;
  ZenComponentHandle_t imu_component_handle_{0};
  ZenComponentHandle_t gnss_component_handle_{0};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr nav_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr autocalibration_status_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr autocalibration_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr gyrocalibration_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_heading_service_;
  rclcpp::TimerBase::SharedPtr event_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<OpenZenNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("openzen_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
