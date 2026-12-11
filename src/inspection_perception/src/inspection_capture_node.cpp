// =============================================================================
// inspection_capture_node.cpp
//
// 本节点负责“巡检证据采集与红色目标检测”，不负责导航决策。
//
// 工作流程：
//   1. 持续缓存最新 /camera/image_raw、/camera/camera_info 和 /scan；
//   2. 等待 /inspection/capture Trigger 服务；
//   3. 服务触发时检查图像和 CameraInfo 是否存在以及是否新鲜；
//   4. 按图像时间戳查询 map -> base_link TF；
//   5. 使用 HSV 颜色分割检测红色目标；
//   6. 用相机方位角和 LiDAR 回波估计目标在 map 中的二维位置；
//   7. 保存原始 PNG 和带检测框的调试图；
//   8. 把时间戳、相机内参、地图位姿和检测/定位结果写入同名 JSON。
//
// 为什么要检查“数据年龄”：
// 相机中断后，节点中的 latest_image_ 仍然会保留最后一张旧图。如果没有年龄
// 检查，服务会误把历史图像当作当前巡检证据。
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "inspection_interfaces/msg/inspection_capture_result.hpp"
#include "inspection_interfaces/msg/inspection_target.hpp"
#include "inspection_interfaces/srv/capture_inspection.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/time.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace
{

using namespace std::chrono_literals;

// 计算某个数据从接收到现在已经过去多少秒。
double seconds_since(
  std::chrono::steady_clock::time_point now,
  std::chrono::steady_clock::time_point received_at)
{
  return std::chrono::duration_cast<std::chrono::duration<double>>(
    now - received_at).count();
}

// 将角度归一化到 [-pi, pi]，用于比较相机射线方位和 LaserScan 角度。
double normalize_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// JSON 字符串需要转义双引号、反斜杠和常见控制字符，否则元数据文件不合法。
std::string json_escape(const std::string & value)
{
  std::ostringstream escaped;
  for (const unsigned char character : value) {
    switch (character) {
      case '"':
        escaped << "\\\"";
        break;
      case '\\':
        escaped << "\\\\";
        break;
      case '\b':
        escaped << "\\b";
        break;
      case '\f':
        escaped << "\\f";
        break;
      case '\n':
        escaped << "\\n";
        break;
      case '\r':
        escaped << "\\r";
        break;
      case '\t':
        escaped << "\\t";
        break;
      default:
        if (character < 0x20) {
          escaped << "\\u"
                  << std::hex << std::setw(4) << std::setfill('0')
                  << static_cast<int>(character)
                  << std::dec;
        } else {
          escaped << static_cast<char>(character);
        }
    }
  }
  return escaped.str();
}

// NaN 和 Infinity 不是合法 JSON 数字，因此转成 null，便于下游解析器处理。
std::string json_number(double value)
{
  if (!std::isfinite(value)) {
    return "null";
  }

  std::ostringstream stream;
  stream << std::setprecision(12) << value;
  return stream.str();
}

// 支持在直接 ros2 run 时把 "~/data" 展开成用户主目录。
std::filesystem::path expand_user_path(const std::string & raw_path)
{
  if (raw_path == "~") {
    const char * home = std::getenv("HOME");
    return home == nullptr ? std::filesystem::path(raw_path) : home;
  }

  if (raw_path.rfind("~/", 0) == 0) {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      return std::filesystem::path(home) / raw_path.substr(2);
    }
  }

  return std::filesystem::path(raw_path);
}

}  // namespace

// -----------------------------------------------------------------------------
// InspectionCaptureNode
//
// 图像、CameraInfo 和位姿都由各自的订阅回调持续更新。服务回调不直接读取
// 相机，而是复制“最新快照”，因此各订阅回调不会因为保存图像而被长期阻塞。
// -----------------------------------------------------------------------------
class InspectionCaptureNode : public rclcpp::Node
{
public:
  using CaptureInspection = inspection_interfaces::srv::CaptureInspection;
  using CaptureResult = inspection_interfaces::msg::InspectionCaptureResult;
  using InspectionTarget = inspection_interfaces::msg::InspectionTarget;

  InspectionCaptureNode()
  : Node("inspection_capture_node")
  {
    // 输入回调使用 Reentrant 组，允许图像、CameraInfo 和位姿回调并发更新缓存。
    // 所有缓存访问仍由 data_mutex_ 保护。
    data_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    // 服务回调保持互斥，确保同一时刻只执行一次文件保存和序号递增。
    service_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    load_parameters();

    // rclcpp 的订阅接口通过 SubscriptionOptions 指定回调组。
    rclcpp::SubscriptionOptions data_subscription_options;
    data_subscription_options.callback_group = data_callback_group_;

    // 相机和 CameraInfo 使用 SENSOR_DATA QoS：
    // 优先保证低延迟，允许 DDS 丢弃来不及处理的旧帧。
    image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_,
      rclcpp::SensorDataQoS().keep_last(1),
      std::bind(
        &InspectionCaptureNode::handle_image,
        this,
        std::placeholders::_1),
      data_subscription_options);

    camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_,
      rclcpp::SensorDataQoS().keep_last(1),
      std::bind(
        &InspectionCaptureNode::handle_camera_info,
        this,
        std::placeholders::_1),
      data_subscription_options);

    // 2D LiDAR 用于给相机方位角提供真实距离。
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS().keep_last(1),
      std::bind(
        &InspectionCaptureNode::handle_scan,
        this,
        std::placeholders::_1),
      data_subscription_options);

    // AMCL 位姿消息数据量小，使用可靠 QoS 即可。
    // TF Buffer 保存最近一段时间的坐标变换。抓拍时使用图像 header.stamp
    // 查询同一时刻的机器人位姿，而不是使用“最后一次收到的 AMCL 消息”。
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    // lookupTransform 使用非零 timeout 时，Buffer 需要专用线程持续清理和
    // 处理缓存；否则 tf2 会报告 timeout 查询无效。
    tf_buffer_->setUsingDedicatedThread(true);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
      *tf_buffer_,
      this,
      false);

    // 抓拍结果以结构化消息发布，供巡检报告节点和 RViz 使用。
    capture_result_publisher_ = create_publisher<CaptureResult>(
      result_topic_,
      rclcpp::QoS(10).reliable());

    // CaptureInspection 请求携带 mission 和 waypoint 上下文，
    // 响应返回路径、机器人位姿以及结构化目标列表。
    capture_service_ = create_service<CaptureInspection>(
      service_name_,
      std::bind(
        &InspectionCaptureNode::handle_capture,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
      rclcpp::ServicesQoS(),
      service_callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "Inspection capture ready: service='%s', output='%s', "
      "red_detection=%s",
      service_name_.c_str(),
      output_directory_.c_str(),
      detect_red_targets_ ? "true" : "false");
  }

private:
  // 一个红色目标的检测结果。
  // bounding_box 使用图像像素坐标，原点位于左上角。
  struct RedTargetDetection
  {
    cv::Rect bounding_box;
    cv::Point2d center;
    double area_px;
    double fill_ratio;
  };

  // 检测框中心与 LiDAR 回波融合后的地图二维位置估计。
  struct MapTargetEstimate
  {
    bool valid{false};
    std::string status;
    double camera_bearing_rad{0.0};
    double lidar_beam_angle_rad{0.0};
    double range_m{0.0};
    geometry_msgs::msg::Point map_position;
  };

  // ---------------------------------------------------------------------------
  // 参数加载
  // ---------------------------------------------------------------------------
  void load_parameters()
  {
    service_name_ =
      declare_parameter<std::string>("service_name", "inspection/capture");
    result_topic_ =
      declare_parameter<std::string>(
      "result_topic",
      "inspection/capture_result");
    image_topic_ =
      declare_parameter<std::string>("image_topic", "/camera/image_raw");
    camera_info_topic_ =
      declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    scan_topic_ =
      declare_parameter<std::string>("scan_topic", "/scan");
    pose_target_frame_ =
      declare_parameter<std::string>("pose_target_frame", "map");
    pose_source_frame_ =
      declare_parameter<std::string>("pose_source_frame", "base_link");
    tf_timeout_sec_ =
      declare_parameter<double>("tf_timeout_sec", 0.20);

    max_image_age_sec_ =
      declare_parameter<double>("max_image_age_sec", 2.0);
    max_camera_info_age_sec_ =
      declare_parameter<double>("max_camera_info_age_sec", 2.0);
    max_scan_age_sec_ =
      declare_parameter<double>("max_scan_age_sec", 1.0);

    require_camera_info_ =
      declare_parameter<bool>("require_camera_info", true);
    require_lidar_ =
      declare_parameter<bool>("require_lidar", true);
    scan_angle_window_rad_ =
      declare_parameter<double>("scan_angle_window_rad", 0.035);

    detect_red_targets_ =
      declare_parameter<bool>("detect_red_targets", true);
    save_annotated_image_ =
      declare_parameter<bool>("save_annotated_image", true);
    min_red_area_px_ =
      declare_parameter<double>("min_red_area_px", 500.0);
    min_red_fill_ratio_ =
      declare_parameter<double>("min_red_fill_ratio", 0.25);
    hsv_saturation_min_ =
      declare_parameter<int>("hsv_saturation_min", 120);
    hsv_value_min_ =
      declare_parameter<int>("hsv_value_min", 70);
    red_hue_max_low_ =
      declare_parameter<int>("red_hue_max_low", 10);
    red_hue_min_high_ =
      declare_parameter<int>("red_hue_min_high", 170);
    morphology_kernel_px_ =
      declare_parameter<int>("morphology_kernel_px", 5);

    output_directory_ =
      declare_parameter<std::string>(
      "output_directory",
      "/tmp/inspection_capture");

    if (service_name_.empty() ||
      result_topic_.empty() ||
      image_topic_.empty() ||
      camera_info_topic_.empty() ||
      scan_topic_.empty() ||
      pose_target_frame_.empty() ||
      pose_source_frame_.empty() ||
      output_directory_.empty())
    {
      throw std::runtime_error(
              "Service, topic and output_directory parameters must not be empty");
    }

    if (max_image_age_sec_ <= 0.0 ||
      max_camera_info_age_sec_ <= 0.0 ||
      max_scan_age_sec_ <= 0.0 ||
      scan_angle_window_rad_ <= 0.0 ||
      tf_timeout_sec_ < 0.0)
    {
      throw std::runtime_error("Maximum data age parameters must be > 0");
    }

    if (min_red_area_px_ < 0.0 ||
      min_red_fill_ratio_ < 0.0 ||
      min_red_fill_ratio_ > 1.0 ||
      hsv_saturation_min_ < 0 ||
      hsv_saturation_min_ > 255 ||
      hsv_value_min_ < 0 ||
      hsv_value_min_ > 255 ||
      red_hue_max_low_ < 0 ||
      red_hue_max_low_ > 180 ||
      red_hue_min_high_ < 0 ||
      red_hue_min_high_ > 180 ||
      red_hue_max_low_ >= red_hue_min_high_ ||
      morphology_kernel_px_ <= 0 ||
      morphology_kernel_px_ % 2 == 0)
    {
      throw std::runtime_error(
              "Invalid red detection thresholds: area/fill ratio, HSV ranges, "
              "and a positive odd morphology kernel are required");
    }

    output_directory_ = expand_user_path(output_directory_).string();
  }

  // ---------------------------------------------------------------------------
  // 订阅回调：只更新最新缓存，不在高频回调中写文件。
  // ---------------------------------------------------------------------------
  void handle_image(const sensor_msgs::msg::Image::ConstSharedPtr image)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_image_ = image;
    latest_image_received_at_ = std::chrono::steady_clock::now();
  }

  void handle_camera_info(
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_camera_info_ = camera_info;
    latest_camera_info_received_at_ = std::chrono::steady_clock::now();
  }

  void handle_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_scan_ = scan;
    latest_scan_received_at_ = std::chrono::steady_clock::now();
  }

  // ---------------------------------------------------------------------------
  // 红色目标检测
  //
  // HSV 色相接近 0/180 的区域都代表红色。OpenCV 的 H 范围是 0~180，
  // 因此红色被拆成低色相和高色相两个区间，再做并集。
  // ---------------------------------------------------------------------------
  std::vector<RedTargetDetection> detect_red_targets(
    const cv::Mat & bgr_image) const
  {
    std::vector<RedTargetDetection> detections;
    if (!detect_red_targets_ || bgr_image.empty()) {
      return detections;
    }

    cv::Mat hsv_image;
    cv::Mat low_red_mask;
    cv::Mat high_red_mask;
    cv::Mat red_mask;

    cv::cvtColor(bgr_image, hsv_image, cv::COLOR_BGR2HSV);

    cv::inRange(
      hsv_image,
      cv::Scalar(0, hsv_saturation_min_, hsv_value_min_),
      cv::Scalar(red_hue_max_low_, 255, 255),
      low_red_mask);

    cv::inRange(
      hsv_image,
      cv::Scalar(red_hue_min_high_, hsv_saturation_min_, hsv_value_min_),
      cv::Scalar(180, 255, 255),
      high_red_mask);

    cv::bitwise_or(low_red_mask, high_red_mask, red_mask);

    // 先开运算去掉小噪点，再闭运算连接目标内部的小孔洞。
    const cv::Mat kernel = cv::getStructuringElement(
      cv::MORPH_ELLIPSE,
      cv::Size(morphology_kernel_px_, morphology_kernel_px_));
    cv::morphologyEx(red_mask, red_mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(red_mask, red_mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(
      red_mask,
      contours,
      cv::RETR_EXTERNAL,
      cv::CHAIN_APPROX_SIMPLE);

    for (const auto & contour : contours) {
      const double contour_area = cv::contourArea(contour);
      if (contour_area < min_red_area_px_) {
        continue;
      }

      const cv::Rect bounding_box = cv::boundingRect(contour);
      const double rectangle_area =
        static_cast<double>(bounding_box.width) * bounding_box.height;
      if (rectangle_area <= 0.0) {
        continue;
      }

      // 填充率 = 前景像素面积 / 外接矩形面积。
      // 该过滤可以排除细长红色边缘和零散反光。
      const double fill_ratio = contour_area / rectangle_area;
      if (fill_ratio < min_red_fill_ratio_) {
        continue;
      }

      RedTargetDetection detection;
      detection.bounding_box = bounding_box;
      detection.center = cv::Point2d(
        bounding_box.x + bounding_box.width * 0.5,
        bounding_box.y + bounding_box.height * 0.5);
      detection.area_px = contour_area;
      detection.fill_ratio = fill_ratio;
      detections.push_back(detection);
    }

    // 大目标优先，便于日志中首先看到主要目标。
    std::sort(
      detections.begin(),
      detections.end(),
      [](const RedTargetDetection & left, const RedTargetDetection & right)
      {
        return left.area_px > right.area_px;
      });
    return detections;
  }

  // 在图像副本上绘制绿色边界框、中心点和序号。
  void draw_detections(
    cv::Mat & image,
    const std::vector<RedTargetDetection> & detections) const
  {
    const cv::Scalar green(0, 255, 0);
    for (std::size_t index = 0; index < detections.size(); ++index) {
      const auto & detection = detections[index];
      cv::rectangle(image, detection.bounding_box, green, 2);
      cv::circle(
        image,
        cv::Point(
          static_cast<int>(std::lround(detection.center.x)),
          static_cast<int>(std::lround(detection.center.y))),
        4,
        green,
        cv::FILLED);
      cv::putText(
        image,
        "red_" + std::to_string(index + 1),
        cv::Point(
          detection.bounding_box.x,
          std::max(18, detection.bounding_box.y - 6)),
        cv::FONT_HERSHEY_SIMPLEX,
        0.55,
        green,
        2);
    }
  }

  // ---------------------------------------------------------------------------
  // 将检测框中心投影到 LiDAR 平面，再转换到 map。
  //
  // 关键点是“像素只提供方位角，不提供距离”：
  // 1. 用 fx、fy、cx、cy 把像素中心变成相机光学坐标系射线；
  // 2. 用图像时刻的 TF 把射线旋转到 LiDAR 坐标系；
  // 3. 根据射线方位在 LaserScan 中寻找最近的有限回波；
  // 4. 用回波距离计算 LiDAR 平面上的点；
  // 5. 用扫描时刻的 TF 把点转换到 map。
  // ---------------------------------------------------------------------------
  MapTargetEstimate estimate_target_map_position(
    const RedTargetDetection & detection,
    const sensor_msgs::msg::Image::ConstSharedPtr & image,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan) const
  {
    MapTargetEstimate estimate;

    if (!camera_info) {
      estimate.status = "missing_camera_info";
      return estimate;
    }
    if (!scan) {
      estimate.status = "missing_lidar_scan";
      return estimate;
    }
    if (camera_info->k[0] <= 0.0 ||
      camera_info->k[4] <= 0.0 ||
      image->header.frame_id.empty())
    {
      estimate.status = "invalid_camera_model";
      return estimate;
    }
    if (scan->angle_increment == 0.0f || scan->ranges.empty()) {
      estimate.status = "invalid_lidar_scan";
      return estimate;
    }

    // 像素坐标 -> 相机光学坐标系中的单位深度射线。
    geometry_msgs::msg::PointStamped camera_origin;
    camera_origin.header = image->header;
    camera_origin.point.x = 0.0;
    camera_origin.point.y = 0.0;
    camera_origin.point.z = 0.0;

    geometry_msgs::msg::PointStamped camera_ray_point;
    camera_ray_point.header = image->header;
    camera_ray_point.point.x =
      (detection.center.x - camera_info->k[2]) / camera_info->k[0];
    camera_ray_point.point.y =
      (detection.center.y - camera_info->k[5]) / camera_info->k[4];
    camera_ray_point.point.z = 1.0;

    geometry_msgs::msg::PointStamped lidar_origin;
    geometry_msgs::msg::PointStamped lidar_ray_point;
    try {
      const auto camera_to_lidar = tf_buffer_->lookupTransform(
        scan->header.frame_id,
        image->header.frame_id,
        image->header.stamp,
        tf2::durationFromSec(tf_timeout_sec_));
      tf2::doTransform(camera_origin, lidar_origin, camera_to_lidar);
      tf2::doTransform(camera_ray_point, lidar_ray_point, camera_to_lidar);
    } catch (const tf2::TransformException &) {
      estimate.status = "camera_to_lidar_tf_failed";
      return estimate;
    }

    const double direction_x =
      lidar_ray_point.point.x - lidar_origin.point.x;
    const double direction_y =
      lidar_ray_point.point.y - lidar_origin.point.y;
    if (std::hypot(direction_x, direction_y) < 1.0e-6) {
      estimate.status = "invalid_camera_ray";
      return estimate;
    }

    const double camera_bearing = std::atan2(direction_y, direction_x);
    estimate.camera_bearing_rad = camera_bearing;

    // 把相机方位转换到 LaserScan 的角度范围内。
    double scan_angle = normalize_angle(camera_bearing);
    const double two_pi = 2.0 * std::acos(-1.0);
    if (scan_angle < scan->angle_min) {
      scan_angle += two_pi;
    }
    if (scan_angle > scan->angle_max) {
      scan_angle -= two_pi;
    }
    if (scan_angle < scan->angle_min || scan_angle > scan->angle_max) {
      estimate.status = "camera_bearing_outside_lidar_fov";
      return estimate;
    }

    const long center_index = std::lround(
      (scan_angle - scan->angle_min) / scan->angle_increment);
    const long max_delta = static_cast<long>(std::ceil(
        scan_angle_window_rad_ / std::abs(scan->angle_increment)));

    bool found_range = false;
    double selected_range = 0.0;
    double selected_beam_angle = 0.0;

    // 从中心光束向两侧搜索。第一个有效回波具有最小角度偏差。
    for (long delta = 0; delta <= max_delta && !found_range; ++delta) {
      for (int direction : {-1, 1}) {
        const long index = center_index + direction * delta;
        if (index < 0 ||
          static_cast<std::size_t>(index) >= scan->ranges.size())
        {
          continue;
        }

        const double range = scan->ranges[static_cast<std::size_t>(index)];
        if (!std::isfinite(range) ||
          range < scan->range_min ||
          range > scan->range_max)
        {
          continue;
        }

        selected_range = range;
        selected_beam_angle =
          scan->angle_min + index * scan->angle_increment;
        found_range = true;
        break;
      }
    }

    if (!found_range) {
      estimate.status = "no_valid_lidar_return";
      return estimate;
    }

    geometry_msgs::msg::PointStamped point_in_lidar;
    point_in_lidar.header = scan->header;
    point_in_lidar.point.x = selected_range * std::cos(selected_beam_angle);
    point_in_lidar.point.y = selected_range * std::sin(selected_beam_angle);
    point_in_lidar.point.z = 0.0;

    geometry_msgs::msg::PointStamped point_in_map;
    try {
      const auto lidar_to_map = tf_buffer_->lookupTransform(
        pose_target_frame_,
        scan->header.frame_id,
        scan->header.stamp,
        tf2::durationFromSec(tf_timeout_sec_));
      tf2::doTransform(point_in_lidar, point_in_map, lidar_to_map);
    } catch (const tf2::TransformException &) {
      estimate.status = "lidar_to_map_tf_failed";
      return estimate;
    }

    estimate.valid = true;
    estimate.status = "ok";
    estimate.lidar_beam_angle_rad = selected_beam_angle;
    estimate.range_m = selected_range;
    estimate.map_position = point_in_map.point;
    return estimate;
  }

  // ---------------------------------------------------------------------------
  // CaptureInspection 服务回调：生成一次完整巡检快照。
  // ---------------------------------------------------------------------------
  void handle_capture(
    const std::shared_ptr<CaptureInspection::Request> request,
    std::shared_ptr<CaptureInspection::Response> response)
  {
    auto & result = response->result;
    result.header.stamp = now();
    result.header.frame_id = pose_target_frame_;
    result.mission_id = request->mission_id;
    result.waypoint_name = request->waypoint_name;
    result.waypoint_index = request->waypoint_index;

    auto fail_capture = [this, &result](const std::string & message)
      {
        result.success = false;
        result.message = message;
        RCLCPP_WARN(get_logger(), "%s", result.message.c_str());
        capture_result_publisher_->publish(result);
      };

    sensor_msgs::msg::Image::ConstSharedPtr image;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;

    // 只在锁内复制 shared_ptr 和接收时间，png 编码和磁盘写入放在锁外，
    // 避免阻塞高频相机回调。
    {
      const auto now = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock(data_mutex_);

      if (latest_image_ &&
        seconds_since(now, latest_image_received_at_) <= max_image_age_sec_)
      {
        image = latest_image_;
      }

      if (latest_camera_info_ &&
        seconds_since(
          now, latest_camera_info_received_at_) <= max_camera_info_age_sec_)
      {
        camera_info = latest_camera_info_;
      }

      if (latest_scan_ &&
        seconds_since(now, latest_scan_received_at_) <= max_scan_age_sec_)
      {
        scan = latest_scan_;
      }

    }

    if (!image) {
      fail_capture("No fresh camera image received");
      return;
    }

    if (require_camera_info_ && !camera_info) {
      fail_capture("No fresh CameraInfo received");
      return;
    }

    if (require_lidar_ && !scan) {
      fail_capture("No fresh LaserScan received");
      return;
    }

    geometry_msgs::msg::TransformStamped robot_pose;
    try {
      // 使用图像时间戳而不是当前时间，保证位姿和图像属于同一采样时刻。
      robot_pose = tf_buffer_->lookupTransform(
        pose_target_frame_,
        pose_source_frame_,
        image->header.stamp,
        tf2::durationFromSec(tf_timeout_sec_));
    } catch (const tf2::TransformException & exception) {
      fail_capture(std::string("TF lookup failed: ") + exception.what());
      return;
    }

    cv_bridge::CvImageConstPtr cv_image;
    try {
      // 无论 Gazebo 输出 RGB8、RGBA8 还是其它受支持编码，
      // cv_bridge 都统一转换为 OpenCV 常用的 BGR8。
      cv_image = cv_bridge::toCvShare(
        image,
        sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & exception) {
      fail_capture(
        std::string("cv_bridge conversion failed: ") + exception.what());
      return;
    }

    if (!cv_image || cv_image->image.empty()) {
      fail_capture("Converted camera image is empty");
      return;
    }

    std::error_code filesystem_error;
    std::filesystem::create_directories(
      output_directory_,
      filesystem_error);
    if (filesystem_error) {
      fail_capture(
        "Failed to create output directory: " + filesystem_error.message());
      return;
    }

    ++capture_sequence_;

    std::ostringstream sequence_stream;
    sequence_stream << std::setw(6) << std::setfill('0') << capture_sequence_;

    const std::string stem =
      "capture_" + sequence_stream.str() +
      "_" + std::to_string(image->header.stamp.sec) +
      "_" + std::to_string(image->header.stamp.nanosec);

    const std::filesystem::path raw_image_path =
      std::filesystem::path(output_directory_) / (stem + ".png");
    const std::filesystem::path annotated_image_path =
      std::filesystem::path(output_directory_) / (stem + "_debug.png");
    const std::filesystem::path metadata_path =
      std::filesystem::path(output_directory_) / (stem + ".json");
    const std::filesystem::path temp_metadata_path =
      std::filesystem::path(output_directory_) / (stem + ".json.tmp");

    try {
      if (!cv::imwrite(raw_image_path.string(), cv_image->image)) {
        fail_capture(
          "OpenCV failed to write image: " + raw_image_path.string());
        return;
      }
    } catch (const cv::Exception & exception) {
      fail_capture(
        std::string("OpenCV image write exception: ") + exception.what());
      return;
    }

    // 检测结果只描述“这张图里看到了什么”，不影响抓拍本身是否成功。
    const auto detections = detect_red_targets(cv_image->image);
    std::vector<MapTargetEstimate> map_estimates;
    map_estimates.reserve(detections.size());
    std::size_t localized_target_count = 0;
    for (const auto & detection : detections) {
      auto estimate = estimate_target_map_position(
        detection,
        image,
        camera_info,
        scan);
      if (estimate.valid) {
        ++localized_target_count;
      }
      map_estimates.push_back(std::move(estimate));
    }

    if (save_annotated_image_) {
      cv::Mat annotated_image = cv_image->image.clone();
      draw_detections(annotated_image, detections);
      try {
        if (!cv::imwrite(
            annotated_image_path.string(),
            annotated_image))
        {
          fail_capture(
            "OpenCV failed to write annotated image: " +
            annotated_image_path.string());
          std::filesystem::remove(raw_image_path, filesystem_error);
          return;
        }
      } catch (const cv::Exception & exception) {
        fail_capture(
          std::string("OpenCV annotated image write exception: ") +
          exception.what());
        std::filesystem::remove(raw_image_path, filesystem_error);
        return;
      }
    }

    const auto captured_at = now();
    const bool metadata_written =
      write_metadata(
      temp_metadata_path,
      captured_at,
      image,
      camera_info,
      robot_pose,
      raw_image_path,
      save_annotated_image_ ? annotated_image_path :
        std::filesystem::path(),
      detections,
      map_estimates,
      scan);

    if (!metadata_written) {
      fail_capture(
        "Failed to write metadata: " + temp_metadata_path.string());
      std::filesystem::remove(raw_image_path, filesystem_error);
      if (save_annotated_image_) {
        std::filesystem::remove(annotated_image_path, filesystem_error);
      }
      std::filesystem::remove(temp_metadata_path, filesystem_error);
      return;
    }

    // 先写临时文件，再重命名，避免下游看到只写入了一半的 JSON。
    std::filesystem::rename(
      temp_metadata_path,
      metadata_path,
      filesystem_error);
    if (filesystem_error) {
      fail_capture(
        "Failed to finalize metadata: " + filesystem_error.message());
      std::filesystem::remove(raw_image_path, filesystem_error);
      if (save_annotated_image_) {
        std::filesystem::remove(annotated_image_path, filesystem_error);
      }
      std::filesystem::remove(temp_metadata_path, filesystem_error);
      return;
    }

    result.success = true;
    result.message =
      "Saved image=" + raw_image_path.string() +
      " annotated=" +
      (save_annotated_image_ ? annotated_image_path.string() : "disabled") +
      " red_targets=" + std::to_string(detections.size()) +
      " localized_targets=" + std::to_string(localized_target_count) +
      " metadata=" + metadata_path.string();
    result.raw_image_path = raw_image_path.string();
    result.annotated_image_path =
      save_annotated_image_ ? annotated_image_path.string() : "";
    result.metadata_path = metadata_path.string();
    result.robot_position.x = robot_pose.transform.translation.x;
    result.robot_position.y = robot_pose.transform.translation.y;
    result.robot_position.z = robot_pose.transform.translation.z;
    result.robot_orientation = robot_pose.transform.rotation;

    result.targets.reserve(detections.size());
    for (std::size_t index = 0; index < detections.size(); ++index) {
      const auto & detection = detections[index];
      const auto & estimate = map_estimates[index];

      InspectionTarget target;
      target.id = static_cast<int32_t>(index + 1);
      target.status = estimate.status;
      target.has_map_position = estimate.valid;
      target.map_position = estimate.map_position;
      target.range_m = estimate.range_m;
      target.camera_bearing_rad = estimate.camera_bearing_rad;
      target.lidar_beam_angle_rad = estimate.lidar_beam_angle_rad;
      target.center_u = detection.center.x;
      target.center_v = detection.center.y;
      target.area_px = detection.area_px;
      target.fill_ratio = detection.fill_ratio;
      result.targets.push_back(target);
    }

    capture_result_publisher_->publish(result);

    RCLCPP_INFO(
      get_logger(),
      "Capture #%llu saved: image='%s', debug='%s', red_targets=%zu, "
      "localized_targets=%zu, metadata='%s'",
      static_cast<unsigned long long>(capture_sequence_),
      raw_image_path.c_str(),
      save_annotated_image_ ? annotated_image_path.c_str() : "disabled",
      detections.size(),
      localized_target_count,
      metadata_path.c_str());
  }

  // 写 JSON 元数据。返回 false 表示文件创建或刷新失败。
  bool write_metadata(
    const std::filesystem::path & metadata_path,
    const rclcpp::Time & captured_at,
    const sensor_msgs::msg::Image::ConstSharedPtr & image,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & camera_info,
    const geometry_msgs::msg::TransformStamped & robot_pose,
    const std::filesystem::path & raw_image_path,
    const std::filesystem::path & annotated_image_path,
    const std::vector<RedTargetDetection> & detections,
    const std::vector<MapTargetEstimate> & map_estimates,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan)
  {
    std::ofstream output(metadata_path);
    if (!output.is_open()) {
      return false;
    }

    output << "{\n";
    output << "  \"sequence\": " << capture_sequence_ << ",\n";
    output << "  \"captured_at_ros_sec\": "
           << json_number(captured_at.seconds()) << ",\n";

    output << "  \"image\": {\n";
    output << "    \"raw_path\": \""
           << json_escape(raw_image_path.string()) << "\",\n";
    output << "    \"annotated_path\": ";
    if (!annotated_image_path.empty()) {
      output << "\"" << json_escape(annotated_image_path.string()) << "\"";
    } else {
      output << "null";
    }
    output << ",\n";
    output << "    \"frame_id\": \""
           << json_escape(image->header.frame_id) << "\",\n";
    output << "    \"stamp\": {\"sec\": " << image->header.stamp.sec
           << ", \"nanosec\": " << image->header.stamp.nanosec << "},\n";
    output << "    \"width\": " << image->width << ",\n";
    output << "    \"height\": " << image->height << ",\n";
    output << "    \"source_encoding\": \""
           << json_escape(image->encoding) << "\"\n";
    output << "  },\n";

    output << "  \"red_detection\": {\n";
    output << "    \"algorithm\": \"hsv_red\",\n";
    output << "    \"enabled\": "
           << (detect_red_targets_ ? "true" : "false") << ",\n";
    output << "    \"target_count\": " << detections.size() << ",\n";
    std::size_t localized_target_count = 0;
    for (const auto & estimate : map_estimates) {
      if (estimate.valid) {
        ++localized_target_count;
      }
    }
    output << "    \"localized_target_count\": "
           << localized_target_count << ",\n";
    output << "    \"lidar\": ";
    if (scan) {
      output << "{\"frame_id\": \"" << json_escape(scan->header.frame_id)
             << "\", \"stamp\": {\"sec\": " << scan->header.stamp.sec
             << ", \"nanosec\": " << scan->header.stamp.nanosec
             << "}, \"angle_increment_rad\": "
             << json_number(scan->angle_increment) << "},\n";
    } else {
      output << "null,\n";
    }
    output << "    \"thresholds\": {\n";
    output << "      \"min_area_px\": " << json_number(min_red_area_px_) << ",\n";
    output << "      \"min_fill_ratio\": "
           << json_number(min_red_fill_ratio_) << ",\n";
    output << "      \"saturation_min\": " << hsv_saturation_min_ << ",\n";
    output << "      \"value_min\": " << hsv_value_min_ << ",\n";
    output << "      \"hue_ranges\": [[0, " << red_hue_max_low_
           << "], [" << red_hue_min_high_ << ", 180]]\n";
    output << "    },\n";
    output << "    \"targets\": [";
    for (std::size_t index = 0; index < detections.size(); ++index) {
      if (index != 0) {
        output << ", ";
      }
      const auto & detection = detections[index];
      output << "{\"id\": " << index + 1
             << ", \"bounding_box\": {\"x\": " << detection.bounding_box.x
             << ", \"y\": " << detection.bounding_box.y
             << ", \"width\": " << detection.bounding_box.width
             << ", \"height\": " << detection.bounding_box.height
             << "}, \"center\": {\"x\": "
             << json_number(detection.center.x)
             << ", \"y\": " << json_number(detection.center.y)
             << "}, \"area_px\": " << json_number(detection.area_px)
             << ", \"fill_ratio\": "
             << json_number(detection.fill_ratio)
             << ", \"map_estimate\": ";

      const auto & estimate = map_estimates[index];
      output << "{\"status\": \"" << json_escape(estimate.status) << "\"";
      if (estimate.valid) {
        output << ", \"range_m\": " << json_number(estimate.range_m)
               << ", \"camera_bearing_rad\": "
               << json_number(estimate.camera_bearing_rad)
               << ", \"lidar_beam_angle_rad\": "
               << json_number(estimate.lidar_beam_angle_rad)
               << ", \"position\": {\"x\": "
               << json_number(estimate.map_position.x)
               << ", \"y\": " << json_number(estimate.map_position.y)
               << ", \"z\": " << json_number(estimate.map_position.z)
               << "}";
      }
      output << "}}";
    }
    output << "]\n";
    output << "  },\n";

    output << "  \"camera_info\": ";
    if (camera_info) {
      output << "{\n";
      output << "    \"frame_id\": \""
             << json_escape(camera_info->header.frame_id) << "\",\n";
      output << "    \"width\": " << camera_info->width << ",\n";
      output << "    \"height\": " << camera_info->height << ",\n";
      output << "    \"fx\": " << json_number(camera_info->k[0]) << ",\n";
      output << "    \"fy\": " << json_number(camera_info->k[4]) << ",\n";
      output << "    \"cx\": " << json_number(camera_info->k[2]) << ",\n";
      output << "    \"cy\": " << json_number(camera_info->k[5]) << "\n";
      output << "  },\n";
    } else {
      output << "null,\n";
    }

    output << "  \"robot_pose\": {\n";
    output << "    \"target_frame\": \""
           << json_escape(robot_pose.header.frame_id) << "\",\n";
    output << "    \"source_frame\": \""
           << json_escape(robot_pose.child_frame_id) << "\",\n";
    output << "    \"position\": {"
           << "\"x\": " << json_number(robot_pose.transform.translation.x)
           << ", \"y\": " << json_number(robot_pose.transform.translation.y)
           << ", \"z\": " << json_number(robot_pose.transform.translation.z)
           << "},\n";
    output << "    \"orientation\": {"
           << "\"x\": " << json_number(robot_pose.transform.rotation.x)
           << ", \"y\": " << json_number(robot_pose.transform.rotation.y)
           << ", \"z\": " << json_number(robot_pose.transform.rotation.z)
           << ", \"w\": " << json_number(robot_pose.transform.rotation.w)
           << "}\n";
    output << "  }\n";

    output << "}\n";
    output.flush();
    return output.good();
  }

  // ------------------------------ 参数 ------------------------------
  std::string service_name_;
  std::string result_topic_;
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string scan_topic_;
  std::string pose_target_frame_;
  std::string pose_source_frame_;
  double max_image_age_sec_{2.0};
  double max_camera_info_age_sec_{2.0};
  double max_scan_age_sec_{1.0};
  double tf_timeout_sec_{0.20};
  bool require_camera_info_{true};
  bool require_lidar_{true};
  double scan_angle_window_rad_{0.035};
  bool detect_red_targets_{true};
  bool save_annotated_image_{true};
  double min_red_area_px_{500.0};
  double min_red_fill_ratio_{0.25};
  int hsv_saturation_min_{120};
  int hsv_value_min_{70};
  int red_hue_max_low_{10};
  int red_hue_min_high_{170};
  int morphology_kernel_px_{5};
  std::string output_directory_;

  // ------------------------------ ROS 接口 ------------------------------
  rclcpp::CallbackGroup::SharedPtr data_callback_group_;
  rclcpp::CallbackGroup::SharedPtr service_callback_group_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr
    image_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
    camera_info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
    scan_subscription_;
  rclcpp::Service<CaptureInspection>::SharedPtr capture_service_;
  rclcpp::Publisher<CaptureResult>::SharedPtr capture_result_publisher_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // ------------------------------ 最新数据缓存 ------------------------------
  // 多线程执行器可能并行调用订阅回调和服务回调，因此必须由 mutex 保护。
  std::mutex data_mutex_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_image_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
  std::chrono::steady_clock::time_point latest_image_received_at_{};
  std::chrono::steady_clock::time_point latest_camera_info_received_at_{};
  std::chrono::steady_clock::time_point latest_scan_received_at_{};

  // 服务回调是 MutuallyExclusive，因此序号不需要额外 mutex。
  std::uint64_t capture_sequence_{0};
};

// 使用双线程执行器：一个线程处理高频图像回调，另一个线程处理服务和位姿。
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<InspectionCaptureNode>();
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(),
    2);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
