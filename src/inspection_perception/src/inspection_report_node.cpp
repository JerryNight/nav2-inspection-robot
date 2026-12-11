// =============================================================================
// inspection_report_node.cpp
//
// 本节点订阅 inspection_interfaces/msg/InspectionCaptureResult：
//   1. 保存本次运行的多次巡检抓拍结果；
//   2. 把有效目标位置发布为 RViz MarkerArray；
//   3. 通过服务把全部结果汇总为一份巡检报告 JSON。
// =============================================================================

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "inspection_interfaces/msg/inspection_capture_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{

// JSON 字符串转义。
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

std::string json_number(double value)
{
  if (!std::isfinite(value)) {
    return "null";
  }
  std::ostringstream stream;
  stream << std::setprecision(12) << value;
  return stream.str();
}

std::filesystem::path expand_user_path(const std::string & raw_path)
{
  if (raw_path.rfind("~/", 0) == 0) {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      return std::filesystem::path(home) / raw_path.substr(2);
    }
  }
  return std::filesystem::path(raw_path);
}

}  // namespace

class InspectionReportNode : public rclcpp::Node
{
public:
  using CaptureResult = inspection_interfaces::msg::InspectionCaptureResult;
  using Marker = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using Trigger = std_srvs::srv::Trigger;

  InspectionReportNode()
  : Node("inspection_report_node")
  {
    callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    report_directory_ = expand_user_path(
      declare_parameter<std::string>(
        "output_directory",
        "/tmp/inspection_reports")).string();
    result_topic_ =
      declare_parameter<std::string>(
      "result_topic",
      "/inspection/capture_result");
    marker_topic_ =
      declare_parameter<std::string>(
      "marker_topic",
      "/inspection/target_markers");
    marker_frame_ =
      declare_parameter<std::string>("marker_frame", "map");

    if (report_directory_.empty() ||
      result_topic_.empty() ||
      marker_topic_.empty() ||
      marker_frame_.empty())
    {
      throw std::runtime_error("Report topics and directory must not be empty");
    }

    marker_publisher_ = create_publisher<MarkerArray>(
      marker_topic_,
      rclcpp::QoS(1).reliable());

    auto subscription_options = rclcpp::SubscriptionOptions();
    subscription_options.callback_group = callback_group_;
    result_subscription_ = create_subscription<CaptureResult>(
      result_topic_,
      rclcpp::QoS(10).reliable(),
      std::bind(
        &InspectionReportNode::handle_capture_result,
        this,
        std::placeholders::_1),
      subscription_options);

    save_service_ = create_service<Trigger>(
      "inspection/report/save",
      std::bind(
        &InspectionReportNode::handle_save,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
      rclcpp::ServicesQoS(),
      callback_group_);

    reset_service_ = create_service<Trigger>(
      "inspection/report/reset",
      std::bind(
        &InspectionReportNode::handle_reset,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
      rclcpp::ServicesQoS(),
      callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "Inspection report ready: result='%s', markers='%s', output='%s'",
      result_topic_.c_str(),
      marker_topic_.c_str(),
      report_directory_.c_str());
  }

private:
  void handle_capture_result(const CaptureResult::ConstSharedPtr result)
  {
    if (!result->success) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring failed capture from waypoint '%s': %s",
        result->waypoint_name.c_str(),
        result->message.c_str());
      return;
    }

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      captures_.push_back(*result);
    }

    RCLCPP_INFO(
      get_logger(),
      "Collected capture %zu: mission='%s', waypoint='%s', targets=%zu",
      captures_.size(),
      result->mission_id.c_str(),
      result->waypoint_name.c_str(),
      result->targets.size());

    publish_markers();
  }

  void publish_markers()
  {
    MarkerArray marker_array;

    Marker clear_marker;
    clear_marker.header.stamp = now();
    clear_marker.header.frame_id = marker_frame_;
    clear_marker.action = Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    std::lock_guard<std::mutex> lock(data_mutex_);
    int marker_id = 0;
    for (const auto & capture : captures_) {
      for (const auto & target : capture.targets) {
        if (!target.has_map_position) {
          continue;
        }

        Marker sphere;
        sphere.header.stamp = now();
        sphere.header.frame_id = marker_frame_;
        sphere.ns = "inspection_targets";
        sphere.id = marker_id++;
        sphere.type = Marker::SPHERE;
        sphere.action = Marker::ADD;
        sphere.pose.position = target.map_position;
        sphere.pose.position.z = 0.50;
        sphere.pose.orientation.w = 1.0;
        sphere.scale.x = 0.22;
        sphere.scale.y = 0.22;
        sphere.scale.z = 0.22;
        sphere.color.r = 1.0f;
        sphere.color.g = 0.05f;
        sphere.color.b = 0.05f;
        sphere.color.a = 0.95f;
        marker_array.markers.push_back(sphere);

        Marker label = sphere;
        label.id = marker_id++;
        label.type = Marker::TEXT_VIEW_FACING;
        label.pose.position.z = 0.85;
        label.scale.x = 0.0;
        label.scale.y = 0.0;
        label.scale.z = 0.16;
        label.color.r = 1.0f;
        label.color.g = 1.0f;
        label.color.b = 1.0f;
        label.text =
          capture.waypoint_name + " / red_" + std::to_string(target.id);
        marker_array.markers.push_back(label);
      }
    }

    marker_publisher_->publish(marker_array);
  }

  void handle_save(
    const std::shared_ptr<Trigger::Request>,
    std::shared_ptr<Trigger::Response> response)
  {
    std::error_code filesystem_error;
    std::filesystem::create_directories(
      report_directory_,
      filesystem_error);
    if (filesystem_error) {
      response->success = false;
      response->message =
        "Failed to create report directory: " + filesystem_error.message();
      return;
    }

    const auto generated_at = now();
    const std::filesystem::path report_path =
      std::filesystem::path(report_directory_) /
      ("inspection_report_" +
      std::to_string(generated_at.nanoseconds()) + ".json");
    const std::filesystem::path temp_path =
      std::filesystem::path(report_directory_) /
      ("inspection_report_" +
      std::to_string(generated_at.nanoseconds()) + ".json.tmp");

    if (!write_report(temp_path, generated_at)) {
      response->success = false;
      response->message =
        "Failed to write report: " + temp_path.string();
      std::filesystem::remove(temp_path, filesystem_error);
      return;
    }

    std::filesystem::rename(temp_path, report_path, filesystem_error);
    if (filesystem_error) {
      response->success = false;
      response->message =
        "Failed to finalize report: " + filesystem_error.message();
      std::filesystem::remove(temp_path, filesystem_error);
      return;
    }

    response->success = true;
    response->message = report_path.string();
  }

  bool write_report(
    const std::filesystem::path & path,
    const rclcpp::Time & generated_at)
  {
    std::ofstream output(path);
    if (!output.is_open()) {
      return false;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::size_t target_count = 0;
    std::size_t localized_target_count = 0;
    for (const auto & capture : captures_) {
      target_count += capture.targets.size();
      for (const auto & target : capture.targets) {
        if (target.has_map_position) {
          ++localized_target_count;
        }
      }
    }

    output << "{\n";
    output << "  \"generated_at_ros_sec\": "
           << json_number(generated_at.seconds()) << ",\n";
    output << "  \"capture_count\": " << captures_.size() << ",\n";
    output << "  \"target_count\": " << target_count << ",\n";
    output << "  \"localized_target_count\": "
           << localized_target_count << ",\n";
    output << "  \"captures\": [";

    for (std::size_t capture_index = 0;
      capture_index < captures_.size(); ++capture_index)
    {
      if (capture_index != 0) {
        output << ", ";
      }
      const auto & capture = captures_[capture_index];
      output << "{\n";
      output << "    \"mission_id\": \""
             << json_escape(capture.mission_id) << "\",\n";
      output << "    \"waypoint_name\": \""
             << json_escape(capture.waypoint_name) << "\",\n";
      output << "    \"waypoint_index\": " << capture.waypoint_index << ",\n";
      output << "    \"raw_image_path\": \""
             << json_escape(capture.raw_image_path) << "\",\n";
      output << "    \"annotated_image_path\": \""
             << json_escape(capture.annotated_image_path) << "\",\n";
      output << "    \"metadata_path\": \""
             << json_escape(capture.metadata_path) << "\",\n";
      output << "    \"robot_position\": {"
             << "\"x\": " << json_number(capture.robot_position.x)
             << ", \"y\": " << json_number(capture.robot_position.y)
             << ", \"z\": " << json_number(capture.robot_position.z)
             << "},\n";
      output << "    \"targets\": [";

      for (std::size_t target_index = 0;
        target_index < capture.targets.size(); ++target_index)
      {
        if (target_index != 0) {
          output << ", ";
        }
        const auto & target = capture.targets[target_index];
        output << "{\"id\": " << target.id
               << ", \"status\": \"" << json_escape(target.status)
               << "\", \"has_map_position\": "
               << (target.has_map_position ? "true" : "false")
               << ", \"map_position\": {"
               << "\"x\": " << json_number(target.map_position.x)
               << ", \"y\": " << json_number(target.map_position.y)
               << ", \"z\": " << json_number(target.map_position.z)
               << "}, \"range_m\": " << json_number(target.range_m)
               << ", \"center_u\": " << json_number(target.center_u)
               << ", \"center_v\": " << json_number(target.center_v)
               << "}";
      }
      output << "]\n";
      output << "  }";
    }

    output << "]\n";
    output << "}\n";
    output.flush();
    return output.good();
  }

  void handle_reset(
    const std::shared_ptr<Trigger::Request>,
    std::shared_ptr<Trigger::Response> response)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      captures_.clear();
    }
    publish_markers();
    response->success = true;
    response->message = "Inspection report state cleared";
  }

  std::string report_directory_;
  std::string result_topic_;
  std::string marker_topic_;
  std::string marker_frame_;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<CaptureResult>::SharedPtr result_subscription_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::Service<Trigger>::SharedPtr save_service_;
  rclcpp::Service<Trigger>::SharedPtr reset_service_;

  std::mutex data_mutex_;
  std::vector<CaptureResult> captures_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<InspectionReportNode>();
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(),
    2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
