// =============================================================================
// waypoint_mission_node.cpp
//
// 本节点是 Nav2 的“任务层客户端”，不是新的导航算法。
//
// 职责链：
//   本节点（决定去哪里）
//     -> /navigate_to_pose Action
//     -> Nav2 BT Navigator
//     -> planner_server + controller_server
//     -> /cmd_vel
//     -> ros2_control + Gazebo
//
// 到达指定巡检点后，本节点还会同步调用：
//   /inspection/capture Trigger
// 只有抓拍服务确认成功，才允许继续前往下一个航点。
//
// 重要设计原则：
// 1. 本节点不直接发布 /cmd_vel，也不做路径规划和避障；
// 2. 同一时刻只发送一个 NavigateToPose Goal；
// 3. 收到 Result 后再发送下一个航点，保证巡检任务按顺序执行；
// 4. 所有共享状态由 state_mutex_ 保护；
// 5. Action 回调可并发执行，前置条件检查必须考虑回调可能乱序到达。
// =============================================================================

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "inspection_interfaces/srv/capture_inspection.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{

using namespace std::chrono_literals;

// 将 ROS Duration 的 sec/nanosec 两个字段转换为以秒为单位的 double。
// NavigateToPose Feedback 中剩余时间使用 builtin_interfaces/msg/Duration。
double duration_to_seconds(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) +
         static_cast<double>(duration.nanosec) * 1.0e-9;
}

// 将平面朝向角 yaw（弧度）转换为只绕 Z 轴旋转的四元数。
// 差速机器人在平面上运动，因此 roll 和 pitch 都保持为 0。
geometry_msgs::msg::Quaternion yaw_to_quaternion(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.x = 0.0;
  quaternion.y = 0.0;
  quaternion.z = std::sin(yaw * 0.5);
  quaternion.w = std::cos(yaw * 0.5);
  return quaternion;
}

}  // namespace

// -----------------------------------------------------------------------------
// WaypointMissionNode
//
// 一个带简单状态机的 Nav2 Action 客户端：
// - 等待 Nav2 的 /navigate_to_pose Action Server；
// - 按顺序发送航点；
// - 逐点等待 Result，再继续下一个点；
// - 对拒绝、ABORTED、UNKNOWN 和意外 CANCELED 执行有限次数重试；
// - 支持通过 Trigger 服务启动和取消任务；
// - 支持单 Goal 超时，并在超时时请求 Nav2 取消 Goal；
// - 到达配置的巡检点后调用抓拍服务，抓拍成功才推进任务；
// - 用任务代次隔离旧 Goal 的迟到回调，避免旧结果污染新任务。
// -----------------------------------------------------------------------------
class WaypointMissionNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose =
    rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Trigger = std_srvs::srv::Trigger;
  using CaptureInspection = inspection_interfaces::srv::CaptureInspection;
  using MissionGeneration = std::uint64_t;

  WaypointMissionNode()
  : Node("waypoint_mission_node")
  {
    // Action 的回调和 Result 回调使用 Reentrant 组，允许不同 Goal 的回调
    // 被 MultiThreadedExecutor 并行调度。
    navigation_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    // 状态机 Timer 和两个服务使用 MutuallyExclusive 组。
    // 这能避免 tick、start_mission 和 cancel_mission 同时修改状态机。
    mission_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    load_parameters();

    // 客户端连接 Nav2 提供的标准 Action，而不是自定义专有协议。
    action_client_ = rclcpp_action::create_client<NavigateToPose>(
      this,
      "/navigate_to_pose",
      navigation_callback_group_);

    // 抓拍服务客户端放在 mission_callback_group_ 中，使服务响应、状态机 Timer
    // 和启动/取消服务串行执行，避免多个回调同时推进航点状态。
    capture_client_ = create_client<CaptureInspection>(
      capture_service_name_,
      rclcpp::ServicesQoS(),
      mission_callback_group_);

    start_service_ = create_service<Trigger>(
      "start_mission",
      std::bind(
        &WaypointMissionNode::handle_start_mission,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
      rclcpp::ServicesQoS(),
      mission_callback_group_);

    cancel_service_ = create_service<Trigger>(
      "cancel_mission",
      std::bind(
        &WaypointMissionNode::handle_cancel_mission,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
      rclcpp::ServicesQoS(),
      mission_callback_group_);

    // Timer 每 100 ms 推进一次状态机。
    // 这里使用 Wall Timer，不依赖仿真时间；即使 Gazebo 暂停，服务和控制逻辑
    // 仍能处理取消和超时。
    state_machine_timer_ = create_wall_timer(
      100ms,
      std::bind(&WaypointMissionNode::tick, this),
      mission_callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "Mission client initialized: %zu waypoints, frame='%s', "
      "retry_count=%d, goal_timeout=%.1f s, capture_service='%s', "
      "capture_waypoints=%zu, auto_start=%s",
      waypoints_.size(),
      frame_id_.c_str(),
      retry_count_,
      goal_timeout_sec_,
      capture_service_name_.c_str(),
      capture_waypoint_names_.size(),
      auto_start_ ? "true" : "false");

    if (auto_start_) {
      const auto now = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock(state_mutex_);
      begin_mission_locked(now);
    }
  }

private:
  // 状态机只表示“客户端当前在做什么”，不表示 Nav2 内部 BT 的运行细节。
  enum class MissionState
  {
    WAITING_FOR_START,   // 等待 start_mission 服务
    WAITING_FOR_SERVER,  // 等待 /navigate_to_pose Action Server
    SENDING_GOAL,        // 已调用 async_send_goal，等待 Goal 是否被接受
    NAVIGATING,          // Goal 已被接受，等待 Feedback 和 Result
    WAITING_FOR_CAPTURE, // 已到达巡检点，等待抓拍服务就绪或重试
    CAPTURING,           // 已发送抓拍请求，等待 Trigger 响应
    WAITING_NEXT,        // 当前航点成功，短暂停顿后发送下一个航点
    WAITING_RETRY,       // 当前航点失败，等待重试间隔
    CANCELING,           // 已向 Nav2 请求取消，等待 CANCELED Result
    CANCELED,            // 任务被用户或超时取消
    COMPLETED,           // 所有航点执行完成
    FAILED               // 某个航点在耗尽重试后失败
  };

  // 把一个航点的名称、坐标和朝向保存在同一对象中。
  // YAML 使用几个平行数组传输参数，因此在加载时必须校验数组长度一致。
  struct Waypoint
  {
    std::string name;
    double x;
    double y;
    double yaw;
  };

  // ---------------------------------------------------------------------------
  // 参数加载与校验
  // ---------------------------------------------------------------------------
  void load_parameters()
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    mission_id_ =
      declare_parameter<std::string>("mission_id", "inspection_mission");

    const auto waypoint_names =
      declare_parameter<std::vector<std::string>>(
      "waypoint_names",
      std::vector<std::string>{});
    const auto waypoint_x =
      declare_parameter<std::vector<double>>("waypoint_x", std::vector<double>{});
    const auto waypoint_y =
      declare_parameter<std::vector<double>>("waypoint_y", std::vector<double>{});
    const auto waypoint_yaw =
      declare_parameter<std::vector<double>>("waypoint_yaw", std::vector<double>{});

    retry_count_ = declare_parameter<int>("retry_count", 1);
    retry_delay_sec_ = declare_parameter<double>("retry_delay_sec", 1.0);
    waypoint_delay_sec_ = declare_parameter<double>("waypoint_delay_sec", 1.0);
    mission_start_delay_sec_ =
      declare_parameter<double>("mission_start_delay_sec", 2.0);
    goal_timeout_sec_ = declare_parameter<double>("goal_timeout_sec", 240.0);
    cancel_timeout_sec_ = declare_parameter<double>("cancel_timeout_sec", 5.0);
    feedback_log_period_sec_ =
      declare_parameter<double>("feedback_log_period_sec", 2.0);
    capture_service_name_ =
      declare_parameter<std::string>("capture_service", "/inspection/capture");
    capture_retry_count_ =
      declare_parameter<int>("capture_retry_count", 1);
    capture_retry_delay_sec_ =
      declare_parameter<double>("capture_retry_delay_sec", 1.0);
    capture_timeout_sec_ =
      declare_parameter<double>("capture_timeout_sec", 5.0);
    const auto capture_waypoint_names =
      declare_parameter<std::vector<std::string>>(
      "capture_waypoint_names",
      std::vector<std::string>{});
    auto_start_ = declare_parameter<bool>("auto_start", true);
    behavior_tree_ = declare_parameter<std::string>("behavior_tree", "");

    if (waypoint_x.size() != waypoint_y.size() ||
      waypoint_x.size() != waypoint_yaw.size())
    {
      throw std::runtime_error(
              "waypoint_x, waypoint_y and waypoint_yaw must have equal lengths");
    }

    if (waypoint_x.empty()) {
      throw std::runtime_error("At least one waypoint must be configured");
    }
    if (mission_id_.empty()) {
      throw std::runtime_error("mission_id must not be empty");
    }

    if (!waypoint_names.empty() && waypoint_names.size() != waypoint_x.size()) {
      throw std::runtime_error(
              "waypoint_names must be empty or have the same length as waypoint_x");
    }

    if (retry_count_ < 0) {
      throw std::runtime_error("retry_count must be >= 0");
    }
    if (capture_retry_count_ < 0) {
      throw std::runtime_error("capture_retry_count must be >= 0");
    }
    if (capture_service_name_.empty()) {
      throw std::runtime_error("capture_service must not be empty");
    }
    if (retry_delay_sec_ < 0.0 ||
      waypoint_delay_sec_ < 0.0 ||
      mission_start_delay_sec_ < 0.0 ||
      cancel_timeout_sec_ < 0.0 ||
      feedback_log_period_sec_ < 0.0 ||
      capture_retry_delay_sec_ < 0.0 ||
      capture_timeout_sec_ <= 0.0)
    {
      throw std::runtime_error(
              "Time parameters must be >= 0; capture_timeout_sec must be > 0");
    }

    waypoints_.reserve(waypoint_x.size());
    for (std::size_t index = 0; index < waypoint_x.size(); ++index) {
      if (!std::isfinite(waypoint_x[index]) ||
        !std::isfinite(waypoint_y[index]) ||
        !std::isfinite(waypoint_yaw[index]))
      {
        throw std::runtime_error(
                "Waypoint coordinates and yaw must be finite numbers");
      }

      Waypoint waypoint;
      waypoint.name = waypoint_names.empty() ?
        "waypoint_" + std::to_string(index) : waypoint_names[index];
      waypoint.x = waypoint_x[index];
      waypoint.y = waypoint_y[index];
      waypoint.yaw = waypoint_yaw[index];
      waypoints_.push_back(std::move(waypoint));
    }

    std::unordered_set<std::string> known_waypoint_names;
    for (const auto & waypoint : waypoints_) {
      known_waypoint_names.insert(waypoint.name);
    }
    for (const auto & capture_name : capture_waypoint_names) {
      if (known_waypoint_names.count(capture_name) == 0) {
        throw std::runtime_error(
                "capture_waypoint_names contains unknown waypoint: " + capture_name);
      }
      capture_waypoint_names_.insert(capture_name);
    }
  }

  // ---------------------------------------------------------------------------
  // 启动服务
  //
  // 默认 auto_start=true；设置为 false 时，可以用以下命令人工开始：
  //   ros2 service call /start_mission std_srvs/srv/Trigger "{}"
  // ---------------------------------------------------------------------------
  void handle_start_mission(
    const std::shared_ptr<Trigger::Request>,
    std::shared_ptr<Trigger::Response> response)
  {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (mission_active_) {
      response->success = false;
      response->message = "Mission is already active";
      return;
    }

    begin_mission_locked(now);
    response->success = true;
    response->message = "Mission scheduled";
  }

  // ---------------------------------------------------------------------------
  // 取消服务
  //
  // 如果 Nav2 已经接受 Goal，需要调用 async_cancel_goal；
  // 如果还在等待 Server 或重试间隔，则可以直接结束本地任务状态。
  // ---------------------------------------------------------------------------
  void handle_cancel_mission(
    const std::shared_ptr<Trigger::Request>,
    std::shared_ptr<Trigger::Response> response)
  {
    const auto now = std::chrono::steady_clock::now();
    GoalHandleNavigateToPose::SharedPtr goal_to_cancel;
    std::optional<std::int64_t> capture_request_to_remove;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      if (!mission_active_) {
        response->success = false;
        response->message = "No active mission";
        return;
      }

      cancel_requested_ = true;
      cancel_reason_ = "Canceled by /cancel_mission service";

      // 尚未形成 Goal Handle 时，没有远程目标可取消。
      // 抓拍请求一旦发送就无法通过 Trigger 协议撤销；直接结束本地任务，
      // 迟到的抓拍响应会因 mission_active_ 或 generation 不匹配而被忽略。
      if (state_ == MissionState::WAITING_FOR_SERVER ||
        state_ == MissionState::WAITING_FOR_CAPTURE ||
        state_ == MissionState::CAPTURING ||
        state_ == MissionState::WAITING_NEXT ||
        state_ == MissionState::WAITING_RETRY)
      {
        if (state_ == MissionState::CAPTURING) {
          capture_request_to_remove = pending_capture_request_id_;
          pending_capture_request_id_.reset();
        }
        finish_mission_locked(MissionState::CANCELED, cancel_reason_, true);
      } else if (current_goal_) {
        state_ = MissionState::CANCELING;
        cancel_deadline_ = now + seconds_to_duration(cancel_timeout_sec_);
        goal_to_cancel = current_goal_;
      } else {
        // SENDING_GOAL 阶段可能出现：Goal Response 还没到达。
        // goal_response_callback 会读取 cancel_requested_，收到 Handle 后立即取消。
        state_ = MissionState::CANCELING;
        cancel_deadline_ = now + seconds_to_duration(cancel_timeout_sec_);
      }
    }

    if (goal_to_cancel) {
      (void)action_client_->async_cancel_goal(goal_to_cancel);
    }
    if (capture_request_to_remove) {
      capture_client_->remove_pending_request(*capture_request_to_remove);
    }

    response->success = true;
    response->message = "Cancel request accepted";
  }

  // 调用方必须持有 state_mutex_。
  void begin_mission_locked(std::chrono::steady_clock::time_point now)
  {
    // 每次启动新任务都递增代次。旧 Goal 晚到的 Response/Feedback/Result
    // 携带旧代次，回调会直接忽略，避免影响重新启动的新任务。
    ++mission_generation_;
    mission_active_ = true;
    cancel_requested_ = false;
    cancel_reason_.clear();
    current_goal_.reset();
    current_waypoint_index_ = 0;
    current_retry_count_ = 0;
    current_capture_retry_count_ = 0;
    pending_capture_request_id_.reset();

    // 给 Gazebo、AMCL 和 Nav2 Lifecycle 管理器留出稳定时间。
    state_ = MissionState::WAITING_FOR_SERVER;
    next_state_time_ = now + seconds_to_duration(mission_start_delay_sec_);
    last_feedback_log_time_ = now;

    RCLCPP_INFO(
      get_logger(),
      "Mission started: waiting %.1f s before the first waypoint",
      mission_start_delay_sec_);
  }

  // ---------------------------------------------------------------------------
  // 状态机主循环
  // ---------------------------------------------------------------------------
  void tick()
  {
    const auto now = std::chrono::steady_clock::now();
    bool should_check_server = false;
    bool should_send_goal = false;
    bool should_call_capture = false;
    MissionGeneration capture_generation = 0;
    std::size_t capture_waypoint_index = 0;
    std::uint64_t capture_token = 0;
    GoalHandleNavigateToPose::SharedPtr goal_to_cancel;
    std::optional<std::int64_t> timed_out_capture_request;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!mission_active_) {
        return;
      }

      if (state_ == MissionState::WAITING_FOR_SERVER && now >= next_state_time_) {
        should_check_server = true;
      } else if (
        (state_ == MissionState::WAITING_NEXT ||
        state_ == MissionState::WAITING_RETRY) &&
        now >= next_state_time_)
      {
        should_send_goal = true;
      } else if (state_ == MissionState::NAVIGATING) {
        // 长时间没有 Result：主动请求 Nav2 取消，避免任务永久卡住。
        if (goal_timeout_sec_ > 0.0 &&
          now - goal_started_time_ > seconds_to_duration(goal_timeout_sec_))
        {
          cancel_requested_ = true;
          cancel_reason_ = "Goal timeout";
          state_ = MissionState::CANCELING;
          cancel_deadline_ = now + seconds_to_duration(cancel_timeout_sec_);
          goal_to_cancel = current_goal_;
          RCLCPP_ERROR(
            get_logger(),
            "Waypoint '%s' exceeded %.1f s; canceling the Nav2 goal",
            waypoints_[current_waypoint_index_].name.c_str(),
            goal_timeout_sec_);
        }
      } else if (state_ == MissionState::WAITING_FOR_CAPTURE &&
        now >= next_state_time_)
      {
        if (now - capture_wait_started_ >
          seconds_to_duration(capture_timeout_sec_))
        {
          schedule_capture_retry_locked(
            "Capture service was not available before timeout");
        } else if (capture_client_->service_is_ready()) {
          state_ = MissionState::CAPTURING;
          capture_generation = mission_generation_;
          capture_waypoint_index = current_waypoint_index_;
          capture_token = ++capture_request_token_;
          capture_wait_started_ = now;
          should_call_capture = true;
        }
      } else if (state_ == MissionState::CAPTURING &&
        now - capture_wait_started_ >
        seconds_to_duration(capture_timeout_sec_))
      {
        // 请求已经发出时不再重试，避免旧请求稍后完成而生成重复证据。
        timed_out_capture_request = pending_capture_request_id_;
        pending_capture_request_id_.reset();
        finish_mission_locked(
          MissionState::FAILED,
          "Capture response timeout for waypoint '" +
          waypoints_[current_waypoint_index_].name + "'",
          true);
      }

      // 如果 Nav2 没有响应取消请求，客户端不能永远停在 CANCELING。
      if (state_ == MissionState::CANCELING && now >= cancel_deadline_) {
        finish_mission_locked(
          MissionState::CANCELED,
          cancel_reason_ + " (Nav2 cancel response timed out)",
          true);
        return;
      }
    }

    if (goal_to_cancel) {
      (void)action_client_->async_cancel_goal(goal_to_cancel);
    }

    if (timed_out_capture_request) {
      capture_client_->remove_pending_request(*timed_out_capture_request);
      return;
    }

    // wait_for_action_server(0ms) 是非阻塞检查。
    // 不在构造函数中阻塞，是为了让节点能持续响应 start/cancel 服务。
    if (should_check_server && action_client_->wait_for_action_server(0ms)) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (mission_active_ &&
        state_ == MissionState::WAITING_FOR_SERVER &&
        !cancel_requested_)
      {
        should_send_goal = true;
      }
    } else if (should_check_server) {
      RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "Waiting for Nav2 action server /navigate_to_pose...");
    }

    if (should_send_goal) {
      send_current_goal();
    }

    if (should_call_capture) {
      send_capture_request(
        capture_generation,
        capture_waypoint_index,
        capture_token);
    }
  }

  // ---------------------------------------------------------------------------
  // 发送当前航点
  // ---------------------------------------------------------------------------
  void send_current_goal()
  {
    Waypoint waypoint;
    MissionGeneration generation = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!mission_active_ || cancel_requested_) {
        return;
      }
      if (current_waypoint_index_ >= waypoints_.size()) {
        finish_mission_locked(
          MissionState::COMPLETED,
          "All waypoints completed",
          true);
        return;
      }

      waypoint = waypoints_[current_waypoint_index_];
      generation = mission_generation_;
      state_ = MissionState::SENDING_GOAL;
    }

    auto goal = NavigateToPose::Goal();
    goal.pose.header.frame_id = frame_id_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = waypoint.x;
    goal.pose.pose.position.y = waypoint.y;
    goal.pose.pose.position.z = 0.0;
    goal.pose.pose.orientation = yaw_to_quaternion(waypoint.yaw);

    // behavior_tree 为空时，BT Navigator 使用它自己的默认导航树。
    // 高级场景可以换成“严格避障”“允许恢复”等自定义 XML。
    goal.behavior_tree = behavior_tree_;

    auto send_goal_options =
      rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback =
      std::bind(
      &WaypointMissionNode::handle_goal_response,
      this,
      generation,
      std::placeholders::_1);
    send_goal_options.feedback_callback =
      std::bind(
      &WaypointMissionNode::handle_feedback,
      this,
      generation,
      std::placeholders::_1,
      std::placeholders::_2);
    send_goal_options.result_callback =
      std::bind(
      &WaypointMissionNode::handle_result,
      this,
      generation,
      std::placeholders::_1);

    const int waypoint_number =
      static_cast<int>(current_waypoint_index_) + 1;
    RCLCPP_INFO(
      get_logger(),
      "Sending waypoint %d/%zu '%s': x=%.2f, y=%.2f, yaw=%.2f rad",
      waypoint_number,
      waypoints_.size(),
      waypoint.name.c_str(),
      waypoint.x,
      waypoint.y,
      waypoint.yaw);

    try {
      (void)action_client_->async_send_goal(goal, send_goal_options);
    } catch (const std::exception & exception) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      schedule_retry_locked(
        std::string("async_send_goal threw an exception: ") + exception.what());
    }
  }

  // ---------------------------------------------------------------------------
  // 到达巡检点后调用抓拍服务。
  //
  // Trigger 请求本身没有业务参数。抓拍节点使用当前最新图像和图像时间戳对应的
  // TF 位姿生成证据。以后如果需要携带 waypoint_name，可以把 Trigger 替换为
  // 自定义 Service 接口。
  // ---------------------------------------------------------------------------
  void send_capture_request(
    MissionGeneration generation,
    std::size_t waypoint_index,
    std::uint64_t capture_token)
  {
    auto request = std::make_shared<CaptureInspection::Request>();
    request->mission_id = mission_id_;
    request->waypoint_name = waypoints_[waypoint_index].name;
    request->waypoint_index = static_cast<uint32_t>(waypoint_index);

    try {
      auto pending_request = capture_client_->async_send_request(
        request,
        [this, generation, waypoint_index, capture_token](
          rclcpp::Client<CaptureInspection>::SharedFuture future)
        {
          handle_capture_response(
            generation,
            waypoint_index,
            capture_token,
            future);
        });
      const std::int64_t request_id = pending_request.request_id;

      std::lock_guard<std::mutex> lock(state_mutex_);
      if (mission_active_ &&
        state_ == MissionState::CAPTURING &&
        generation == mission_generation_ &&
        capture_token == capture_request_token_)
      {
        pending_capture_request_id_ = request_id;
      } else {
        capture_client_->remove_pending_request(request_id);
      }
    } catch (const std::exception & exception) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      schedule_capture_retry_locked(
        std::string("async_send_request threw an exception: ") +
        exception.what());
    }
  }

  // ---------------------------------------------------------------------------
  // 抓拍服务响应回调。
  //
  // generation、waypoint_index 和 capture_token 三重校验用于忽略已被取消、
  // 已重试或被新任务替代的迟到响应。
  // ---------------------------------------------------------------------------
  void handle_capture_response(
    MissionGeneration generation,
    std::size_t waypoint_index,
    std::uint64_t capture_token,
    rclcpp::Client<CaptureInspection>::SharedFuture future)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);

    if (generation != mission_generation_ ||
      !mission_active_ ||
      state_ != MissionState::CAPTURING ||
      waypoint_index != current_waypoint_index_ ||
      capture_token != capture_request_token_)
    {
      return;
    }

    pending_capture_request_id_.reset();

    CaptureInspection::Response::SharedPtr response;
    try {
      response = future.get();
    } catch (const std::exception & exception) {
      schedule_capture_retry_locked(
        std::string("Capture service response failed: ") + exception.what());
      return;
    }

    if (!response || !response->result.success) {
      const std::string detail = response ?
        response->result.message : "empty capture response";
      schedule_capture_retry_locked(detail);
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Capture succeeded at waypoint '%s': %s",
      waypoints_[waypoint_index].name.c_str(),
      response->result.message.c_str());

    current_capture_retry_count_ = 0;
    advance_after_waypoint_locked();
  }

  // 调用方必须持有 state_mutex_。
  bool current_waypoint_requires_capture_locked() const
  {
    if (current_waypoint_index_ >= waypoints_.size()) {
      return false;
    }
    return capture_waypoint_names_.count(
      waypoints_[current_waypoint_index_].name) != 0;
  }

  // 抓拍失败时只重试抓拍，不重新导航到同一个航点。
  // 调用方必须持有 state_mutex_。
  void schedule_capture_retry_locked(const std::string & reason)
  {
    const std::string waypoint_name =
      waypoints_[current_waypoint_index_].name;

    if (current_capture_retry_count_ >= capture_retry_count_) {
      finish_mission_locked(
        MissionState::FAILED,
        "Capture failed at waypoint '" + waypoint_name +
        "': " + reason + "; retry limit reached",
        true);
      return;
    }

    ++current_capture_retry_count_;
    state_ = MissionState::WAITING_FOR_CAPTURE;
    const auto now = std::chrono::steady_clock::now();
    next_state_time_ = now + seconds_to_duration(capture_retry_delay_sec_);
    capture_wait_started_ = next_state_time_;

    RCLCPP_WARN(
      get_logger(),
      "Capture at waypoint '%s' failed (%s). Retry %d/%d in %.1f s",
      waypoint_name.c_str(),
      reason.c_str(),
      current_capture_retry_count_,
      capture_retry_count_,
      capture_retry_delay_sec_);
  }

  // 调用方必须持有 state_mutex_。
  void advance_after_waypoint_locked()
  {
    ++current_waypoint_index_;
    current_retry_count_ = 0;
    current_capture_retry_count_ = 0;

    if (current_waypoint_index_ >= waypoints_.size()) {
      finish_mission_locked(
        MissionState::COMPLETED,
        "All waypoints completed",
        true);
      return;
    }

    state_ = MissionState::WAITING_NEXT;
    next_state_time_ =
      std::chrono::steady_clock::now() +
      seconds_to_duration(waypoint_delay_sec_);
  }

  // ---------------------------------------------------------------------------
  // Goal Response：Nav2 只回答“接受还是拒绝”，并不代表导航完成。
  // ---------------------------------------------------------------------------
  void handle_goal_response(
    MissionGeneration generation,
    const GoalHandleNavigateToPose::SharedPtr goal_handle)
  {
    bool cancel_new_goal = false;
    bool is_stale = false;
    std::string waypoint_name;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (generation != mission_generation_) {
        // 旧任务已经被取消或重启。如果旧 Goal 实际被 Nav2 接受，
        // 必须主动取消，不能让它继续控制底盘。
        is_stale = true;
        cancel_new_goal = static_cast<bool>(goal_handle);
      } else if (!goal_handle) {
        schedule_retry_locked("Goal was rejected by Nav2");
        return;
      } else {
        current_goal_ = goal_handle;

        if (!mission_active_) {
          cancel_new_goal = true;
        } else if (cancel_requested_) {
          state_ = MissionState::CANCELING;
          cancel_deadline_ =
            std::chrono::steady_clock::now() +
            seconds_to_duration(cancel_timeout_sec_);
          cancel_new_goal = true;
        } else {
          state_ = MissionState::NAVIGATING;
          goal_started_time_ = std::chrono::steady_clock::now();
          last_feedback_log_time_ = goal_started_time_;
          waypoint_name = waypoints_[current_waypoint_index_].name;
        }
      }
    }

    if (cancel_new_goal) {
      (void)action_client_->async_cancel_goal(goal_handle);
      return;
    }

    if (is_stale) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring a Goal response from an older mission generation");
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Nav2 accepted waypoint '%s'",
      waypoint_name.c_str());
  }

  // ---------------------------------------------------------------------------
  // Feedback：距离、已用时间、预计剩余时间和恢复次数。
  // 高频日志会拖慢 WSL，因此按 feedback_log_period_sec 做节流。
  // ---------------------------------------------------------------------------
  void handle_feedback(
    MissionGeneration generation,
    GoalHandleNavigateToPose::SharedPtr goal_handle,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
  {
    const auto now = std::chrono::steady_clock::now();
    std::string waypoint_name;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (generation != mission_generation_ ||
        !mission_active_ ||
        state_ != MissionState::NAVIGATING ||
        !current_goal_ ||
        goal_handle->get_goal_id() != current_goal_->get_goal_id())
      {
        return;
      }
      if (now - last_feedback_log_time_ <
        seconds_to_duration(feedback_log_period_sec_))
      {
        return;
      }

      last_feedback_log_time_ = now;
      waypoint_name = waypoints_[current_waypoint_index_].name;
    }

    RCLCPP_INFO(
      get_logger(),
      "Waypoint '%s' feedback: remaining=%.2f m, elapsed=%.1f s, "
      "eta=%.1f s, recoveries=%d",
      waypoint_name.c_str(),
      static_cast<double>(feedback->distance_remaining),
      duration_to_seconds(feedback->navigation_time),
      duration_to_seconds(feedback->estimated_time_remaining),
      static_cast<int>(feedback->number_of_recoveries));
  }

  // ---------------------------------------------------------------------------
  // Result：Terminal 状态。
  //
  // SUCCEEDED -> 进入下一个航点；
  // ABORTED / UNKNOWN / 意外 CANCELED -> 有限重试；
  // 用户或超时发起的 CANCELED -> 终止任务。
  // ---------------------------------------------------------------------------
  void handle_result(
    MissionGeneration generation,
    const GoalHandleNavigateToPose::WrappedResult & wrapped_result)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // Result 也携带 generation 和 Goal UUID。两重校验可防止旧 Goal 的迟到
    // 结果推进当前航点索引。
    if (generation != mission_generation_ ||
      !mission_active_ ||
      !current_goal_ ||
      wrapped_result.goal_id != current_goal_->get_goal_id())
    {
      return;
    }

    current_goal_.reset();

    // 只有“客户端主动请求取消”才把 CANCELED 当作任务终止。
    // 如果 Nav2 自己意外取消了 Goal，则仍按失败处理并进入有限重试。
    if (cancel_requested_) {
      finish_mission_locked(
        MissionState::CANCELED,
        cancel_reason_,
        true);
      return;
    }

    switch (wrapped_result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(
          get_logger(),
          "Waypoint '%s' succeeded",
          waypoints_[current_waypoint_index_].name.c_str());

        if (current_waypoint_requires_capture_locked()) {
          // 导航完成但任务尚未完成。状态机先停留在当前航点，等待抓拍服务。
          current_capture_retry_count_ = 0;
          state_ = MissionState::WAITING_FOR_CAPTURE;
          capture_wait_started_ = std::chrono::steady_clock::now();
          next_state_time_ = capture_wait_started_;

          RCLCPP_INFO(
            get_logger(),
            "Waypoint '%s' requires inspection capture",
            waypoints_[current_waypoint_index_].name.c_str());
        } else {
          advance_after_waypoint_locked();
        }
        break;

      case rclcpp_action::ResultCode::ABORTED:
        {
          std::string error_message = "Nav2 aborted the goal";
          if (wrapped_result.result && !wrapped_result.result->error_msg.empty()) {
            error_message += ": " + wrapped_result.result->error_msg;
          }
          schedule_retry_locked(error_message);
          break;
        }

      case rclcpp_action::ResultCode::CANCELED:
        schedule_retry_locked("Nav2 canceled the goal unexpectedly");
        break;

      case rclcpp_action::ResultCode::UNKNOWN:
      default:
        schedule_retry_locked("Nav2 returned an unknown result code");
        break;
    }
  }

  // 调用方必须持有 state_mutex_。
  void schedule_retry_locked(const std::string & reason)
  {
    const std::string waypoint_name =
      waypoints_[current_waypoint_index_].name;

    if (current_retry_count_ >= retry_count_) {
      finish_mission_locked(
        MissionState::FAILED,
        reason + "; retry limit reached",
        true);
      return;
    }

    ++current_retry_count_;
    state_ = MissionState::WAITING_RETRY;
    next_state_time_ =
      std::chrono::steady_clock::now() +
      seconds_to_duration(retry_delay_sec_);

    RCLCPP_WARN(
      get_logger(),
      "Waypoint '%s' attempt failed (%s). Retry %d/%d in %.1f s",
      waypoint_name.c_str(),
      reason.c_str(),
      current_retry_count_,
      retry_count_,
      retry_delay_sec_);
  }

  // 调用方必须持有 state_mutex_。
  void finish_mission_locked(
    MissionState terminal_state,
    const std::string & message,
    bool log_message)
  {
    state_ = terminal_state;
    mission_active_ = false;
    current_goal_.reset();

    if (!log_message) {
      return;
    }

    if (terminal_state == MissionState::COMPLETED) {
      RCLCPP_INFO(get_logger(), "Mission completed: %s", message.c_str());
    } else if (terminal_state == MissionState::CANCELED) {
      RCLCPP_WARN(get_logger(), "Mission canceled: %s", message.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Mission failed: %s", message.c_str());
    }
  }

  // 将 double 秒安全转换为 steady_clock 使用的 duration。
  static std::chrono::steady_clock::duration seconds_to_duration(double seconds)
  {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
  }

  // ------------------------------ 配置参数 ------------------------------
  std::string frame_id_;
  std::string mission_id_;
  std::vector<Waypoint> waypoints_;
  int retry_count_{1};
  double retry_delay_sec_{1.0};
  double waypoint_delay_sec_{1.0};
  double mission_start_delay_sec_{2.0};
  double goal_timeout_sec_{240.0};
  double cancel_timeout_sec_{5.0};
  double feedback_log_period_sec_{2.0};
  std::string capture_service_name_;
  int capture_retry_count_{1};
  double capture_retry_delay_sec_{1.0};
  double capture_timeout_sec_{5.0};
  std::unordered_set<std::string> capture_waypoint_names_;
  bool auto_start_{true};
  std::string behavior_tree_;

  // ------------------------------ ROS 接口 ------------------------------
  rclcpp::CallbackGroup::SharedPtr navigation_callback_group_;
  rclcpp::CallbackGroup::SharedPtr mission_callback_group_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  rclcpp::Client<CaptureInspection>::SharedPtr capture_client_;
  rclcpp::Service<Trigger>::SharedPtr start_service_;
  rclcpp::Service<Trigger>::SharedPtr cancel_service_;
  rclcpp::TimerBase::SharedPtr state_machine_timer_;

  // ------------------------------ 状态机数据 ------------------------------
  // 由 state_mutex_ 保护，因为 Action Result 和 Timer 可能并发执行。
  std::mutex state_mutex_;
  MissionGeneration mission_generation_{0};
  MissionState state_{MissionState::WAITING_FOR_START};
  bool mission_active_{false};
  bool cancel_requested_{false};
  std::string cancel_reason_;
  std::size_t current_waypoint_index_{0};
  int current_retry_count_{0};
  int current_capture_retry_count_{0};
  std::uint64_t capture_request_token_{0};
  GoalHandleNavigateToPose::SharedPtr current_goal_;
  std::optional<std::int64_t> pending_capture_request_id_;

  std::chrono::steady_clock::time_point next_state_time_{};
  std::chrono::steady_clock::time_point goal_started_time_{};
  std::chrono::steady_clock::time_point cancel_deadline_{};
  std::chrono::steady_clock::time_point last_feedback_log_time_{};
  std::chrono::steady_clock::time_point capture_wait_started_{};
};

// -----------------------------------------------------------------------------
// main
//
// MultiThreadedExecutor 允许 Action Feedback、Result 和状态机 Timer 在被阻塞
// 或等待时不互相堵死。共享数据仍必须通过 mutex 保护。
// -----------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<WaypointMissionNode>();
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(),
    2);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
