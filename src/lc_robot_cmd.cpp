#include "../include/lc_robot_cmd/lc_robot_cmd.hpp"

using namespace std::chrono_literals;

LcRobotCmdNode::LcRobotCmdNode(const rclcpp::NodeOptions & options)
: Node("LcRobotCmdNode", options),
  current_state_(RobotState::IDLE),
  hp_(100),
  ammo_(50),
  enemy_detected_(false)
{
    //预留接口对解裁判系统或自瞄
    hp_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/robot/hp", 10,
      std::bind(&LcRobotCmdNode::hpCallback, this, std::placeholders::_1));

    ammo_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/robot/ammo", 10,
      std::bind(&LcRobotCmdNode::ammoCallback, this, std::placeholders::_1));

    enemy_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/auto_aim/target_pose", 10,
      std::bind(&LcRobotCmdNode::enemyCallback, this, std::placeholders::_1));

    //nav2 Action接口
    nav_client_ =
      rclcpp_action::create_client<NavigateToPose>(this, "/red_standard_robot1/navigate_to_pose");

    /* -------- FSM Timer -------- */
    fsm_timer_ = create_wall_timer(
      100ms, std::bind(&LcRobotCmdNode::stateUpdate, this));

    /* -------- Home Pose (示例) -------- */
    home_pose_.header.frame_id = "map";
    home_pose_.pose.position.x = 0.0;
    home_pose_.pose.position.y = 0.0;
    home_pose_.pose.orientation.w = 1.0;

    geometry_msgs::msg::PoseStamped patrol_points_temp;
    patrol_points_temp.header.frame_id = "map";
    patrol_points_temp.pose.position.x = 3.0;
    patrol_points_temp.pose.position.y = 1.0;
    patrol_points_temp.pose.orientation.w = 1.0;
    patrol_points_.push_back(patrol_points_temp);
    patrol_points_temp.pose.position.x = 1.0;
    patrol_points_temp.pose.position.y = 0.0;
    patrol_points_temp.pose.orientation.w = 1.0;
    patrol_points_.push_back(patrol_points_temp);

    current_state_ = RobotState::IDLE;
    nav_status_ = NavState::IDLE;
    hp_ = 100;

    RCLCPP_INFO(get_logger(), "LcRobotCmdNode node started.");
}

void LogPrint(){

}

/* ================= FSM ================= */

void LcRobotCmdNode::stateUpdate()
{
  switch (current_state_)
  {
    case RobotState::IDLE:
        switchState(RobotState::RETURN_HOME);
        break;

    case RobotState::PATROL:
        if(patrol_count > 2){
            switchState(RobotState::RETURN_HOME);
            patrol_count = 0;
        }
        if (hp_ < 30) {
          switchState(RobotState::RETURN_HOME);
        } else if (enemy_detected_ && ammo_ > 0) {
          switchState(RobotState::CHASE);
        }

        break;

    case RobotState::CHASE:
        if (hp_ < 30) {
          switchState(RobotState::RETURN_HOME);
        } else if (!enemy_detected_) {
          switchState(RobotState::PATROL);
        }
        break;

    case RobotState::RETURN_HOME:
        if(nav_status_ != NavState::ACTIVE && nav_status_ != NavState::SENDING){
            RCLCPP_INFO(this->get_logger(), "Healing!!!!");
            home_waiting_count++;
        }
        if(home_waiting_count >= 50){
            switchState(RobotState::PATROL);
            home_waiting_count = 0;
        }
        // if (hp_ > 80) {
        //   switchState(RobotState::PATROL);
        // }
        break;
    }

    if (nav_status_ == NavState::SENDING)
    {
        if ((now() - nav_start_time_).seconds() > 5.0) {
            RCLCPP_ERROR(get_logger(),
                "Nav watchdog timeout, force reset");
            nav_status_ = NavState::FAILED;
            current_state_ = RobotState::IDLE;
            cancelNav();
        }
    }
}

void LcRobotCmdNode::switchState(RobotState new_state)
{
    if (new_state == current_state_ && 
        (nav_status_ == NavState::ACTIVE || nav_status_ == NavState::SENDING)) {
        return;
    }

    RCLCPP_INFO(
      get_logger(),
      "State switch: %d -> %d",
      static_cast<int>(current_state_),
      static_cast<int>(new_state));

    cancelNav();

    current_state_ = new_state;

    if (current_state_ == RobotState::PATROL) {
        patrol_index_ = 0;
        if(!sendNavGoal(patrol_points_[patrol_index_])){
            nav_status_ = NavState::FAILED;
        }else{

        };
        
    }
    else if (current_state_ == RobotState::CHASE) {
        sendNavGoal(enemy_pose_);
    }
    else if (current_state_ == RobotState::RETURN_HOME) {
        sendNavGoal(home_pose_);
    }
}

/* ================= Nav2 ================= */

bool LcRobotCmdNode::sendNavGoal(const geometry_msgs::msg::PoseStamped & pose)
{
    if (!nav_client_->wait_for_action_server(500ms)) {
        RCLCPP_WARN(get_logger(), "Nav2 action server not available.");
        current_state_ = RobotState::IDLE;
        return false;
    }

    if(nav_status_ == NavState::ACTIVE || nav_status_ == NavState::SENDING){
        RCLCPP_WARN(get_logger(), "Nav2 is Running, send fail!");
        return false;
    }
    nav_status_ = NavState::SENDING;

    NavigateToPose::Goal goal;
    goal.pose = pose;

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.result_callback =
      std::bind(&LcRobotCmdNode::navResultCallback, this, std::placeholders::_1);

    options.feedback_callback =
    std::bind(&LcRobotCmdNode::navFeedbackCallback, this,
              std::placeholders::_1, std::placeholders::_2);

    nav_client_->async_send_goal(goal, options);
    nav_owner_state_ = current_state_;
    nav_start_time_ = now();
    return true;
}

void LcRobotCmdNode::cancelNav()
{
    if (nav_client_ && (nav_status_ == NavState::ACTIVE ||
        nav_status_ == NavState::SENDING)) {

        nav_client_->async_cancel_all_goals();
        nav_status_ = NavState::CANCELED;

    }
}

void LcRobotCmdNode::navFeedbackCallback(
    GoalHandleNav::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
    if(nav_status_ == NavState::SENDING){
        nav_status_ = NavState::ACTIVE;
    }
    // 当前机器人位置
    auto & pose = feedback->current_pose.pose.position;

    // 剩余距离
    double dist = feedback->distance_remaining;

    // 导航耗时
    rclcpp::Duration time = feedback->navigation_time;

    RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "Nav active: dist=%.2f, x=%.2f y=%.2f",
        dist, pose.x, pose.y
    );
}

void LcRobotCmdNode::navResultCallback(
  const GoalHandleNav::WrappedResult & result)
{
    switch(result.code){
    case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(get_logger(), "Navigation succeeded.");
        nav_status_ = NavState::IDLE;
        break;
    case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_INFO(get_logger(), "Navigation Canceled.");
        nav_status_ = NavState::CANCELED;
        break;
    case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_INFO(get_logger(), "Navigation Aborted.");
        nav_status_ = NavState::ABORTED;
        break;
    default:
        RCLCPP_INFO(get_logger(), "Navigation Falid.");
        nav_status_ = NavState::FAILED;
        break;
    }

    if (current_state_ == RobotState::PATROL) {
        UpdatePatrol(result);
    }

}

void LcRobotCmdNode::UpdatePatrol(GoalHandleNav::WrappedResult result){
    if (nav_status_ == NavState::IDLE) {
        // 切换到下一个点
        patrol_index_ = (patrol_index_ + 1) % patrol_points_.size();
        sendNavGoal(patrol_points_[patrol_index_]);
        patrol_count++;
    } else if(nav_status_ == NavState::FAILED){
        RCLCPP_WARN(get_logger(), "Patrol nav failed, retrying...");
        sendNavGoal(patrol_points_[patrol_index_]);
        patrol_count++;
    }
}

/* ================= Callbacks ================= */

void LcRobotCmdNode::hpCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    hp_ = msg->data;
}

void LcRobotCmdNode::ammoCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    ammo_ = msg->data;
}

void LcRobotCmdNode::enemyCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    enemy_pose_ = *msg;
    enemy_detected_ = true;
}

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    auto lc_robot_cmd = std::make_shared<LcRobotCmdNode>();
    rclcpp::spin(lc_robot_cmd);
    rclcpp::shutdown();
    return 0;
}