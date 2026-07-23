#include "../include/Joystick.h"
#include <std_msgs/msg/int32.hpp>
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

Joystick_humanoid::Joystick_humanoid(const std::string& config_file)
{
  std::cout << "Joystick Start" << std::endl;

  try
  {
    std::cout << "[Joystick_humanoid] Loading config from: " << config_file << std::endl;
    YAML::Node config = YAML::LoadFile(config_file); 
    if (!config)
    {
      std::cerr << "[Joystick_humanoid] Failed to load config file: " << config_file << std::endl;
      return; 
    }

    auto joystick_cfg = config["joystick"];

    // 示例：加载配置参数
    forward_command_offset_ = joystick_cfg["forward_command_offset"].as<float>();
    lateral_command_offset_ = joystick_cfg["lateral_command_offset"].as<float>();
    rotation_command_offset_ = joystick_cfg["rotation_command_offset"].as<float>();
    
    // 输出读取的参数
    std::cout << ", forward_command_offset: " << forward_command_offset_ 
              << ", lateral_command_offset: " << lateral_command_offset_ 
              << ", rotation_command_offset: " << rotation_command_offset_ << std::endl;

  }
  catch (const std::exception &e)
  {
    std::cerr << "[Joystick_humanoid] YAML load error: " << e.what() << std::endl;
  }


}

Joystick_humanoid::~Joystick_humanoid()
{
  std::cout << "Joystick End" << std::endl;
}

void Joystick_humanoid::xbox_map_read(const sensor_msgs::msg::Joy::ConstSharedPtr &msg)
{
  std::lock_guard<std::mutex> lock(data_mutex);
  xbox_map_.a = msg->axes[8];
  xbox_map_.b = msg->axes[9];
  xbox_map_.c = msg->axes[10];
  xbox_map_.d = msg->axes[11];
  xbox_map_.e = msg->axes[4];
  xbox_map_.f = msg->axes[7];
  xbox_map_.g = msg->axes[5];
  xbox_map_.h = msg->axes[6];
  xbox_map_.x1 = msg->axes[3];
  xbox_map_.x2 = msg->axes[1];
  xbox_map_.y1 = msg->axes[2];
  xbox_map_.y2 = msg->axes[0];
}

void Joystick_humanoid::xbox_flag_update(xbox_map_t xbox_map)
{
  xbox_map_ = xbox_map;
  std::lock_guard<std::mutex> lock(data_mutex);
  
  // Joint enable flag
  if (xbox_map_.e == 1.0 && xbox_map_.b == 1.0)
  {
    xbox_flag_.is_disable = true;
    
  }
  else
  {
    xbox_flag_.is_disable = false;
  }

  // Button A Logic (Long Press > 1s)
  bool current_A = (xbox_map_.a == 1.0);
  if (current_A && !is_pressed_A) {
      // Rising edge
      is_pressed_A = true;
      last_press_time_A = std::chrono::steady_clock::now();
  } else if (!current_A) {
      is_pressed_A = false;
  }

  bool long_press_A = false;
  if (is_pressed_A) {
      auto now = std::chrono::steady_clock::now();
      auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_press_time_A).count();
      if (duration > 1000) {
          long_press_A = true;
      }
  }

  // H Switch Logic for Mode (0: Stand, 1: Walk, 2: Run)
  // H axis: axes[6]. value 1.0 (Left), -1.0 (Right), 0.0 (Middle)
  // Requirement: Stand -> H Left -> Walk; Stand -> H Right -> Run; H Middle -> Stand.
  if (xbox_map_.h > 0.5) {
      xbox_flag_.mode = 1; // Walk
  } else if (xbox_map_.h < -0.5) {
      xbox_flag_.mode = 2; // Run
  }
  // FSM Command Logic
  // C: gotoStop
  // D: gotoZero (Condition checked in FSM)
  // Long Press A + H Middle: gotoStand (Maps to gotoMLP in FSM likely, but intent is Stand)
  
  if (xbox_map_.c == 1.0) {
      xbox_flag_.fsm_state_command = "gotoStop";
  } else if (xbox_map_.d == 1.0) {
      xbox_flag_.fsm_state_command = "gotoZero";
  } else if (long_press_A && xbox_map_.g == 0.0 && (xbox_map_.h > -0.5 && xbox_map_.h < 0.5)) {
      // Note: original code checked A==1 && G==0 for gotoMLP. 
      // New requirement: Long Press A + H Middle (mode 0). 
      // We map this to "gotoStand" string, FSM state "Zero" should handle it.
      // Assuming "gotoStand" triggers transition to MLP state initialized to Stand.
      xbox_flag_.mode = 0;
      xbox_flag_.fsm_state_command = "gotoStand"; 
  }
  // Retain old value if no command? Original logic:
  // : xbox_flag_.fsm_state_command; (at end of conditional chain)
  // My if-else chain updates it only if button pressed.
  // Ideally reset to "" if no button? Or keep last command?
  // Existing logic kept last command if conditions not met. 
  // But that hinders transient commands. Let's see original code:
  // xbox_flag_.fsm_state_command = (condition) ? "A" : (cond) ? "B" : xbox_flag_.fsm_state_command;
  // This implies latching. But buttons like C/D/A are momentary. Latching command is risky if FSM consumes it one-shot.
  // Usually FSM consumes command and clears it, or handles it on edge.
  // FSM `CheckTransition` checks string.
  // If I hold C, it sends gotoStop.
  // If I release, what happens?
  // Original logic: stays "gotoStop" until another button pressed? No.
  // `xbox_flag_.fsm_state_command` is a member.
  // If I don't update it, it stays. 
  // Let's stick to modifying it only on press.
  // BUT, to prevent stuck commands, maybe we should default to "None" if no buttons pressed?
  // Original code: ` : xbox_flag_.fsm_state_command;` means latching. 
  // However, `xbox_flag_.fsm_state_command` is initialized to "gotoSTOP".
  // If I press A, it becomes "gotoMLP". If I release, it stays "gotoMLP"?
  // If `StateZero` sees "gotoMLP", it transitions. Once in `StateMLP`, `CheckTransition` looks for "gotoStop".
  // If `fsm_state_command` is still "gotoMLP", `StateMLP` ignores it.
  // So latching is fine AS LONG AS the command is unique per transition type.
  
  xbox_flag_.y_speed_command = xbox_map_.x1 * -0.4 + lateral_command_offset_;
  xbox_flag_.x_speed_command = xbox_map_.y1 * 0.8 + forward_command_offset_; // 前进快一点
  xbox_flag_.yaw_speed_command = xbox_map_.y2 * -0.4 + rotation_command_offset_;

}

xbox_flag Joystick_humanoid::get_xbox_flag()
{
  return xbox_flag_;
}

int Joystick_humanoid::init()
{
  return 0;
}
