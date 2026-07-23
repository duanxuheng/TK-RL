#include "StateMLP.h"
#include "FSMStateImpl.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <openvino/op/parameter.hpp>
extern std::map<int, ov::InferRequest> infer_requests;
extern ov::Tensor ov_in_tensor0;

StateMLP::StateMLP(RobotData *robot_data) : FSMState(robot_data) {
  robot_data_ = robot_data;
  current_state_name_ = FSMStateName::MLP;

  if (!robot_data_->config_file_.empty()) {
      try {
        YAML::Node config = YAML::LoadFile(robot_data_->config_file_);

        dt_ = config["dt"].as<double>();//loong mark dt        

        if (config["actions_size"]) { 
            action_num = config["actions_size"].as<int>();
        }

        // Load Gait Params for each mode
        std::vector<std::string> mode_names = {"stand", "walk", "run"};
        for (int i=0; i<3; ++i) {
            std::string name = mode_names[i];
            if (config["mlp"][name]) {
                GaitParams params;
                auto m_cfg = config["mlp"][name];
                params.gait_cycle = m_cfg["gait_cycle"].as<double>();
                params.left_phase_ratio = m_cfg["left_phase_ratio"].as<double>();
                params.right_phase_ratio = m_cfg["right_phase_ratio"].as<double>();
                params.left_theta_offset = m_cfg["left_theta_offset"].as<double>();
                params.right_theta_offset = m_cfg["right_theta_offset"].as<double>();
                gait_params_map[i] = params;
            }
        }

      } catch (const std::exception& e) {
        std::cerr << "StateMLP config error: " << e.what() << std::endl;
      }
  }


  output_data_mlp = Eigen::VectorXd::Zero(action_num);
  default_dof_pos = Eigen::VectorXd::Zero(action_num);
  action_last = Eigen::VectorXd::Zero(action_num);

  command_scales[0] = obs_scales_lin_vel;
  command_scales[1] = obs_scales_lin_vel;
  command_scales[2] = obs_scales_ang_vel;
}

void StateMLP::OnEnter() {
  std::cout << "MLPenter" << std::endl;
  timer = 0.;
  timer_gait = 0.;
  
  // Hardcoded default pos if not loaded, but ideally should use zero_pos or loaded config
  default_dof_pos = zero_pos; 
  
  action_last.setZero();
  
  // Clear input vector on enter
  std::fill(input_vec.begin(), input_vec.end(), 0.0f);
  run_mod = -1;
}

void StateMLP::UpdateGaitParams(int mode) {
    if (gait_params_map.find(mode) != gait_params_map.end()) {
        const auto& params = gait_params_map[mode];
        gait_cycle = params.gait_cycle;
        left_phase_ratio = params.left_phase_ratio;
        right_phase_ratio = params.right_phase_ratio;
        left_theta_offset = params.left_theta_offset;
        right_theta_offset = params.right_theta_offset;
    } else {
        std::cerr << "[StateMLP] Error: Gait params for mode " << mode << " not found!" << std::endl;
    }
}


void StateMLP::Run(xbox_flag &flag) {
  // Update mode parameters
  if (std::abs(flag.mode - run_mod) == 1 ) {
    std::cout << "Mode changed to: " << flag.mode << " old Mode: " << run_mod << std::endl;
    OnEnter();
    run_mod = flag.mode;
    UpdateGaitParams(flag.mode);
  }
  if(run_mod == -1){
    return;
  }
  // command
  if (run_mod == 0) { // Stand Mode: Force zero velocity
      joystick_command.setZero();
  } else {
      joystick_command(0) = flag.x_speed_command;
      joystick_command(1) = flag.y_speed_command;
      joystick_command(2) = flag.yaw_speed_command;
  }
  
  // Ensure strict zero if command is small
  if (std::abs(joystick_command(0)) < 0.05) joystick_command(0) = 0.0;
  if (std::abs(joystick_command(1)) < 0.05) joystick_command(1) = 0.0;
  if (std::abs(joystick_command(2)) < 0.05) joystick_command(2) = 0.0;

  double x_command_slope = 0.02; 

  if ((fabs(joystick_command(0)) > 0.1)) {
    if ((fabs(joystick_command(0) - command(0)) > x_command_slope)) {
        command(0) += x_command_slope * (joystick_command(0) - command(0)) / fabs(joystick_command(0) - command(0));
    } else {
        command(0) = joystick_command(0);
    }
  } else {
    if ((fabs(joystick_command(0) - command(0)) > 0.015)) {
        command(0) += 0.015 * (joystick_command(0) - command(0)) / fabs(joystick_command(0) - command(0));
    } else {
        command(0) = joystick_command(0);
    }
  }
  command(1) = joystick_command(1);
  if ((fabs(joystick_command(2) - command(2)) > 0.01) && (fabs(joystick_command(2)) > 0.1)) { 
    command(2) += 0.01 * (joystick_command(2) - command(2)) / fabs(joystick_command(2) - command(2));
  } else {
    command(2) = joystick_command(2);
  }

  // --- Observation Vector Generation ---
  // Use local buffer for current observation
  std::vector<float> current_obs(obs_length, 0.0f);

  double qw = robot_data_->imu_data_(9);
  double qx = robot_data_->imu_data_(10);
  double qy = robot_data_->imu_data_(11);
  double qz = robot_data_->imu_data_(12);

  current_obs[0] = robot_data_->imu_data_(3); // Ang Vel X
  current_obs[1] = robot_data_->imu_data_(4); // Ang Vel Y
  current_obs[2] = robot_data_->imu_data_(5); // Ang Vel Z

  current_obs[3] = 2.0 * (qy * qw - qx * qz);      // Projected Gravity X
  current_obs[4] = -2.0 * (qx * qw + qy * qz);     // Projected Gravity Y
  current_obs[5] = 1.0 - 2.0 * (qw * qw + qz * qz); // Projected Gravity Z

  // command
  current_obs[6] = command[0] * command_scales[0];
  current_obs[7] = command[1] * command_scales[1];
  current_obs[8] = command[2] * command_scales[2];

  std::vector<int> mujoco_to_isaac_idx = {
    0,  6,  12, 16, 1,  7,  13, 17, 2,  8,
    14, 18, 3,  9,  15, 19, 4,  10, 5,  11
  };

  for (int i = 0; i < joint_num_; i++) {
    int idx = mujoco_to_isaac_idx[i];
    current_obs[9 + i] = (robot_data_->q_a_(6 + idx) - default_dof_pos(idx)) * obs_scales_dof_pos;
  }

 for (int i = 0; i < joint_num_; i++) {
    int idx = mujoco_to_isaac_idx[i];
    current_obs[29 + i] = robot_data_->q_dot_a_(6 + idx) * obs_scales_dof_vel;
  }

  clip(action_last, -100.0, 100.0);
  for (int i = 0; i < action_num; i++) {
      current_obs[49 + i] = action_last(i);
  }

  Eigen::VectorXd gait = gait_phase(
    timer_gait,gait_cycle, left_theta_offset,
    right_theta_offset, left_phase_ratio, right_phase_ratio
  );
  for (int i = 0; i < 6; i++) {
      current_obs[69 + i] = gait(i);
  }


  std::vector<int> isaac_to_mujoco_idx = {
    0, 4, 8, 12, 16, 18, 1, 5, 9, 13, 17, 19, 2, 6, 10, 14, 3, 7, 11, 15
  };

  std::move(input_vec.begin() + obs_length, input_vec.end(), input_vec.begin());
  std::copy(current_obs.begin(), current_obs.end(), input_vec.end() - obs_length);

  // Sync to OpenVINO tensor
  // Note: ov_in_tensor0 wraps input_vec.data(), so logic above updates tensor memory directly.
  // But adding explicit check/copy for safety if mapping changes.
  if (ov_in_tensor0.data<float>() != input_vec.data()) {
      std::copy(input_vec.begin(), input_vec.end(), ov_in_tensor0.data<float>());
  }
  
  int mode_idx = run_mod;
  if (infer_requests.find(mode_idx) != infer_requests.end()) {
      auto& req = infer_requests[mode_idx];
      
      req.set_input_tensor(0, ov_in_tensor0);
      req.infer();
      
      ov::Tensor ov_out_tensor = req.get_output_tensor();
      const float *ov_out_data = ov_out_tensor.data<float>();
      for (int i = 0; i < ov_out_tensor.get_size(); i++) {
        output_data_mlp(i) = ov_out_data[i];
      }
  } else {
      std::cerr << "No infer request for mode " << mode_idx << std::endl;
      output_data_mlp.setZero();
  }

  Eigen::VectorXd mlp_out = output_data_mlp.head(action_num);
  Eigen::VectorXd mlp_out_reordered = Eigen::VectorXd::Zero(action_num);
  for (int i = 0; i < action_num; ++i) {
    mlp_out_reordered(i) = mlp_out(isaac_to_mujoco_idx[i]);
  }
  Eigen::VectorXd mlp_out_dot = Eigen::VectorXd::Zero(action_num);

  Eigen::VectorXd mlp_out_scaled = mlp_out_reordered * action_scales + default_dof_pos;
  // Eigen::VectorXd mlp_out_dot_scaled = mlp_out_dot * action_scales;

  robot_data_->q_d_.tail(joint_num_) = mlp_out_scaled;
  robot_data_->q_dot_d_.setZero();
  robot_data_->tau_d_.setZero();
  robot_data_->pos_mode_ = false;

  action_last = output_data_mlp.head(action_num);
  timer += dt_;
  timer_gait += dt_;
  
  // Reconstruct quaternion to body frame
  qw = robot_data_->imu_data_(9);
  qx = robot_data_->imu_data_(10);
  qy = robot_data_->imu_data_(11);
  qz = robot_data_->imu_data_(12);
  
  Eigen::Matrix3d Rb_w;
  Rb_w(0, 0) = 1 - 2*qy*qy - 2*qz*qz; Rb_w(0, 1) = 2*qx*qy - 2*qz*qw;     Rb_w(0, 2) = 2*qx*qz + 2*qy*qw;
  Rb_w(1, 0) = 2*qx*qy + 2*qz*qw;     Rb_w(1, 1) = 1 - 2*qx*qx - 2*qz*qz; Rb_w(1, 2) = 2*qy*qz - 2*qx*qw;
  Rb_w(2, 0) = 2*qx*qz - 2*qy*qw;     Rb_w(2, 1) = 2*qy*qz + 2*qx*qw;     Rb_w(2, 2) = 1 - 2*qx*qx - 2*qy*qy;
  
  robot_data_->q_d_.segment(0, 3) = Rb_w.transpose() * robot_data_->q_d_.segment(0, 3);
}

FSMStateName StateMLP::CheckTransition(const xbox_flag &flag) {
  if (flag.fsm_state_command == "gotoStop") {
    std::cout << "MLP2Stop" << std::endl;
    return FSMStateName::STOP;
  }
  return FSMStateName::MLP;
}

void StateMLP::OnExit() {
}
