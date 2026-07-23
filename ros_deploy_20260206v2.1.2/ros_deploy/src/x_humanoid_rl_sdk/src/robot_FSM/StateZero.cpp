#include "StateZero.h"
#include "FSMStateImpl.h" // For globals if necessary? Actually globals were in FSMStateImpl.cpp. 
// We need to handle `zero_pos` global variable. 
// In FSMStateImpl.cpp, `Eigen::VectorXd zero_pos` was global.
// We should declare it extern in a common header or move it.
// I'll assume FSMInit sets it and StateZero needs it.
// Let's create `FSMGlobal.h` or just put it in `FSMStateImpl.h` as extern.

extern Eigen::VectorXd zero_pos;

StateZero::StateZero(RobotData *robot_data) : FSMState(robot_data) {
  robot_data_ = robot_data;
  current_state_name_ = FSMStateName::ZERO;
  if (!robot_data_->config_file_.empty()) {
      try {
        YAML::Node config = YAML::LoadFile(robot_data_->config_file_);
        total_time = config["zero_duration"].as<double>();
      } catch (const std::exception& e) {
        std::cout << "StateZero: " << e.what() << std::endl;
      }
  }
}

void StateZero::OnEnter() {
  timer = 0.;
  init_joint_pos = robot_data_->q_a_.tail(joint_num_);
  std::cout << "enter zero" << std::endl;
}

void StateZero::Run(xbox_flag &flag) {
  if (!first_run){
    init_joint_pos = robot_data_->q_a_.tail(joint_num_);
    std::cout << "init_joint_pos for enter zero: " << init_joint_pos.transpose() << std::endl;
    first_run = true;    
  }
  
  // zero
  Eigen::VectorXd zero = Eigen::VectorXd::Zero(joint_num_);
  Eigen::VectorXd joint_pos = Eigen::VectorXd::Zero(joint_num_);
  Eigen::VectorXd joint_vel = Eigen::VectorXd::Zero(joint_num_);
  Eigen::VectorXd joint_acc = Eigen::VectorXd::Zero(joint_num_);

  if (timer < total_time) {
    FifthPoly(init_joint_pos, zero, zero,
              zero_pos, zero, zero,
              total_time, timer,
              joint_pos, joint_vel, joint_acc);
  } else {
    zero_finish_flag = true;
    joint_pos = zero_pos;
    joint_vel.setZero();
  }
  robot_data_->q_d_.tail(joint_num_) = joint_pos;
  robot_data_->q_dot_d_.tail(joint_num_) = joint_vel;
  robot_data_->tau_d_.setZero();
  robot_data_->pos_mode_ = true;
  timer += dt_;

}

FSMStateName StateZero::CheckTransition(const xbox_flag &flag) {

  // New logic: Transition to Stand (MLP) via "gotoStand" command.
  // Original was "gotoMLP". New Joystick sends "gotoStand".
  if ((flag.fsm_state_command == "gotoMLP" || flag.fsm_state_command == "gotoStand") && zero_finish_flag) {
    std::cout << "Zero2MLP" << std::endl;
    return FSMStateName::MLP;
  } else if (flag.fsm_state_command == "gotoStop") {
    std::cout << "Zero2Stop" << std::endl;
    return FSMStateName::STOP;
  } 
  
  return FSMStateName::ZERO;
}

void StateZero::OnExit() {
  zero_finish_flag = false;
}
