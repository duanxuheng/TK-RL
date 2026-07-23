#include "StateStop.h"
#include "FSMStateImpl.h" // For checking definition of things

StateStop::StateStop(RobotData *robot_data) : FSMState(robot_data) {
  robot_data_ = robot_data;
  current_state_name_ = FSMStateName::STOP;
}

void StateStop::OnEnter() {
  std::cout << "enter into stop" << std::endl;
  timer = 0.;
  init_joint_pos = robot_data_->q_a_.tail(joint_num_);

}

void StateStop::Run(xbox_flag &flag) {
  if (!first_run){
    init_joint_pos = robot_data_->q_a_.tail(joint_num_);
    first_run = true;
  }
  robot_data_->q_d_.tail(joint_num_) = init_joint_pos;

  robot_data_->q_dot_d_.setZero();
  robot_data_->tau_d_.setZero();
  robot_data_->pos_mode_ = true;

  timer += dt_;

}

FSMStateName StateStop::CheckTransition(const xbox_flag &flag) {
  // New logic: Only transition allowed from Stop is gotoZero (Button D).
  if (flag.fsm_state_command == "gotoZero") {
    std::cout << "Stop2Zero" << std::endl;
    return FSMStateName::ZERO;
  }
  // Does Stop allow gotoMLP directly? Usually not safe, but check requirements.
  // "D Zero only valid after C Stop".
  // "Stand Activate (Long Press A)". Does this apply in Stop?
  // "After Zero... Long Press A".
  // So likely Stop -> Zero -> Stand.
  
  return FSMStateName::STOP;
}

void StateStop::OnExit() {
}
