#ifndef STATE_ZERO_H_
#define STATE_ZERO_H_

#include "FSMState.h"
#include <Eigen/Dense>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <iostream>

class StateZero : public FSMState {
 public:
  explicit StateZero(RobotData *robot_data);

  void OnEnter() override;

  void Run(xbox_flag &flag) override;

  FSMStateName CheckTransition(const xbox_flag &flag) override;

  void OnExit() override;

 private:
  double timer = 0.;
  double total_time = 2.0;

  bool zero_finish_flag = false;
  bool first_run = false;
  Eigen::VectorXd init_joint_pos;
};

#endif // STATE_ZERO_H_
