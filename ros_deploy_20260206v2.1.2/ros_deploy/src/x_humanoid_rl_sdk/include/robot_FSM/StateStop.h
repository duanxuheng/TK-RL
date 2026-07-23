#ifndef STATE_STOP_H_
#define STATE_STOP_H_

#include "FSMState.h"
#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>
#include <iostream>

class StateStop : public FSMState {
 public:
  explicit StateStop(RobotData *robot_data);

  void OnEnter() override;

  void Run(xbox_flag &flag) override;

  FSMStateName CheckTransition(const xbox_flag &flag) override;

  void OnExit() override;

 private:
  double timer = 0.;

  bool first_run = false;
  Eigen::VectorXd init_joint_pos;
};

#endif // STATE_STOP_H_
