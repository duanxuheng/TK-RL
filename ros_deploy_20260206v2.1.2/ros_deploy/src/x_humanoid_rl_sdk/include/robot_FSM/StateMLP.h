#ifndef STATE_MLP_H_
#define STATE_MLP_H_

#include "FSMState.h"
#include "BasicFunction.h"
#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>
#include <iostream>

class StateMLP : public FSMState {
 public:
  explicit StateMLP(RobotData *robot_data);

  void OnEnter() override;

  void Run(xbox_flag &flag) override;

  FSMStateName CheckTransition(const xbox_flag &flag) override;

  void OnExit() override;

 private:
  void UpdateGaitParams(int mode);

  struct GaitParams {
      double gait_cycle = 0.85;
      double left_phase_ratio = 0.38;
      double right_phase_ratio = 0.38;
      double left_theta_offset = 0.38;
      double right_theta_offset = 0.88;
  };
  std::map<int, GaitParams> gait_params_map;

  double timer = 0.;

  int action_num = 20;
  Eigen::VectorXd output_data_mlp;

  Eigen::Vector3d command = Eigen::Vector3d::Zero();
  Eigen::Vector3d joystick_command = Eigen::Vector3d::Zero();
  Eigen::Vector3d command_scales = Eigen::Vector3d::Zero();
  Eigen::VectorXd default_dof_pos;
  Eigen::VectorXd action_last;

  double obs_scales_lin_vel = 1.0;
  double obs_scales_ang_vel = 1.0;
  double obs_scales_dof_pos = 1.0;
  double obs_scales_dof_vel = 1.0;
  double action_scales = 0.25;

  int run_mod = -1;

  // Gait parameters
  double gait_cycle = 0.85; 
  double left_phase_ratio = 0.38; 
  double right_phase_ratio = 0.38; 
  double left_theta_offset = 0.38;  
  double right_theta_offset = 0.88; 

  double timer_gait = 0.0;
};

#endif // STATE_MLP_H_
