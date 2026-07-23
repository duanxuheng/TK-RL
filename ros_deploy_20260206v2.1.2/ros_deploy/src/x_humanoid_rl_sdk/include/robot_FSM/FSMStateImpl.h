
#ifndef FSM_STATE_IMPL_H_
#define FSM_STATE_IMPL_H_

#include <time.h>
#include "FSMState.h"
#include "BasicFunction.h"
#include "Joystick.h"

#include "StateZero.h"
#include "StateStop.h"
#include "StateMLP.h"

#include <openvino/runtime/core.hpp>
#include <fstream>
#include <vector>
#include <map>
#include <Eigen/Dense>

constexpr int obs_length = 75;
constexpr int obs_history = 10;
constexpr int all_obs_length = obs_length * obs_history; // 750

void FSMInit(const std::string& config_file, const std::string& model_package);

extern std::vector<float> input_vec;
extern Eigen::VectorXd zero_pos;
extern std::map<int, ov::InferRequest> infer_requests;

#endif // FSM_STATE_IMPL_H_
