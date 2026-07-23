#include "FSMStateImpl.h"
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <openvino/op/parameter.hpp>

#ifndef PI
#define PI 3.141592654
#endif

// const int obs_num = 750; // Defined in header

std::vector<float> input_vec(all_obs_length, 0.);

ov::Core core;
std::map<int, std::shared_ptr<ov::Model>> models;
std::map<int, ov::CompiledModel> compiled_models;
std::map<int, ov::InferRequest> infer_requests;
ov::Tensor ov_in_tensor0(ov::element::f32, ov::Shape{1, (size_t)all_obs_length}, input_vec.data());


Eigen::VectorXd zero_pos = Eigen::VectorXd::Zero(20);

void FSMInit(const std::string& config_file, const std::string& model_package) {
  YAML::Node config = YAML::LoadFile(config_file);
  
  // 0: Stand, 1: Walk, 2: Run
  std::vector<std::pair<int, std::string>> modes = {
      {0, "stand"},
      {1, "walk"},
      {2, "run"}
  };

  std::string package_path = ament_index_cpp::get_package_share_directory(model_package);
  
  for (const auto& mode : modes) {
      int mode_idx = mode.first;
      std::string mode_name = mode.second;
      
      try {
          if (!config["mlp"][mode_name]) {
              std::cerr << "Config for " << mode_name << " not found in mlp section." << std::endl;
              continue;
          }
          
          auto relative_path = config["mlp"][mode_name]["path"].as<std::string>();
          std::string mlp_path = package_path + relative_path;
          
          std::cout << "Loading model for " << mode_name << " from: " << mlp_path << std::endl;

          auto model = core.read_model(mlp_path + ".xml",  mlp_path + ".bin");
          models[mode_idx] = model;

          std::map<ov::Output<ov::Node>, ov::PartialShape> shape_map;
          auto input = model->input();
          // Set element type layout
          auto param = std::dynamic_pointer_cast<ov::op::v0::Parameter>(input.get_node_shared_ptr());
          if (param) {
              param->set_element_type(ov::element::f32);
          }
          shape_map[input] = ov::Shape{1, (size_t)all_obs_length};
          model->reshape(shape_map);

          auto compiled_model = core.compile_model(model, "CPU");
          compiled_models[mode_idx] = compiled_model;
          
          auto infer_request = compiled_model.create_infer_request();
          infer_requests[mode_idx] = infer_request;
          
          // Pre-bind input tensor
          infer_request.set_input_tensor(0, ov_in_tensor0);

          for (int i = 0; i < 3; i++) {
            std::cout << "MLP forward: " << i << std::endl;
            infer_request.infer();
          }
          std::cout << "MLP forward succeed!" << std::endl;
          
          std::cout << "Loaded and compiled model for " << mode_name << std::endl;

      } catch (const std::exception& e) {
          std::cerr << "Error loading model for " << mode_name << ": " << e.what() << std::endl;
      }
  }

  core.set_property("CPU", ov::inference_num_threads(1)); 

  if (config["zero_pos"]) {
    std::vector<double> zero_pos_vec = config["zero_pos"].as<std::vector<double>>();
    if (zero_pos_vec.size() == 20) {
        zero_pos = Eigen::Map<Eigen::VectorXd>(zero_pos_vec.data(), 20);
        std::cout << "Loaded zero_pos from config:" << zero_pos.transpose() << std::endl;
    } else {
        std::cerr << "Config zero_pos size mismatch! Expected 20, got " << zero_pos_vec.size() << std::endl;
    }
  } else {
    std::cout << "Using default hardcoded zero_pos" << std::endl;
    zero_pos << 0.0, -0.5, 0.0, 1.0, -0.5, 0.0,
        0.0, -0.5, 0.0, 1.0, -0.5, 0.0,
        0.0, 0.1, 0.0, -0.3,
        0.0, -0.1, -0.0, -0.3;
  }
}
