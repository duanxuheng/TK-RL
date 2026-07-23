#include <cstdio>
#include <cstring>
#include <iostream>
#include <vector>
#include <map>
#include <string>
#include <thread>
#include <chrono>
#include <mutex>
#include <atomic>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mujoco/mujoco.h"
#include "GLFW/glfw3.h"

#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "bodyctrl_msgs/msg/cmd_motor_ctrl.hpp"
#include "bodyctrl_msgs/msg/cmd_set_motor_position.hpp"
#include "bodyctrl_msgs/msg/motor_status_msg.hpp"
#include "bodyctrl_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

// Motor IDs from bodyctrl_msgs/MotorName.msg
#define MOTOR_HEAD_1  1
#define MOTOR_HEAD_2  2
#define MOTOR_HEAD_3  3
#define MOTOR_ARM_LEFT_1  11
#define MOTOR_ARM_LEFT_2  12
#define MOTOR_ARM_LEFT_3  13
#define MOTOR_ARM_LEFT_4  14
#define MOTOR_ARM_LEFT_5  15
#define MOTOR_ARM_LEFT_6  16
#define MOTOR_ARM_LEFT_7  17
#define MOTOR_ARM_RIGHT_1  21
#define MOTOR_ARM_RIGHT_2  22
#define MOTOR_ARM_RIGHT_3  23
#define MOTOR_ARM_RIGHT_4  24
#define MOTOR_ARM_RIGHT_5  25
#define MOTOR_ARM_RIGHT_6  26
#define MOTOR_ARM_RIGHT_7  27
#define MOTOR_WAIST_1  31
#define MOTOR_WAIST_2  32
#define MOTOR_WAIST_3  33
#define MOTOR_LEG_LEFT_1  51
#define MOTOR_LEG_LEFT_2  52
#define MOTOR_LEG_LEFT_3  53
#define MOTOR_LEG_LEFT_4  54
#define MOTOR_LEG_LEFT_5  55
#define MOTOR_LEG_LEFT_6  56
#define MOTOR_LEG_RIGHT_1  61
#define MOTOR_LEG_RIGHT_2  62
#define MOTOR_LEG_RIGHT_3  63
#define MOTOR_LEG_RIGHT_4  64
#define MOTOR_LEG_RIGHT_5  65
#define MOTOR_LEG_RIGHT_6  66

class MujocoNode : public rclcpp::Node
{
public:
    MujocoNode() : Node("mujoco_node")
    {
        // Declare parameters
        this->declare_parameter<std::string>("model_package", "tienkung2_pro");
        this->declare_parameter<std::string>("model_file", "assets/mjcf/tienkung.xml");

        std::string model_package;
        std::string model_file;

        this->get_parameter("model_package", model_package);
        this->get_parameter("model_file", model_file);

        // Load MuJoCo model
        std::string pkg_path = ament_index_cpp::get_package_share_directory(model_package);
        std::string xml_path = pkg_path + "/" + model_file;
        
        RCLCPP_INFO(this->get_logger(), "Loading model from: %s", xml_path.c_str());
        
        char error[1000];
        m = mj_loadXML(xml_path.c_str(), 0, error, 1000);
        if (!m) {
            RCLCPP_ERROR(this->get_logger(), "Load XML error: %s", error);
            throw std::runtime_error("Found XML error");
        }

        d = mj_makeData(m);

        init_mapping();

        // 初始时将机器人悬吊在空中，直到按键开始仿真
        // Find the free joint (root)
        int free_joint_id = -1;
        for (int i=0; i < m->njnt; ++i) {
            if (m->jnt_type[i] == mjJNT_FREE) {
                free_joint_id = i;
                break;
            }
        }
        if (free_joint_id != -1) {
            int qpos_adr = m->jnt_qposadr[free_joint_id];
            d->qpos[qpos_adr + 2] = 1.05; // Set Initial Height
        }

        // Initialize motors to hold position (PD control)
        for (auto& [id, info] : motor_map) {
             info.current_cmd.kp = 500.0;
             info.current_cmd.kd = 20.0;
             info.current_cmd.pos = 0.0; // Zero position
             info.current_cmd.spd = 0.0;
             info.current_cmd.tor = 0.0;
        }

        mj_forward(m, d); // Update kinematics to reflect new pos

        // Publishers
        pub_leg_status_ = this->create_publisher<bodyctrl_msgs::msg::MotorStatusMsg>("/leg/status", 10);
        pub_arm_status_ = this->create_publisher<bodyctrl_msgs::msg::MotorStatusMsg>("/arm/status", 10);
        pub_imu_status_ = this->create_publisher<bodyctrl_msgs::msg::Imu>("/imu/status", 10);
        pub_joint_states_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

        // Subscribers
        sub_joy_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "/sbus_data", 10, std::bind(&MujocoNode::joy_callback, this, std::placeholders::_1));

        sub_leg_cmd_ = this->create_subscription<bodyctrl_msgs::msg::CmdMotorCtrl>(
            "/leg/cmd_ctrl", 10, std::bind(&MujocoNode::cmd_callback, this, std::placeholders::_1));
        sub_arm_cmd_ = this->create_subscription<bodyctrl_msgs::msg::CmdMotorCtrl>(
            "/arm/cmd_ctrl", 10, std::bind(&MujocoNode::cmd_callback, this, std::placeholders::_1));

        // Position Mode Subscriptions
        sub_waist_cmd_ = this->create_subscription<bodyctrl_msgs::msg::CmdSetMotorPosition>(
            "/waist/cmd_pos", 100, std::bind(&MujocoNode::position_cmd_callback, this, std::placeholders::_1));
        sub_leg_pos_cmd_ = this->create_subscription<bodyctrl_msgs::msg::CmdSetMotorPosition>(
            "/leg/cmd_pos", 100, std::bind(&MujocoNode::position_cmd_callback, this, std::placeholders::_1));
        sub_arm_pos_cmd_ = this->create_subscription<bodyctrl_msgs::msg::CmdSetMotorPosition>(
            "/arm/cmd_pos", 100, std::bind(&MujocoNode::position_cmd_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Mujoco node initialized.");

        // Prepare joint name list in the same order as sim2sim.py sensordata[0:20]
        joint_names_ = {
            "hip_roll_l_joint", "hip_pitch_l_joint", "hip_yaw_l_joint", "knee_pitch_l_joint",
            "ankle_pitch_l_joint", "ankle_roll_l_joint", "hip_roll_r_joint", "hip_pitch_r_joint",
            "hip_yaw_r_joint", "knee_pitch_r_joint", "ankle_pitch_r_joint", "ankle_roll_r_joint",
            "shoulder_pitch_l_joint", "shoulder_roll_l_joint", "shoulder_yaw_l_joint", "elbow_pitch_l_joint",
            "shoulder_pitch_r_joint", "shoulder_roll_r_joint", "shoulder_yaw_r_joint", "elbow_pitch_r_joint"
        };
        extra_joints_ = {"head_yaw_joint", "head_pitch_joint", "head_roll_joint"};
    }

    ~MujocoNode()
    {
        if (d) mj_deleteData(d);
        if (m) mj_deleteModel(m);
        // Clean up visualizer resources
        mjv_freeScene(&scn);
        mjr_freeContext(&con);
    }

    // Main loop processing physics and visualization
    void run_simulation_loop()
    {
        // Initialize visualization
        if (!glfwInit()) {
            RCLCPP_ERROR(this->get_logger(), "Could not initialize GLFW");
            return;
        }

        window = glfwCreateWindow(1200, 900, "Mujoco Simulation", NULL, NULL);
        if (!window) {
            glfwTerminate();
            RCLCPP_ERROR(this->get_logger(), "Could not create GLFW window");
            return;
        }

        glfwMakeContextCurrent(window);
        glfwSwapInterval(0); // Disable VSync to prevent blocking in background

        mjv_defaultCamera(&cam);
        mjv_defaultOption(&opt);
        mjv_defaultScene(&scn);
        mjr_defaultContext(&con);
        
        mjv_makeScene(m, &scn, 2000);
        mjr_makeContext(m, &con, mjFONTSCALE_150);

        // Initialize camera
        cam.type = mjCAMERA_FREE;
        cam.distance = 3.0;
        cam.azimuth = 90;
        cam.elevation = -45;
        cam.lookat[0] = 0;
        cam.lookat[1] = 0;
        cam.lookat[2] = 1;

        glfwSetWindowUserPointer(window, this);
        glfwSetCursorPosCallback(window, mouse_move);
        glfwSetMouseButtonCallback(window, mouse_button);
        glfwSetScrollCallback(window, scroll);

        // Limit FPS to avoid super-fast simulation when VSync is off (or if window is hidden)
        using Clock = std::chrono::steady_clock;
        auto next_frame = Clock::now();
        
        while(rclcpp::ok() && !glfwWindowShouldClose(window))
        {
             auto now = Clock::now();
            if (now < next_frame) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            // Avoid spiraling death / fast-forward if we lag too much
            if (now > next_frame + std::chrono::milliseconds(100)) {
                next_frame = now;
            }
            next_frame += std::chrono::milliseconds(16); // ~60Hz
            
            // Physics stepping
            // Calculate steps required to match 60Hz frame rate
            mjtNum timestep = m->opt.timestep;
            if (timestep <= 0) timestep = 0.002;
            
            int steps_per_frame = (int)(1.0 / 60.0 / timestep);
            if (steps_per_frame < 1) steps_per_frame = 1;

            // Limit max sub-steps to avoid lockup
            if (steps_per_frame > 50) steps_per_frame = 50;

            if (!simulation_started || (simulation_started && !received_first_cmd)) {
                 // Suspended mode: Reset velocity constantly to zero to simulate hanging
                 std::lock_guard<std::mutex> lock(data_mutex);
                 mju_zero(d->qvel, m->nv); // Kill velocity

                 // Apply joint positions from commands directly to qpos for visualization/debugging
                 // This allows checking poses without physics integration (falling)
                 for (auto& [id, info] : motor_map) {
                     d->qpos[info.qpos_adr] = info.current_cmd.pos;
                 }
                 
                 mj_forward(m, d);
                 
                 // Also publish states so ROS knows
                 publish_states();
            } else {
                for (int i=0; i < steps_per_frame; ++i) 
                {
                    {
                        std::lock_guard<std::mutex> lock(data_mutex);
                        
                        // Apply controls
                        for (auto& [id, info] : motor_map) {
                            
                           d->ctrl[info.actuator_idx] = info.current_cmd.pos;
                        }
                    }
                    
                    mj_step(m, d);
                }
                // Publish once per frame to save overhead
                publish_states();
            }

            // Render
            mjrRect viewport = {0, 0, 0, 0};
            glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

            // Handle reset request from callback
            if (trigger_reset_) {
                 std::lock_guard<std::mutex> lock(data_mutex);
                 reset_robot();
                 // Clear cmd monitoring
                 cmd_vel_x = 0;
                 cmd_vel_y = 0;
                 cmd_turn = 0;
                 received_first_cmd = false;
                 
                 trigger_reset_ = false;
            }

            mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
            mjr_render(viewport, &scn, &con);

            // Display velocity info on overlay
            {
                char info_lines[1024];
                 // Get actual velocity (approximated from free joint if available, otherwise just use qvel[0])
                double act_vx = d->qvel[0]; // Local x 
                double act_vy = d->qvel[1]; // Local y
                double act_wz = d->qvel[5]; // Local yaw rate

                snprintf(info_lines, sizeof(info_lines), 
                    "Command:\n  Vel X: %.2f\n  Vel Y: %.2f\n  Turn:  %.2f\n\n"
                    "State (Approx):\n  Vel X: %.2f\n  Vel Y: %.2f\n  Yaw Rate: %.2f\n\n"
                    "Status: %s",
                    cmd_vel_x, cmd_vel_y, cmd_turn,
                    act_vx, act_vy, act_wz,
                    (!simulation_started) ? "Suspended" : ((!received_first_cmd) ? "Waiting for ROS..." : "Running"));
                
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, "Status", info_lines, &con);
            }

            glfwSwapBuffers(window);
            glfwPollEvents();
        }
        
        glfwTerminate();
        rclcpp::shutdown();
    }

    // Callbacks for mouse interaction
    static void mouse_button(GLFWwindow* window, int /*button*/, int /*act*/, int /*mods*/) {
         MujocoNode* node = (MujocoNode*)glfwGetWindowUserPointer(window);
         node->button_left = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
         node->button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
         node->button_right = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
         glfwGetCursorPos(window, &node->lastx, &node->lasty);
    }

    static void mouse_move(GLFWwindow* window, double xpos, double ypos) {
         MujocoNode* node = (MujocoNode*)glfwGetWindowUserPointer(window);
         if (!node->button_left && !node->button_middle && !node->button_right) return;

         double dx = xpos - node->lastx;
         double dy = ypos - node->lasty;
         node->lastx = xpos;
         node->lasty = ypos;

         int width, height;
         glfwGetWindowSize(window, &width, &height);

         bool shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || 
                       glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

         mjtMouse action;
         if (node->button_right) action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
         else if (node->button_left) action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
         else action = mjMOUSE_ZOOM;

         mjv_moveCamera(node->m, action, dx/height, dy/height, &node->scn, &node->cam);
    }
    
    static void scroll(GLFWwindow* window, double /*xoffset*/, double yoffset) {
         MujocoNode* node = (MujocoNode*)glfwGetWindowUserPointer(window);
         mjv_moveCamera(node->m, mjMOUSE_ZOOM, 0, -0.05*yoffset, &node->scn, &node->cam);
    }

private:
    char preKey = '\0';
    mjModel* m = nullptr;
    mjData* d = nullptr;
    mjvCamera cam;
    mjvOption opt;
    mjvScene scn;
    mjrContext con;
    GLFWwindow* window = nullptr;
    
    // Mouse Interaction
    bool button_left = false;
    bool button_middle = false;
    bool button_right = false;
    double lastx = 0;
    double lasty = 0;

    // Add start flag
    std::atomic<bool> simulation_started{false};
    std::atomic<bool> trigger_reset_{false};
    bool last_d_pressed_ = false; 
    bool a_button_pressed_ = false;
    rclcpp::Time a_button_press_start_time_;
    
    // Command monitoring
    double cmd_vel_x = 0.0;
    double cmd_vel_y = 0.0;
    double cmd_turn = 0.0;
    
    std::mutex data_mutex;
    std::atomic<bool> received_first_cmd{false};

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
    rclcpp::Publisher<bodyctrl_msgs::msg::MotorStatusMsg>::SharedPtr pub_leg_status_;
    rclcpp::Publisher<bodyctrl_msgs::msg::MotorStatusMsg>::SharedPtr pub_arm_status_;
    rclcpp::Publisher<bodyctrl_msgs::msg::Imu>::SharedPtr pub_imu_status_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_states_;

    rclcpp::Subscription<bodyctrl_msgs::msg::CmdMotorCtrl>::SharedPtr sub_leg_cmd_;
    rclcpp::Subscription<bodyctrl_msgs::msg::CmdMotorCtrl>::SharedPtr sub_arm_cmd_;
    rclcpp::Subscription<bodyctrl_msgs::msg::CmdSetMotorPosition>::SharedPtr sub_waist_cmd_;
    rclcpp::Subscription<bodyctrl_msgs::msg::CmdSetMotorPosition>::SharedPtr sub_leg_pos_cmd_;
    rclcpp::Subscription<bodyctrl_msgs::msg::CmdSetMotorPosition>::SharedPtr sub_arm_pos_cmd_;

    struct ControlCommand {
        double kp = 0;
        double kd = 0;
        double pos = 0;
        double spd = 0;
        double tor = 0;
    };
    
    struct JointInfo {
        int id;
        std::string name;
        int actuator_idx; 
        int qpos_adr;     
        int qvel_adr;     
        ControlCommand current_cmd;
    };

    std::map<int, JointInfo> motor_map;
    std::vector<std::string> joint_names_;
    std::vector<std::string> extra_joints_;

    void init_mapping() {
        auto get_joint_id = [](const std::string& name) -> int {
            if (name == "hip_roll_l_joint") return MOTOR_LEG_LEFT_1;
            if (name == "hip_pitch_l_joint") return MOTOR_LEG_LEFT_2;
            if (name == "hip_yaw_l_joint") return MOTOR_LEG_LEFT_3;
            if (name == "knee_pitch_l_joint") return MOTOR_LEG_LEFT_4;
            if (name == "ankle_pitch_l_joint") return MOTOR_LEG_LEFT_5;
            if (name == "ankle_roll_l_joint") return MOTOR_LEG_LEFT_6;
            if (name == "hip_roll_r_joint") return MOTOR_LEG_RIGHT_1;
            if (name == "hip_pitch_r_joint") return MOTOR_LEG_RIGHT_2;
            if (name == "hip_yaw_r_joint") return MOTOR_LEG_RIGHT_3;
            if (name == "knee_pitch_r_joint") return MOTOR_LEG_RIGHT_4;
            if (name == "ankle_pitch_r_joint") return MOTOR_LEG_RIGHT_5;
            if (name == "ankle_roll_r_joint") return MOTOR_LEG_RIGHT_6;
            if (name == "shoulder_pitch_l_joint") return MOTOR_ARM_LEFT_1;
            if (name == "shoulder_roll_l_joint") return MOTOR_ARM_LEFT_2;
            if (name == "shoulder_yaw_l_joint") return MOTOR_ARM_LEFT_3;
            if (name == "elbow_pitch_l_joint") return MOTOR_ARM_LEFT_4;
            if (name == "shoulder_pitch_r_joint") return MOTOR_ARM_RIGHT_1;
            if (name == "shoulder_roll_r_joint") return MOTOR_ARM_RIGHT_2;
            if (name == "shoulder_yaw_r_joint") return MOTOR_ARM_RIGHT_3;
            if (name == "elbow_pitch_r_joint") return MOTOR_ARM_RIGHT_4;
            return -1;
        };

        for (int i = 0; i < m->nu; ++i) {
            int joint_id_mj = m->actuator_trnid[i * 2 + 0]; 
            const char* joint_name = mj_id2name(m, mjOBJ_JOINT, joint_id_mj);
            
            if (!joint_name) continue;

            int motor_id = get_joint_id(joint_name);
            if (motor_id != -1) {
                JointInfo info;
                info.id = motor_id;
                info.name = joint_name;
                info.actuator_idx = i;
                info.qpos_adr = m->jnt_qposadr[joint_id_mj];
                info.qvel_adr = m->jnt_dofadr[joint_id_mj];
                
                motor_map[motor_id] = info;
            }
        }
    }

    void cmd_callback(const bodyctrl_msgs::msg::CmdMotorCtrl::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex);
        received_first_cmd = true;
        for (const auto& cmd : msg->cmds) {
            if (motor_map.find(cmd.name) != motor_map.end()) {
                motor_map[cmd.name].current_cmd.kp = cmd.kp;
                motor_map[cmd.name].current_cmd.kd = cmd.kd;
                motor_map[cmd.name].current_cmd.pos = cmd.pos;
                motor_map[cmd.name].current_cmd.spd = cmd.spd;
                motor_map[cmd.name].current_cmd.tor = cmd.tor;
            }
        }
    }

    void position_cmd_callback(const bodyctrl_msgs::msg::CmdSetMotorPosition::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex);
        for (const auto& cmd : msg->cmds) {
            if (motor_map.find(cmd.name) != motor_map.end()) {
                motor_map[cmd.name].current_cmd.pos = cmd.pos;
                // Usually Position Mode means High Stiffness (Position Control)
                // We can optionally set KP/KD here if we want to enforce "Position Mode" 
                // but since underlying actuator is Position, we just set pos.
            }
        }
    }
    
void reset_robot()
    {
        // Find the free joint (root)
        int free_joint_id = -1;
        for (int i=0; i < m->njnt; ++i) {
            if (m->jnt_type[i] == mjJNT_FREE) {
                free_joint_id = i;
                break;
            }
        }

        if (free_joint_id != -1) {
            int qpos_adr = m->jnt_qposadr[free_joint_id];
            
            // Reset position
            d->qpos[qpos_adr + 0] = 0.0;
            d->qpos[qpos_adr + 1] = 0.0;
            d->qpos[qpos_adr + 2] = 1.00; // Hang height
            
            // Reset orientation
            d->qpos[qpos_adr + 3] = 1.0;
            d->qpos[qpos_adr + 4] = 0.0;
            d->qpos[qpos_adr + 5] = 0.0;
            d->qpos[qpos_adr + 6] = 0.0;
        }
        mj_resetData(m, d);
        mju_zero(d->qvel, m->nv);
        
        if (free_joint_id != -1) {
             int qpos_adr = m->jnt_qposadr[free_joint_id];
             d->qpos[qpos_adr + 0] = 0.0;
             d->qpos[qpos_adr + 1] = 0.0;
             d->qpos[qpos_adr + 2] = 0.95;
             d->qpos[qpos_adr + 3] = 1.0;
             d->qpos[qpos_adr + 4] = 0.0;
             d->qpos[qpos_adr + 5] = 0.0;
             d->qpos[qpos_adr + 6] = 0.0;
        }
        double val = 0.0;

        for (auto& [id, info] : motor_map) {
            d->qpos[info.qpos_adr] = val;
            info.current_cmd.pos = val;
        }

        mj_forward(m, d); // Update kinematics
    }

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex);
        // Update monitoring variables
        if (msg->axes.size() > 3) {
            cmd_vel_x = msg->axes[2];
            cmd_vel_y = msg->axes[3];
            cmd_turn  = msg->axes[1];
        }

        // A key (Start) -> axes[8]
        bool current_a_pressed = (msg->axes.size() > 8 && msg->axes[8] > 0.5);
        if (current_a_pressed) {
            if (!a_button_pressed_) {
                a_button_pressed_ = true;
                a_button_press_start_time_ = this->now();
            } else {
                if ((this->now() - a_button_press_start_time_).seconds() > 1.0) {
                    simulation_started = true;
                    preKey = 'A';
                }
            }
        } else {
            a_button_pressed_ = false;
        }

        if (msg->axes[10] > 0.5) {
            preKey = 'C';
        }

        // D key (Stop/Reset) -> axes[11]
        // Edge detection to avoid spamming reset
        if(preKey == 'C'){
            bool current_d_pressed = (msg->axes.size() > 11 && msg->axes[11] > 0.5);
            if (current_d_pressed && !last_d_pressed_) {
                preKey = 'D';
                simulation_started = false;
                trigger_reset_ = true;
            }
            last_d_pressed_ = current_d_pressed;
        }
    }

    void publish_states()
    {
        auto stamp = this->now();

        bodyctrl_msgs::msg::MotorStatusMsg leg_msg;
        leg_msg.header.stamp = stamp;
        
        auto fill_status = [&](int id, bodyctrl_msgs::msg::MotorStatus& status) {
            if (motor_map.find(id) != motor_map.end()) {
                const auto& info = motor_map[id];
                status.name = id;
                status.pos = d->qpos[info.qpos_adr];
                status.speed = d->qvel[info.qvel_adr];
                status.current = d->ctrl[info.actuator_idx];
                return true;
            }
            return false;
        };

        std::vector<int> leg_ids = {
            MOTOR_LEG_LEFT_1, MOTOR_LEG_LEFT_2, MOTOR_LEG_LEFT_3, MOTOR_LEG_LEFT_4, MOTOR_LEG_LEFT_5, MOTOR_LEG_LEFT_6,
            MOTOR_LEG_RIGHT_1, MOTOR_LEG_RIGHT_2, MOTOR_LEG_RIGHT_3, MOTOR_LEG_RIGHT_4, MOTOR_LEG_RIGHT_5, MOTOR_LEG_RIGHT_6
        };
        for (int id : leg_ids) {
            bodyctrl_msgs::msg::MotorStatus s;
            if (fill_status(id, s)) {
                leg_msg.status.push_back(s);
            }
        }
        pub_leg_status_->publish(leg_msg);

        bodyctrl_msgs::msg::MotorStatusMsg arm_msg;
        arm_msg.header.stamp = stamp;
        std::vector<int> arm_ids = {
            MOTOR_ARM_LEFT_1, MOTOR_ARM_LEFT_2, MOTOR_ARM_LEFT_3, MOTOR_ARM_LEFT_4,
            MOTOR_ARM_RIGHT_1, MOTOR_ARM_RIGHT_2, MOTOR_ARM_RIGHT_3, MOTOR_ARM_RIGHT_4
        };
        for (int id : arm_ids) {
            bodyctrl_msgs::msg::MotorStatus s;
            if (fill_status(id, s)) {
                arm_msg.status.push_back(s);
            }
        }
        pub_arm_status_->publish(arm_msg);

        bodyctrl_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = stamp;
        imu_msg.header.frame_id = "imu_link";
        
        int imu_site_id = mj_name2id(m, mjOBJ_SITE, "imu");
        if (imu_site_id != -1) {
            mjtNum q_imu[4];
            
            // Prefer reading from sensor "orientation" to get simulated noise
            int ori_sensor_id = mj_name2id(m, mjOBJ_SENSOR, "orientation");
            if (ori_sensor_id != -1) {
                int adr = m->sensor_adr[ori_sensor_id];
                q_imu[0] = d->sensordata[adr + 0]; // w
                q_imu[1] = d->sensordata[adr + 1]; // x
                q_imu[2] = d->sensordata[adr + 2]; // y
                q_imu[3] = d->sensordata[adr + 3]; // z
            } else {
                // Fallback to perfect ground truth
                mjtNum mat[9];
                memcpy(mat, d->site_xmat + 9*imu_site_id, 9*sizeof(mjtNum));
                mju_mat2Quat(q_imu, mat);
            }
            
            imu_msg.orientation.w = q_imu[0];
            imu_msg.orientation.x = q_imu[1];
            imu_msg.orientation.y = q_imu[2];
            imu_msg.orientation.z = q_imu[3];

            // Convert Quaternion to Euler (Roll, Pitch, Yaw)
            // q_imu is w, x, y, z
            double w = q_imu[0];
            double x = q_imu[1];
            double y = q_imu[2];
            double z = q_imu[3];

            // Roll (x-axis rotation)
            double sinr_cosp = 2 * (w * x + y * z);
            double cosr_cosp = 1 - 2 * (x * x + y * y);
            imu_msg.euler.roll = std::atan2(sinr_cosp, cosr_cosp);

            // Pitch (y-axis rotation)
            double sinp = 2 * (w * y - z * x);
            if (std::abs(sinp) >= 1)
                imu_msg.euler.pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
            else
                imu_msg.euler.pitch = std::asin(sinp);

            // Yaw (z-axis rotation)
            double siny_cosp = 2 * (w * z + x * y);
            double cosy_cosp = 1 - 2 * (y * y + z * z);
            imu_msg.euler.yaw = std::atan2(siny_cosp, cosy_cosp);

            int gyro_id = mj_name2id(m, mjOBJ_SENSOR, "angular-velocity");
            if (gyro_id != -1) {
                int adr = m->sensor_adr[gyro_id];
                imu_msg.angular_velocity.x = d->sensordata[adr+0];
                imu_msg.angular_velocity.y = d->sensordata[adr+1];
                imu_msg.angular_velocity.z = d->sensordata[adr+2];
            }

            int acc_id = mj_name2id(m, mjOBJ_SENSOR, "linear-acceleration");
            if (acc_id != -1) {
                int adr = m->sensor_adr[acc_id];
                imu_msg.linear_acceleration.x = d->sensordata[adr+0];
                imu_msg.linear_acceleration.y = d->sensordata[adr+1];
                imu_msg.linear_acceleration.z = d->sensordata[adr+2];
            }
        }

        pub_imu_status_->publish(imu_msg);
        // Also publish combined JointState for RViz / robot_state_publisher
        publish_joint_states();

    }

    // Publish all joint names and positions as sensor_msgs/JointState
    void publish_joint_states()
    {
        if (!pub_joint_states_) return;

        sensor_msgs::msg::JointState js;
        js.header.stamp = this->now();

        // Fill names
        for (const auto &n : joint_names_) js.name.push_back(n);
        for (const auto &n : extra_joints_) js.name.push_back(n);

        // Fill positions: try to find each joint in motor_map and read qpos, default 0.0
        for (const auto &jn : joint_names_) {
            double pos = 0.0;
            for (const auto &kv : motor_map) {
                const JointInfo &info = kv.second;
                if (info.name == jn) {
                    pos = d->qpos[info.qpos_adr];
                    break;
                }
            }
            js.position.push_back(pos);
        }
        // extra joints -> zeros
        js.position.push_back(0.0);
        js.position.push_back(0.0);
        js.position.push_back(0.0);

        pub_joint_states_->publish(js);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    // Create node
    auto node = std::make_shared<MujocoNode>();

    // Spin in a separate thread to separate ROS communication from rendering loop
    std::thread spin_thread([&node]() {
        rclcpp::spin(node);
    });

    // Run main loop with visualization in main thread
    node->run_simulation_loop();

    // Cleanup
    if (spin_thread.joinable()) {
        spin_thread.join();
    }
    
    return 0;
}
