#ifndef EXO_PLUGIN_H
#define EXO_PLUGIN_H

#include <string>
#include <vector>
#include <map>
#include <cstring>
#include <iostream>
#include <fstream>
#include <atomic>

#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <fcntl.h>
#include <termios.h>
#include <cerrno>

#include <EmgAndAngleAndComsumerPlugin.h>
#include "OpenSimFileLogger.h"
#include "ExecutionXmlReader.h"
#include "XMLInterpreter.h"
#include <getTime.h>
#include "MEP_class.h"
#include "Walking_Speed_Estimate.h"
#include "Gait_Phase.h"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

class Exo_Plugin : public EmgAndAngleAndComsumerPlugin {
public:
    Exo_Plugin();
    ~Exo_Plugin();
    void init(std::string& xmlName, std::string& executionName);
    void stop();

    const std::map<std::string, double>& GetDataMapAngle();
    const std::map<std::string, double>& GetDataMapTorque();
    const std::map<std::string, double>& GetDataMapEMG();
    const double& getTime();
    const std::vector<std::string>& GetDofName() { return dofName_; }

    void setDofTorque(const std::vector<double>& dofTorque);
    void setMuscleForce(const std::vector<double>& muscleForce);
    void setMuscleFiberLength(const std::vector<double>& muscleFiberLength);
    void setMuscleFiberVelocity(const std::vector<double>& muscleFiberVelocity);

    void setDofName(const std::vector<std::string>& dofName) { dofName_ = dofName; }
    void setDofStiffness(const std::vector<double>& dofStiffness) {}
    void setMuscleName(const std::vector<std::string>& muscleName) { muscleName_ = muscleName; }
    void setOutputTimeStamp(const double& timeStamp) {}
    void setDirectory(std::string outDirectory, std::string inDirectory = std::string());
    void setVerbose(int verbose) {}
    void setRecord(bool record) { record_ = record; }

protected:
    // MEP model — currently used as EMG surrogate fed into CEINMS.
    // Future: replace with real EMG, or toggle between MEP and EMG at runtime.
    MEP_class MEP_right;
    MEP_class MEP_left;

    WalkingSpeedEstimate walkingSpeedEst_right;
    WalkingSpeedEstimate walkingSpeedEst_left;

    GaitPhaseEstimate gaitPhase_right;
    GaitPhaseEstimate gaitPhase_left;

    // TODO: make configurable via XML
    float height     = 1.8f;
    float leg_length = 0.53f * height;  // [m]

    float speed_estimate_r = 0, speed_estimate_l = 0;  // [km/h]
    float tilt_angle_r = 0, tilt_angle_l = 0;
    float gait_phase_index_right = 0, gait_phase_index_left = 0;
    float motor_torque_r = 0,    motor_torque_l = 0;
    float torque_command_r = 0,  torque_command_l = 0;
    float pos_command_r = 0,     pos_command_l = 0;
    float control_mode_r = 0,    control_mode_l = 0;
    float motor_pos_r = 0,       motor_pos_l = 0;
    float motor_vel_r = 0,       motor_vel_l = 0;
    float theta_max_r = 0,       theta_max_l = 0;
    float theta_min_r = 0,       theta_min_l = 0;
    float stride_frequency_r = 0, stride_frequency_l = 0;
    float pos_max_r = 0, pos_min_r = 0, vel_max_r = 0, vel_min_r = 0;
    float pos_max_l = 0, pos_min_l = 0, vel_max_l = 0, vel_min_l = 0;

    // PLACEHOLDER — current exo only.
    // Sensor feedback packet received from each Arduino over USB serial.
    // Replace fields with whatever the pneumatic exo's low-level controller provides.
    struct MuxPacket {
        float angle        = 0;
        float time         = 0;
        float prev_time    = 0;  // echoed frame counter from Jetson
        float torque       = 0;
        float torque_command = 0;
        float pos_command  = 0;
        float control_mode = 0;
        float motor_pos    = 0;
        float motor_vel    = 0;
        float motor_torque = 0;
        float hip_vel      = 0;
    };

    void serial_write(int serial_fd, float torque, float frame_counter);
    MuxPacket read_latest(int serial_fd, MuxPacket last);
    void serial_config(int serial_fd);

    std::atomic<int> serial_fd_right{-1}, serial_fd_left{-1};

    // pthreads
    static void* serialFeedEntry(void* arg) {
        static_cast<Exo_Plugin*>(arg)->serialFeed(); return nullptr;
    }
    static void* rosSpinEntry(void* arg) {
        static_cast<Exo_Plugin*>(arg)->rosSpin(); return nullptr;
    }

    void serialFeed();
    void rosSpin();

    pthread_t serialThread_;
    pthread_t rosThread_;
    std::atomic<bool> threadStop_;

    // UDP visualizer
    int logSock_;
    struct sockaddr_in laptopAddr_;
    struct LogPacket {
        float angle_r, angle_l;
        float torque_r, torque_l;
        float gp_r, gp_l;
        float vel_r, vel_l;
        float mep0, mep1, mep2, mep3, mep4, mep5;
    };

    // Shared data (protected by mtxData_ unless noted)
    std::vector<double> data_         {0, 0};   // hip angles [r, l]
    std::vector<double> dataTorqueID_ {0, 0};
    std::vector<double> dataMEP_      {0, 0, 0, 0, 0, 0};  // MEP surrogate for EMG — see GetDataMapEMG()
    float time_r = 0.f, time_l = 0.f;
    uint32_t write_counter_ = 0;

    std::map<std::string, double> dataAngle_;
    std::map<std::string, double> dataTorque_;
    std::map<std::string, double> dataEMGMap_;
    double timeStamp_ = 0.01, timeNow_ = 0.01;  // timeStamp_ protected by mtxTime_

    pthread_mutex_t mtxTime_;
    pthread_mutex_t mtxData_;
    pthread_mutex_t mtxDataTorqueID_;

    XMLInterpreter* _xmlInterpreter;
    int port_;
    std::string ip_, outDirectory_;
    std::vector<std::string> dofName_, muscleName_;
    bool record_;
    std::ofstream logFile;

    rclcpp::Node::SharedPtr rosNode_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr classifierSub_;
    std::string classifierOutput_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr hipJointPub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr mepPub_;
    float hip_vel_r_ = 0.f, hip_vel_l_ = 0.f;
};

#endif
