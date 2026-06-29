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
#include <pthread.h>       // replaces <thread> and <mutex>
#include <sched.h>

typedef int SOCKET;
#ifndef INVALID_SOCKET
#define INVALID_SOCKET (-1)
#endif
inline int closesocket(SOCKET s) { return ::close(s); }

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
    // MEP
    MEP_class MEP_right;
    MEP_class MEP_left;

    // Walking speed estimate
    WalkingSpeedEstimate walkingSpeedEst_right;
    WalkingSpeedEstimate walkingSpeedEst_left;

    // Gait phase / angle range estimate
    GaitPhaseEstimate gaitPhase_right;
    GaitPhaseEstimate gaitPhase_left;

    // TODO: make subject_height configurable (XML, runtime setter, etc.)
    float height = 1.8;
    float leg_length     = 0.53 * height;  // [m]
    float speed_estimate_l = 0, speed_estimate_r = 0; // km/h
    float tilt_angle_r = 0, tilt_angle_l =0;
    float gait_phase_index_right, gait_phase_index_left;
    float motor_torque_r, motor_torque_l; 
    float torque_command_r, torque_command_l;
    float pos_command_r, pos_command_l;
    float control_mode_r, control_mode_l;
    float motor_pos_r, motor_pos_l;
    float motor_vel_r, motor_vel_l;
    float theta_max_r, theta_max_l;
    float theta_min_r, theta_min_l;
    float stride_frequency_r, stride_frequency_l;
    float pos_max_r, pos_min_r, vel_max_r, vel_min_r;
    float pos_max_l, pos_min_l, vel_max_l, vel_min_l;

    // Serial
    struct MuxPacket { float angle = 0, time = 0, prev_time = 0, torque = 0, torque_command = 0, pos_command = 0, control_mode = 0, motor_pos = 0, motor_vel = 0, motor_torque = 0, hip_vel = 0; };
    uint8_t buffer_right[sizeof(MuxPacket)];
    uint8_t buffer_left[sizeof(MuxPacket)];
    void serial_write(int serial_fd, float torque, float prev_time);
    void print_serial_input(MuxPacket serial_data, std::string side);
    MuxPacket serial_read(int serial_fd, uint8_t* buffer, MuxPacket serial_data);
    MuxPacket read_latest(int serial_fd, MuxPacket last);
    std::atomic<int> serial_fd_right{-1}, serial_fd_left{-1};
    void serial_config(int serial_fd);

    // pthreads
    static void* serialFeedRightEntry(void* arg) {
        static_cast<Exo_Plugin*>(arg)->serialFeedRight(); return nullptr;
    }
    static void* serialFeedLeftEntry(void* arg) {
        static_cast<Exo_Plugin*>(arg)->serialFeedLeft();  return nullptr;
    }
    static void* rosSpinEntry(void* arg) {
        static_cast<Exo_Plugin*>(arg)->rosSpin();         return nullptr;
    }

    void serialFeedRight();
    void serialFeedLeft();
    void rosSpin();

    pthread_t serialThreadRight_;
    pthread_t serialThreadLeft_;
    pthread_t rosThread_;
    std::atomic<bool> threadStop_;

    // UDP
    int logSock_;
    struct sockaddr_in laptopAddr_;
    struct LogPacket { float angle_r, angle_l, torque_r, torque_l, gp_r, gp_l, vel_r, vel_l, mep0, mep1, mep2, mep3, mep4, mep5; };

    // Data
    std::vector<double> data_           {0, 0};
    std::vector<double> dataTorqueID_   {0, 0};
    // std::vector<double> dataEMG_        {0, 0, 0, 0, 0, 0};
    std::vector<double> dataMEP_        {0, 0, 0, 0, 0, 0};
    float time_r = 0.f, time_l = 0.f;
    uint32_t write_counter_ = 0;
    uint32_t echoed_r_ = 0, echoed_l_ = 0;
    double last_setdof_time_ = 0.0;

    std::map<std::string, double> dataAngle_;
    std::map<std::string, double> dataTorque_;
    std::map<std::string, double> dataEMGMap_;
    double timeStamp_ = 0.01, timeNow_ = 0.01;

    // pthread mutexes (replaces std::mutex)
    pthread_mutex_t mtxTime_;
    pthread_mutex_t mtxData_;
    pthread_mutex_t mtxDataTorqueID_;
    // pthread_mutex_t mtxDataEMG_;
    // pthread_mutex_t mtxDataMEP_;

    // Config
    XMLInterpreter* _xmlInterpreter;
    int port_;
    std::string ip_, outDirectory_;
    std::vector<std::string> dofName_, muscleName_;
    bool record_;
    std::ofstream logFile; 
    
    // ROS
    rclcpp::Node::SharedPtr rosNode_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr classifierSub_;
    std::string classifierOutput_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr hipJointPub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr mepPub_;
    float hip_vel_r_ = 0.f, hip_vel_l_ = 0.f;
};

#endif