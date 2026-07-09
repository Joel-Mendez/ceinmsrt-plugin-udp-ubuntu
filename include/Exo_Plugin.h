#ifndef EXO_PLUGIN_H
#define EXO_PLUGIN_H

#include <string>
#include <vector>
#include <map>
#include <cstring>
#include <cmath>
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
    float echo_r_ = 0,           echo_l_ = 0;  // round-trip counter, mtxData_-protected like the rest of this block
    float torque_command_r = 0,  torque_command_l = 0;
    float pos_command_r = 0,     pos_command_l = 0;
    float control_mode_r = 0,    control_mode_l = 0;
    float control_state_r = 0,   control_state_l = 0;
    float motor_pos_r = 0,       motor_pos_l = 0;
    float motor_vel_r = 0,       motor_vel_l = 0;
    float theta_max_r = 0,       theta_max_l = 0;
    float theta_min_r = 0,       theta_min_l = 0;
    float stride_frequency_r = 0, stride_frequency_l = 0;
    float pos_max_r = 0, pos_min_r = 0, vel_max_r = 0, vel_min_r = 0;
    float pos_max_l = 0, pos_min_l = 0, vel_max_l = 0, vel_min_l = 0;

    // PLACEHOLDER — current exo only.
    // Sensor feedback packet received from each Arduino over USB serial.
    // Field order must match the Arduino's send order exactly (raw memcpy).
    // Replace fields with whatever the pneumatic exo's low-level controller provides.
    struct MuxPacket {
        float hip_pos        = 0;
        float hip_vel        = 0;
        float time           = 0;
        float ceinms_torque  = 0;
        float control_mode   = 0;
        float control_state  = 0;
        float torque_command = 0;
        float pos_command    = 0;
        float motor_pos      = 0;
        float motor_vel      = 0;
        float motor_torque   = 0;
        float echo           = 0;  // echoes back whatever the Jetson last sent (frame counter, or any variable for round-trip diagnostics)
    };

    // Persistent per-port framer: buf/head carry bytes that don't yet form
    // a complete, validated frame over to the NEXT call instead of
    // discarding them, so byte alignment is never re-guessed from scratch.
    struct SerialFramer {
        uint8_t buf[4096];
        int     head = 0;  // number of valid, not-yet-consumed bytes currently in buf
    };

    // read_all() returns EVERY confirmed frame since the last call, in
    // order, up to maxOut — never just the newest — so the caller can
    // process each real Arduino sample instead of silently dropping any
    // extra frame that arrived in the same tick.
    static constexpr int kMaxFramesPerTick = 8;
    void serial_write(int serial_fd, float torque, float frame_counter);
    int read_all(int serial_fd, SerialFramer& framer, MuxPacket* out, int maxOut);
    void serial_config(int serial_fd);

    std::atomic<int> serial_fd_right{-1}, serial_fd_left{-1};
    SerialFramer framerR_, framerL_;

    // Set by serialFeed() each 100 Hz tick: true if the packet's `.time`
    // (Arduino's own clock) advanced from the previous frame, false if it's
    // unchanged (stale — no new sample since last tick). Read by
    // setDofTorque() to decide whether to hold the last commanded torque
    // instead of writing a fresh one.
    std::atomic<bool> freshRight_{true}, freshLeft_{true};
    float lastTorque_r_ = 0.f, lastTorque_l_ = 0.f;  // setDofTorque() only, single-threaded

    // 2nd-order Butterworth lowpass (Direct Form I biquad, Q = 1/sqrt(2) for
    // a maximally-flat passband). Used only to smooth the torque value sent
    // to the UDP visualizer / CSV — does NOT feed the actual serial_write()
    // torque command sent to the Arduinos.
    struct ButterworthLPF {
        float b0, b1, b2, a1, a2;
        float x1 = 0.f, x2 = 0.f, y1 = 0.f, y2 = 0.f;

        ButterworthLPF(float cutoffHz, float sampleHz) {
            constexpr float kPi = 3.14159265358979323846f;
            constexpr float kQ  = 0.70710678f;  // 1/sqrt(2) -> Butterworth response
            float w0     = 2.f * kPi * cutoffHz / sampleHz;
            float cosw0  = std::cos(w0), sinw0 = std::sin(w0);
            float alpha  = sinw0 / (2.f * kQ);
            float a0     = 1.f + alpha;
            b0 = ((1.f - cosw0) / 2.f) / a0;
            b1 = (1.f - cosw0) / a0;
            b2 = b0;
            a1 = (-2.f * cosw0) / a0;
            a2 = (1.f - alpha) / a0;
        }

        float process(float x) {
            float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1; x1 = x;
            y2 = y1; y1 = y;
            return y;
        }
    };
    // setDofTorque() only, single-threaded. 5 Hz cutoff @ fixed 100 Hz sample rate.
    ButterworthLPF torqueFiltR_{5.f, 100.f}, torqueFiltL_{5.f, 100.f};
    float torqueFilt_r_ = 0.f, torqueFilt_l_ = 0.f;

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
    struct sockaddr_in laptopAddr_;   // port 55555 — setDofTorque()'s stream (tick-indexed)
    struct sockaddr_in laptopAddr2_;  // port 55556 — serialFeed()'s stream (per-frame)
    struct LogPacket {
        float angle_r, angle_l;
        float torque_r, torque_l;
        float gp_r, gp_l;
        float vel_r, vel_l;
        float mep0, mep1, mep2, mep3, mep4, mep5;
        float arduino_time_r, arduino_time_l;
        float jetson_time;
        float count_r, count_l;
        // 1 if THIS packet's send was triggered by that side's frame just
        // arriving (its fields are fresh this packet); 0 if that side's
        // fields are reused/last-known because the OTHER side triggered
        // the send. Exactly one of these is 1 per packet. Filter on this
        // before diffing arduino_time_r/l — every packet carries both
        // sides' fields, but only one side updates per send.
        float fresh_r, fresh_l;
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

    // Session-start wall-clock reference, captured once in init(). UDP
    // packet's jetson_time is sent relative to this instead of raw epoch
    // seconds — at raw epoch magnitude (~1.78e9) a float32's resolution is
    // only ~128s, so a 10ms tick-to-tick change is completely invisible
    // once truncated from double to float for the packet.
    double pluginStartTime_ = 0.0;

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
