#include "Exo_Plugin.h"

//===========================================================================
// CONSTRUCTOR / DESTRUCTOR
//===========================================================================
Exo_Plugin::Exo_Plugin()
    : record_(false), outDirectory_("output"), threadStop_(false)
{
    pthread_mutex_init(&mtxTime_,         nullptr);
    pthread_mutex_init(&mtxData_,         nullptr);
    pthread_mutex_init(&mtxDataTorqueID_, nullptr);
}

Exo_Plugin::~Exo_Plugin()
{
    pthread_mutex_destroy(&mtxTime_);
    pthread_mutex_destroy(&mtxData_);
    pthread_mutex_destroy(&mtxDataTorqueID_);
    delete _xmlInterpreter;
}

//===========================================================================
// INITIALIZATION
//===========================================================================
void Exo_Plugin::init(std::string& xmlName, std::string& executionName)
{
    ExecutionXmlReader xml(executionName);
    _xmlInterpreter = new XMLInterpreter(xml.getAngleFile());
    _xmlInterpreter->readXML();
    port_ = _xmlInterpreter->getPort();
    ip_   = _xmlInterpreter->getIP();

    logFile.open("/home/swag/Desktop/ceinms_data.csv");

    // UDP socket for laptop visualizer
    logSock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (logSock_ < 0)
        std::cerr << "[UDP] socket() failed: " << std::strerror(errno) << "\n";
    memset(&laptopAddr_, 0, sizeof(laptopAddr_));
    laptopAddr_.sin_family      = AF_INET;
    laptopAddr_.sin_port        = htons(55555);
    laptopAddr_.sin_addr.s_addr = inet_addr("100.108.200.24"); // Joel Tailscale
    std::cout << "[UDP] streaming to " << inet_ntoa(laptopAddr_.sin_addr) << ":55555\n";

    // Launch serial thread with SCHED_FIFO real-time scheduling.
    // Requires CAP_SYS_NICE (run as root or set in /etc/security/limits.conf).
    auto launch_rt_thread = [](pthread_t* t, void*(*fn)(void*), void* arg, int prio, int core) {
        pthread_attr_t attr;
        pthread_attr_init(&attr);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        sched_param param{};
        param.sched_priority = prio;
        pthread_attr_setschedparam(&attr, &param);
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(core, &cpuset);
        pthread_attr_setaffinity_np(&attr, sizeof(cpu_set_t), &cpuset);
        int rc = pthread_create(t, &attr, fn, arg);
        pthread_attr_destroy(&attr);
        return rc;
    };

    if (launch_rt_thread(&serialThread_, serialFeedEntry, this, 80, 1) != 0) {
        std::cerr << "serialFeed: RT thread failed (need root or CAP_SYS_NICE), falling back to default scheduling\n";
        pthread_create(&serialThread_, nullptr, serialFeedEntry, this);
    }

    // ROS2 — HLC integration point.
    // This node is the bridge between the plugin and the High Level Controller (HLC).
    // Subscriptions receive intent/classification from the HLC.
    // Publishers send sensor data back to the HLC for state estimation and logging.
    //
    // TODO: add subscriptions/publishers as new data sources come online, e.g.:
    //   - Real EMG signals (to replace or run alongside MEP)
    //   - Data from low-level controller
    rclcpp::init(0, nullptr);
    rosNode_ = std::make_shared<rclcpp::Node>("exo_plugin");
    classifierSub_ = rosNode_->create_subscription<std_msgs::msg::String>(
        "/swag/intent/fusion", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            pthread_mutex_lock(&mtxData_);
            classifierOutput_ = msg->data;
            pthread_mutex_unlock(&mtxData_);
            std::cout << "Classifier: " << msg->data << "\n";
        }
    );
    hipJointPub_ = rosNode_->create_publisher<std_msgs::msg::Float32MultiArray>("/swag/sensor/hip_joints", 10);
    mepPub_      = rosNode_->create_publisher<std_msgs::msg::Float32MultiArray>("/swag/sensor/mep", 10);
    pthread_create(&rosThread_, nullptr, rosSpinEntry, this);

    std::cout << "  ROS2 node: exo_plugin\n";
    std::cout << "  Subscribed to: /swag/intent/fusion\n";
    std::cout << "  Publishing:    /swag/sensor/hip_joints, /swag/sensor/mep\n";

    for (const auto& name : dofName_) {
        dataAngle_[name]  = 0.0;
        dataTorque_[name] = 0.0;
    }
    data_.resize(dofName_.size(), 0.0);
}

void Exo_Plugin::rosSpin()
{
    while (!threadStop_ && rclcpp::ok()) {
        rclcpp::spin_some(rosNode_);
        struct timespec ts = {0, 1000000}; // 1 ms
        nanosleep(&ts, nullptr);
    }
}

//===========================================================================
// DATA OUTPUT
//===========================================================================
// PLACEHOLDER — current exo only.
// Sends a torque command to one Arduino over USB serial.
// Protocol: 0xBB | float torque (4 B) | float frame_counter (4 B) = 9 bytes.
// Replace with the pneumatic exo's low-level controller interface (e.g. CAN, EtherCAT, shared-memory IPC).
void Exo_Plugin::serial_write(int serial_fd, float torque, float frame_counter)
{
    uint8_t buf[9];
    buf[0] = 0xBB;
    memcpy(buf + 1, &torque,         sizeof(float));
    memcpy(buf + 5, &frame_counter,  sizeof(float));
    write(serial_fd, buf, sizeof(buf));
}

void Exo_Plugin::setDofTorque(const std::vector<double>& dofTorque)
{
    float snap_time_r, snap_time_l;
    float snap_angle_r, snap_angle_l;
    float snap_hip_vel_r, snap_hip_vel_l;
    float snap_gp_r, snap_gp_l;
    float snap_motor_r, snap_motor_l;
    float snap_motor_pos_r, snap_motor_pos_l;
    float snap_motor_vel_r, snap_motor_vel_l;
    float snap_torque_command_r, snap_torque_command_l;
    float snap_pos_command_r, snap_pos_command_l;
    float snap_control_mode_r, snap_control_mode_l;
    float snap_control_state_r, snap_control_state_l;
    double snap_mep[6] = {0};

    pthread_mutex_lock(&mtxData_);
    snap_time_r           = time_r;
    snap_time_l           = time_l;
    snap_angle_r          = (float)data_[0];
    snap_angle_l          = (float)data_[1];
    snap_hip_vel_r        = hip_vel_r_;
    snap_hip_vel_l        = hip_vel_l_;
    snap_gp_r             = gait_phase_index_right;
    snap_gp_l             = gait_phase_index_left;
    snap_motor_r          = motor_torque_r;
    snap_motor_l          = motor_torque_l;
    snap_motor_pos_r      = motor_pos_r;
    snap_motor_pos_l      = motor_pos_l;
    snap_motor_vel_r      = motor_vel_r;
    snap_motor_vel_l      = motor_vel_l;
    snap_torque_command_r = torque_command_r;
    snap_torque_command_l = torque_command_l;
    snap_pos_command_r    = pos_command_r;
    snap_pos_command_l    = pos_command_l;
    snap_control_mode_r   = control_mode_r;
    snap_control_mode_l   = control_mode_l;
    snap_control_state_r  = control_state_r;
    snap_control_state_l  = control_state_l;
    // Snapshot MEP values (used as EMG surrogate for logging, UDP, and ROS)
    for (int i = 0; i < 6; i++) snap_mep[i] = dataMEP_[i];
    pthread_mutex_unlock(&mtxData_);

    // If either side missed a fresh packet this tick, hold both torques at
    // their last commanded value instead of writing a fresh command computed
    // from stale/desynced sensor data. Both are frozen together (not just the
    // stale side) since gait phase / MEP depend on right and left being from
    // the same synchronized cycle.
    bool fresh = freshRight_.load(std::memory_order_relaxed) &&
                 freshLeft_.load(std::memory_order_relaxed);

    float torque_r, torque_l;
    if (fresh) {
        torque_r = (float)dofTorque[0];
        torque_l = (float)dofTorque[1];
        lastTorque_r_ = torque_r;
        lastTorque_l_ = torque_l;
    } else {
        torque_r = lastTorque_r_;
        torque_l = lastTorque_l_;
    }

    write_counter_++;
    serial_write(serial_fd_right, torque_r, (float)write_counter_);
    serial_write(serial_fd_left,  torque_l, (float)write_counter_);

    // 2nd-order Butterworth lowpass (5 Hz cutoff, 100 Hz sample rate) — for
    // the UDP visualizer / CSV only, does not affect the torque command just sent above.
    torqueFilt_r_ = torqueFiltR_.process(torque_r);
    torqueFilt_l_ = torqueFiltL_.process(torque_l);

    // CSV log
    logFile << snap_time_r          << ","
            << snap_time_l          << ","
            << snap_angle_r         << ","
            << snap_angle_l         << ","
            << snap_hip_vel_r       << ","
            << snap_hip_vel_l       << ","
            << torque_r             << ","
            << torque_l             << ","
            << snap_gp_r            << ","
            << snap_gp_l            << ","
            << speed_estimate_r     << ","
            << speed_estimate_l     << ","
            << snap_mep[0]          << ","
            << snap_mep[1]          << ","
            << snap_mep[2]          << ","
            << snap_mep[3]          << ","
            << snap_mep[4]          << ","
            << snap_mep[5]          << ","
            << snap_torque_command_r << ","
            << snap_torque_command_l << ","
            << snap_pos_command_r   << ","
            << snap_pos_command_l   << ","
            << snap_control_mode_r  << ","
            << snap_control_mode_l  << ","
            << snap_control_state_r << ","
            << snap_control_state_l << ","
            << snap_motor_pos_r     << ","
            << snap_motor_pos_l     << ","
            << snap_motor_vel_r     << ","
            << snap_motor_vel_l     << ","
            << snap_motor_r         << ","
            << snap_motor_l         << ","
            << torqueFilt_r_        << ","
            << torqueFilt_l_        << "\n";

    // UDP visualizer
    LogPacket pkt;
    pkt.angle_r  = snap_angle_r;
    pkt.angle_l  = snap_angle_l;
    pkt.torque_r = torque_r;
    pkt.torque_l = torque_l;
    pkt.gp_r     = snap_gp_r;
    pkt.gp_l     = snap_gp_l;
    pkt.vel_r    = speed_estimate_r;
    pkt.vel_l    = speed_estimate_l;
    pkt.mep0     = (float)snap_mep[0];
    pkt.mep1     = (float)snap_mep[1];
    pkt.mep2     = (float)snap_mep[2];
    pkt.mep3     = (float)snap_mep[3];
    pkt.mep4     = (float)snap_mep[4];
    pkt.mep5     = (float)snap_mep[5];
    if (sendto(logSock_, &pkt, sizeof(pkt), 0, (sockaddr*)&laptopAddr_, sizeof(laptopAddr_)) < 0) {
        static int udpErrCount = 0;
        if (++udpErrCount <= 5)
            std::cerr << "[UDP] sendto failed: " << std::strerror(errno) << "\n";
    }

    // ROS: hip joints [angle_r, angle_l, vel_r, vel_l]
    {
        std_msgs::msg::Float32MultiArray msg;
        msg.data = {snap_angle_r, snap_angle_l, snap_hip_vel_r, snap_hip_vel_l};
        hipJointPub_->publish(msg);
    }

    // ROS: MEP [mep0..mep5]
    {
        std_msgs::msg::Float32MultiArray msg;
        msg.data = {(float)snap_mep[0], (float)snap_mep[1], (float)snap_mep[2],
                    (float)snap_mep[3], (float)snap_mep[4], (float)snap_mep[5]};
        mepPub_->publish(msg);
    }
}

void Exo_Plugin::setMuscleForce(const std::vector<double>&) {}
void Exo_Plugin::setMuscleFiberLength(const std::vector<double>&) {}
void Exo_Plugin::setMuscleFiberVelocity(const std::vector<double>&) {}

//===========================================================================
// DATA INPUT
//===========================================================================
const std::map<std::string, double>& Exo_Plugin::GetDataMapAngle()
{
    std::vector<double> dataSafe;
    pthread_mutex_lock(&mtxData_);
    dataSafe = data_;
    pthread_mutex_unlock(&mtxData_);

    for (size_t i = 0; i < dofName_.size(); ++i)
        dataAngle_[dofName_[i]] = dataSafe[i];

    static bool printed = false;
    if (!printed && !dofName_.empty()) {
        std::cout << "DOF names: ";
        for (auto& n : dofName_) std::cout << n << " ";
        std::cout << "\n";
        printed = true;
    }
    return dataAngle_;
}

const std::map<std::string, double>& Exo_Plugin::GetDataMapTorque()
{
    std::vector<double> dataSafe;
    pthread_mutex_lock(&mtxDataTorqueID_);
    dataSafe = dataTorqueID_;
    pthread_mutex_unlock(&mtxDataTorqueID_);

    for (size_t i = 0; i < dofName_.size(); ++i)
        dataTorque_[dofName_[i]] = dataSafe[i];

    return dataTorque_;
}

// MEP → EMG interface: CEINMS calls this to get muscle excitation inputs.
// Currently returns MEP model values as a surrogate for real EMG.
// Future: replace dataMEP_ with real EMG data, or add a runtime toggle to
// select between MEP, real EMG, or a blended/parallel combination.
const std::map<std::string, double>& Exo_Plugin::GetDataMapEMG()
{
    if (dataEMGMap_.empty() && !muscleName_.empty())
        for (const auto& name : muscleName_)
            dataEMGMap_[name] = 0.0;

    std::vector<double> dataSafe;
    pthread_mutex_lock(&mtxData_);
    dataSafe = dataMEP_;
    pthread_mutex_unlock(&mtxData_);

    for (size_t i = 0; i < muscleName_.size() && i < dataSafe.size(); i++)
        dataEMGMap_[muscleName_[i]] = dataSafe[i];

    static bool printed = false;
    if (!printed && !muscleName_.empty()) {
        std::cout << "Muscle names: ";
        for (auto& n : muscleName_) std::cout << n << " ";
        std::cout << "\n";
        printed = true;
    }
    return dataEMGMap_;
}

const double& Exo_Plugin::getTime()
{
    pthread_mutex_lock(&mtxTime_);
    timeNow_ = timeStamp_;
    pthread_mutex_unlock(&mtxTime_);
    return timeNow_;
}

//===========================================================================
// SERIAL
//===========================================================================
void Exo_Plugin::serial_config(int serial_fd)
{
    struct termios tty;
    memset(&tty, 0, sizeof tty);
    tcgetattr(serial_fd, &tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_lflag = 0;
    tty.c_iflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;  // 100 ms timeout — allows threadStop_ to be checked
    tcsetattr(serial_fd, TCSAFLUSH, &tty);
}

// PLACEHOLDER — current exo only.
// Reads sensor feedback from one Arduino over USB serial.
// Protocol: scans for 0xAA header, copies trailing MuxPacket (48 B).
// Scanning backwards finds the last valid frame, discarding stale queued data.
// If nothing new arrived (or no valid header is found), returns `last`
// unchanged — the caller detects staleness itself by comparing `.time`
// (the Arduino's own clock) against the previous frame.
// Replace with the pneumatic exo's sensor feedback interface.
Exo_Plugin::MuxPacket Exo_Plugin::read_latest(int serial_fd, MuxPacket last)
{
    uint8_t scratch[4096];
    int n = read(serial_fd, scratch, sizeof(scratch));
    if (n <= 0) return last;

    constexpr int pkt_size = (int)sizeof(MuxPacket);
    for (int i = n - pkt_size - 1; i >= 0; i--) {
        if (scratch[i] == 0xAA) {
            std::memcpy(&last, scratch + i + 1, pkt_size);
            return last;
        }
    }
    return last;
}

// PLACEHOLDER — current exo only.
// 100 Hz thread that polls both Arduinos via USB serial (ttyACM0/ttyACM1).
// Both ports are read back-to-back in the same tick so right and left data are
// always from the same logical iteration and timeStamp_ is set once per cycle.
// For the pneumatic exo: replace the two serial reads and MuxPacket unpacking
// with calls to the low-level controller's feedback API, then populate the same
// shared variables (data_, time_r/l, motor_*, gait_phase_index_*, etc.) so the
// rest of the plugin (gait phase, MEP, CEINMS interface) remains unchanged.
void Exo_Plugin::serialFeed()
{
    while (muscleName_.empty() && !threadStop_) {
        struct timespec ts = {0, 100000};
        nanosleep(&ts, nullptr);
    }
    if (threadStop_) return;

    std::vector<std::string> rightMuscles(muscleName_.begin(),     muscleName_.begin() + 3);
    std::vector<std::string> leftMuscles (muscleName_.begin() + 3, muscleName_.begin() + 6);

    serial_fd_right = open("/dev/ttyACM0", O_RDWR);
    if (serial_fd_right < 0) std::cerr << "Failed to open right serial port: " << std::strerror(errno) << "\n";
    serial_config(serial_fd_right);
    fcntl(serial_fd_right, F_SETFL, O_NONBLOCK);

    serial_fd_left = open("/dev/ttyACM1", O_RDWR);
    if (serial_fd_left < 0) std::cerr << "Failed to open left serial port: " << std::strerror(errno) << "\n";
    serial_config(serial_fd_left);
    fcntl(serial_fd_left, F_SETFL, O_NONBLOCK);

    MuxPacket serial_data_right, serial_data_left;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    const long period_ns = 10000000L; // 100 Hz

    while (!threadStop_) {
        next.tv_nsec += period_ns;
        if (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);

        // Both reads in the same tick — O_NONBLOCK so neither blocks.
        // Staleness is based on the Arduino's own clock: if `.time` didn't
        // advance from the previous frame, the Arduino re-sent (or we
        // re-read) the same sample rather than a new one.
        float prev_time_r = serial_data_right.time;
        float prev_time_l = serial_data_left.time;
        serial_data_right = read_latest(serial_fd_right, serial_data_right);
        serial_data_left  = read_latest(serial_fd_left,  serial_data_left);
        freshRight_.store(serial_data_right.time != prev_time_r, std::memory_order_relaxed);
        freshLeft_.store(serial_data_left.time  != prev_time_l, std::memory_order_relaxed);

        // Right: gait phase → speed → MEP
        // MEP used as EMG surrogate — future: replace or run in parallel with real EMG.
        gaitPhase_right.updateGaitPhase(serial_data_right.hip_pos, serial_data_right.hip_vel, serial_data_right.time);
        theta_max_r      = gaitPhase_right.theta_max;
        theta_min_r      = gaitPhase_right.theta_min;
        speed_estimate_r = walkingSpeedEst_right.get_speed(theta_max_r, theta_min_r, leg_length, gaitPhase_right.stride_frequency);
        float local_gp_idx_r = MEP_right.rad2idx(gaitPhase_right.gait_phase);
        MEP_right.calcMEP_RT(tilt_angle_r, speed_estimate_r, local_gp_idx_r, rightMuscles);
        double mep0 = MEP_right.getMEP(local_gp_idx_r, MEP_right.getMEPName(rightMuscles[0]));
        double mep1 = MEP_right.getMEP(local_gp_idx_r, MEP_right.getMEPName(rightMuscles[1]));
        double mep2 = MEP_right.getMEP(local_gp_idx_r, MEP_right.getMEPName(rightMuscles[2]));

        // Left: gait phase → speed → MEP
        // MEP used as EMG surrogate — future: replace or run in parallel with real EMG.
        gaitPhase_left.updateGaitPhase(serial_data_left.hip_pos, serial_data_left.hip_vel, serial_data_left.time);
        theta_max_l      = gaitPhase_left.theta_max;
        theta_min_l      = gaitPhase_left.theta_min;
        speed_estimate_l = walkingSpeedEst_left.get_speed(theta_max_l, theta_min_l, leg_length, gaitPhase_left.stride_frequency);
        float local_gp_idx_l = MEP_left.rad2idx(gaitPhase_left.gait_phase);
        MEP_left.calcMEP_RT(tilt_angle_l, speed_estimate_l, local_gp_idx_l, leftMuscles);
        double mep3 = MEP_left.getMEP(local_gp_idx_l, MEP_left.getMEPName(leftMuscles[0]));
        double mep4 = MEP_left.getMEP(local_gp_idx_l, MEP_left.getMEPName(leftMuscles[1]));
        double mep5 = MEP_left.getMEP(local_gp_idx_l, MEP_left.getMEPName(leftMuscles[2]));

        pthread_mutex_lock(&mtxData_);
        time_r                 = serial_data_right.time;
        gait_phase_index_right = local_gp_idx_r;
        motor_torque_r         = serial_data_right.motor_torque;
        torque_command_r       = serial_data_right.torque_command;
        pos_command_r          = serial_data_right.pos_command;
        control_mode_r         = serial_data_right.control_mode;
        control_state_r        = serial_data_right.control_state;
        motor_pos_r            = serial_data_right.motor_pos;
        motor_vel_r            = serial_data_right.motor_vel;
        stride_frequency_r     = gaitPhase_right.stride_frequency;
        pos_max_r              = gaitPhase_right.max_hip_pos;
        pos_min_r              = gaitPhase_right.min_hip_pos;
        vel_max_r              = gaitPhase_right.max_hip_vel;
        vel_min_r              = gaitPhase_right.min_hip_vel;
        dataMEP_[0] = mep0;
        dataMEP_[1] = mep1;
        dataMEP_[2] = mep2;
        data_[0]    = serial_data_right.hip_pos;
        hip_vel_r_  = serial_data_right.hip_vel;

        time_l                = serial_data_left.time;
        gait_phase_index_left = local_gp_idx_l;
        motor_torque_l        = serial_data_left.motor_torque;
        torque_command_l      = serial_data_left.torque_command;
        pos_command_l         = serial_data_left.pos_command;
        control_mode_l        = serial_data_left.control_mode;
        control_state_l       = serial_data_left.control_state;
        motor_pos_l           = serial_data_left.motor_pos;
        motor_vel_l           = serial_data_left.motor_vel;
        stride_frequency_l    = gaitPhase_left.stride_frequency;
        pos_max_l             = gaitPhase_left.max_hip_pos;
        pos_min_l             = gaitPhase_left.min_hip_pos;
        vel_max_l             = gaitPhase_left.max_hip_vel;
        vel_min_l             = gaitPhase_left.min_hip_vel;
        dataMEP_[3] = mep3;
        dataMEP_[4] = mep4;
        dataMEP_[5] = mep5;
        data_[1]   = serial_data_left.hip_pos;
        hip_vel_l_ = serial_data_left.hip_vel;
        pthread_mutex_unlock(&mtxData_);

        pthread_mutex_lock(&mtxTime_);
        timeStamp_ = rtb::getTime();
        pthread_mutex_unlock(&mtxTime_);
    }
}

//===========================================================================
// SHUTDOWN
//===========================================================================
void Exo_Plugin::stop()
{
    threadStop_ = true;

    pthread_join(serialThread_, nullptr);

    if (serial_fd_right >= 0) close(serial_fd_right);
    if (serial_fd_left  >= 0) close(serial_fd_left);
    close(logSock_);

    logFile.close();

    rclcpp::shutdown();
    pthread_join(rosThread_, nullptr);
}

//===========================================================================
// MISC
//===========================================================================
void Exo_Plugin::setDirectory(std::string outDirectory, std::string inDirectory) {
    outDirectory_ = outDirectory;
}

extern "C" EmgAndAngleAndComsumerPlugin* create() { return new Exo_Plugin; }
extern "C" void destroy(EmgAndAngleAndComsumerPlugin* p) { delete p; }
