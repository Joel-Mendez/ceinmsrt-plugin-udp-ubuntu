#include "Exo_Plugin.h"

// Constructor
Exo_Plugin::Exo_Plugin() : record_(false), outDirectory_("output"), threadStop_(false),rosThread_(nullptr){}

// Destructor
Exo_Plugin::~Exo_Plugin()
{
	delete serialThread;
	delete serialThreadRight;
	delete serialThreadLeft;
	delete _xmlInterpreter;
	delete rosThread_;
}

//===========================================================================
// INITIALIZATION
//===========================================================================
void Exo_Plugin::init(std::string& xmlName, std::string& executionName)
{
	// Parse XML to get IP and Port
	ExecutionXmlReader xml(executionName);
	_xmlInterpreter = new XMLInterpreter(xml.getAngleFile());
	_xmlInterpreter->readXML();
	port_ = _xmlInterpreter->getPort();
	ip_ = _xmlInterpreter->getIP();

	// UDP
	logSock_ = socket(AF_INET, SOCK_DGRAM, 0);
	laptopAddr_.sin_family = AF_INET;
	laptopAddr_.sin_port = htons(55555);
	laptopAddr_.sin_addr.s_addr = inet_addr("10.183.173.45");

	// Start Receiver Threads
	serialThreadRight = new std::thread(&Exo_Plugin::serialFeedRight, this);
	serialThreadLeft = new std::thread(&Exo_Plugin::serialFeedLeft, this);

	// ROS2 Init
	rclcpp::init(0, nullptr);
    rosNode_ = std::make_shared<rclcpp::Node>("exo_plugin");

    classifierSub_ = rosNode_->create_subscription<std_msgs::msg::String>(
        "chatter", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            mtxData_.lock();
            classifierOutput_ = msg->data;
            mtxData_.unlock();
            std::cout << "Classifier: " << msg->data << std::endl;
        }
    );

    rosThread_ = new std::thread(&Exo_Plugin::rosSpin, this);

    std::cout << "  ROS2 node: exo_plugin" << std::endl;
    std::cout << "  Subscribed to: chatter" << std::endl;

	// Pre-populate maps with zeros
	for (const auto& name : dofName_)
	{
		dataAngle_[name] = 0.0;
		dataTorque_[name] = 0.0;
	}
	data_.resize(dofName_.size(), 0.0);
}

void Exo_Plugin::rosSpin()
{
    while (!threadStop_ && rclcpp::ok())
    {
        rclcpp::spin_some(rosNode_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
//===========================================================================
// DATA OUTPUT
//===========================================================================

void Exo_Plugin::serial_write(int serial_fd, float torque, float prev_time)
{
	uint8_t startByte = 0xBB;
	uint8_t write_buffer[9];

	write_buffer[0] = startByte;
	memcpy(write_buffer+1, &torque, sizeof(float));
	memcpy(write_buffer+5, &prev_time, sizeof(float));
	write(serial_fd, write_buffer, 9);
}

void Exo_Plugin::setDofTorque(const std::vector<double>& dofTorque)
{
	mtxData_.lock();
	float torque_r = (float)dofTorque[0];
	float torque_l = (float)dofTorque[1];
	float prev_time_r = (float)time_r;
	float prev_time_l = (float)time_l; 
	mtxData_.unlock();

	serial_write(serial_fd_right, torque_r, prev_time_r);
	serial_write(serial_fd_left, torque_l, prev_time_l);

	LogPacket pkt;
	pkt.angle_r = (float)data_[0];
	pkt.angle_l = (float)data_[1];
	pkt.torque_r = (float)dofTorque[0];
	pkt.torque_l = (float)dofTorque[1];
	sendto(logSock_, &pkt, sizeof(pkt), 0, (sockaddr*)&laptopAddr_, sizeof(laptopAddr_));
}


// Unused
void Exo_Plugin::setMuscleForce(const std::vector<double>& muscleForce){}
void Exo_Plugin::setMuscleFiberLength(const std::vector<double>& muscleFiberLength){}
void Exo_Plugin::setMuscleFiberVelocity(const std::vector<double>& muscleFiberVelocity){}

//===========================================================================
// DATA INPUT
//===========================================================================

// Joint Angle Map 
const std::map<std::string, double>& Exo_Plugin::GetDataMapAngle()
{
	// Retrieving copy of raw data
	std::vector<double> dataSafe;
	mtxData_.lock();
	dataSafe = data_;
	mtxData_.unlock();

	// Mapping raw data to angles
	if (dataSafe.size() != 0)
		for (std::vector<std::string>::const_iterator it = dofName_.begin(); it != dofName_.end(); it++)
			dataAngle_[*it] = dataSafe[std::distance<std::vector<std::string>::const_iterator>(dofName_.begin(), it)];

	static bool printed = false;
    if (!printed && !dofName_.empty())
    {
        std::cout << "DOF names: ";
        for (auto& n : dofName_) std::cout << n << " ";
        std::cout << std::endl;
        printed = true;
    }

	return dataAngle_;
}

// Torque ID Map
const std::map<std::string, double>& Exo_Plugin::GetDataMapTorque()
{
	std::vector<double> dataSafe;
	mtxDataTorqueID_.lock();
	dataSafe = dataTorqueID_;
	mtxDataTorqueID_.unlock();

	if (dataSafe.size() != 0)
		for (std::vector<std::string>::const_iterator it = dofName_.begin(); it != dofName_.end(); it++)
			dataTorque_[*it] = dataSafe[std::distance<std::vector<std::string>::const_iterator>(dofName_.begin(), it)];

	return dataTorque_;
}

// EMG Map
const std::map<std::string, double>& Exo_Plugin::GetDataMapEMG()
{
    if (dataEMGMap_.empty() && !muscleName_.empty())
    {
        for (const auto& name : muscleName_)
            dataEMGMap_[name] = 0.0;
    }

    std::vector<double> dataSafe;
    mtxDataEMG_.lock();
	// dataSafe = dataEMG_;
	dataSafe = dataMEP_;
    mtxDataEMG_.unlock();

    if (dataSafe.size() != 0)
        for (size_t i = 0; i < muscleName_.size() && i < dataSafe.size(); i++)
            dataEMGMap_[muscleName_[i]] = dataSafe[i];

	static bool printed = false;
    if (!printed && !muscleName_.empty())
    {
        std::cout << "Muscle names: ";
        for (auto& n : muscleName_) std::cout << n << " ";
        std::cout << std::endl;
        printed = true;
    }

    return dataEMGMap_;
}

// Time Stamp
const double& Exo_Plugin::getTime()
{
	mtxTime_.lock();
	timeNow_ = timeStamp_;
	mtxTime_.unlock();
	return timeNow_;
}

////////////////////////////////////////////////////////
// RECEIVER THREADS
////////////////////////////////////////////////////////
void Exo_Plugin::serial_config(int serial_fd)
{
	struct termios tty; 
	memset(&tty, 0, sizeof tty); // clear 
    tcgetattr(serial_fd, &tty); // get current settings
    cfsetispeed(&tty, B115200); //baud rate
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD); 
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8; // set 8 data bits
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_lflag = 0;
    tty.c_iflag = 0;
    tty.c_oflag = 0;
    tcsetattr(serial_fd, TCSANOW, &tty);
}
void Exo_Plugin::print_serial_input(MuxPacket serial_data, std::string side)
{
	std::cout<< side <<" Side -";
	// std::cout<< "angle: " << serial_data.angle;
	// std::cout<< ", gp: " << serial_data.gp;
	// std::cout<< ", speed: " << serial_data.speed ;
	// std::cout<< ", tilt: " << serial_data.tilt ;
	std::cout<< ", time: " << serial_data.time ;
	std::cout<< ", prev_time: " << serial_data.prev_time;
	std::cout<< ", deltaT: " << serial_data.time-serial_data.prev_time;
	// std::cout<< ", torque: "	<< serial_data.torque;
	std::cout<< "	";
}

Exo_Plugin::MuxPacket Exo_Plugin::serial_read(int serial_fd, uint8_t* buffer, MuxPacket serial_data)
{
	// Read - Start Byte
	uint8_t	startByte = 0; 
	while (startByte != 0xAA && !threadStop_)
	{
		int n = read(serial_fd, &startByte,1);
		if (n<=0) continue; 
	}

	// Read - Main Packet
	int totalRead = 0;
	while (totalRead < (int)sizeof(MuxPacket))
	{
		int n = read(serial_fd, buffer + totalRead, sizeof(MuxPacket) - totalRead);
		if (n > 0) totalRead += n;
	}
	std::memcpy(&serial_data, buffer, sizeof(MuxPacket));
	return serial_data;
}

void Exo_Plugin::serialFeedRight()
{
	while (muscleName_.empty() && !threadStop_)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    if (threadStop_) return;
	double timeInitCpy; 
	std::vector<std::string> rightMuscles(muscleName_.begin(), muscleName_.begin() + 3);
	
	// Serial Communcation 
	//   Port
	const char* serial_port_right = "/dev/ttyACM0"; // arduino serial port 
	serial_fd_right = open(serial_port_right, O_RDWR); // open  port, read+write access

	if (serial_fd_right<0){
		std::cerr << "Failed to open serial port for right hip ...\n";
        std::cerr << std::strerror(errno) <<"\n";
	}

	//  Configuration 
	serial_config(serial_fd_right);

	//  Init
	MuxPacket serial_data_right;
	
	// Main Loop
	while (!threadStop_)
	{
		serial_data_right = serial_read(serial_fd_right, buffer_right, serial_data_right);

		print_serial_input(serial_data_right,"Right");
		std::cout<<std::endl;

		mtxData_.lock();
		time_r = serial_data_right.time;
		walking_velocity_r = serial_data_right.speed;
		tilt_angle_r = serial_data_right.tilt; 

		// Right-side MEP
		gait_phase_index_right = MEP_right.rad2idx(serial_data_right.gp);
		MEP_right.calcMEP_RT(tilt_angle_r, walking_velocity_r,gait_phase_index_right,rightMuscles);
		dataMEP_[0] = MEP_right.getMEP(gait_phase_index_right,MEP_right.getMEPName(rightMuscles[0]));
		dataMEP_[1] = MEP_right.getMEP(gait_phase_index_right,MEP_right.getMEPName(rightMuscles[1]));
		dataMEP_[2] = MEP_right.getMEP(gait_phase_index_right,MEP_right.getMEPName(rightMuscles[2]));

		// data_ = {serial_data_right.angle,0};
		data_[0] = serial_data_right.angle;
		mtxData_.unlock();
	}

	close(serial_fd_right);
}

void Exo_Plugin::serialFeedLeft()
{
	while (muscleName_.empty() && !threadStop_)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    if (threadStop_) return;
	double timeInitCpy; 

	std::vector<std::string> leftMuscles(muscleName_.begin() + 3, muscleName_.begin() + 6);
	
	// Serial Communcation 
	//   Port
	const char* serial_port_left = "/dev/ttyACM1";
	serial_fd_left = open(serial_port_left, O_RDWR);

	if (serial_fd_left<0){
		std::cerr << "Failed to open serial port for left hip ...\n";
        std::cerr << std::strerror(errno) <<"\n";
	}

	//  Configuration 
	serial_config(serial_fd_left);

	//  Init
	MuxPacket serial_data_left; 
	
	// Main Loop
	while (!threadStop_)
	{
		serial_data_left = serial_read(serial_fd_left, buffer_left, serial_data_left);

		print_serial_input(serial_data_left,"Left");
		std::cout<<std::endl;

		mtxData_.lock();
		timeStamp_ = rtb::getTime();
		timeInitCpy = timeStamp_;
		time_l = serial_data_left.time;
		walking_velocity_l = serial_data_left.speed;
		tilt_angle_l = serial_data_left.tilt;

		gait_phase_index_left = MEP_left.rad2idx(serial_data_left.gp);
		MEP_left.calcMEP_RT(tilt_angle_l, walking_velocity_l,gait_phase_index_left,leftMuscles);
		dataMEP_[3] = MEP_left.getMEP(gait_phase_index_left,MEP_left.getMEPName(leftMuscles[0]));
		dataMEP_[4] = MEP_left.getMEP(gait_phase_index_left,MEP_left.getMEPName(leftMuscles[1]));
		dataMEP_[5] = MEP_left.getMEP(gait_phase_index_left,MEP_left.getMEPName(leftMuscles[2]));	

		// data_ = {serial_data_left.angle,0};
		data_[1] = serial_data_left.angle;
		mtxData_.unlock();
	}

	close(serial_fd_left);
}

////////////////////////////////////////////////////////
// SHUTDOWN
////////////////////////////////////////////////////////
void Exo_Plugin::stop()
{
	threadStop_ = true;

	// Close Serial Port
	close(serial_fd_right);
	close(serial_fd_left);

	close(logSock_);

	serialThreadLeft->join();
	serialThreadRight->join();

	rclcpp::shutdown();
    if (rosThread_) rosThread_->join();
}

/////////////////////////////////////////////////////////////
// MISC CONFIGURATION
/////////////////////////////////////////////////////////////
void Exo_Plugin::setDirectory(std::string outDirectory, std::string inDirectory){ outDirectory_ = outDirectory;}

//////////////////////////////////////////////////////////////
// PLUGIN FACTORY FUNCTIONS
//////////////////////////////////////////////////////////////

// Creating Plugin Instance
extern "C" EmgAndAngleAndComsumerPlugin* create() { return new Exo_Plugin; }

// Destroying Plugin Instance
extern "C" void destroy(EmgAndAngleAndComsumerPlugin* p) { delete p; }