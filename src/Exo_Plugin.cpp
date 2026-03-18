#include "Exo_Plugin.h"

// Constructor
Exo_Plugin::Exo_Plugin() : record_(false), outDirectory_("output"), threadStop_(false),rosThread_(nullptr)
{
	// Init sockets to invalid (helps stop() on Linux/Windows)
	// torqueSock_ = INVALID_SOCKET;
}

// Destructor
Exo_Plugin::~Exo_Plugin()
{
	delete serialThread;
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

	// Initialize MEP Class

	// Start Receiver Threads
	serialThread = new std::thread(&Exo_Plugin::serialFeed, this);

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
void Exo_Plugin::setDofTorque(const std::vector<double>& dofTorque)
{
	uint8_t write_buffer[13];
	uint8_t startByte = 0xBB; 
	mtxData_.lock();
	float torque_r = (float)dofTorque[0];
	float torque_l = (float)dofTorque[1];
	// float torque_l = torque_r; // change later to corresponding joint torque
	// float torque_r = (float)data_[0];
	// float torque_l = (float)data_[1];
	float prev_time = (float)time; 
	mtxData_.unlock();
	write_buffer[0] = startByte;
	memcpy(write_buffer+1, &torque_r, sizeof(float));
	memcpy(write_buffer+5, &torque_l, sizeof(float));
	memcpy(write_buffer+9, &prev_time, sizeof(float));
	write(serial_fd, write_buffer, 13);
	// std::cout<<"torque output: "<<torque<<std::endl;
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
void Exo_Plugin::serialFeed()
{
	double timeInitCpy; 
	std::vector<std::string> rightMuscles(muscleName_.begin(), muscleName_.begin() + 3);
	std::vector<std::string> leftMuscles(muscleName_.begin() + 3, muscleName_.begin() + 6);

	// Serial Communcation 
	//   Port
	const char* serial_port = "/dev/ttyACM0"; // arduino serial port 
	serial_fd = open(serial_port, O_RDWR); // open  port, read+write access

	if (serial_fd<0){
		std::cerr << "Failed to open serial port\n";
        std::cerr << std::strerror(errno) <<"\n";
	}
	//  Configuration 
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
	//  Init
	MuxPacket   serial_data; 
    uint8_t buffer[sizeof(MuxPacket)]; 
    std::cout<<"Size of MuxPacket: "<<sizeof(MuxPacket)<<" Bytes"<<std::endl;

	// Main Loop
	while (!threadStop_)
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
		// std::cout<<"Pos:"<<serial_data.angle<<", Speed:"<<serial_data.speed<<", Tilt:"<<serial_data.tilt<<", GP:"<<serial_data.gp<<", Time:"<<serial_data.time<<", Prev_Time:"<<serial_data.prev_time<<", Torque:"<<serial_data.torque<<std::endl;
		// std::cout<<"GP:"<<serial_data.gp<<", Time:"<<serial_data.time<<", Prev_Time:"<<serial_data.prev_time<<", deltaT:"<<serial_data.time - serial_data.prev_time<<std::endl;
		std::cout<<"Right Leg - Angle:"<<serial_data.angle_r<<" GP:"<<serial_data.gp_r<<"	Left Leg - Angle:"<<serial_data.angle_l<<" GP:"<<serial_data.gp_l<<"	Walking Speed:"<<serial_data.speed<<", Terrain Angle:"<<serial_data.tilt<<"		Time: "<<serial_data.time<<" PrevTime:"<<serial_data.prev_time<<" 	TorqueR:"<<serial_data.torque_r<<", TorqueL:"<<serial_data.torque_l<<std::endl;

		mtxTime_.lock();
		timeStamp_ = rtb::getTime();
		timeInitCpy = timeStamp_;
		time = serial_data.time;
		walking_velocity = serial_data.speed;
		tilt_angle = serial_data.tilt; 

		// Right-side MEP
		gait_phase_index_right = MEP_right.rad2idx(serial_data.gp_r);
		MEP_right.calcMEP_RT(tilt_angle, walking_velocity,gait_phase_index_right,rightMuscles);
		dataMEP_[0] = MEP_right.getMEP(gait_phase_index_right,MEP_right.getMEPName(rightMuscles[0]));
		dataMEP_[1] = MEP_right.getMEP(gait_phase_index_right,MEP_right.getMEPName(rightMuscles[1]));
		dataMEP_[2] = MEP_right.getMEP(gait_phase_index_right,MEP_right.getMEPName(rightMuscles[2]));

		// Left-side MEP
		gait_phase_index_left = MEP_left.rad2idx(serial_data.gp_l);
		MEP_left.calcMEP_RT(tilt_angle, walking_velocity,gait_phase_index_left,leftMuscles);
		dataMEP_[3] = MEP_left.getMEP(gait_phase_index_left,MEP_left.getMEPName(leftMuscles[0]));
		dataMEP_[4] = MEP_left.getMEP(gait_phase_index_left,MEP_left.getMEPName(leftMuscles[1]));
		dataMEP_[5] = MEP_left.getMEP(gait_phase_index_left,MEP_left.getMEPName(leftMuscles[2]));	

		mtxTime_.unlock(); 

		mtxData_.lock();
		data_ = {serial_data.angle_r, serial_data.angle_l};
		mtxData_.unlock();
	}

	close(serial_fd);
}

////////////////////////////////////////////////////////
// SHUTDOWN
////////////////////////////////////////////////////////
void Exo_Plugin::stop()
{
	threadStop_ = true;

	// Close Serial Port
	close(serial_fd);

	serialThread->join();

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