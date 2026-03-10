#include "Exo_Plugin.h"

// Constructor
Exo_Plugin::Exo_Plugin() : record_(false), outDirectory_("output"), threadStop_(false), newData_(false)
{
	// Init sockets to invalid (helps stop() on Linux/Windows)
	positionSock_ = INVALID_SOCKET;
	torqueSock_ = INVALID_SOCKET;
}

// Destructor
Exo_Plugin::~Exo_Plugin()
{
	delete feederPositionThread;
	delete _xmlInterpreter;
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

	// Logging
	if (record_)
	{
		logger_ = new OpenSimFileLogger<double>(outDirectory_);
		logger_->addLog(Logger::IK, dofName_);
		logger_->addLog(Logger::ID, dofName_);
	}

	// Torque Output Sockets
	torqueAddr_.sin_family = AF_INET;
	torqueAddr_.sin_port = htons(port_+1);
	torqueAddr_.sin_addr.s_addr = inet_addr(ip_.c_str());
	torqueSock_ = socket(AF_INET, SOCK_DGRAM, 0);

	// Start Receiver Threads
	feederPositionThread = new std::thread(&Exo_Plugin::positionFeed, this);

	// Pre-populate maps with zeros
	for (const auto& name : dofName_)
	{
		dataAngle_[name] = 0.0;
		dataTorque_[name] = 0.0;
	}
	data_.resize(dofName_.size(), 0.0);
}

//===========================================================================
// DATA OUTPUT
//===========================================================================
void Exo_Plugin::setDofTorque(const std::vector<double>& dofTorque)
{
	// std::vector<char> buffer;
	// buffer.resize(sizeof(double) * dofTorque.size());
	// memcpy(buffer.data(), dofTorque.data(), sizeof(double) * dofTorque.size());
	// sendto(torqueSock_, buffer.data(), buffer.size(), 0, (sockaddr*)&torqueAddr_, sizeof(torqueAddr_));

	// std::cout<<"torque output:"; 
	// for (auto a: dofTorque)
	// 	std::cout << a << " ";
	// std::cout << std::endl;

	std::vector<char> buffer;
	buffer.resize(sizeof(double) * data_.size());
	memcpy(buffer.data(), data_.data(), sizeof(double) * data_.size());
	sendto(torqueSock_, buffer.data(), buffer.size(), 0, (sockaddr*)&torqueAddr_, sizeof(torqueAddr_));

	std::cout<<"torque output:"; 
	for (auto a: data_)
		std::cout << a << " ";
	std::cout << std::endl;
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
	dataSafe = dataEMG_;
    mtxDataEMG_.unlock();

    if (dataSafe.size() != 0)
        for (size_t i = 0; i < muscleName_.size() && i < dataSafe.size(); i++)
            dataEMGMap_[muscleName_[i]] = dataSafe[i];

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
void Exo_Plugin::positionFeed()
{
	// Configure UDP Socket
	struct sockaddr_in from;
	socklen_t fromlen = sizeof(from);

	struct sockaddr_in local;
	local.sin_family = AF_INET;
	local.sin_port = htons(port_);
	local.sin_addr.s_addr = INADDR_ANY;

	positionSock_ = socket(AF_INET, SOCK_DGRAM, 0);
	bind(positionSock_, (sockaddr*)&local, sizeof(local));

	const int NBOFCHANNEL = dofName_.size(); 
	double timeInitCpy; 

	// Serial Communcation 
	//   Port
	serial_port = "/dev/ttyACM0"; // arduino serial port 
	fd = open(serial_port, O_RDWR); // open  port, read+write access

	if (fd<0){
		std::cerr << "Failed to open serial port\n";
        std::cerr << std::strerror(errno) <<"\n";
	}
	//  Configuration 
    memset(&tty, 0, sizeof tty); // clear 
    tcgetattr(fd, &tty); // get current settings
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
    tcsetattr(fd, TCSANOW, &tty);
	//  Init
	MuxPacket   serial_data; 
    uint8_t buffer[sizeof(MuxPacket)]; // size 16 bytes (4 floats)
    std::cout<<"Size of MuxPacket: "<<sizeof(MuxPacket)<<" Bytes"<<std::endl;

	// Main Loop
	while (!threadStop_)
	{
		int bytesRead = read(fd, &buffer, sizeof(MuxPacket));

        if (bytesRead == sizeof(MuxPacket)){
            std::memcpy(&serial_data, buffer, sizeof(MuxPacket));
            std::cout<<"Received: "<<serial_data.angle<<", "<<serial_data.speed<<", "<<serial_data.tilt<<", "<<serial_data.gp<<std::endl;
        }

		mtxTime_.lock();
		timeStamp_ = rtb::getTime();
		timeInitCpy = timeStamp_;
		mtxTime_.unlock();

		mtxData_.lock();
		data_ = {serial_data.angle};
		mtxData_.unlock();
	}

	// Cleanup
	closesocket(positionSock_);
}

////////////////////////////////////////////////////////
// SHUTDOWN
////////////////////////////////////////////////////////
void Exo_Plugin::stop()
{
	threadStop_ = true;

	// Close Sockets
	closesocket(positionSock_);
	closesocket(torqueSock_);

	// Close Serial Port
	close(fd);

	feederPositionThread->join();

	// Stop Recording
	if (record_)
	{
		logger_->stop();
		delete logger_;
	}
}

/////////////////////////////////////////////////////////////
// MISC CONFIGURATION
/////////////////////////////////////////////////////////////
void Exo_Plugin::setDirectory(std::string outDirectory, std::string inDirectory)
{
	outDirectory_ = outDirectory;
}

//////////////////////////////////////////////////////////////
// PLUGIN FACTORY FUNCTIONS
//////////////////////////////////////////////////////////////

// Creating Plugin Instance
extern "C" EmgAndAngleAndComsumerPlugin* create() {
	return new Exo_Plugin;
}

// Destroying Plugin Instance
extern "C" void destroy(EmgAndAngleAndComsumerPlugin* p) {
	delete p;
}