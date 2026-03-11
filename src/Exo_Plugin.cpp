#include "Exo_Plugin.h"

// Constructor
Exo_Plugin::Exo_Plugin() : record_(false), outDirectory_("output"), threadStop_(false)
{
	// Init sockets to invalid (helps stop() on Linux/Windows)
	torqueSock_ = INVALID_SOCKET;
}

// Destructor
Exo_Plugin::~Exo_Plugin()
{
	delete serialThread;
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

	// Torque Output Sockets
	torqueAddr_.sin_family = AF_INET;
	torqueAddr_.sin_port = htons(port_+1);
	torqueAddr_.sin_addr.s_addr = inet_addr(ip_.c_str());
	torqueSock_ = socket(AF_INET, SOCK_DGRAM, 0);

	// Start Receiver Threads
	serialThread = new std::thread(&Exo_Plugin::serialFeed, this);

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
	uint8_t write_buffer[5];
	uint8_t startByte = 0xBB; 
	mtxData_.lock();
	float torque = (float)data_[0];
	mtxData_.unlock();
	write_buffer[0] = startByte;
	memcpy(write_buffer+1, &torque, sizeof(float));
	write(serial_fd, write_buffer, 5);
	std::cout<<"torque output: "<<torque<<std::endl;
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
void Exo_Plugin::serialFeed()
{
	double timeInitCpy; 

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
    uint8_t buffer[sizeof(MuxPacket)]; // size 16 bytes (4 floats)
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
		// std::cout<<"StartByte: "<<(int)startByte<<std::endl;


		// Read - Full Packet
		// int bytesRead = read(serial_fd, &buffer, sizeof(MuxPacket));

        // if (bytesRead == sizeof(MuxPacket)){
        //     std::memcpy(&serial_data, buffer, sizeof(MuxPacket));
        //     std::cout<<"Received: "<<serial_data.angle<<", "<<serial_data.speed<<", "<<serial_data.tilt<<", "<<serial_data.gp<<", "<<serial_data.torque<<std::endl;
        // }

		// Read - Main Packet
        int totalRead = 0;
        while (totalRead < (int)sizeof(MuxPacket))
        {
            int n = read(serial_fd, buffer + totalRead, sizeof(MuxPacket) - totalRead);
            if (n > 0) totalRead += n;
        }
        std::memcpy(&serial_data, buffer, sizeof(MuxPacket));
		std::cout<<"Received: "<<serial_data.angle<<", "<<serial_data.speed<<", "<<serial_data.tilt<<", "<<serial_data.gp<<", "<<serial_data.torque<<std::endl;

		mtxTime_.lock();
		timeStamp_ = rtb::getTime();
		timeInitCpy = timeStamp_;
		mtxTime_.unlock(); 

		mtxData_.lock();
		data_ = {serial_data.angle};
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

	// Close Sockets
	closesocket(torqueSock_);

	// Close Serial Port
	close(serial_fd);

	serialThread->join();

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