#include "Torque_Position_UDP_Simulink.h"

// Constructor
TorqueAndPositionUDPSimulink::TorqueAndPositionUDPSimulink() : record_(false), outDirectory_("output"), threadStop_(false), newData_(false)
{
	// Init sockets to invalid (helps stop() on Linux/Windows)
	positionSock_ = INVALID_SOCKET;
	torqueIDSock_ = INVALID_SOCKET;
	torqueSock_ = INVALID_SOCKET;
	fiberLengthSock_ = INVALID_SOCKET;
	fiberVelSock_ = INVALID_SOCKET;
	muscleForceSock_ = INVALID_SOCKET;
}

// Destructor
TorqueAndPositionUDPSimulink::~TorqueAndPositionUDPSimulink()
{
	delete feederPositionThread;
	delete feederTorqueIDThread;
	delete _xmlInterpreter;
}

//===========================================================================
// INITIALIZATION
//===========================================================================
void TorqueAndPositionUDPSimulink::init(std::string& executableXMLFileName)
{
	// Parse XML to get IP and Port
	ExecutionXmlReader xml(executableXMLFileName);
	_xmlInterpreter = new XMLInterpreter(xml.getAngleFile());
	_xmlInterpreter->readXML();
	port_ = _xmlInterpreter->getPort();
	ip_ = _xmlInterpreter->getIP();

	// Logging
	if (record_)
	{
		logger_ = new OpenSimFileLogger<double>(outDirectory_);
		logger_->addLog(Logger::IK, dofName_);
	}

	// Torque Output Sockets
	torqueAddr_.sin_family = AF_INET;
	torqueAddr_.sin_port = htons(port_+1);
	torqueAddr_.sin_addr.s_addr = inet_addr(ip_.c_str());//INADDR_ANY;//
	torqueSock_ = socket(AF_INET, SOCK_DGRAM, 0);

	// Start Receiver Threads
	feederPositionThread = new std::thread(&TorqueAndPositionUDPSimulink::positionFeed, this);
	feederTorqueIDThread = new std::thread(&TorqueAndPositionUDPSimulink::torqueIDFeed, this);
}

//===========================================================================
// DATA OUTPUT
//===========================================================================
void TorqueAndPositionUDPSimulink::setDofTorque(const std::vector<double>& dofTorque)
{
	std::vector<char> buffer;
	buffer.resize(sizeof(double) * dofTorque.size());
	memcpy(buffer.data(), dofTorque.data(), sizeof(double) * dofTorque.size());
	sendto(torqueSock_, buffer.data(), buffer.size(), 0, (sockaddr*)&torqueAddr_, sizeof(torqueAddr_));
}

// Unused
void TorqueAndPositionUDPSimulink::setMuscleForce(const std::vector<double>& muscleForce){}
void TorqueAndPositionUDPSimulink::setMuscleFiberLength(const std::vector<double>& muscleFiberLength){}
void TorqueAndPositionUDPSimulink::setMuscleFiberVelocity(const std::vector<double>& muscleFiberVelocity){}

//===========================================================================
// DATA INPUT
//===========================================================================

// Joint Angle Map 
const std::map<std::string, double>& TorqueAndPositionUDPSimulink::GetDataMap()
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

	// Map of angles

	return dataAngle_;
}

// Torque ID Map
const std::map<std::string, double>& TorqueAndPositionUDPSimulink::GetDataMapTorque()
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

// Time Stamp
const double& TorqueAndPositionUDPSimulink::GetAngleTimeStamp()
{
	mtxTime_.lock();
	timeNow_ = timeStamp_;
	mtxTime_.unlock();
	return timeNow_;
}

////////////////////////////////////////////////////////
// RECEIVER THREADS
////////////////////////////////////////////////////////
void TorqueAndPositionUDPSimulink::positionFeed()
{
	// Configure UDP Socket
	struct sockaddr_in serverInfo;
	socklen_t len = sizeof(serverInfo);
	serverInfo.sin_family = AF_INET;
	serverInfo.sin_port = htons(port_);
	serverInfo.sin_addr.s_addr = inet_addr(ip_.c_str());

	std::cout << "IP position: " << ip_ << " port position: " << port_ << std::endl;
	positionSock_ = socket(AF_INET, SOCK_DGRAM, 0);

	// Handshake (number of DOFs expected)
	char buffer[1];
	buffer[0] = dofName_.size();

	if (sendto(positionSock_, buffer, sizeof(buffer), 0, (sockaddr*)&serverInfo, len) == SOCKET_ERROR)
	{
		std::cout << "error: sendto" << std::endl;
		closesocket(positionSock_);
		exit(-1);
	}

	const int NBOFCHANNEL = dofName_.size(); //??
	double timeInitCpy; //??

	// Main Loop
	while (!threadStop_)
	{
		std::vector<char> dataChar;
		std::vector<double> tempData;
		tempData.resize(NBOFCHANNEL);
		dataChar.resize(sizeof(double) * tempData.size());

		recvfrom(positionSock_, dataChar.data(), NBOFCHANNEL * sizeof(double), 0, (sockaddr*)&serverInfo, &len);
		memcpy(tempData.data(), dataChar.data(), NBOFCHANNEL * sizeof(double));

		std::cout<<"Angles: ";
		for (auto a: tempData)
			std::cout<<a<<" ";
		std::cout<<std::endl;

		mtxTime_.lock();
		timeStamp_ = rtb::getTime();
		timeInitCpy = timeStamp_;
		mtxTime_.unlock();

		mtxData_.lock();
		data_ = tempData;
		mtxData_.unlock();

		if (record_)
		{
			loggerMutex_.lock();
			logger_->log(Logger::IK, timeInitCpy, tempData);
			loggerMutex_.unlock();
		}
	}

	// Cleanup
	closesocket(positionSock_);
}

void TorqueAndPositionUDPSimulink::torqueIDFeed()
{
	// Configure UDP Socket
	struct sockaddr_in serverInfo;
	socklen_t len = sizeof(serverInfo);
	serverInfo.sin_family = AF_INET;
	serverInfo.sin_port = htons(port_+2);
	serverInfo.sin_addr.s_addr = inet_addr(ip_.c_str());

	std::cout << "IP Torque ID: " << ip_ << " port Torque ID: " << port_ + 2 << std::endl;
	torqueIDSock_ = socket(AF_INET, SOCK_DGRAM, 0);

	// Handshake
	char buffer[1];
	buffer[0] = dofName_.size();
	if (sendto(torqueIDSock_, buffer, sizeof(buffer), 0, (sockaddr*)&serverInfo, len) == SOCKET_ERROR)
	{
		std::cout << "error: sendto" << std::endl;
		closesocket(torqueIDSock_);
		exit(-1);
	}
	
	const int NBOFCHANNEL = dofName_.size();
	double timeInitCpy;

	// Main Loop
	while (!threadStop_)
	{
		std::vector<char> dataChar;
		std::vector<double> tempData;
		tempData.resize(NBOFCHANNEL);
		dataChar.resize(sizeof(double) * tempData.size());

		recvfrom(torqueIDSock_, dataChar.data(), NBOFCHANNEL * sizeof(double), 0, (sockaddr*)&serverInfo, &len);
		memcpy(tempData.data(), dataChar.data(), NBOFCHANNEL * sizeof(double));

		std::cout<<"ids: ";
		for (auto a: tempData)
			std::cout<<a<<" ";
		std::cout<<std::endl;

		timeInitCpy = rtb::getTime();

		mtxDataTorqueID_.lock();
		dataTorqueID_ = tempData;
		mtxDataTorqueID_.unlock();

		if (record_)
		{
			loggerMutex_.lock();
			logger_->log(Logger::ID, timeInitCpy, tempData);
			loggerMutex_.unlock();
		}

	}

	// Cleanup 
	closesocket(torqueIDSock_);
}

////////////////////////////////////////////////////////
// SHUTDOWN
////////////////////////////////////////////////////////
void TorqueAndPositionUDPSimulink::stop()
{
	threadStop_ = true;
	feederPositionThread->join();
	feederTorqueIDThread->join();

	// Stop Recording
	if (record_)
	{
		logger_->stop();
		delete logger_;
	}

	// Close Sockets
	closesocket(torqueSock_);
	closesocket(fiberLengthSock_);
	closesocket(fiberVelSock_);
	closesocket(muscleForceSock_);
	closesocket(torqueIDSock_);
}

/////////////////////////////////////////////////////////////
// MISC CONFIGURATION
/////////////////////////////////////////////////////////////
void TorqueAndPositionUDPSimulink::setDirectory(std::string outDirectory, std::string inDirectory)
{
	outDirectory_ = outDirectory;
}

//////////////////////////////////////////////////////////////
// PLUGIN FACTORY FUNCTIONS
//////////////////////////////////////////////////////////////

// Creating Plugin Instance
extern "C" AngleAndComsumerPlugin* create() {
	return new TorqueAndPositionUDPSimulink;
}

// Destroying Plugin Instance
extern "C" void destroy(AngleAndComsumerPlugin* p) {
	delete p;
}