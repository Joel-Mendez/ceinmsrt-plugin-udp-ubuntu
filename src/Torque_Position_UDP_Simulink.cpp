#include "Torque_Position_UDP_Simulink.h"

// Constructor
TorqueAndPositionUDPSimulink::TorqueAndPositionUDPSimulink() : record_(false), outDirectory_("output"), threadStop_(false), newData_(false)
{
	// Init sockets to invalid (helps stop() on Linux/Windows)
	positionSock_ = INVALID_SOCKET;
	torqueIDSock_ = INVALID_SOCKET;
	torqueSock_ = INVALID_SOCKET;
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
void TorqueAndPositionUDPSimulink::init(std::string& xmlName, std::string& executionName)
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
	}

	// Torque Output Sockets
	torqueAddr_.sin_family = AF_INET;
	torqueAddr_.sin_port = htons(port_+1);
	torqueAddr_.sin_addr.s_addr = inet_addr(ip_.c_str());//INADDR_ANY;//
	torqueSock_ = socket(AF_INET, SOCK_DGRAM, 0);

	// Start Receiver Threads
	feederPositionThread = new std::thread(&TorqueAndPositionUDPSimulink::positionFeed, this);
	feederTorqueIDThread = new std::thread(&TorqueAndPositionUDPSimulink::torqueIDFeed, this);

	// Pre-populate maps with zeros
	for (const auto& name : dofName_)
	{
		dataAngle_[name] = 0.0;
		dataTorque_[name] = 0.0;
	}
	data_.resize(dofName_.size(), 0.0);
	dataTorqueID_.resize(dofName_.size(), 0.0);

	// for (const auto& name : muscleName_)
	// {
	// 	dataEMGMap_[name] = 0.0;
	// }

	// std::cout << "=== PRE-POPULATE ===" << std::endl;
	// std::cout << "DOFs: " << dofName_.size() << std::endl;
	// for (auto& p : dataAngle_)
	// 	std::cout << "  angle: " << p.first << std::endl;
	// std::cout << "Muscles: " << muscleName_.size() << std::endl;
	// for (auto& p : dataEMGMap_)
	// 	std::cout << "  emg: " << p.first << std::endl;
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
const std::map<std::string, double>& TorqueAndPositionUDPSimulink::GetDataMapAngle()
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
	// std::cout << "dataAngle_ keys: ";
	// for (auto& p : dataAngle_)
	// 	std::cout << "[" << p.first << "=" << p.second << "] ";
	// std::cout << " | data size: " << data_.size() << std::endl;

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

	// std::cout << "dataTorque_ keys: ";
	// for (auto& p : dataTorque_)
	// 	std::cout << "[" << p.first << "=" << p.second << "] ";
	// std::cout << " | data size: " << data_.size() << std::endl;

	return dataTorque_;
}

// EMG Map
const std::map<std::string, double>& TorqueAndPositionUDPSimulink::GetDataMapEMG()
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

	std::cout << "dataEMGMap_ keys: ";
	for (auto& p : dataEMGMap_)
		std::cout << "[" << p.first << "=" << p.second << "] ";
	std::cout << std::endl;

    return dataEMGMap_;
}

// Time Stamp
const double& TorqueAndPositionUDPSimulink::getTime()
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
	std::this_thread::sleep_for(std::chrono::seconds(2));
	// Configure UDP Socket
	struct sockaddr_in from;
	socklen_t fromlen = sizeof(from);

	struct sockaddr_in local;
	local.sin_family = AF_INET;
	local.sin_port = htons(port_);
	local.sin_addr.s_addr = INADDR_ANY;

	std::cout << "IP position: " << ip_ << " port position: " << port_ << std::endl;
	positionSock_ = socket(AF_INET, SOCK_DGRAM, 0);
	bind(positionSock_, (sockaddr*)&local, sizeof(local));

	const int NBOFCHANNEL = dofName_.size(); //??
	double timeInitCpy; //??

	// Main Loop
	while (!threadStop_)
	{
		std::vector<char> dataChar;
		std::vector<double> tempData;
		tempData.resize(NBOFCHANNEL);
		dataChar.resize(sizeof(double) * tempData.size());

		recvfrom(positionSock_, dataChar.data(), NBOFCHANNEL * sizeof(double), 0, (sockaddr*)&from, &fromlen);
		memcpy(tempData.data(), dataChar.data(), NBOFCHANNEL * sizeof(double));

		// std::cout<<"Angles: ";
		// for (auto a: tempData)
		// 	std::cout<<a<<" ";
		// std::cout<<std::endl;

		mtxTime_.lock();
		timeStamp_ = rtb::getTime();
		timeInitCpy = timeStamp_;
		mtxTime_.unlock();

		mtxData_.lock();
		data_ = tempData;
		mtxData_.unlock();

		// if (record_)
		// {
		// 	loggerMutex_.lock();
		// 	logger_->log(Logger::IK, timeInitCpy, tempData);
		// 	loggerMutex_.unlock();
		// }
	}

	// Cleanup
	closesocket(positionSock_);
}

void TorqueAndPositionUDPSimulink::torqueIDFeed()
{
	std::this_thread::sleep_for(std::chrono::seconds(2));
	// Configure UDP Socket
	struct sockaddr_in from;
	socklen_t fromlen = sizeof(from);

	struct sockaddr_in local;
	local.sin_family = AF_INET;
	local.sin_port = htons(port_+2);
	local.sin_addr.s_addr = INADDR_ANY;

	std::cout << "IP Torque ID: " << ip_ << " port Torque ID: " << port_ + 2 << std::endl;
	torqueIDSock_ = socket(AF_INET, SOCK_DGRAM, 0);
	bind(torqueIDSock_, (sockaddr*)&local, sizeof(local));
	
	const int NBOFCHANNEL = dofName_.size();
	double timeInitCpy;

	// Main Loop
	while (!threadStop_)
	{
		std::vector<char> dataChar;
		std::vector<double> tempData;
		tempData.resize(NBOFCHANNEL);
		dataChar.resize(sizeof(double) * tempData.size());

		recvfrom(torqueIDSock_, dataChar.data(), NBOFCHANNEL * sizeof(double), 0, (sockaddr*)&from, &fromlen);
		memcpy(tempData.data(), dataChar.data(), NBOFCHANNEL * sizeof(double));

		// std::cout<<"ids: ";
		// for (auto a: tempData)
		// 	std::cout<<a<<" ";
		// std::cout<<std::endl;

		timeInitCpy = rtb::getTime();

		mtxDataTorqueID_.lock();
		dataTorqueID_ = tempData;
		mtxDataTorqueID_.unlock();

		// if (record_)
		// {
		// 	loggerMutex_.lock();
		// 	logger_->log(Logger::ID, timeInitCpy, tempData);
		// 	loggerMutex_.unlock();
		// }

	}

	// Cleanup 
	closesocket(torqueIDSock_);
}

void TorqueAndPositionUDPSimulink::emgFeed()
{
	std::this_thread::sleep_for(std::chrono::seconds(2));
    struct sockaddr_in local;
    struct sockaddr_in from;
    socklen_t fromlen = sizeof(from);

    local.sin_family = AF_INET;
    local.sin_port = htons(port_ + 3);
    local.sin_addr.s_addr = INADDR_ANY;

    std::cout << "EMG: listening on port " << port_ + 3 << std::endl;

    emgSock_ = socket(AF_INET, SOCK_DGRAM, 0);
    bind(emgSock_, (sockaddr*)&local, sizeof(local));

    const int NBOFCHANNEL = muscleName_.size();

    while (!threadStop_)
    {
        std::vector<char> dataChar;
        std::vector<double> tempData;
        tempData.resize(NBOFCHANNEL);
        dataChar.resize(sizeof(double) * tempData.size());

        recvfrom(emgSock_, dataChar.data(), NBOFCHANNEL * sizeof(double), 0, (sockaddr*)&from, &fromlen);
        memcpy(tempData.data(), dataChar.data(), NBOFCHANNEL * sizeof(double));

        mtxDataEMG_.lock();
        dataEMG_ = tempData;
        mtxDataEMG_.unlock();
    }

    closesocket(emgSock_);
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
extern "C" EmgAndAngleAndComsumerPlugin* create() {
	return new TorqueAndPositionUDPSimulink;
}

// Destroying Plugin Instance
extern "C" void destroy(EmgAndAngleAndComsumerPlugin* p) {
	delete p;
}