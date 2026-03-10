#include "Exo_Plugin.h"

// Constructor
Exo_Plugin::Exo_Plugin() : record_(false), outDirectory_("output"), threadStop_(false), newData_(false)
{
	// Init sockets to invalid (helps stop() on Linux/Windows)
	positionSock_ = INVALID_SOCKET;
	torqueSock_ = INVALID_SOCKET;
	mepSock_ = INVALID_SOCKET;
}

// Destructor
Exo_Plugin::~Exo_Plugin()
{
	delete feederPositionThread;
	delete feederMEPThread;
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
	feederMEPThread = new std::thread(&Exo_Plugin::mepFeed, this);

	// Pre-populate maps with zeros
	for (const auto& name : dofName_)
	{
		dataAngle_[name] = 0.0;
		dataTorque_[name] = 0.0;
	}
	data_.resize(dofName_.size(), 0.0);

	// MEP Class
	MEP_class mepModel;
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

	// mtxDataMEP_.lock();
	// dataSafe = dataMEP_;
	// mtxDataMEP_.unlock();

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
	std::cout << "Torque ID: listening on port " << port_  << std::endl;

	const int NBOFCHANNEL = dofName_.size(); 
	double timeInitCpy; 

	// Main Loop
	while (!threadStop_)
	{
		std::vector<char> dataChar;
		std::vector<double> tempData;
		tempData.resize(NBOFCHANNEL);
		dataChar.resize(sizeof(double) * tempData.size());

		recvfrom(positionSock_, dataChar.data(), NBOFCHANNEL * sizeof(double), 0, (sockaddr*)&from, &fromlen);
		memcpy(tempData.data(), dataChar.data(), NBOFCHANNEL * sizeof(double));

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

void Exo_Plugin::mepFeed()
{
	// std::this_thread::sleep_for(std::chrono::seconds(2));
    struct sockaddr_in local;
    struct sockaddr_in from;
    socklen_t fromlen = sizeof(from);

    local.sin_family = AF_INET;
    local.sin_port = htons(port_ + 4);
    local.sin_addr.s_addr = INADDR_ANY;

    std::cout << "MEP Parameters: listening on port " << port_ + 4 << std::endl;

    mepSock_ = socket(AF_INET, SOCK_DGRAM, 0);
    bind(mepSock_, (sockaddr*)&local, sizeof(local));

	int walking_velocity = 0; 
	int tilt_angle = 0; 
	int gait_phase_index = 0; 

    while (!threadStop_)
    {
        std::vector<char> dataChar;
        std::vector<double> tempData;
        tempData.resize(3); // 3 for the three input parameters (walking vel, terrain tilt, gait phase)
        dataChar.resize(sizeof(double) * tempData.size());

        recvfrom(mepSock_, dataChar.data(), 3 * sizeof(double), 0, (sockaddr*)&from, &fromlen);
        memcpy(tempData.data(), dataChar.data(), 3 * sizeof(double));

        mtxDataMEP_.lock();
        dataMEP_ = tempData;
		walking_velocity = tempData[0];
		tilt_angle = tempData[1];
		gait_phase_index = mepModel.rad2idx(tempData[2]);
		mtxDataMEP_.unlock();
    }
    closesocket(mepSock_);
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
	closesocket(mepSock_);

	feederPositionThread->join();
	feederMEPThread->join();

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