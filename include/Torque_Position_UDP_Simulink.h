#ifndef TORQUE_POSITION_UDP_SIMULINK_H
#define TORQUE_POSITION_UDP_SIMULINK_H

// STANDARD LIBRARIES ////////////////////////////////
#include <string>
#include <chrono>
#include <ctime>
#include <thread>
#include <mutex>
#include <vector>
#include <map>
#include <cstring>
#include <iostream>

// FOR SOCKET //////////////////////////////////// 
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
// (some cross-platform abstraction)
typedef int SOCKET;
#ifndef SOCKET_ERROR
#define SOCKET_ERROR (-1)
#endif
#ifndef INVALID_SOCKET
#define INVALID_SOCKET (-1)
#endif
inline int closesocket(SOCKET s) { return ::close(s); }

// FOR CEINMS-RT ////////////////////////////////////
#include <AngleAndComsumerPlugin.h>
#include "OpenSimFileLogger.h"
#include "ExecutionXmlReader.h"
#include "XMLInterpreter.h"
#include <getTime.h>

// CLASS DEFINITION FOR PLUGIN ///////////////////////
class  TorqueAndPositionUDPSimulink : public AngleAndComsumerPlugin {
	public:

		// Plugin Lifecycle
		TorqueAndPositionUDPSimulink(); // Constructor
		~TorqueAndPositionUDPSimulink(); // Destructor

		void init(std::string& executableXMLFileName); // Initialize from XML File 
		void stop(); // Joins threads, closes socket

		// Input Data (From Simulink)
		const std::map<std::string, double>& GetDataMap();
		const std::map<std::string, double>& GetDataMapTorque();
		const double& GetAngleTimeStamp();
		const std::vector<std::string>& GetDofName(){return dofName_;}

		// Output Data (To Simulink)
		void setDofTorque(const std::vector<double>& dofTorque);
		void setMuscleForce(const std::vector<double>& muscleForce);
		void setMuscleFiberLength(const std::vector<double>& muscleFiberLength);
		void setMuscleFiberVelocity(const std::vector<double>& muscleFiberVelocity);

		// Stubs (Simply carried over from AngleAndConsumerPlugin)
		void setDofName(const std::vector<std::string>& dofName){dofName_ = dofName;}
		void setDofStiffness(const std::vector<double>& dofStiffness){}
		void setMuscleName(const std::vector<std::string>& muscleName){}
		void setOutputTimeStamp(const double& timeStamp){}
		void setMuscleForcePassive(const std::vector<double>& muscleForcePassive){}
		void setMuscleForceActive(const std::vector<double>& muscleForceActive){}
		void setMuscleTendonStrain(const std::vector<double>& tendonStrain){}
		void setTendonStrain (const std::vector<double>& tendonStrain){}



		
		

		void setDirectory(std::string outDirectory, std::string inDirectory = std::string());
		void setVerbose(int verbose){}
		void setRecord(bool record)
		{
			record_ = record;
		}

	protected:

		void positionFeed();


		void torqueIDFeed();

		std::thread* feederPositionThread; 
		std::thread* feederTorqueIDThread;

		std::map<std::string, double> dataAngle_; 
		std::vector< double> data_;
		std::vector< double> dataTorqueID_;
		double timeStamp_;
		double timeNow_;
		std::map<std::string, double> dataTorque_;
		OpenSimFileLogger<double>* logger_;
		std::mutex mtxTime_;
		std::mutex mtxData_;
		std::mutex loggerMutex_;
		std::mutex mtxDataTorqueID_;
		std::string outDirectory_;
		bool record_;
		std::vector<std::string> dofName_;
		bool threadStop_;
		bool newData_; 
		XMLInterpreter* _xmlInterpreter;

		std::string ip_;
		int port_;

		SOCKET positionSock_;
		SOCKET torqueIDSock_;
		SOCKET torqueSock_;
		SOCKET fiberLengthSock_;
		SOCKET fiberVelSock_;
		SOCKET muscleForceSock_;
		struct sockaddr_in torqueAddr_;
		struct sockaddr_in fiberVelAddr_;
		struct sockaddr_in fiberLengthAddr_;
		struct sockaddr_in muscleForceAddr_;
		int fromlen_;
};

#endif