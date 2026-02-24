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
#include <EmgAndAngleAndComsumerPlugin.h>
#include "OpenSimFileLogger.h"
#include "ExecutionXmlReader.h"
#include "XMLInterpreter.h"
#include <getTime.h>

// CLASS DEFINITION FOR PLUGIN ///////////////////////
class  TorqueAndPositionUDPSimulink : public EmgAndAngleAndComsumerPlugin {
	public:
		// Plugin Lifecycle
		TorqueAndPositionUDPSimulink(); // Constructor
		~TorqueAndPositionUDPSimulink(); // Destructor

		void init(std::string& xmlName, std::string& executionName); // Initialize from XML File 
		void stop(); // Joins threads, closes socket

		// Input Data (From Simulink)
		const std::map<std::string, double>& GetDataMapAngle();
		const std::map<std::string, double>& GetDataMapTorque();
		const std::map<std::string, double>& GetDataMapEMG();
		// const double& GetAngleTimeStamp();
		const double& getTime();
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
		void setRecord(bool record){record_ = record;}

	protected:
		// UDP Receiver Threads
		void positionFeed(); // listening for joint angles
		void torqueIDFeed(); // listening for torque ID
		std::thread* feederPositionThread; //
		std::thread* feederTorqueIDThread; //
		bool threadStop_; // Flag to signal threads to exit

		// Received Data  
		std::vector< double> data_;
		std::vector< double> dataTorqueID_;
		std::map<std::string, double> dataAngle_;
		std::map<std::string, double> dataTorque_;
		double timeStamp_;
		double timeNow_;
		bool newData_; 

		// Thread Safety
		std::mutex mtxTime_;
		std::mutex mtxData_;
		std::mutex loggerMutex_;
		std::mutex mtxDataTorqueID_;
		
		// Configuration 
		XMLInterpreter* _xmlInterpreter;
		int port_;
		std::string ip_;
		std::string outDirectory_;
		std::vector<std::string> dofName_;
		bool record_;

		// Logging
		OpenSimFileLogger<double>* logger_;

		// Sockets
		SOCKET positionSock_; // joint angles
		SOCKET torqueIDSock_; // torque IDs
		SOCKET torqueSock_; // torque output
		SOCKET fiberLengthSock_; //fiber lengths
		SOCKET fiberVelSock_; //fiber velocities
		SOCKET muscleForceSock_; //muscle forces
		struct sockaddr_in torqueAddr_; // address for torque output
		struct sockaddr_in fiberVelAddr_; // address for fiber velocity
		struct sockaddr_in fiberLengthAddr_; // address for fiber length
		struct sockaddr_in muscleForceAddr_; // address for muscle force
		int fromlen_; // ???
};

#endif