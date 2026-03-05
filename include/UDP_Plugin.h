#ifndef UDP_PLUGIN_H
#define UDP_PLUGIN_H

// STANDARD LIBRARIES ////////////////////////////////
#include <string>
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

// FOR MEP 
#include "MEP_class.h"

// CLASS DEFINITION FOR PLUGIN ///////////////////////
class  UDP_Plugin : public EmgAndAngleAndComsumerPlugin {
	public:
		// Plugin Lifecycle
		UDP_Plugin(); // Constructor
		~UDP_Plugin(); // Destructor
		void init(std::string& xmlName, std::string& executionName); // Initialize from XML File 
		void stop(); // Joins threads, closes socket

		// Input Data (From Simulink)
		const std::map<std::string, double>& GetDataMapAngle();
		const std::map<std::string, double>& GetDataMapTorque();
		const std::map<std::string, double>& GetDataMapEMG();
		const double& getTime();
		const std::vector<std::string>& GetDofName(){return dofName_;}

		// Output Data (To Simulink)
		void setDofTorque(const std::vector<double>& dofTorque);
		void setMuscleForce(const std::vector<double>& muscleForce);
		void setMuscleFiberLength(const std::vector<double>& muscleFiberLength);
		void setMuscleFiberVelocity(const std::vector<double>& muscleFiberVelocity);

		// Configuration
		void setDofName(const std::vector<std::string>& dofName){dofName_ = dofName;}
		void setDofStiffness(const std::vector<double>& dofStiffness){}
		void setMuscleName(const std::vector<std::string>& muscleName){muscleName_ = muscleName;}
		void setOutputTimeStamp(const double& timeStamp){}
		void setDirectory(std::string outDirectory, std::string inDirectory = std::string());
		void setVerbose(int verbose){}
		void setRecord(bool record){record_ = record;}

	protected:
		// MEP 
		MEP_class mepModel;

		// UDP Receiver Threads
		void positionFeed(); // listening for joint angles
		void torqueIDFeed(); // listening for torque ID
		void emgFeed();		 // listening for emg signals
		void mepFeed(); 
		std::thread* feederPositionThread; 
		std::thread* feederTorqueIDThread; 
		std::thread* feederEMGThread;
		std::thread* feederMEPThread;
		bool threadStop_; 

		// Received Data  
		//	Raw Data
		std::vector< double> data_;			// joint angles
		std::vector< double> dataTorqueID_;	// inverse dynamics
		std::vector< double> dataEMG_;		// emg signals
		std::vector<double> dataMEP_; // MEP inputs
		// 	Maps 
		std::map<std::string, double> dataAngle_; 	// map to DOF
		std::map<std::string, double> dataTorque_;	// map to DOF
		std::map<std::string, double> dataEMGMap_;	// map to muscle name
		std::map<std::string, double> dataMEPMap_; // necessary? 
		
		double timeStamp_;
		double timeNow_;
		bool newData_; 

		// Thread Safety
		std::mutex mtxTime_;
		std::mutex mtxData_;
		std::mutex loggerMutex_;
		std::mutex mtxDataTorqueID_;
		std::mutex mtxDataEMG_;
		std::mutex mtxDataMEP_; 
		
		// Configuration 
		XMLInterpreter* _xmlInterpreter;
		int port_;
		std::string ip_;
		std::string outDirectory_;
		std::vector<std::string> dofName_;
		std::vector<std::string> muscleName_;
		bool record_;

		// Logging
		OpenSimFileLogger<double>* logger_;

		// Sockets
		SOCKET positionSock_; // joint angles
		SOCKET torqueIDSock_; // torque IDs
		SOCKET torqueSock_; // torque output
		SOCKET emgSock_; // emg signals
		SOCKET mepSock_; // MEP inputs 
		struct sockaddr_in torqueAddr_; // address for torque output
};

#endif