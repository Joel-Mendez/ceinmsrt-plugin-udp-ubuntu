#ifndef EXO_PLUGIN_H
#define EXO_PLUGIN_H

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

// Serial Comm
#include <fcntl.h>      // for open()
#include <termios.h>    // for serial port configuration
#include <cerrno>

// FOR CEINMS-RT ////////////////////////////////////
#include <EmgAndAngleAndComsumerPlugin.h>
#include "OpenSimFileLogger.h"
#include "ExecutionXmlReader.h"
#include "XMLInterpreter.h"
#include <getTime.h>

// FOR MEP 
#include "MEP_class.h"

// CLASS DEFINITION FOR PLUGIN ///////////////////////
class  Exo_Plugin : public EmgAndAngleAndComsumerPlugin {
	public:
		// Plugin Lifecycle
		Exo_Plugin(); // Constructor
		~Exo_Plugin(); // Destructor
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
		// MEP_class mepModel;

		// UDP Receiver Threads
		void positionFeed(); // listening for joint angles
		std::thread* feederPositionThread; 
		bool threadStop_; 

		// Serial Communication
		struct MuxPacket {float angle, speed, tilt, gp;};
		const char* serial_port; // Arduino serial port
		int fd; // open port, read+write access
		struct termios tty; 

		// Received Data  
		//	Raw Data
		std::vector<double> data_;			// joint angles
		std::vector<double> dataTorqueID_ = {0};	// set manually for hip only model...inverse dynamics
		std::vector<double> dataEMG_ {.0107799, .0241375, .0112553};		// emg signals
		// 	Maps 
		std::map<std::string, double> dataAngle_; 	// map to DOF
		std::map<std::string, double> dataTorque_;	// map to DOF
		std::map<std::string, double> dataEMGMap_;	// map to muscle name
		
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
		SOCKET torqueSock_; // torque output
		struct sockaddr_in torqueAddr_; // address for torque output
};

#endif