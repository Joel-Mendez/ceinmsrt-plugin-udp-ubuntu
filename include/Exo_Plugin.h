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

// FOR ROS
#include <rclcpp/rclcpp.hpp> 
#include <std_msgs/msg/string.hpp>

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
		MEP_class MEP_right;
		MEP_class MEP_left;
		float walking_velocity;
		float tilt_angle;
		float gait_phase_index_right;
		float gait_phase_index_left;
		
		// Serial Communication
		struct MuxPacket {float angle_r, gp_r, angle_l, gp_l, speed, tilt, time, prev_time, torque_r, torque_l;};
		int serial_fd; // open port, read+write access
		struct termios tty; 
		void serialFeed(); // listening for joint angles
		std::thread* serialThread; 
		bool threadStop_; 

		// Received Data  
		//	Raw Data
		std::vector<double> data_;			// joint angles
		std::vector<double> dataTorqueID_ = {0, 0};	// set manually for hip only model...inverse dynamics
		std::vector<double> dataEMG_ {.0107799, .0241375, .0112553, 0, 0, 0};		// emg signals
		std::vector<double> dataMEP_ {0, 0, 0, 0, 0, 0};
		float time;
		// 	Maps 
		std::map<std::string, double> dataAngle_; 	// map to DOF
		std::map<std::string, double> dataTorque_;	// map to DOF
		std::map<std::string, double> dataEMGMap_;	// map to muscle name
		
		double timeStamp_;
		double timeNow_;

		// Thread Safety
		std::mutex mtxTime_;
		std::mutex mtxData_;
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
		std::vector<std::string> rightMuscles;
		std::vector<std::string> leftMuscles;
		bool record_;

		// ROS
		rclcpp::Node::SharedPtr rosNode_;
		rclcpp::Subscription<std_msgs::msg::String>::SharedPtr classifierSub_;
		std::thread* rosThread_;
		void rosSpin();
		std::string classifierOutput_; 
};

#endif