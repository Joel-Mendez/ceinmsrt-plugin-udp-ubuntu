// ===========================
// Linux UDP Server - Position 
// ===========================

// Standard Libraries 
#include <stdlib.h>
#include <stdio.h>
#include <vector>
#include <iostream>
#include <csignal>
#include <string.h>
#include <netinet/in.h> // sockaddr_in, htons, INADDR_ANY
#include <arpa/inet.h> // inet_ntoa

// Cross-Platform Helpers 
#define SOCKET_ERROR (-1)
typedef int SOCKET;
inline int closesocket(SOCKET s) { return ::close(s); }

// Global Variables
bool stop;

// ????
void CEINMSSigintHandler(int sig)
{
	stop = true;
}
// ========================================
// Main Server Function
// ========================================
int main(void)
{
	stop = false;

	// CTRL-R
	signal(SIGINT, CEINMSSigintHandler);

	// Socket Setup
	SOCKET socketS;

	struct sockaddr_in local; //local address
	struct sockaddr_in from; //client address
	socklen_t fromlen = sizeof(from); // ??

	local.sin_family = AF_INET; //??
	local.sin_port = htons(1238); //Specify Port
	local.sin_addr.s_addr = INADDR_ANY; //Listen to all interfaces

	// Create Socket
	socketS = socket(AF_INET, SOCK_DGRAM, 0);

	// Bind socket to local address and port
	bind(socketS, (sockaddr*)&local, sizeof(local));

	// Get the actual bound IP/port (if INADDR_ANY)
	socklen_t addrlen = sizeof(local);
	getsockname(socketS, (sockaddr*)&local,&addrlen);

	printf("Server: Receiving IP(s) used: %s\n", inet_ntoa(local.sin_addr));
	printf("Server: Receiving port used: %d\n", htons(local.sin_port));
	printf("Server: I\'m ready to receive a datagram...\n");

	// Prepare Data to Send
	std::vector<double> data;
	data.push_back(0);
	data.push_back(0.5);
	std::vector<char> dataSend;
	dataSend.resize(sizeof(double)*data.size());
	memcpy(dataSend.data(), data.data(), sizeof(double)*data.size());

	std::cout << dataSend.size() << std::endl;

	// receive client info
	char ReceiveBuf[1024];
	memset(ReceiveBuf, 0, sizeof(ReceiveBuf));

	if (recvfrom(socketS, ReceiveBuf, 1, 0, (sockaddr*)&from, &fromlen) == SOCKET_ERROR)
	{
		closesocket(socketS);
		return 0;
	}

	std::cout << "Number of joint position needed: " << int(ReceiveBuf[0]) << std::endl;

	if (int(ReceiveBuf[0]) != 2)
	{
		std::cout << "ERROR: Number of Channel needed different from 2." << std::endl;
		closesocket(socketS);
		return 0;
	}

	// Send data in a loop until Ctrl+C

	std::cout << "data is being send..." << std::endl;
	while (!stop)
	{
		sendto(socketS, dataSend.data(), dataSend.size(), 0, (sockaddr*)&from, fromlen);
		sleep(10);
	}

	// Clean UP
	closesocket(socketS);

	return 0;
}