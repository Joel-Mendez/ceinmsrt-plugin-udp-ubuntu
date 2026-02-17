IF(WIN32)


ADD_EXECUTABLE(testUDPPlugin testUDPPlugin.cpp
)

target_compile_features(testUDPPlugin PRIVATE cxx_std_17)
TARGET_LINK_LIBRARIES(testUDPPlugin
	Torque_Position_UDP_Simulink
)

ADD_EXECUTABLE(testServerPosition testServerPosition.cpp
)

TARGET_LINK_LIBRARIES(testServerPosition
	wsock32
	ws2_32
)

ADD_EXECUTABLE(testServerTorqueID testServerTorqueID.cpp
)

TARGET_LINK_LIBRARIES(testServerTorqueID
	wsock32
	ws2_32
)

ADD_EXECUTABLE(testServerTorque testServerTorque.cpp
)

TARGET_LINK_LIBRARIES(testServerTorque
	wsock32
	ws2_32
)

ADD_EXECUTABLE(testServerFibLen testServerFibLen.cpp
)

TARGET_LINK_LIBRARIES(testServerFibLen
	wsock32
	ws2_32
)

ADD_EXECUTABLE(testServerFibVel testServerFibVel.cpp
)

TARGET_LINK_LIBRARIES(testServerFibVel
	wsock32
	ws2_32
)

ADD_EXECUTABLE(testServerMusFor testServerMusFor.cpp
)

TARGET_LINK_LIBRARIES(testServerMusFor
	wsock32
	ws2_32
)
endif()

if(UNIX)
	# Specify plugin name 
	set(PLUGIN_NAME UDP_Plugin)
	
	# Source File 
	ADD_LIBRARY(${PLUGIN_NAME} 
		SHARED 
		Torque_Position_UDP_Simulink.cpp
	)

	# Add Dependencies 
	target_include_directories(${PLUGIN_NAME} 
		PUBLIC 
		${CMAKE_CURRENT_SOURCE_DIR}/../include
	)

	# Specify Compile Features
	target_compile_features(${PLUGIN_NAME} PRIVATE cxx_std_17)

	# Link Libraries 
	TARGET_LINK_LIBRARIES(${PLUGIN_NAME}
		XMLIKIDInterpreter
		XMLExecutionInterpreter
		FileIO
		${Boost_LIBRARIES}
		XercesC::XercesC
		pthread
	)
	
endif()