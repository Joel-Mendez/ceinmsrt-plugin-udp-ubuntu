if(WIN32)


	ADD_EXECUTABLE(testServerPosition testServerPosition.cpp)
	TARGET_LINK_LIBRARIES(testServerPosition pthread)

	ADD_EXECUTABLE(testServerTorqueID testServerTorqueID.cpp)
	TARGET_LINK_LIBRARIES(testServerTorqueID pthread)

	ADD_EXECUTABLE(testServerTorque testServerTorque.cpp)
	TARGET_LINK_LIBRARIES(testServerTorque pthread)

	ADD_EXECUTABLE(testServerFibLen testServerFibLen.cpp)
	TARGET_LINK_LIBRARIES(testServerFibLen pthread)

	ADD_EXECUTABLE(testServerFibVel testServerFibVel.cpp)
	TARGET_LINK_LIBRARIES(testServerFibVel pthread)

	ADD_EXECUTABLE(testServerMusFor testServerMusFor.cpp)
	TARGET_LINK_LIBRARIES(testServerMusFor pthread)
endif()

if(UNIX)
	# Specify plugin name 
	set(PLUGIN_NAME Torque_Position_UDP_Simulink)
	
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
	
	# Executables
	ADD_EXECUTABLE(testUDPPlugin testUDPPlugin.cpp)
	target_compile_features(testUDPPlugin PRIVATE cxx_std_17)
	TARGET_LINK_LIBRARIES(testUDPPlugin ${PLUGIN_NAME})

	ADD_EXECUTABLE(testServerPosition testServerPosition.cpp)
	TARGET_LINK_LIBRARIES(testServerPosition pthread)

endif()