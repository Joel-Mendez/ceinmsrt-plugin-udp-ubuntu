if(UNIX)
	# Specify plugin name 
	set(PLUGIN_NAME Exo_Plugin)
	
	# Source File 
	ADD_LIBRARY(${PLUGIN_NAME} 
		SHARED 
		Exo_Plugin.cpp
		MEP_class.cpp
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