RPLIDAR_SDK ?= $(HOME)/rplidar_sdk
SDK_LIBRARY = $(RPLIDAR_SDK)/output/Linux/Release/libsl_lidar_sdk.a

lidar_capture: lidar_capture.cpp lidar_boundary.h lidar_motor.h $(SDK_LIBRARY)
	$(CXX) -std=c++17 -O2 -Wall -Wextra -isystem $(RPLIDAR_SDK)/sdk/include $< $(SDK_LIBRARY) -lpthread -o $@
