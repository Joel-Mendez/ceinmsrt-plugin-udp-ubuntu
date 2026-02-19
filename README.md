<img src="https://github.com/CEINMS-RT/ceinmsrt-core-cpp/blob/main/logo-ceinms-rt-white-v.png" width="50%" alt="CEINMS-RT logo">

[![PRs Welcome](https://img.shields.io/badge/PRs-welcome-brightgreen.svg)]()

CEINMS-RT [installation](https://ceinms-docs.readthedocs.io/en/latest/Installation%20%5BWindows%5D.html) and [use](https://ceinms-docs.readthedocs.io/en/latest/Tutorial%20%5BWindows%5D%5BUbuntu%5D.html).
Plugin [installation](#installation) and [compilation](https://ceinms-docs.readthedocs.io/en/latest/Compilation%20%5BWindows%5D.html). How to use a [plugin](#how-to-use-it).

# UDP Plugin

Plugin for sending torque from CEINMS-RT and receiving position and torque (from sensor) via UDP.

# Installing CEINMS-RT Plugin
- Working from `jetson-orin-nano` branch. New branch:  `udp_plugin`
- cloning plugin `ceinmsrt-plugin-udp-cpp` repo into corresponding folder `plugin/TorquePositionUDPPlugin`

# Delete and recreate build directory
```sh
rm -rf build
mkdir build
cd build
```

# Run cmake with additional flags
Set `-DCOMPILE_PLUGIN=ON` and `-DCOMPILE_TORQUE_POSITION_UDP_SIMULINK_PLUGIN=ON` (Second flag is dependent on the plugin. Defined in the plugin's cmake file)

Run: `cmake ..   -DUSE_GUI=OFF   -DCOMPILE_PLUGIN=ON  -DCOMPILE_TORQUE_POSITION_UDP_SIMULINK_PLUGIN=ON  -DOpenSim_DIR=~/opensim-core/cmake   -Wno-dev   -DCMAKE_CXX_FLAGS="-std=c++14 -w"   -DCALIBRATION_REFLEX=ON   -DCMAKE_BUILD_TYPE=Debug`

`cmake --build .`

`sudo cmake --install .`

# Run CEINMS-RT
`./bin/Unix/CEINMS -e ./cfg/LowerLimbModel/executionRT.xml -s ./cfg/LowerLimbModel/data/subjectCalibrated.xml -p ./cfg/LowerLimbModel/data/walk36 -g -t 5 -r ./recordings -v 3`

Note: remove -p modifier ... add plugin to `executionRT.xml`. 
