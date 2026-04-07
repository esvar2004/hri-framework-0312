cmake_minimum_required(VERSION 3.5)
project(orbslam3_python)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
find_package(OpenCV 4 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED)
find_package(pybind11 REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)

# ORB-SLAM3 paths
set(ORB_SLAM3_ROOT /root/ORB_SLAM3)
include_directories(
    ${ORB_SLAM3_ROOT}
    ${ORB_SLAM3_ROOT}/include
    ${ORB_SLAM3_ROOT}/include/CameraModels
    ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
    ${EIGEN3_INCLUDE_DIR}
    ${Pangolin_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

# ORB-SLAM3 libraries
set(ORB_SLAM3_LIBS
    ${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so
    ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib/libDBoW2.so
    ${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib/libg2o.so
)

# Create Python module
pybind11_add_module(orbslam3 orbslam3_python.cpp)

# Link libraries
target_link_libraries(orbslam3 PRIVATE
    ${ORB_SLAM3_LIBS}
    ${OpenCV_LIBS}
    ${EIGEN3_LIBS}
    ${Pangolin_LIBRARIES}
    -lboost_system
    -lpthread
)

# Install to Python site-packages
install(TARGETS orbslam3
    LIBRARY DESTINATION ${Python3_SITELIB}
)
