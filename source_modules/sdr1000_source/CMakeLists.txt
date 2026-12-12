cmake_minimum_required(VERSION 3.13)
project(sdr1000_source)

file(GLOB SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)
pkg_check_modules(RTAUDIO REQUIRED rtaudio)

target_include_directories(sdr1000_source PRIVATE "src/" ${LIBUSB_INCLUDE_DIRS} ${RTAUDIO_INCLUDE_DIRS})
target_link_directories(sdr1000_source PRIVATE ${LIBUSB_LIBRARY_DIRS} ${RTAUDIO_LIBRARY_DIRS})
target_link_libraries(sdr1000_source PRIVATE ${LIBUSB_LIBRARIES} ${RTAUDIO_LIBRARIES})
