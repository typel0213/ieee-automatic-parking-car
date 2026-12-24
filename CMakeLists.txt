cmake_minimum_required(VERSION 3.16)

project(AutomaticParkingCar LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)

pkg_check_modules(GPIOD REQUIRED IMPORTED_TARGET libgpiod)

add_executable(parkingCar
    src/main.cpp
    src/GPIOController.cpp
    src/motorController.cpp
    src/gyroController.cpp
    src/navigationController.cpp
    src/parkingController.cpp
    src/stateMachine.cpp
    src/socketController.cpp
)

target_include_directories(parkingCar PRIVATE include)

target_link_libraries(parkingCar PRIVATE
    PkgConfig::GPIOD
    Threads::Threads
)
