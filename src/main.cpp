#include "GPIOController.h"
#include "gyroController.h"
#include "motorController.h"
#include "parkingController.h"
#include "navigationController.h"
#include "socketController.h"
#include "stateMachine.h"

#include <iostream>
#include <thread>
#include <chrono>
#include <exception>
#include <array>
#include <cstddef>

// 12/03/26 change: commented out the guidanceState conditions to see if it
// works without needing to update the python socket to receive 

int main() {
    try {
        GPIOController gpio;
        motorController motor(gpio);
        gyroController gyro;
        socketController socket;
        stateMachine state;
        parkingController parking(motor, gyro);
        navigationController navigation(motor, gyro);

        gyro.calibrateGyro();
        
        float originalHead = gyro.getHeading();
        float parkingHead = 0.0f;

        int pixel = 0;
        int orientation = 0;
        bool previousConnected = false;
        bool previousFresh = false;

        bool parkingStarted = false;
        std::chrono::steady_clock::time_point parkingStartTime;

        constexpr int PARKING_DURATION = 1500; // milliseconds

        while(state.getState() != stateMachine::states::COMPLETE && state.getState() != stateMachine::states::ERROR) {
            StateCondition conditions;
            gyro.updateHeading();
            //Get cameraInfo
            //int pixel = pixeloffset from socket
            //int orientation = -1 or 1 from socket
            //Check for errors
            
            socket.update();
            CameraData cameraData = socket.getCameraData();

            bool connected = socket.isConnected();
            bool freshData = socket.hasFreshData();

            auto currentState = state.getState();

            
            bool active = currentState != stateMachine::states::IDLE;
            bool tracking = currentState == stateMachine::states::TRACK_LANE || currentState == stateMachine::states::TRACK_PARKING;

            // Camera information
            pixel = cameraData.pixelOffset;

            // State conditions
            conditions.systemReady = connected && freshData && cameraData.cameraReady && cameraData.laneDetected;

            conditions.startRequested = cameraData.startRequested;

            // conditions.parkingDetected = cameraData.parkingDetected && cameraData.guidanceState == currentState;
            conditions.parkingDetected = cameraData.parkingDetected;

            // conditions.turnPositionReached = cameraData.turnPositionReached && cameraData.guidanceState == currentState;
            conditions.turnPositionReached = cameraData.turnPositionReached;

            // Safety checks
            conditions.systemError = active && (!connected || !cameraData.cameraReady);

            conditions.timedOut = active && !freshData;

            // if (tracking && cameraData.guidanceState == currentState && !cameraData.laneDetected) {
            if (tracking && !cameraData.laneDetected) {
                conditions.systemError = true;
            }

            // Save orientation before rotating
            if (currentState == stateMachine::states::TRACK_PARKING && conditions.turnPositionReached) {

                if (cameraData.orientation == 1 ||
                    cameraData.orientation == -1) {

                    orientation = cameraData.orientation;
                }
                else {
                    conditions.systemError = true;
                }
            }
            
            if (connected != previousConnected) {
                std::cerr << (connected ? "Camera connected" : "Camera disconnected") << std::endl;
                previousConnected = connected;
            }

            if (freshData != previousFresh) {
                std::cerr << (freshData ? "Camera data fresh" : "Camera data not fresh") << std::endl;
                previousFresh = freshData;
            }
            state.updateState(conditions);
            
            //Check state machine
            switch(state.getState()) {
                case stateMachine::states::IDLE:
                    motor.stop();
                    break;
                    //Track and stay within middle of lane
                case stateMachine::states::TRACK_LANE:
                    // if(cameraData.guidanceState == stateMachine::states::TRACK_LANE && cameraData.laneDetected) {
                    if(cameraData.laneDetected) {
                        navigation.realignCar(pixel, originalHead);
                    }
                    else {
                        motor.stop();
                    }
                    break;
                //Track for parking
                case stateMachine::states::TRACK_PARKING:
                    // if(cameraData.guidanceState == stateMachine::states::TRACK_PARKING && cameraData.laneDetected) {
                    if(cameraData.laneDetected) {
                        navigation.realignCar(pixel, originalHead);
                    }
                    else {
                        motor.stop();
                    }
                    break;
                //Begin rotating when parking is aligned
                case stateMachine::states::ROTATING: {
                    parkingController::rotation currentParking = parking.rotateToAngle(90 * orientation);

                    if(currentParking == parkingController::rotation::COMPLETE) {
                        conditions.rotationComplete = true;
                        state.updateState(conditions);
                        parkingHead = gyro.getHeading();
                    }
                    else if (currentParking == parkingController::rotation::FAILED){
                        conditions.timedOut = true;
                        state.updateState(conditions);
                    }
                    break;
                }
                case stateMachine::states::PARKING_GUIDE: {
                    if (!parkingStarted) {
                        parkingStartTime = std::chrono::steady_clock::now();
                        parkingStarted = true;
                    }

                    auto elapsed = std::chrono::duration_cast<
                        std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - parkingStartTime
                        ).count();

                    if (elapsed >= PARKING_DURATION) {
                        motor.stop();
                        conditions.parkingComplete = true;
                        state.updateState(conditions);
                    }
                    else {
                        navigation.realignCar(0, parkingHead);
                    }
                    break;
                }
                case stateMachine::states::COMPLETE:
                    motor.stop();
                    break;
                case stateMachine::states::ERROR:
                    motor.stop();
                    break;
            }
            socket.sendState(state.getState());
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        motor.stop();

        if (state.getState() == stateMachine::states::ERROR) {
            std::cerr << "System entered ERROR state\n";
            return 1;
        }

        std::cout << "Parking completed successfully\n";
    }
    catch(const std::exception& e) {
        std::cerr << "System error: " << e.what() << '\n';
        return -1;
    }
    return 0;
}