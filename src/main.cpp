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
#include <string>

int main() {
    try {
        GPIOController gpio;
        motorController motor(gpio);
        gyroController gyro;
        stateMachine state;
        parkingController parking(motor, gyro);
        navigationController navigation(motor, gyro);

        gyro.calibrateGyro();
        // Do not queue approach observations while the car is calibrating.
        socketController socket;
        
        float originalHead = gyro.getHeading();
        float parkingHead = 0.0f;

        int pixel = 0;
        bool previousConnected = false;
        bool previousFresh = false;

        bool parkingStarted = false;
        std::chrono::steady_clock::time_point parkingStartTime;
        std::string errorReason;

        // Straight travel into the bay, starting only after the gyro turn.
        constexpr auto PARKING_DURATION = std::chrono::milliseconds(3500);

        while(state.getState() != stateMachine::states::COMPLETE && state.getState() != stateMachine::states::ERROR) {
            StateCondition conditions;
            gyro.updateHeading();
            // A late frame or a reconnect must not hide a missed watchdog.
            const bool freshBeforeRead = socket.hasFreshData();
            socket.update();
            CameraData cameraData = socket.getCameraData();

            bool connected = socket.isConnected();
            bool freshData = socket.hasFreshData();

            auto currentState = state.getState();

            
            bool active = currentState != stateMachine::states::IDLE;
            bool tracking = currentState == stateMachine::states::TRACK_LANE || currentState == stateMachine::states::TRACK_PARKING;

            auto addErrorReason = [&errorReason](const char* reason) {
                if (!errorReason.empty()) {
                    errorReason += "; ";
                }
                errorReason += reason;
            };

            // Camera information
            pixel = cameraData.pixelOffset;

            // State conditions
            conditions.systemReady = connected && freshData && cameraData.cameraReady && cameraData.laneDetected;

            conditions.startRequested = cameraData.startRequested;

            conditions.parkingConfirmed = cameraData.parkingConfirmed;
            conditions.orientation = cameraData.orientation;
            conditions.turnPositionReached = cameraData.turnPositionReached;

            // Safety checks
            conditions.systemError = cameraData.stopRequested || (active && (!connected || !cameraData.cameraReady));
            if (cameraData.stopRequested) {
                addErrorReason("camera requested STOP or sent inconsistent guidance");
            }
            else if (active && !connected) {
                addErrorReason("camera disconnected");
            }
            else if (active && !cameraData.cameraReady) {
                addErrorReason("camera has not provided valid data");
            }

            conditions.timedOut = active && (!freshBeforeRead || !freshData);
            if (conditions.timedOut && !conditions.systemError) {
                addErrorReason("camera frame watchdog expired");
            }

            if (tracking && !conditions.systemError && !cameraData.laneDetected) {
                conditions.systemError = true;
                addErrorReason("lane not detected while tracking");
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
            if (state.getState() == stateMachine::states::ERROR && errorReason.empty()) {
                addErrorReason(state.approachError());
            }
            
            //Check state machine
            switch(state.getState()) {
                case stateMachine::states::IDLE:
                    motor.stop();
                    break;
                // Keep steering from the current green lane throughout approach.
                case stateMachine::states::TRACK_LANE:
                case stateMachine::states::TRACK_PARKING:
                    if(cameraData.laneDetected) {
                        navigation.realignCar(pixel, originalHead);
                    }
                    else {
                        motor.stop();
                    }
                    break;
                //Begin rotating when parking is aligned
                case stateMachine::states::ROTATING: {
                    parkingController::rotation currentParking = parking.rotateToAngle(90 * state.parkingOrientation());

                    if(currentParking == parkingController::rotation::COMPLETE) {
                        conditions.rotationComplete = true;
                        state.updateState(conditions);
                        parkingHead = gyro.getHeading();
                    }
                    else if (currentParking == parkingController::rotation::FAILED){
                        conditions.timedOut = true;
                        addErrorReason("parking rotation did not reach its target within 5 seconds");
                        state.updateState(conditions);
                    }
                    break;
                }
                case stateMachine::states::PARKING_GUIDE: {
                    if (!parkingStarted) {
                        parkingStartTime = std::chrono::steady_clock::now();
                        parkingStarted = true;
                    }

                    if (std::chrono::steady_clock::now() - parkingStartTime >= PARKING_DURATION) {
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
            if (errorReason.empty()) {
                errorReason = "unspecified state-machine error";
            }
            std::cerr << "System entered ERROR state: " << errorReason << '\n';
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
