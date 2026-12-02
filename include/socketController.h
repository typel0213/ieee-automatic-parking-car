#ifndef SOCKETCONTROLLER_H
#define SOCKETCONTROLLER_H

#include <chrono>
#include <string>

#include "stateMachine.h"

struct CameraData {
    bool cameraReady = false;
    bool startRequested = false;
    bool laneDetected = false;
    bool parkingDetected = false;
    bool turnPositionReached = false;

    int pixelOffset = 0;
    int orientation = 0;

    stateMachine::states guidanceState = stateMachine::states::IDLE;
};

class socketController {
    public:
        socketController();
        ~socketController();
        CameraData getCameraData() const;
        socketController(const socketController&) = delete;
        socketController& operator=(const socketController&) = delete;

        void update();

        bool isConnected() const;
        bool hasFreshData() const;
        void sendState(stateMachine::states state);

    private:

        CameraData cameraData;

        bool connected = false;
        bool receivedData = false;
};

#endif