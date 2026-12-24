#ifndef SOCKETCONTROLLER_H
#define SOCKETCONTROLLER_H

#include <chrono>
#include <cstdint>
#include <string>

#include "stateMachine.h"

struct CameraData {
    bool cameraReady = false;
    bool startRequested = false;
    bool laneDetected = false;
    bool parkingConfirmed = false;
    bool turnPositionReached = false;
    bool stopRequested = false;

    int pixelOffset = 0;
    int orientation = 0;

    stateMachine::states guidanceState = stateMachine::states::IDLE;
};

class socketController {
    public:
        using Clock = std::chrono::steady_clock;
        static constexpr auto FRAME_TIMEOUT = std::chrono::milliseconds(500);

        explicit socketController(std::uint16_t port = 5050);
        ~socketController();
        std::uint16_t listeningPort() const;
        CameraData getCameraData() const;
        socketController(const socketController&) = delete;
        socketController& operator=(const socketController&) = delete;

        void update(Clock::time_point now = Clock::now());

        bool isConnected() const;
        bool hasFreshData(Clock::time_point now = Clock::now()) const;
        void sendState(stateMachine::states state);

    private:

        CameraData cameraData;

        bool connected = false;
        bool receivedData = false;
};

#endif
