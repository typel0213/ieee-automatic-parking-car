#ifndef STATEMACHINE_H
#define STATEMACHINE_H

#include <chrono>

struct StateCondition {
    bool systemReady = false;
    bool startRequested = false;
    bool parkingConfirmed = false;
    int orientation = 0;
    bool turnPositionReached = false;
    bool rotationComplete = false;
    bool parkingComplete = false;
    bool systemError = false;
    bool timedOut = false;
};

class stateMachine {
    public:
        using Clock = std::chrono::steady_clock;
        // Independent backstop if vision keeps sending frames but never decides.
        static constexpr auto APPROACH_TIMEOUT = std::chrono::seconds(12);

        enum class states {
            IDLE,
            ROTATING,
            TRACK_LANE,
            TRACK_PARKING,
            PARKING_GUIDE,
            COMPLETE,
            ERROR
        };
        void updateState(StateCondition drivingState, Clock::time_point now = Clock::now());
        states getState();
        int parkingOrientation() const { return orientation; }
        const char* approachError() const { return approachFailure; }
    private:
        states currentState = states::IDLE;
        int orientation = 0;
        Clock::time_point approachDeadline{};
        const char* approachFailure = "";
};
#endif
