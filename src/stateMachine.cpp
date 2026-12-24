#include "stateMachine.h"

void stateMachine::updateState(StateCondition drivingState, Clock::time_point now) {
    if(drivingState.systemError || drivingState.timedOut) {
        currentState = states::ERROR;
        return;
    }

    switch(currentState) {
        case states::IDLE:
            if(drivingState.systemReady && drivingState.startRequested) {
                currentState = states::TRACK_LANE;
            }
            break;
        case states::TRACK_LANE:
            if(drivingState.turnPositionReached) {
                approachFailure = "turn requested before entering the parking approach";
                currentState = states::ERROR;
            }
            else if(drivingState.parkingConfirmed) {
                if(drivingState.orientation != -1 && drivingState.orientation != 1) {
                    approachFailure = "invalid parking orientation at confirmation";
                    currentState = states::ERROR;
                    break;
                }
                orientation = drivingState.orientation;
                approachDeadline = now + APPROACH_TIMEOUT;
                currentState = states::TRACK_PARKING;
            }
            break;
        case states::TRACK_PARKING:
            // Confirmation is remembered by vision; loss of the blue pixels
            // alone must never clear it, restart this deadline, or cause a turn.
            if(now >= approachDeadline) {
                approachFailure = "parking approach timed out";
                currentState = states::ERROR;
            }
            else if(!drivingState.parkingConfirmed || drivingState.orientation != orientation) {
                approachFailure = "parking confirmation lost or orientation changed";
                currentState = states::ERROR;
            }
            else if(drivingState.turnPositionReached) {
                currentState = states::ROTATING;
            }
            break;
        case states::PARKING_GUIDE:
            if(drivingState.parkingComplete) {
                currentState = states::COMPLETE;
            }
            break;
        case states::ROTATING:
            if(drivingState.rotationComplete) {
                currentState = states::PARKING_GUIDE;
            }
            break;
        case states::COMPLETE:
            
            break;
        default:
            break;
    }
}

stateMachine::states stateMachine::getState() {
    return currentState;
}
