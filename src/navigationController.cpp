#include "navigationController.h"
#include "motorController.h"
#include "gyroController.h"
#include "stateMachine.h"

#include <iostream>
#include <thread>
#include <chrono>
#include <cmath>
#include <algorithm>

navigationController::navigationController(motorController& motorControl, gyroController& gyroControl) 
: motor(motorControl), gyro(gyroControl){

}

void navigationController::realignCar(int pixel, float desiredHeading) {
    constexpr float steeringSpeed = 10.0f;
    constexpr float maxCorrection = 5.0f;

    float currentHeading = gyro.getHeading();

    if(std::abs(pixel) < 10 && (std::abs(desiredHeading - currentHeading) < 3.0f)) {
        motor.forward(steeringSpeed);
        return;
    }

    float requestedCorrection =
        pixel * 0.05f + (currentHeading - desiredHeading) * 0.2f;
    float correction = std::clamp(requestedCorrection, -maxCorrection, maxCorrection);
    motor.steer(steeringSpeed, correction);
    
}