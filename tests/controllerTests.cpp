#include "socketController.h"
#include "stateMachine.h"

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using State = stateMachine::states;
using Clock = stateMachine::Clock;
using namespace std::chrono_literals;

static void check(bool ok, const char* reason) {
    if(!ok) {
        throw std::runtime_error(reason);
    }
}

static void testApproach() {
    const auto start = Clock::time_point{};
    stateMachine state;
    StateCondition frame;
    frame.startRequested = frame.systemReady = true;
    state.updateState(frame, start);
    check(state.getState() == State::TRACK_LANE, "ready car must follow lane");
    frame.turnPositionReached = true;
    auto premature = state;
    premature.updateState(frame, start);
    check(premature.getState() == State::ERROR, "turn before confirmation");
    frame.turnPositionReached = false;
    frame.parkingConfirmed = true;
    auto invalid = state;
    invalid.updateState(frame, start);
    check(invalid.getState() == State::ERROR, "missing orientation");

    frame.orientation = -1;
    state.updateState(frame, start);
    check(state.getState() == State::TRACK_PARKING && state.parkingOrientation() == -1,
          "latch orientation on confirmation");
    const auto deadline = start + stateMachine::APPROACH_TIMEOUT;
    state.updateState(frame, deadline - 1ms);
    check(state.getState() == State::TRACK_PARKING, "approach must wait for qualified turn");
    frame.turnPositionReached = true;
    auto expired = state;
    expired.updateState(frame, deadline);
    check(expired.getState() == State::ERROR, "deadline must win over a late turn");

    for(int fault = 0; fault < 4; ++fault) {
        auto failed = state;
        auto bad = frame;
        if(fault == 0) bad.orientation = 1;
        if(fault == 1) bad.parkingConfirmed = false;
        if(fault == 2) bad.timedOut = true;
        if(fault == 3) bad.systemError = true;
        failed.updateState(bad, deadline - 1ms);
        failed.updateState(frame, deadline - 1ms);
        check(failed.getState() == State::ERROR, "approach fault must stay stopped");
    }
    state.updateState(frame, deadline - 1ms);
    check(state.getState() == State::ROTATING, "qualified turn should rotate");
    frame.orientation = 1;
    state.updateState(frame, deadline);
    check(state.parkingOrientation() == -1, "orientation changed during rotation");
    frame.rotationComplete = true;
    state.updateState(frame, deadline);
    check(state.getState() == State::PARKING_GUIDE, "rotation should finish once");
    frame.parkingComplete = true;
    state.updateState(frame, deadline);
    state.updateState(frame, deadline);
    check(state.getState() == State::COMPLETE, "repeated turn must not restart parking");
}

static int connectCamera(socketController& server) {
    int client = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(server.listeningPort());
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    check(connect(client, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "connect");
    return client;
}

static void testSocket() {
    socketController server(0);
    int client = connectCamera(server);
    const auto now = Clock::time_point{};
    auto transmit = [&](const std::string& bytes) {
        check(send(client, bytes.data(), bytes.size(), 0) == static_cast<ssize_t>(bytes.size()), "send");
        server.update(now);
    };
    transmit("1,0,1,1,1?,-1\n");
    check(!server.hasFreshData(now), "malformed flag authorized a turn");
    transmit("1.5,0,1,1,0,-1\nST");
    check(server.getCameraData().parkingConfirmed && server.getCameraData().orientation == -1,
          "six-field confirmation was not parsed");
    check(server.hasFreshData(now), "new frame must be fresh");
    check(!server.hasFreshData(now + socketController::FRAME_TIMEOUT), "stale frame watchdog");
    transmit("OP\n1,0,1,1,1,-1\n");
    check(server.getCameraData().stopRequested, "coalesced turn overrode STOP");
    transmit("1,0,1,1,1,-1\n");
    check(server.getCameraData().stopRequested && !server.hasFreshData(now), "STOP not latched");
    close(client);
}

static void testFaults() {
    for(const std::string bad : {"0,0,1,0,1,-1\n", "0,0,1,1,0,0\n", "0,0,0,1,1,1\n", "STOP\n"}) {
        socketController server(0);
        int client = connectCamera(server);
        check(send(client, bad.data(), bad.size(), 0) == static_cast<ssize_t>(bad.size()), "send");
        close(client);
        server.update();
        check(server.getCameraData().stopRequested, "terminal fault ignored on disconnect");
    }
}

// Optional Python integration peer: print the ephemeral port, exchange actual
// camera messages and state replies, then exit instead of actuating any motors.
static int serve() {
    socketController server(0);
    std::cout << server.listeningPort() << std::endl;
    stateMachine state;
    const auto deadline = Clock::now() + 30s;
    while(Clock::now() < deadline) {
        const bool active = state.getState() != State::IDLE;
        bool wasFresh = server.hasFreshData();
        server.update();
        auto camera = server.getCameraData();
        StateCondition frame;
        frame.systemReady = server.hasFreshData() && camera.laneDetected;
        frame.startRequested = camera.startRequested;
        frame.systemError = camera.stopRequested || (active && (!wasFresh || !frame.systemReady));
        frame.parkingConfirmed = camera.parkingConfirmed;
        frame.orientation = camera.orientation;
        frame.turnPositionReached = camera.turnPositionReached;
        state.updateState(frame);
        server.sendState(state.getState());
        if(state.getState() == State::ROTATING || state.getState() == State::ERROR) {
            return state.getState() == State::ROTATING ? 0 : 1;
        }
        std::this_thread::sleep_for(5ms);
    }
    return 2;
}

int main(int argc, char** argv) {
    if(argc == 2 && std::string(argv[1]) == "--serve") {
        return serve();
    }
    testApproach();
    testSocket();
    testFaults();
}
