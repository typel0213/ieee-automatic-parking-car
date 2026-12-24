// Non-blocking guidance socket. Keep the newest complete frame, except that
// an explicit STOP must survive every subsequent frame until the car exits.
 
#include "socketController.h"
 
#include <sys/socket.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <unistd.h>
 
#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <chrono>
#include <vector>
 
namespace {
    // These variables are only visible inside this file.
    // (socketController.h doesn't have room for them, so they live here.
    //  This is fine because the program only ever makes ONE socketController.)
    int serverSocket = -1;   // the socket that listens for the camera to connect
    int clientSocket = -1;   // the socket for the connected camera
    std::string streamBuffer; // leftover text that hasn't formed a full line yet
 
    std::chrono::steady_clock::time_point lastDataTime; // when we last got good data
 
    bool hasSentState = false;
    stateMachine::states lastSentState = stateMachine::states::IDLE;
 
    const int MSG_BUFFER_SIZE = 200;
    const size_t MAX_BUFFER_SIZE = 1000;    // stops the buffer growing forever
 
    // Makes a socket non-blocking so recv/accept return immediately
    // instead of waiting for something to happen.
    void setNonBlocking(int fd) {
        int flags = fcntl(fd, F_GETFL, 0);
        if(flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
            throw std::runtime_error(std::string("fcntl() failed: ") + strerror(errno));
        }
    }
 
    // Turns a state into text so it can be sent over the socket
    const char* stateToString(stateMachine::states state) {
        switch(state) {
            case stateMachine::states::IDLE:          return "IDLE";
            case stateMachine::states::ROTATING:      return "ROTATING";
            case stateMachine::states::TRACK_LANE:    return "TRACK_LANE";
            case stateMachine::states::TRACK_PARKING: return "TRACK_PARKING";
            case stateMachine::states::PARKING_GUIDE: return "PARKING_GUIDE";
            case stateMachine::states::COMPLETE:      return "COMPLETE";
            case stateMachine::states::ERROR:         return "ERROR";
        }
        return "UNKNOWN";
    }
 
    // Closes the camera connection and resets everything that came from it.
    void dropClient(bool& connected, bool& receivedData, CameraData& cameraData) {
        if(clientSocket >= 0) {
            close(clientSocket);
            clientSocket = -1;
        }
        streamBuffer.clear();
        hasSentState = false;
        connected = false;
        receivedData = false;
        cameraData = CameraData(); // back to all defaults (nothing detected)
    }
 
    // Reads one line in the format:
    //   offset,angle,laneDetected,parkingConfirmed,qualifiedTurn,orientation
    // Example: "12.5000,0.0000,1,0,0,-1"
    // Returns true if the line was valid and cameraData was updated.
    // Ignore malformed lines; contradictory turn commands latch a stop.
    bool parseLine(const std::string& line, CameraData& cameraData) {
        // Step 1: split the line into pieces at each comma
        std::vector<std::string> fields;
        size_t start = 0;
        size_t commaPos;
        while((commaPos = line.find(',', start)) != std::string::npos) {
            fields.push_back(line.substr(start, commaPos - start));
            start = commaPos + 1;
        }
        fields.push_back(line.substr(start)); // the last piece has no comma after it

        // We expect exactly 6 pieces
        if(fields.size() != 6) {
            return false;
        }

        try {
            // Step 2: turn the text pieces into numbers
            double offset = std::stod(fields[0]);
            double angle = std::stod(fields[1]);
            // Require exact flags. stoi("1?") would incorrectly authorize a turn.
            for(size_t i = 2; i <= 4; ++i) {
                if(fields[i] != "0" && fields[i] != "1") return false;
            }
            bool laneDetected = fields[2] == "1";
            bool parkingConfirmed = fields[3] == "1";
            bool turnReached = fields[4] == "1";
            size_t orientationLength = 0;
            int orientation = std::stoi(fields[5], &orientationLength);

            // Step 3: check that the values make sense
            if(!std::isfinite(offset) || !std::isfinite(angle)) {
                return false; // rejects "nan" and "inf"
            }
            if(orientationLength != fields[5].size() || orientation < -1 || orientation > 1 ||
               (parkingConfirmed && orientation == 0) ||
               (turnReached && (!parkingConfirmed || !laneDetected))) {
                cameraData.stopRequested = true;
                return false;
            }

            // Step 4: everything is valid, so save it
            (void)angle; // CameraData has no angle field yet, so it is unused
            cameraData.pixelOffset = static_cast<int>(std::lround(offset));
            cameraData.laneDetected = laneDetected;
            cameraData.parkingConfirmed = parkingConfirmed;
            cameraData.turnPositionReached = turnReached;
            cameraData.orientation = orientation;

            // A valid message means the camera is running.
            // The camera no longer sends a start request, so every valid
            // message counts as one.
            cameraData.cameraReady = true;
            cameraData.startRequested = true;
            return true;
        }
        catch(const std::exception&) {
            return false; // stod or stoi could not turn the text into a number
        }
    }
}
 
socketController::socketController(std::uint16_t port) {
    // creates the actual socket (tcp)
    serverSocket = socket(AF_INET, SOCK_STREAM, 0);
    if(serverSocket < 0) {
        throw std::runtime_error(std::string("socket() failed: ") + strerror(errno));
    }
 
    // Lets us restart the program right away without "address in use" errors
    int yes = 1;
    setsockopt(serverSocket, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
 
    // Keep remote camera support. The ephemeral test listener is loopback only.
    sockaddr_in service{};
    service.sin_family = AF_INET;
    service.sin_addr.s_addr = htonl(port == 0 ? INADDR_LOOPBACK : INADDR_ANY);
    service.sin_port = htons(port);
 
    if(bind(serverSocket, (sockaddr*)&service, sizeof(service)) < 0) {
        std::string message = std::string("bind() failed: ") + strerror(errno);
        close(serverSocket);
        serverSocket = -1;
        throw std::runtime_error(message);
    }
 
    if(listen(serverSocket, 1) < 0) {
        std::string message = std::string("listen() failed: ") + strerror(errno);
        close(serverSocket);
        serverSocket = -1;
        throw std::runtime_error(message);
    }
 
    // accept() will now return immediately instead of waiting for the camera
    try {
        setNonBlocking(serverSocket);
    }
    catch(...) {
        close(serverSocket);
        serverSocket = -1;
        throw;
    }
}
 
socketController::~socketController() {
    if(clientSocket >= 0) {
        close(clientSocket);
        clientSocket = -1;
    }
    if(serverSocket >= 0) {
        close(serverSocket);
        serverSocket = -1;
    }
    streamBuffer.clear();
    hasSentState = false;
}

std::uint16_t socketController::listeningPort() const {
    sockaddr_in bound{};
    socklen_t length = sizeof(bound);
    if(getsockname(serverSocket, reinterpret_cast<sockaddr*>(&bound), &length) < 0) {
        throw std::runtime_error("could not read camera socket port");
    }
    return ntohs(bound.sin_port);
}
 
CameraData socketController::getCameraData() const {
    return cameraData;
}
 
bool socketController::isConnected() const {
    return connected;
}
 
bool socketController::hasFreshData(Clock::time_point now) const {
    if(!connected || !receivedData || cameraData.stopRequested) {
        return false;
    }
    return now - lastDataTime < FRAME_TIMEOUT;
}
 
void socketController::update(Clock::time_point now) {
    if(cameraData.stopRequested) {
        return;
    }
    // Step 1: if no camera is connected, check if one is trying to connect
    if(!connected) {
        int newClient = accept(serverSocket, nullptr, nullptr);
        if(newClient < 0) {
            return; // nobody is trying to connect right now, that's okay
        }
        try {
            setNonBlocking(newClient);
        }
        catch(...) {
            close(newClient);
            return;
        }
        clientSocket = newClient;
        connected = true;
        receivedData = false;
        streamBuffer.clear();
    }
 
    // Step 2: read everything the camera has sent since the last update()
    char receiveBuffer[MSG_BUFFER_SIZE];
    bool closed = false;
    while(true) {
        ssize_t byteCount = recv(clientSocket, receiveBuffer, MSG_BUFFER_SIZE, 0);
 
        if(byteCount > 0) {
            streamBuffer.append(receiveBuffer, byteCount);
            if(streamBuffer.size() > MAX_BUFFER_SIZE) {
                // Excessive backlog is unsafe even if it includes a valid frame.
                cameraData.stopRequested = true;
                return;
            }
        }
        else if(byteCount == 0) {
            // Check for a final STOP even if the sender closed immediately.
            closed = true;
            break;
        }
        else {
            if(errno == EAGAIN || errno == EWOULDBLOCK) {
                break; // nothing more to read right now
            }
            if(errno == EINTR) {
                continue; // interrupted, just try again
            }
            // Any other error means the connection is broken
            dropClient(connected, receivedData, cameraData);
            return;
        }
    }
 
    // Step 3: STOP has priority over all the frames in this batch.
    size_t newlinePos;
    while((newlinePos = streamBuffer.find('\n')) != std::string::npos) {
        std::string line = streamBuffer.substr(0, newlinePos);
        streamBuffer.erase(0, newlinePos + 1);
 
        // Remove '\r' if the sender used Windows-style line endings
        if(!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
 
        if(line == "STOP") {
            cameraData.stopRequested = true;
            return;
        }
        if(parseLine(line, cameraData)) {
            receivedData = true;
            lastDataTime = now;
        }
        if(cameraData.stopRequested) {
            return;
        }
        // Bad lines are ignored. If they keep coming, hasFreshData() turns
        // false and main.cpp will handle the timeout.
    }
    if(closed) {
        dropClient(connected, receivedData, cameraData);
    }
}
 
void socketController::sendState(stateMachine::states state) {
    if(!connected || clientSocket < 0) {
        return;
    }
 
    // Only send when the state changes, so we don't flood the connection
    if(hasSentState && state == lastSentState) {
        return;
    }
 
    std::string message = std::string("STATE:") + stateToString(state) + "\n";
 
    // MSG_NOSIGNAL stops the program from crashing if the camera disconnected
    ssize_t result = send(clientSocket, message.c_str(), message.size(), MSG_NOSIGNAL);
 
    if(result != static_cast<ssize_t>(message.size())) {
        if(result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            return; // buffer full, try again on the next call
        }
        dropClient(connected, receivedData, cameraData);
        return;
    }
 
    lastSentState = state;
    hasSentState = true;
}
