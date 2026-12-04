// socketController.cpp
// Updated version of the original file now in unneeded_code/oldLinuxSocketController.cpp
// Changes: had to make it non-blocking so the car could do things while the
// socket was still receiving messages from the camera's socket
//
// What this class does:
//   - Opens a TCP server on port 5050 (the Python camera code connects to it)
//   - Receives lines of text like "offset,angle\n" from cam_socket.py
//   - Stores the newest values in a CameraData struct for main.cpp to read
//   - Sends the current state machine state back to the camera computer
// Class Description: Opens a server on port 5050 that receives messages from
// the camera in the form of "offset,angle\n", and stores it in a struct for
// main to use.
//
// IMPORTANT: update() never waits (it is "non-blocking"). main.cpp calls it
// every 20 ms, so it must check for data and return right away.
 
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
 
    const int PORT = 5050;
    const int MSG_BUFFER_SIZE = 200;
    const int FRESH_DATA_TIMEOUT_MS = 500;  // data older than this is "not fresh"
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
    //   offset,angle,laneDetected,parkingDetected,turnReached,orientation
    // Example: "12.5000,0.0000,1,0,0,-1"
    // Returns true if the line was valid and cameraData was updated.
    // Returns false if the line was malformed, and cameraData is left untouched.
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
            int laneDetected = std::stoi(fields[2]);
            int parkingDetected = std::stoi(fields[3]);
            int turnReached = std::stoi(fields[4]);
            int orientation = std::stoi(fields[5]);

            // Step 3: check that the values make sense
            if(!std::isfinite(offset) || !std::isfinite(angle)) {
                return false; // rejects "nan" and "inf"
            }
            if((laneDetected != 0 && laneDetected != 1) ||
               (parkingDetected != 0 && parkingDetected != 1) ||
               (turnReached != 0 && turnReached != 1)) {
                return false; // these three must be 0 or 1
            }
            if(orientation < -1 || orientation > 1) {
                return false; // must be -1, 0, or 1
            }

            // Step 4: everything is valid, so save it
            (void)angle; // CameraData has no angle field yet, so it is unused
            cameraData.pixelOffset = static_cast<int>(std::lround(offset));
            cameraData.laneDetected = (laneDetected == 1);
            cameraData.parkingDetected = (parkingDetected == 1);
            cameraData.turnPositionReached = (turnReached == 1);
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
 
socketController::socketController() {
    // creates the actual socket (tcp)
    serverSocket = socket(AF_INET, SOCK_STREAM, 0);
    if(serverSocket < 0) {
        throw std::runtime_error(std::string("socket() failed: ") + strerror(errno));
    }
 
    // Lets us restart the program right away without "address in use" errors
    int yes = 1;
    setsockopt(serverSocket, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
 
    // Listen on every network interface so the camera computer can reach the Pi.
    // (127.0.0.1 would only allow connections from the Pi itself.)
    sockaddr_in service{};
    service.sin_family = AF_INET;
    service.sin_addr.s_addr = htonl(INADDR_ANY);
    service.sin_port = htons(PORT);
 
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
}
 
CameraData socketController::getCameraData() const {
    return cameraData;
}
 
bool socketController::isConnected() const {
    return connected;
}
 
bool socketController::hasFreshData() const {
    if(!connected || !receivedData) {
        return false;
    }
    auto age = std::chrono::steady_clock::now() - lastDataTime;
    return age < std::chrono::milliseconds(FRESH_DATA_TIMEOUT_MS);
}
 
void socketController::update() {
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
    while(true) {
        ssize_t byteCount = recv(clientSocket, receiveBuffer, MSG_BUFFER_SIZE, 0);
 
        if(byteCount > 0) {
            streamBuffer.append(receiveBuffer, byteCount);
        }
        else if(byteCount == 0) {
            // The camera closed the connection
            dropClient(connected, receivedData, cameraData);
            return;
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
 
    // Step 3: split the text into lines. Each line is one "offset,angle" message.
    size_t newlinePos;
    while((newlinePos = streamBuffer.find('\n')) != std::string::npos) {
        std::string line = streamBuffer.substr(0, newlinePos);
        streamBuffer.erase(0, newlinePos + 1);
 
        // Remove '\r' if the sender used Windows-style line endings
        if(!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
 
        if(parseLine(line, cameraData)) {
            receivedData = true;
            lastDataTime = std::chrono::steady_clock::now();
        }
        // Bad lines are ignored. If they keep coming, hasFreshData() turns
        // false and main.cpp will handle the timeout.
    }
 
    // If the camera sends junk with no newline, don't let the buffer grow forever
    if(streamBuffer.size() > MAX_BUFFER_SIZE) {
        streamBuffer.clear();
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
 
    if(result < 0) {
        if(errno == EAGAIN || errno == EWOULDBLOCK) {
            return; // buffer full, try again on the next call
        }
        dropClient(connected, receivedData, cameraData);
        return;
    }
 
    lastSentState = state;
    hasSentState = true;
}
 