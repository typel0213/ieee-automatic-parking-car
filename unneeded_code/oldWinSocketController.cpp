// g++ oldWinSocketController.cpp -o socketController -lws2_32
// NOTE: THE #include's CHANGE FROM WINDOWS --> RASPBERRY PI, AND THE ENTIRE
// WINSOCK DLL SEARCHING IS NOT NEEDED
// === comment out everything in either windows or linux includes
// ---- Windows #includes -----------
#include <winsock2.h>
#include <ws2tcpip.h>
#include "iostream"
#include <string>
#include <stdexcept>
// ---- End of Windows #includes ----
// ---- Linux and Raspberry Pi #includes ----
// #include <sys/socket.h>
// #include <netinet/in.h>
// #include <arpa/inet.h>
// #include <unistd.h>
// #include <cerrno>
// #include <cstring>
// #include <iostream>
// #include <string>
// #include <stdexcept>


using namespace std;

const int MSG_BUFFER_SIZE = 200;

int main(int argc, char* argv[]) {
    SOCKET serverSocket, acceptSocket;
    int port = 5050;

    // ----WINDOWS EXCLUSIVE CODE----
    WSADATA wsaData;
    int wsaerr;
    WORD wVersionRequested = MAKEWORD(2, 2);
    wsaerr = WSAStartup(wVersionRequested, &wsaData);
    if(wsaerr != 0) {
        cout<<"The Winsock dll was not found"<<endl;
        return 0;
    }
    else {
        cout<<"The Winsock dll was found"<<endl;
        cout<<"The status: "<<wsaData.szSystemStatus<<endl;
    }
    // ---WINDOWS EXCLUSIVE CODE----

    serverSocket = INVALID_SOCKET;
    serverSocket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if(serverSocket == INVALID_SOCKET) {
        cout<<"Error at socket(): "<< WSAGetLastError() << endl;
        WSACleanup();
        return 0;
    }
    else {
        cout<<"Socket is okay"<<endl;
    }

    sockaddr_in service;
    service.sin_family = AF_INET;
    InetPtonA(AF_INET, "127.0.0.1", &service.sin_addr.s_addr);
    service.sin_port = htons(port);
    
    service.sin_port = htons(port);
    if(bind(serverSocket, (SOCKADDR*)&service, sizeof(service)) == SOCKET_ERROR) {
        cout<<"bind() failed: "<< WSAGetLastError() << endl;
        closesocket(serverSocket);
        WSACleanup();
        return 0;
    }
    else {
        cout<<"bind okay"<<endl;
    }

    if(listen(serverSocket, 1) == SOCKET_ERROR) {
        cout<<"listen(): Error listening on socket: "<< WSAGetLastError() << endl;
    }
    else {
        cout<<"listen() is okay, waiting for accept()"<<endl;
    }

    acceptSocket = accept(serverSocket, NULL, NULL);
    if(acceptSocket == INVALID_SOCKET) {
        cout<<"accept() failed: "<<WSAGetLastError()<<endl;
        WSACleanup();
        return -1;
    }
    cout<<"Accepted connection"<<endl;

    char receiveBuffer[MSG_BUFFER_SIZE];
    string streamBuffer;

    while(true) {
        // puts msg into receiveBuffer accepting a certain amount of characters at a time
        int byteCount = recv(acceptSocket, receiveBuffer, MSG_BUFFER_SIZE - 1, 0);
        if(byteCount > 0) {
            // if byteCount was a positive number (meaning receiveBuffer was added to)
            receiveBuffer[byteCount] = '\0';
            streamBuffer.append(receiveBuffer, byteCount);
            
// --------------------- formatting received msg to doubles start -------------
            size_t newlinePos;
            while((newlinePos = streamBuffer.find('\n')) != string::npos) {
                // newlinePos = position of \name
                // for reference: string::npos is often what's returned when std functions fail
                string line = streamBuffer.substr(0, newlinePos);
                streamBuffer.erase(0, newlinePos + 1);
                // line is equal to "offset,angle", and the streamBuffer gets
                // rid of the text that became line

                if(!(line.empty()) && line.back() == '\r') {
                    // if line is not empty and the last char of line is '\r' (ASCII carriage return)
                    line.pop_back(); // gets rid of the '\r' 
                }

                size_t commaPos = line.find(',');
                if(commaPos != string::npos) {
                    // if commaPos was found and not error value
                    try { // needed help to understand C++ try/catch
                        double offset = stod(line.substr(0, commaPos));
                        double angle = stod(line.substr(commaPos + 1));
                        printf("Offset: %f, Angle: %f\n", offset, angle);
                    }
                    catch(const exception&) {
                        cout<<"Issue with message captured in line"<<endl;
                    }
                }
                else {
                    cout<<"Error with format of offset,angle sent by cam socket"<<endl;
                }
// ------------------------ formatting received msg to doubles end ------------
            }
        }
        else if(byteCount == 0) {
            cout<<"Client disconnected"<<endl;
            break;
        }
        else {
            cout<<"recv() failed: "<< WSAGetLastError() <<endl;
            break;
        }

    }
// ------------------ one time message code start -----------------------------
    // int byteCount = recv(acceptSocket, receiveBuffer, 200, 0); // 200 elements, 0 flags
    // if(byteCount < 0) {
    //     printf("Client: error %ld.\n", WSAGetLastError());
    //     return 0;
    // }
    // else {
    //     printf("Received Data: %s \n", receiveBuffer);
    // }

    // char confirmation[200] = "Message Received";
    // byteCount = send(acceptSocket, confirmation, 200, 0);
    // if(byteCount > 0) {
    //     printf("Message Sent to client %s.\n", byteCount);
    // }
    // else {
    //     printf("not sent\n");
    //     WSACleanup();
    // }

// ------------------ one time message code end --------------------------------

    system("pause");
    closesocket(serverSocket);
    closesocket(acceptSocket);
    WSACleanup();

    return 0;
}