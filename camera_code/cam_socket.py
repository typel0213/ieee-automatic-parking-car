import lane_and_parking_detection as cam
import socket
import cv2 as cv
import time
# import threading

# Constants
HEADER = 64 # how long the first message sent must be
PORT = 5050 # generic port
SERVER = "insert raspberry pi ip address here"
ADDR = (SERVER, PORT)
FORMAT = 'utf-8'
ORIENTATION = -1 # 90 degrees * -1 = -90 degrees = 90 degrees right 
# DISCONNECT_MSG = "[CAM_DISCONNECT]"
# INITIALIZE_MSG = "[CAM_INITIALIZED]"

# creates a socket that opens camera up to internet connection
# client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
# client.connect(ADDR)

# Attempts to connect to the client
"""
Note: after double checking with claude, claude said:
Use client = socket.create_connection(ADDR, timeout=2) inside of a while loop
because it's more reliable in case connection issues occur
"""
def connect():
    # open socket, start reciever thread
    while True:
        # client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # client.connect(ADDR)
        # Instead, use a loop and create_connection with a timeout
        try:
            client = socket.create_connection(ADDR, timeout=2)
            # set the options for protocol and disable Nagle's algorithm ??
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return client
        except OSError: # If the C++ socket wasn't opened yet, wait 1 second
            print("OSError, waiting for host")
            time.sleep(1)

def detect_lane(frame):
    result = cam.getError(frame)
    if result is None:
        return None, None, False, False, False # for when lane stops being detected
    offset, parkingDetected, turnReached = result
    return offset, 0.0, True, parkingDetected, turnReached
    # offset, angle, laneDetected, parkingDetected, turnReached
    # (offset is how far car is from lane center)

# TODO: update main to use all of the returned stuff from detect_lane()
def main():
    client = connect()
    video = cv.VideoCapture(0) # assume 0 is camera
    while True:
        isTrue, frame = video.read()
        if not isTrue:
            time.sleep(0.01) # for performance reasons if video didn't load
            continue
        offset, angle, laneDetected, parkingDetected, turnReached = detect_lane(frame)
        if offset is None:
            time.sleep(0.01)
            continue
        message = f"{offset:.4f},{angle:.4f},{int(laneDetected)},{int(parkingDetected)},{int(turnReached),{ORIENTATION}}\n" 
        # MIGHT NEED TO PUT THIS IN A TRY/EXCEPT IF THINGS BREAK
        try:
            client.sendall(message.encode()) # use sendall just in case send only sends part of the message
        except (OSError):
            # restarts in case sendall fails
            client.close()
            client = connect() 

if __name__ == "__main__":
    main()


# def close():
#     # close the connection and join the thread
#     pass


# unneeded for now
# def send(msg):
#     message = msg.encode(FORMAT)
#     msg_length = len(message)

#     # message needs to be a specific length to avoid errors, so pad with ' '
#     send_length = str(msg_length).encode(FORMAT)
#     send_length += b' ' * (HEADER - len(send_length))

#     # temp format for now
#     client.send(send_length)
#     client.send(message)

#     # if feedback is needed, this should store the feedback msg from server
#     # feedback = client.recv(2048).decode(FORMAT)
#     # return feedback

# Sends offset,angle to C++ code, where offset is the distance of car to lane
# and angle is the angle between the car and the lane