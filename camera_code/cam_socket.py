from picamera2 import Picamera2
import lane_and_parking_detection as cam
import socket
import cv2 as cv
import time
# import threading

# Constants
HEADER = 64 # how long the first message sent must be
PORT = 5050 # generic port
SERVER = "127.0.0.1"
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
        print("Lane not detected", flush=True)
        return 0.0, 0.0, False, False, False # for when lane stops being detected
    offset, parkingDetected, turnReached = result
    print(
        f"Offset: {offset}, Lane: True, "
        f"Parking: {parkingDetected}, Turn: {turnReached}",
        flush=True)
    return offset, 0.0, True, parkingDetected, turnReached
    # offset, angle, laneDetected, parkingDetected, turnReached
    # (offset is how far car is from lane center)

def main():
    client = None
    video = Picamera2()

    try:
        config = video.create_video_configuration(
            main={"size": (640, 480), "format": "RGB888"}
        )

        video.configure(config)
        video.start()

        time.sleep(1)

        print("Camera initialized", flush=True)

        client = connect()

        print("Connected to C++ server", flush=True)
        while True:
            frame = video.capture_array()

            offset, angle, laneDetected, parkingDetected, turnReached = detect_lane(frame)

            message = (
                f"{offset:.4f},{angle:.4f},"
                f"{int(laneDetected)},{int(parkingDetected)},"
                f"{int(turnReached)},{ORIENTATION}\n"
            )

            try:
                client.sendall(message.encode(FORMAT))
                print(f"Sent: {message.strip()}", flush=True)

            except OSError:
                client.close()
                client = connect()

    except KeyboardInterrupt:
        print("\nStopping camera...", flush=True)

    finally:
        if client is not None:
            client.close()
        video.close()
        print("Camera and socket closed", flush=True)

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