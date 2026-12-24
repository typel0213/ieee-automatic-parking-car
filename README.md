# IEEE Automatic Parking Car

A Raspberry Pi car follows green tape and parks in a bay marked by two blue stripes on the right. Python uses OpenCV to track the lane and sends steering and turn requests to a C++ controller over TCP port 5050.

<video controls playsinline width="640" src="recordings/parking-20261223-233357/annotated.mp4">
  <a href="recordings/parking-20261223-233357/annotated.mp4"><img src="recordings/parking-20261223-233357/annotated.webp" alt="The car follows the green lane, tracks the second blue stripe, turns right and parks" width="640"></a>
</video>

[Download the annotated run (MP4, 17.5 seconds)](recordings/parking-20261223-233357/annotated.mp4?raw=true)

## How it parks

1. The camera confirms the bay over four frames and tracks the farther blue stripe.
2. Before the blue tape leaves the frame, the car starts tracking the ends of both green lines. Their average position must reach the orange line for two consecutive frames.
3. The controller uses an MPU-6050 gyroscope to turn 90° right, drives forward for 3.5 seconds and stops.

The track needs two visible green endpoints near the bay. If the car loses lane guidance during the approach or the camera stops sending data, the controller stops the motors.

## Build and test

Use a Raspberry Pi with a Camera Module 3, I²C and hardware PWM enabled. Install a C++17 compiler, CMake, pkg-config, libgpiod 2.x development files, Python 3.11+, Picamera2, OpenCV and NumPy.

Run these commands from the repository root. The tests run without driving the motors.

```sh
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
python3 -B -m unittest discover -s camera_code/tests
```

## Live camera preview

This branch includes a browser view of the raw camera, detected lines and parking state. To use it without connecting to the motor controller, run

```sh
python3 camera_code/cam_socket.py --preview-only
```

Open [the preview](http://127.0.0.1:8765/) on the Pi. For laptop access, add `--feed-host <Pi-IP>` and visit `http://<Pi-IP>:8765/` on the same trusted network. The feed has no authentication. Stop the preview with Ctrl+C before starting a drive.

## Run the car

**The car moves as soon as the controller receives a valid lane.** Clear the track, keep the car still during gyro calibration and run each command in a separate terminal on the Pi.

```sh
./build/parkingCar
```

```sh
python3 camera_code/cam_socket.py
```

The demo used 30% drive power. [The controller](src/navigationController.cpp) defaults to 10%. Adjust [`pivot_row`](camera_code/settings.py) to change where the turn starts and [`PARKING_DURATION`](src/main.cpp) to change how long the car drives into the bay. Rebuild after C++ changes.

For a build without the HTTP server, use [main](https://github.com/typel0213/ieee-automatic-parking-car/tree/main).
