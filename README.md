[README.md](https://github.com/user-attachments/files/35542946/README.md)
# Delivery Bot

**A PIN-secured, line-following delivery robot built on the ESP32-S3, controlled from a phone over its own Wi-Fi network.**

![Platform](https://img.shields.io/badge/platform-ESP32--S3-blue)
![Framework](https://img.shields.io/badge/framework-ESP--IDF-red)
![Build](https://img.shields.io/badge/build-PlatformIO-orange)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-green)
![Language](https://img.shields.io/badge/language-C%2B%2B-00599C)
![Status](https://img.shields.io/badge/status-prototype-yellow)

The robot creates its own Wi-Fi access point and serves a mobile-friendly control page. From the page you can drive it by hand, send it along a taped line to one of three delivery locations, get notified when it stops for an obstacle or reaches its destination, and unlock its compartment with a one-time PIN. After the recipient collects the parcel, the robot drives its recorded path backwards to where it started.

---

## Table of contents

- [Features](#features)
- [How it works](#how-it-works)
- [Hardware](#hardware)
- [Project structure](#project-structure)
- [Getting started](#getting-started)
- [Using the robot](#using-the-robot)
- [Web API](#web-api)
- [Configuration and tuning](#configuration-and-tuning)
- [Calibration checklist](#calibration-checklist)
- [Troubleshooting](#troubleshooting)
- [Known limitations](#known-limitations)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## Features

- **Two drive modes** - manual driving with a touch d-pad, or autonomous line following.
- **Three delivery locations** - at the junction the robot goes **straight (A)**, **right (B)** or **left (C)**, depending on the location picked on the web page.
- **Obstacle interrupt** - an obstacle in front stops the robot immediately and sends a notification to the web app. **Play** continues the journey, **Stop** pauses it.
- **Destination notification** - when the line ends the robot stops and the web app shows that the destination has been reached.
- **PIN-protected compartment** - placing an order generates a random 4-digit PIN. The servo lock opens only for the correct PIN, stays open for a set time, then closes.
- **Automatic return trip** - every movement is logged, and after a delivery the robot replays the log in reverse to drive back to its starting point.
- **Self-hosted web UI** - no internet or app needed. The robot is its own Wi-Fi access point and serves a responsive control page with a power button, mode switch, live status and notifications.
- **Thread-safe design** - sensor tasks, the control task and the web server share one mutex-protected state, so the HTTP server never blocks the control loop.

---

## How it works

### Architecture

Four FreeRTOS tasks plus the HTTP server cooperate through a shared, mutex-protected state.

```mermaid
flowchart LR
    subgraph Sensors
        IR[IR line sensors] --> LT[line_sensor_task]
        US[4 x ultrasonic] --> UT[ultrasonic_task]
    end
    LT --> ST[(Bot_state)]
    UT --> ST
    ST --> CT[control_task]
    WEB[Web server] <--> ST
    CT --> MOT[L298N motors]
    CT --> LOG[Movement log]
    WEB --> SRV[Servo unlock task]
    SRV --> LOG
```

| Task | Priority | Role |
|---|---|---|
| `control_task` | 5 | Reads the shared state every 10 ms, runs manual mode or the line-following navigator, drives the motors and records every movement. |
| `ultrasonic_task` | 4 | Reads the four HC-SR04 sensors one after another. Each reading is the median of three pings and implausible values are rejected. |
| `line_sensor_task` | 4 | Samples the three analog IR sensors and publishes raw values. |
| `debug_task` | 3 | Prints sensor readings to the serial monitor for calibration. |
| HTTP server | - | Serves the page and the REST-style endpoints, and polls status once a second. |

### The track

Line following assumes a black line on a light floor with a **junction marked by a black bar across the track**. The junction is detected when both outer IR sensors see black.

```
            A  (straight)
                 |
   C (left) -----+----- B (right)
                 |
               start
```

### Line-following navigator

The navigator runs inside `control_task`. Steering uses differential wheel speeds, so the robot keeps moving forward while it corrects: it never stops and spins on the spot.

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> FollowToJunction: location picked
    FollowToJunction --> RollOntoJunction: bar seen
    RollOntoJunction --> TurnAtJunction: B or C
    RollOntoJunction --> FollowToDestination: A
    TurnAtJunction --> FollowToDestination: branch found
    FollowToJunction --> Paused: obstacle or Stop
    FollowToDestination --> Paused: obstacle or Stop
    Paused --> FollowToJunction: Play before the junction
    Paused --> FollowToDestination: Play after the junction
    FollowToJunction --> Arrived: line ends
    FollowToDestination --> Arrived: line ends or bar
    Arrived --> [*]
```

| IR sensors see | Robot does |
|---|---|
| Middle only | Drives straight |
| Left + middle | Small steer left |
| Middle + right | Small steer right |
| Left only | Big steer left |
| Right only | Big steer right |
| All three | Keeps straight (wide line or bar) |
| None for 0.2 s | Stops and reports **destination reached** |

### Delivery flow

1. The user places an order on the web page and receives a 4-digit PIN.
2. In line-follow mode the user picks location **A**, **B** or **C**.
3. The robot follows the line, takes the matching route at the junction and stops at the end of the line. The web page shows **Destination reached**.
4. The recipient enters the PIN. If it is correct, the servo opens the compartment for the configured hold time (`UNLOCK_HOLD_MS`) and then closes it.
5. The robot replays its movement log in reverse to return to its starting point and switches back to manual mode.

---

## Hardware

### Bill of materials

| Part | Qty | Notes |
|---|---|---|
| ESP32-S3 development board | 1 | Any board with enough free GPIOs (see the pin warning below) |
| L298N dual H-bridge motor driver | 1 | Drives both wheels |
| DC gear motors with wheels and chassis | 2 | Two-wheel differential drive with a caster |
| Analog IR reflectance line sensors | 3 | Left, centre and right |
| HC-SR04 ultrasonic sensors | 4 | Front-left, front-centre, front-right and rear |
| Servo motor | 1 | Compartment lock (270 degree range configured) |
| Battery pack | 1 | Powers the motors; see notes |
| Resistors for the echo voltage dividers | 4 pairs | HC-SR04 echo is 5 V, GPIO inputs are 3.3 V |

### Wiring

Pins are defined in [`Bot_config.h`](src/Bot_config.h). The defaults are:

| Function | Signal | GPIO |
|---|---|---|
| L298N | ENA (left motor PWM) | 14 |
| L298N | ENB (right motor PWM) | 9 |
| L298N | IN1 / IN2 (left motor) | 13 / 12 |
| L298N | IN3 / IN4 (right motor) | 11 / 10 |
| Ultrasonic front-left | TRIG / ECHO | 35 / 36 |
| Ultrasonic front-centre | TRIG / ECHO | 1 / 2 |
| Ultrasonic front-right | TRIG / ECHO | 16 / 15 |
| Ultrasonic rear | TRIG / ECHO | 37 / 38 |
| IR sensors | left / centre / right | 7 / 5 / 6 |
| Servo | signal | 8 |

### Hardware notes

- **Echo pins are 3.3 V only.** Put a voltage divider (for example 1 k and 2 k) on each HC-SR04 echo line.
- **GPIO 35, 36 and 37 are reserved for octal PSRAM** on ESP32-S3 modules that have 8 MB PSRAM (N8R8, N16R8). On those modules they cannot be used as normal GPIOs, so move the affected sensors to free pins in `Bot_config.h`.
- **Share grounds** between the battery, the L298N and the ESP32.
- **Power the motors from the battery, not from the USB port.** The L298N drops about 2 V, so a low battery noticeably reduces motor power.
- Motor PWM is 8-bit (0 to 255) at 5 kHz. Speed values above 255 are clamped.

---

## Project structure

```
delivery-bot/
├── platformio.ini
├── README.md
└── src/
    ├── CMakeLists.txt      # lists the sources below
    ├── main.cpp            # app_main: init, create tasks
    ├── Bot_config.h        # pins, speeds, thresholds, Wi-Fi settings
    ├── Bot_state.h/.cpp    # mutex-protected shared state
    ├── IR.h/.cpp           # line_sensor_task, read_line_pattern()
    ├── Ultrasonic.h/.cpp   # ultrasonic_task, median filtering
    ├── motor.h/.cpp        # L298N driver (LEDC PWM)
    ├── movement.h/.cpp     # movement log and reverse replay
    ├── servo.h/.cpp        # lock servo and timed unlock task
    ├── Task.h/.cpp         # control_task, manual mode, line-following navigator
    ├── web_server.h/.cpp   # Wi-Fi access point, HTTP server, web page
    └── readings.h/.cpp     # debug_task (serial readings)
```

---

## Getting started

### Prerequisites

- [Visual Studio Code](https://code.visualstudio.com/) with the [PlatformIO IDE](https://platformio.org/install/ide?install=vscode) extension (or PlatformIO Core)
- An ESP32-S3 board and a USB cable

### Build and flash

```bash
git clone https://github.com/<your-username>/<repo-name>.git
cd <repo-name>
pio run                 # build
pio run -t upload       # flash the board
pio device monitor      # serial monitor, 115200 baud
```

`platformio.ini`:

```ini
[env:esp32-s3-devkitc-1]
platform = espressif32
board = esp32-s3-devkitc-1
framework = espidf
monitor_speed = 115200
```

Every source file must be listed in `src/CMakeLists.txt`. An example (adjust it to your files):

```cmake
idf_component_register(
    SRCS "main.cpp" "Bot_state.cpp" "IR.cpp" "Ultrasonic.cpp" "motor.cpp"
         "movement.cpp" "servo.cpp" "Task.cpp" "web_server.cpp" "readings.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_timer esp_rom esp_wifi esp_event esp_netif
                  esp_http_server nvs_flash
)
```

> **Important:** keep the project in a folder whose full path has **no spaces**. ESP-IDF refuses to build otherwise.

### Before you deploy

Change the Wi-Fi name and password in `Bot_config.h` (`WIFI_AP_SSID`, `WIFI_AP_PASS`). The web interface has no login, so anyone who can join the network can control the robot.

---

## Using the robot

1. Power the robot and join its Wi-Fi network from your phone.
2. Open **http://192.168.4.1** in a browser.
3. Press the round **power** button so it shows **ON**.

### Manual mode

Hold the arrow buttons to drive. Releasing a button stops the robot. Commands must keep arriving, and the robot stops by itself if they stop for more than 400 ms.

### Line-follow mode

1. Press **Line Follow**.
2. Press **Pick a Location** and choose **A** (straight), **B** (right) or **C** (left). The robot waits until a location has been picked.
3. The robot follows the line and takes the matching route at the junction.
4. Use the **Journey** card:
   - **Stop** pauses the journey, **Play** continues it.
   - If an **obstacle** is detected the robot stops and a red notification appears (the phone also vibrates if it supports it). Clear the path and press **Play**.
   - When the line ends the robot stops and a green **Destination reached** notification appears.

### Delivering a parcel

1. Press **Place Order** to generate a 4-digit PIN.
2. After the robot has reached the destination, enter the PIN and press **Unlock**.
3. The compartment opens for the configured hold time, then closes.
4. The robot drives its recorded path backwards to the start and returns to manual mode.

The compartment can also be locked or unlocked directly with **Lock Now** and **Unlock Now**.

---

## Web API

All endpoints use `HTTP GET`.

| Endpoint | Parameters | Description |
|---|---|---|
| `/` | - | The control page |
| `/live` | - | Status as `mode,power,location,journey`, for example `line,on,B,running`. The page polls it once a second. |
| `/status` | - | `manual` or `line` |
| `/cmd` | `dir` = `forward`, `backward`, `left`, `right` or `stop` | Manual drive command |
| `/mode` | `value` = `manual` or `line` | Switch drive mode |
| `/power` | `action` = `on` or `off` | Power the robot on or off |
| `/location` | `loc` = `A`, `B`, `C` or `none` | Pick the delivery location |
| `/play` | - | Continue the journey after a pause or an obstacle stop |
| `/pause` | - | Pause the journey |
| `/order` | - | Create an order, returns the 4-digit PIN |
| `/unlock` | `pin` = 4 digits | Opens the compartment if the PIN is correct |
| `/manual_lock` | `state` = `lock` or `unlock` | Move the lock servo directly |

Journey states reported by `/live`: `idle`, `waiting`, `running`, `obstacle`, `paused`, `arrived`, `stopped`.

---

## Configuration and tuning

### `Bot_config.h`

| Setting | Meaning |
|---|---|
| `PIN_*`, `*_TRIG`, `*_ECHO`, `IR_*_PIN`, `PIN_SERVO` | GPIO assignments |
| `SPEED_FORWARD`, `SPEED_TURN` | Base motor speeds. They are used as 0 to 255 PWM duty, so values above 255 are clamped. |
| `LINE_DETECT_THRESHOLD`, `IR_ACTIVE_LOW` | How raw IR readings become "line seen" |
| `UNLOCK_HOLD_MS` | How long the compartment stays open after a correct PIN |
| `SERVO_OPEN_ANGLE`, `SERVO_CLOSED_ANGLE` | Lock positions |
| `WIFI_AP_SSID`, `WIFI_AP_PASS`, `WIFI_AP_CHANNEL` | Access point settings |

### `Task.cpp` (navigator)

| Setting | Meaning |
|---|---|
| `NAV_FOLLOW_SPEED_PCT` | Line-following speed as a percentage of cruise speed |
| `NAV_STEER_GENTLE_PCT`, `NAV_STEER_SHARP_PCT` | Inner-wheel speed for small and big corrections |
| `NAV_SWAP_SIDES` | Set to 1 if the robot steers away from the line instead of toward it |
| `NAV_SWAP_TURNS` | Set to 1 if the junction turns go the wrong way (B turns left, C turns right) |
| `NAV_SWAP_IR` | Set to 1 if the left and right line sensors are mirrored |
| `NAV_JUNCTION_ROLL_MS` | How far the robot rolls onto the junction before turning |
| `NAV_JUNCTION_TURN_PCT` | Turn power at the junction |
| `NAV_OBSTACLE_CM`, `NAV_OBSTACLE_CONFIRM_MS` | Distance and duration that count as an obstacle |
| `NAV_LINE_LOST_STOP_MS` | How long without a line before the robot stops |
| `NAV_DEBUG_LINE` | Print IR readings and decisions to the serial monitor |

---

## Calibration checklist

1. **IR sensors.** Open the serial monitor, move each sensor over the line and the floor, and set `LINE_DETECT_THRESHOLD` between the two readings. With `NAV_DEBUG_LINE` on, the monitor prints lines like `IR L1 M0 R0 -> STEER LEFT (big)`.
2. **Direction.** Put the robot beside the line and check it steers toward it. If not, set `NAV_SWAP_SIDES`.
3. **Junction.** Run to the junction with B and C selected. Watch for `Bar seen`, then the turn messages. Adjust `NAV_JUNCTION_ROLL_MS` and `NAV_SWAP_TURNS` if needed.
4. **Speed.** If the robot swings from side to side, lower `NAV_FOLLOW_SPEED_PCT`. If the motors stall on corrections, raise `NAV_STEER_*_PCT`.
5. **Obstacle distance.** If the robot stops too close to obstacles, raise `NAV_OBSTACLE_CM`. Ultrasonic readings can be a few hundred milliseconds old.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `ModuleNotFoundError: No module named 'pkg_resources'` while building | In a terminal run `<home>\.platformio\penv\Scripts\python.exe -m pip install "setuptools<81"` and build again. |
| `Detected a whitespace character in project paths` | Move the project to a folder with no spaces in its full path, then delete the `.pio` folder. |
| An ultrasonic sensor always reads no echo | Check power, GND and the trig/echo wiring, and check that its pins are not GPIO 35 to 37 on a module with octal PSRAM. |
| The robot never moves in line-follow mode | Make sure the power button shows **ON** and a location has been picked. |
| The robot steers away from the line | Set `NAV_SWAP_SIDES` to 1. |
| B and C both go the wrong way at the junction | Set `NAV_SWAP_TURNS` to the other value. |
| The robot goes straight at the junction | Check the serial monitor for `Bar seen`. If it never appears, both outer IR sensors are not seeing the bar. Slow the robot down or check the bar width. |
| Motors do not start at low speed | Raise the speed values. Small DC motors usually need about 40 to 50 percent duty to start. |

---

## Known limitations

- **The return trip is dead reckoning.** It replays the logged movement times in reverse, so it is approximate and drifts with battery level, floor grip and wheel differences.
- **A lost line counts as arrival.** The robot cannot tell the real end of the track from losing the line by mistake.
- **Ultrasonic readings are not instant.** Four sensors are read in turn with filtering, so a reading can be a few hundred milliseconds old.
- **Obstacle go-around is disabled.** The code to drive round an obstacle and find the line again exists but is switched off (`NAV_OBSTACLE_AVOIDANCE 0`). For now the robot stops and waits for **Play**.
- **No authentication.** The HTTP interface is unauthenticated and unencrypted, so use it only on a private network.

---

## Roadmap

- [ ] Wheel encoders or an IMU for accurate turns and a reliable return trip
- [ ] Re-enable and test the obstacle go-around
- [ ] Separate "line lost" from "destination reached" with an end marker
- [ ] More junctions and more delivery locations
- [ ] Authentication for the web interface
- [ ] Battery voltage monitoring on the web page

---

## Contributing

Issues and pull requests are welcome. Please open an issue first to discuss larger changes. When reporting a bug, include the board, a short description of the track, and the serial monitor output around the problem.

---

## License

Distributed under the MIT License. See `LICENSE` for details.

---

## Oloruntola Zion

**<your-name>** - [GitHub](https://github.com/<Zionblaq>)
