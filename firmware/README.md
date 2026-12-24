# Firmware

ESP32 core 3.x, board NodeMCU-32S, no extra libraries.

| Sketch | Use |
|---|---|
| `humanoid_board_test` | Checks a new carrier board over USB, then one servo at a time. Flash this first |
| `humanoid_servo_90`, `humanoid_servo_90_bt` | Move servos to 90° for fitting the horns, over USB or Bluetooth |
| `humanoid_servo_zero` | Setup over Wi-Fi: zero, direction, limits, leg IK, moves, settings. On the robot now |
| `humanoid_kicker_esp32` | Main firmware for play: receives WALK, TURN, KICK and plays the stored moves. Not run on the robot yet |

## Setup pages

Copy `humanoid_servo_zero/wifi_secrets.example.h` to `wifi_secrets.h` in the same folder and fill it in. Git ignores that file. Flash the sketch, then:

```bash
python firmware/humanoid_servo_zero/pc_server/zero_server.py
```

## Test without a robot (Linux or WSL)

`sim_test/` compiles the unchanged sketches against a simulated board.

```bash
cd firmware/sim_test
mkdir -p /tmp/secrets && printf '#define WIFI_SSID "testnet"\n#define WIFI_PASSWORD "testpass"\n' > /tmp/secrets/wifi_secrets.h
for t in zero legs limits settings servo90 servo90_bt; do g++ -std=c++17 -w -I. -I/tmp/secrets t_$t.cpp -o /tmp/t_$t -lpthread && /tmp/t_$t | tail -1; done
```

To open the pages on the simulated board:

```bash
SIM_ALL=1 /tmp/t_legs serve 8099 &
python ../humanoid_servo_zero/pc_server/zero_server.py --robot 127.0.0.1:8099 --no-wifi --port 8082
```
