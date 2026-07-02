# mBot1 ROS2 Bridge

A very basic ROS2 Humble bridge between Raspberry Pi and mBot1 (Makeblock mCore).
Interface between motors and ultrasonic sensor (for distance measurements) is demonstrated.

---

## Hardware

- Raspberry Pi with ROS2 (Ubuntu or Debian; easist is probably installation via Docker)
- mBot1 (with mCore board)
- USB connection RPi <-> mBot

---

## mBot1 Firmware

The **default firmware** does not understand serial commands. The **mBlock Firmata firmware** has to be installed:

1. Source Code: [https://github.com/Makeblock-official/Makeblock-Libraries](https://github.com/Makeblock-official/Makeblock-Libraries)
2. Copy source code in Arduino standard library folder.
3. Flash via Arduino IDE (_File -> Examples -> Makeblock -> Firmware for mBlock -> mbot_firmware_)

---

## Makeblock protocol

### Port adresses mCore

| Hardware   | protocol ID |
|------------|-------------|
| M1 left    | `0x09`      |
| M2 right   | `0x0A`      |
| Port 1     | `0x01`      |
| Port 2     | `0x02`      |
| Port 3     | `0x03`      |
| Port 4     | `0x04`      |

---

## ROS2 Topics

| Topic        | Type                     | Direction   |
|--------------|--------------------------|-------------|
| `/cmd_vel`   | `geometry_msgs/Twist`    | Pi → mBot   |
| `/ultrasonic`| `std_msgs/Float32`       | mBot → Pi   |

### Start bridge node

```bash
python3 /root/ros2_ws/mbot_bridge.py
```

### Testing

```bash
# Send velocity
ros2 topic pub /cmd_vel geometry_msgs/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"

# Read distance by ultrasonic sensor
ros2 topic echo /ultrasonic
```

---

## References

- [xeecos/python-for-mbot](https://github.com/xeecos/python-for-mbot)
- [to4dy/makeblock-ros](https://github.com/to4dy/makeblock-ros)