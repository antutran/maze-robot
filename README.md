# Maze solving robot

A two-wheel robot that drives through a maze with 20 cm cells by following the walls. Built for the Microcontroller course at UEH, November 2025.

![Robot](images/robot.jpg)

## Hardware

The two-layer PCB is also the chassis. There is no separate frame.

| Part | Pins |
| --- | --- |
| STM32F411CEU6 board | |
| 4 analog IR sensors for the walls | PA0 to PA3 |
| VL53L0X distance sensor, facing forward | PB8 (SCL), PB9 (SDA), PA12 (XSHUT) |
| TB6612FNG driver, PWM | PA8, PA9 |
| TB6612FNG driver, direction | PB10, PB2, PB12, PB13 |
| Encoders of the two GA12-N20 motors (1:100) | PA6 and PA7, PB6 and PB7 |
| 2 buttons, 3 LEDs | PA4 and PA5, PB3 to PB5 |

Power comes from a 2-cell LiPo. Two LM2596 modules make 3.3 V and 5 V, and an XL6009 makes 12 V for the motors.

![PCB](images/pcb.png)

![Schematic](images/schematic.png)

## How it works

- Between two walls, a PD loop on the four IR sensors keeps the robot in the middle (Kp = 0.1, Kd = 0.2). If the front sensor on one side loses its wall, it follows the other wall. With no walls it goes straight.
- If only one side is open, it turns 90 degrees into the opening.
- If the VL53L0X sees a wall closer than 90 mm, it stops and turns to the free side. If both sides are free it goes right, and if both are blocked it turns around.
- After each turn it drives about 20 cm into the next cell, measured with the encoder, and stops early if there is a wall in front.

## Problems we had

- On the first board the wheel axis was not at the centre of the robot, so turns drifted. We swapped the positions of the encoders and two IR sensors to bring the axis back to the centre.
- The left encoder gave no pulses on PA6 and PA7, so turns and distances use only the right encoder.
- The front right IR sensor (PA1) read higher than the others. The code scales both front sensors by 0.8.

## Known limits

- Our first idea was flood fill on a 10 x 10 map. This firmware does not do that: the robot keeps no map and does not know where the end cell is.
- `pulsesPerRev` is 700, but the interrupt counts both edges of the encoder signal, so one wheel turn gives 1400 counts. This is why 0.38 m in the code is about 20 cm on the floor.
- The buttons, the LEDs, the left encoder and XSHUT are on the board, but the firmware does not use them.

## Upload

Open `firmware/maze_robot/maze_robot.ino` in the Arduino IDE with the STM32 boards package (STM32duino). Install the Adafruit VL53L0X library, choose BlackPill F411CE and upload. To read the log, set USB support to CDC, because the default serial TX pin (PA9) drives a motor.

The PCB source files are not in this repo yet.

## Team

Tran Dinh Anh Tuan, [Nguyen Minh Quan](https://github.com/minhquan250406), Nguyen Tuan Kiet, Tran Vinh Phat
