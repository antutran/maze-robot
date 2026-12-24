# Maze solving robot

A two-wheel robot that maps a 10 x 10 maze (20 cm cells) and looks for the shortest way to the end cell. Built for the Microcontroller course at UEH, November 2025.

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

- It moves one cell at a time. The encoders measure the 20 cm and a PID on the IR sensors keeps it in the middle.
- If only one wall is there, it follows that wall. If both are missing, it holds its direction.
- The VL53L0X stops it in front of a wall and confirms that the wall is there.
- After each new wall it updates the map, runs flood fill again and goes to the neighbour cell with the lowest value.

## Problems we had

- On the first board the wheel axis was not at the centre of the robot, so turns drifted. We swapped the positions of the encoders and two IR sensors to bring the axis back to the centre.
- The left encoder gave no pulses on PA6 and PA7, so both wheels use the right encoder as reference.
- The IR sensor on PA1 read higher than the other three. We scale it in the code.

The firmware and the PCB source files are not in this repo yet.

## Team

Trần Đình Anh Tuấn, [Nguyễn Minh Quân](https://github.com/minhquan250406), Nguyễn Tuấn Kiệt, Trần Vĩnh Phát
