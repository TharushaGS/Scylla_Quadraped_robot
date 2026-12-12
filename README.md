# SCYLLA | Quadruped Robot

Team Volt Vision built this autonomous four-legged robot for **EN2533 Robotics Design & Competition** at the **University of Moratuwa**, where the team earned **second runners-up**. The robot searches a marked grid for a ball, picks it up, carries it through a narrow passage, pushes a box out of its path, and delivers the ball according to its colour.
<p align="center">
  <img src="images/quadruped-robot.jpeg" alt="Volt Vision quadruped on the competition arena, with its front gripper facing the camera" width="520">
</p>

## Competition tasks

| Stage | How the robot approaches it |
| --- | --- |
| 1. Grid navigation and ball pickup | An eight-channel infrared array tracks the grid lines while the robot searches intersections in a snake pattern. It tracks its grid position for the return trip. When the front distance sensor detects the ball, the gripper collects it and the colour sensor records its colour. |
| 2. Wall following | Two side-facing distance sensors guide the robot through a narrow passage. The robot adjusts its steps to maintain clearance from one wall and switches to the opposite wall when it reaches a gap. |
| 3. Obstacle pushing | The front distance sensor detects the box. The robot walks forward and pushes the box with the front gripper assembly while retaining the ball. |
| 4. Colour-sorted delivery | The controller uses the colour recorded at pickup to select the delivery route. The robot follows the line, releases the ball at the matching destination, and continues to the finish. |

## Mechanical design

### Body and legs

The chassis carries the controller, power electronics, sensors, and front gripper. Each of the four legs uses **three MG90S servos**, giving the gait controller twelve leg servos to coordinate. The CAD render below shows the servo mounts, links, and foot of one leg.

<p align="center">
  <img src="images/leg-design.png" alt="CAD render of one quadruped leg showing the servo mounts, links, and foot" width="480">
</p>

### Front arm and gripper

The front-mounted gripper uses one **SG90 servo** to turn a pinion between two opposing racks. As the pinion rotates, the racks move in opposite directions, opening or closing the parallel fingers around the ball. A colour sensor mounted on the gripper reads the ball at pickup.

<p align="center">
  <img src="images/robot-arm.jpeg" alt="Front-mounted robot arm and ball gripper" width="480">
</p>

## Electronics and power

| Component | Role |
| --- | --- |
| STM32F407VGT6 microcontroller | Reads the sensors, runs the competition state machine, and coordinates walking and gripping. |
| PCA9685 16-channel PWM servo shield | Provides the control signals for the leg and gripper servos. |
| 12 × MG90S servos | Actuate the four legs, with three servos per leg. |
| 1 × SG90 servo | Opens and closes the gripper. |
| 8-channel IR reflectance array | Tracks lines and detects grid intersections beneath the chassis. |
| 3 × VL53L0X time-of-flight sensors | One faces forward for ball and obstacle detection. The other two face sideways for wall following. |
| TCS34725 colour sensor | Identifies the ball colour used to select its delivery route. |
| 7.4 V, 2S, 2200 mAh LiPo battery | Supplies onboard power. |
| 20 A, 300 W DC–DC buck converter | Steps down the battery voltage for the robot’s power system. |

## Firmware

[Arduino sketch and build instructions](firmware/README.md)

The STM32 firmware connects the four tasks through a state machine. When the robot detects the ball, it switches from searching to pickup and saves the colour for delivery. After leaving the grid, it switches to wall following. Detecting the box triggers the push sequence. At the delivery point, it opens the gripper and resumes line following to reach the finish.

## Repository layout

| Directory | Contents |
| --- | --- |
| `mechanical/body/` | Chassis and electronics enclosure CAD files |
| `mechanical/legs/` | Leg links, servo mounts, and leg assemblies |
| `mechanical/gripper/` | Front arm, gripper fingers, and rack-and-pinion mechanism |
| [electronics/](electronics/) | [Circuit diagram (PDF)](electronics/Scylla-Wiring.pdf) and [editable Altium project](electronics/Scylla.PrjPcb) |
| `firmware/` | STM32 project and robot control code |
| `images/` | Robot photographs and CAD renders used in this README |

## Team Volt Vision

| Team member | Contribution |
| --- | --- |
| [L. K. S. S. Jayasinghe](https://github.com/SandeepaJayasinghe) | Mechanical design and CAD |
| [S. M. N. L. Thennakoon](https://github.com/devnuwan-tech) | Line following and wall following |
| [R. M. T. D. Rathnayake](https://github.com/ThenuraRathnayake) | Task logic, algorithms, and obstacle pushing |
| [S. M. T. G. Samaranayake](https://github.com/TharushaGS) | Electronics, power, and ball pickup |
| [W. G. I. D. Jayathissa](https://github.com/ishara-mora) | Locomotion and gait programming |
