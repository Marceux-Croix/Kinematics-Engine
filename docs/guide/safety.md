# Safety

**This program is not certified safety equipment. With a real robot, you must:**

- have a power switch within reach,
- keep everybody outside the space where the robot moves, while it learns and while it drives,
- check the limits in the safety process for your robot. No real robot has been moved with them yet. See
  [Real motors](real-motors.md).

The program cannot see people, and it does not know about objects near the robot unless you mark them.

## The safety process

![The safety process between the requests and the motors](../images/safety.svg)

The safety process is a small, separate program. It is the only part that can move the motors. The window, the planner and the
plugins send it requests, and it checks each one.

- **Start:** no motor moves before a person confirms that the area is clear.
- **Stop:** the Stop button and the space bar work on every screen. In a test with simulated arms, the arm stood still 55 to
  60 milliseconds after Stop.
- **Limits:** speed, torque, range and the size of each step are limited.
- **Sensors:** the robot stops when the load, the temperature or another sensor of the machine leaves its safe range.
- **Lost connection:** the safety process stops the robot when the main program sends nothing for 100 milliseconds while a
  motor moves or a pump, heater or other output is on. A robot that stands still with all outputs off stays as it is.
- **Blocked motors:** the robot stops when a motor does not come closer to its goal. This does not work for a stepper that
  only counts its steps. Such a motor moves slower, and you cannot guide it by hand.
- **Motors that only count their steps:** a robot with a saved model does not move until the pictures, or you, confirm that it
  stands where its learning began. After about 10 moves it goes to that position by itself, looks for lost steps, and comes
  back. The window says so 5 seconds before, and Stop ends it.
- **Pumps and heaters:** they return to their safe value on a stop, on a fault and when the program ends.

## How the program plans moves

- When you drive the robot, the program blocks moves that would make it touch itself, go below the lowest place that it
  reached while it learned, enter a box that you marked, or turn a joint past its range. Other space that the robot has
  not visited is not blocked.
- While the robot learns where its joints are, it moves to positions that the program has not checked for contact.
- When the robot looks for the end of a joint's movement, it uses little force.
