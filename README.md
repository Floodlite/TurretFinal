# TurretFinal
<b>What?</b> <br>
A turret is a variant of a shooter subsystem in which the shooter can freely rotate to face different directions, independent of the robot's pose <br>
This turret mechanism consists of three distinct subsystems: <br>
* Shooter.java: Shoots loaded projectiles at variable speeds <br>
* Swivel: Rotates the direction that the shooter is facing (yaw) <br>
* Hood.java: Adjusts the angle that projectiles are launched out of the shooter

<br>
<b>For Whom?</b> <br>
Robotics teams wanting to leverage the power and versatility of a turret system for shooting-based games <br>

<br>
<b>User Guide</b> <br>
1. Download the Shooter.java, Swivel.java, and Hood.java files and insert them into your Subsystems folder <br>
2. Change the import package names to correspond to the name of your current repo (instead of <i>BotchoCheese</i>) <br>
3. In your RobotMap.java file, assign ID values to each of the subsystems' motors and encoders <br>
4. Download the RobotContainer.java file and insert it into your main java/src/frc folder <br>
5. Add your remaining subsystems to the RobotContainer (intake, indexer, climber, etc), and add them to the shoot commands' parallel sequences <br>
  * An optional feeder subsystem has been included in the shoot commands for demonstration purposes, so you may also need a feeder class to populate it <br>

<br>
<b>Controls</b><br>
2nd Controller <br>
* Left Joystick: Rotate the direction that the swivel is facing <br>
* D-Pad Up/Down/Left/Right: Snap the swivel to face 0, 90, 180, or 270 degrees respectively <br>
* Right Trigger: Run the shooter at normal speed <br>
* Right Bumper: Run the shooter at a faster speed <br>
* Left Trigger: Move the hood up <br>
* Left Bumper: Move the hood down <br>
* x/y/b/a: Various shooting variants
