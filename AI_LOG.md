<u>Log 1: 12/08</u> <br>
Tool: Gemini <br>
Active Version: Commit f426144301c03e0afadc5ca98ec9f62f9da7efc0 <br>
Task: Review and revise rough draft of swivel code to verify functionality (or lack thereof), provide correct command syntax, and determine whether an angle controller object was needed <br>
Changes Amended: <br>
* Corrected capitalization in various places
  * P.S. Do not write code directly with GitHub's edit file function because it will not warn you
* Identified correct CANcoder command to get its current rotation measurement in degrees
* Moved continuous motor movement out of while loop
  * Putting motor movement code inside a while loop causes CAN values to not update properly
* Added setSwivel helper function that sets the swivel motor's speed
  * Allows runSwivel and swivelToDegree to call this function independently, rather than having swivelToDegree call runSwivel and possibly cause conflicts
* Added PID controller back in
  * Prevents grievous overshooting and jittering
  * Configured in the constructor
* Identified correct command syntax for functions
* Fixed logic error in swivelToDegrees loop
  * Using the error value in the conditional likely causes an infinite loop

<br><br>
<u>Log 2: 12/10</u> <br>
Tool: Gemini <br>
Active Version: Commit 3242ec7ca60ead2c007efe790fa5963073f88f15 <br>
Task: Asses pros and cons of using a pivot or Hood for shooter angle manipulation, replace Pivot.java code with a new Hood subsystem <br>
Changes Amended: <br>
* Replaced Pivot.java with Hood.java

<br><br>
<u>Log 3: 12/10</u> <br>
Tool: Gemini <br>
Active Version: Commit 4c52dba40ed66ac7a1860f5900e5d1c3bfe4fda8 <br>
Task: Review Shooter.java subsystem for any technical faults <br>
Notice: I copied the shooter class directly from the main repo, so any errors found in the original Shooter.java code apparently existed for a while without anyone resolving them <br>
Changes Amended: <br>
* Possibly removed motor stalling from follower motors turning the wrong way compared to their leader motors
* Applied motion magic velocity easing in the shooterVelocityRequest
* Set shooter motors to coast mode instead of brake mode to avoid causing damage on abrupt stops

<br><br>
<u>Log 4: 12/10</u> <br>
Tool: Gemini <br>
Active Version: Commit 537cedc3712b2ae5ed261b5b7cb1524ed9ce0153 <br>
Task: Review the newly created RobotContainer file for any bugs or technical faults <br>
Changed Amended: <br>
* Fixed command factory syntax for joystick controls
* Re-added feeder commands after initially removing them
* Fixed several typos where "hood" was spelled as "hoot," like an owl
* Removed redundant and/or detrimental timeouts during auto commands

<br><br>
<u>Log 5: 12/11</u> <br>
Tool: Gemini <br>
Active version: Commit 92436857b93aa387883cd6d5dfabd5667d55094e <br>
Task: Outline potential ways to demonstrate subsystem functionality without a physical robot <br>
Changes Amended: <br>
* Decided on and implemented Mechanism2d drawings to act as visualizations for each mechanism (viewable in the Sim GUI)


<br><br>
<u>Log 6: 12/13</u> <br>
Tool: Gemini <br>
Active version: Commit 8b10171a8ffb7f942e20772638cef1b72e7e5d8b <br>
Task: Fix the problem where Mechanism2d simulations do not respond to controller/keyboard inputs <br>
Changes Amended: <br>
* Implemented simulationPeriodic methods and motor physics sims to Hood and Swivel subsystems to resolve the error
* Added an overload to the manual swivel control function to translate controller inputs to usable rotation values
