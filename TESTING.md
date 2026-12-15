<b>Running the 2D Simulation</b>
1. Follow the setup steps in README.md
2. Open the VS Code command palette (Ctrl+Shift+P or Cmd+Shift+P)
3. Run WPILib: Simulate Robot Code --> Sim GUI
4. In the Sim GUI application, go to NetworkTables --> SmartDashboard --> Sim
5. Drag the "Swivel" and "Hood" canvases out into the main window to make them larger
6. Set the robot status to "Teleoperated" under the "Robot State" menu
7. Grab a controller or bind a keyboard, enable Teleop in the GUI, and watch the mechanisms react to your inputs:
    * When pressing the D-pad, the blue swivel line will snap to the cardinal directions
    * When holding the tirggers, the red hood line will raise and lower as you hold the triggers

<br>
<b>Common Errors</b> <br>
* Nothing is moving at all in the simulation: Make sure the robot's state is set to teleoperated <br>
* Nothing is still moving in the simulation: <br>
      1. Make sure that the JOYSTICK2_CONTROLLER is bound to a keyboard under the controller settings
      2. In the settings for the controller's selected keyboard, make sure that there bindings are configured to map keyboard keys to the controller buttons <br>
      3. If no bindings exist for a certain button or axis, press the "+" button to add more bindings, click on the field you want to set a binding to, and physically press the key on your keyboard you want that button to be bound to <br>
* The visualizations showing the lines are not there: Navigate through the NetworkTables --> SmartDashboard --> Sim tabs on the top of the screen and drag out the swivelViewFromAbove and hoodViewFromSide canvases
   

<br><br>
<b>Video Link</b>: See me for the link
