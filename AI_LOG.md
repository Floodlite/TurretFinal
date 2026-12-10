<u>12/08</u> <br>
Tool: Gemini <br>
Active Version: Commit f426144301c03e0afadc5ca98ec9f62f9da7efc0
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
