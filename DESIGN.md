<b>Raison d'etre</b>
<br>
Last season, our team briefly considered building a turret-based shooter for our robot, which was a mechanism we didn't know how to program.
While they ended up pivoting to a new design, I still feel that it is important to figure out how to create one of these turrets, in case our team ever needs one for a future season.

<br>
<b>Approaches</b>
<br>
* Going into the mechanism, I broke it down into two parts: the shooter and the swiveling base. My original plan was to have one subsystem script with two motors, one for the shooter and swivel respectively. Instead, I opted to split the shooter and swivel into two separate classes because of how different they actually function compared to each other, similar to how we split the intake and pivot into two different files last year. <br>
* Another point of contention was a pivot mechanism that would have angled the shooter up and down atop the swivel. After consulting an agent, there seemed to be a lot of risks and potential damage from miscalibrating the MAX_ROTATION values. Seeing as how we hardly have time to calibrate scarcely anything nowadays, I decided to fully remove the pivot subsystem and replace it with a hood. In addition to causing less potential damage upon miscalibrated values, it weighs a lot less than an entire pivot mechanism.

<br>
<b>Limitations</b>
* Whole system takes up a lot of controller buttons <br>
* Many rotation values must be manually calibrated <br>
* More complex to handle, fine-tune, and fix 3 distinct subsystem classes rather than one <br>
