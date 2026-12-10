<b>Raison d'etre</b>
<br>
Last season, our team briefly considered building a turret-based shooter for our robot, which was a mechanism we didn't know how to program.
While they ended up pivoting to a new design, I still feel that it is important to figure out how to create one of these turrets, in case our team ever needs one for a future season.

<br>
<b>Approaches</b>
<br>
* Going into the mechanism, I broke it down into two parts: the shooter and the swiveling base. My original plan was to have one subsystem script with two motors, one for the shooter and swivel respectively. Instead, I opted to split the shooter and swivel into two separate classes because of how different they actually function compared to each other, similar to how we split the intake and pivot into two different files last year.
* The pivot was a feature added after the swivel and shooter were done. It is designed to move the shooter up and down. A problem with this subsystem is that it may add too much weight to the mechanism a whole. Alternative approaches included using a lighter hood or simply not including a pivot at all. I decided to keep the pivot because correctly calibrating a hood requires much more trial and error compared to just a regular up/down pivot. As for the argument of not including a pivot at all, I think that a pivot would greatly improve the range and precision of the shooter, but it could easily be deleted if adding one proves too unfeasible.

<br>
<b>Limitations</b>
Pending
