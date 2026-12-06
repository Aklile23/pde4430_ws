# Plan

**In short:** build the smallest robot that can do the job, make it deliver all three objects into the bay on its own, and only then improve it. Start from the course PushBot, add two simple arms at the front, map the arena, find the objects with the laser scanner, drive behind each one with Nav2 and push it. Every object is first pushed into a marked zone in front of the bay, and from there one straight push takes it through the opening. The bay and the zone are simply marked on the map. Once that works, upgrade the robot step by step: four wheels, then better arms. A camera is an optional extra if time is left.

## The task

The robot has to move three objects into a loading bay: a large blue sphere, a small red sphere and a green cylinder. The bay has three walls and one opening, marked with a yellow strip on the floor. The robot must fit inside a 0.5 m square when it starts, must move the objects by touching them, and must not read the objects' positions from the simulator. It has to find them with its own sensors.

## The robot, version 1

I am keeping the course PushBot as it is: a box chassis, two driven wheels, one caster wheel at the back, and a laser scanner on top. I add a flat bumper across the front, a little wider than the wheels, and two flat arms, one pivoting on each end of the bumper. At the start the arms are folded back along the sides of the robot so it fits the 0.5 m start square; the first thing it does is swing them forward. Because the arms add weight at the front, I moved the body a few centimetres back over the wheels so the robot does not tip onto its nose.

The objects in this world roll forever once they are moving, so pushing is not enough: the moment the robot slows down, a pushed ball keeps going. The arms have to hold things.

- Closed, the arms point slightly inward and their tips are closer together than the small sphere and the cylinder are wide. Either one sits in the cage in front of the robot and cannot roll out.
- Opened, the arms make a V. The large sphere is too big to cage, so it sits in the V, which keeps it centred, and the robot pushes it slowly and steadily all the way to the back wall of the bay, which stops it.

The bumper and the arms are each two plates, one low and one high, with an open slot between them, like a door with a letterbox. The low plate handles the small sphere and the cylinder. The high plate touches the big sphere at its middle: when the plates were only low, they pressed on the underside of the ball and lifted it, and it slipped out. The laser scanner looks out through the slot, so the taller plates do not block its view.

## How it finds things

First I drive the robot around the empty arena and build a map with SLAM. That map only contains the walls and the fixed pillars. When the real run starts, anything the laser sees that is not on the map must be one of the three objects. A small program groups those laser points into objects and works out where each one is and roughly how big it is. The big sphere is easy to tell apart by size.

## How it delivers

Every object is delivered in two pushes.

The first push gets the object into a staging zone: a funnel-shaped patch of floor in front of the bay, widening away from it, with no pillars in it. Anything inside that funnel is lined up well enough that a single push toward the opening will go in nearly straight. The first push does not have to be accurate. It just has to land the object somewhere in the funnel, so it can be short and come from whatever direction happens to be free. If the straight-behind spot is blocked by a pillar, the robot tries directions a little to either side, up to 45 degrees, and takes the first one that is clear on the map.

The second push is always the same: the robot gets behind the object on the line to the opening, drives at the opening while correcting its heading, and stops when its own position on the map passes a stop line inside the bay. Then it lets go and backs out. Because this push always starts from the funnel it is the same manoeuvre every time, so there is only one thing to tune by trial and error: the stop line.

For each push the robot uses Nav2 to drive to a spot 0.7 m behind the object, facing the target, and then a separate pushing routine takes over. Nav2 is only used to get into position. It is not used for the push itself, because it would see the object in the arms as something to avoid and try to drive around it.

If an object is already sitting in the funnel when it is found, the first push is skipped. If a push leaves the object short of where it should be, the laser finds it again and the robot simply pushes it again. It is a loop, not a single shot.

A few details that matter:

- The large sphere goes first and gets pushed all the way to the back wall. The bay is only 1 m wide and the sphere is 0.6 m, so nothing fits beside it. Pushing it to the back leaves room in front for the other two.
- The cylinder and small sphere stop just past the yellow line, in front of the sphere. So there are two stop lines, a deep one and a shallow one.
- The large sphere is never gripped, only guided, so letting go just means stopping and reversing. The small objects are held between the arms, so the arms open first. The robot has to be centred in the opening when it opens them, because the open arms are nearly as wide as the bay.
- Once an object is inside the bay the robot ignores it, even though the laser still sees it.
- The staging zone costs one extra approach per object, so a run takes a little longer. Reliability matters more than speed for version 1.

## Order of work

1. Get the PushBot copy spawning in the arena and driving by keyboard.
2. Add the two arms and a controller to open and close them.
3. Push all three objects into the bay by hand to prove the design works.
4. Build the map and get Nav2 driving to a chosen point.
5. Write the object finder and check it in RViz.
6. Write the push routine and deliver one object from a command: first into the staging zone, then into the bay.
7. Join it all up so one launch delivers all three objects. Tag this as version 1.

Then the improvements, each on its own branch and only kept if the robot does the task at least as well as version 1:

8. Replace the caster with two more wheels.
9. Replace the flat arms with proper ones.
10. Optional, only if there is time: add a camera to tell the objects apart by colour and to see the yellow strip.

Last, run the whole thing many times on the normal layout and on random layouts, write up the results, finish the README and record the video.

## How I test

The course package has a checker that reports which objects are inside the bay. I use it after every trial to count successes. It reads the simulator's true positions, so it is only ever used for testing, never by the robot. The random layout option tests whether the robot copes with objects in new places.

## Git

Small commits, one change each. One branch per piece of work, merged into main when it is done. 
