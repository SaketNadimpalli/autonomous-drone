# Journal

What went wrong, why, and what fixed it. Newest first. The README covers how to use the drone.
All of this was in simulation. The code in brackets is the git commit, so `git show fe1b5f1`
shows the exact change.

## 2026-12-31: The drone finds the steps by itself (`ed51ba8`)

**Problem:** on the first flight by hand, the drone crashed on the stairs. The ramp was marked about 10 cm
too far left, there are only 11 cm to spare on each side, and the ramp was hidden inside the steps.

**Cause of the crash:** it stopped for "something is in the way", waited, and then turned on the spot to look
around, as it does anywhere else. That turned a propeller into the railing.

**Fix:**
- The drone looks for the steps in the 3D map and puts the ramp on them. You only place it roughly.
- On the stairs it never turns on the spot, and it climbs along the steps instead of before them.
- The ramp is drawn above the steps. "Add stairs" moves the ramp instead of adding a second one.

**Problem 2:** when it stopped halfway, the position sometimes jumped, and one test flight crashed.

**Cause:** two faults together.
- Over the edge of a step, the readings do not jump from one step to the next but slide there within a few
  readings. Each one was close enough to be believed, so the height slid along, by a whole step (0.19 m).
- With a height that was too low, the scan matcher still used the map of floor 1, while the lidar already saw
  the edge of floor 2. It then accepted a match that was 0.35 m away.

**Fix:**
- A reading may correct the height by at most 0.2 m/s, and is compared with the known steps.
- A match on a map may be at most 8 cm from where the speed says the drone is, plus 5 cm for each second
  without a match. Otherwise the last few scans are used.

**Problem 3:** without a stop it once passed 10 cm below the ceiling at the bottom. It climbed in the open room,
and flew level over the first steps. Now there is no way over the lane.

**Result:** six flights up and down with all of this, two of them with five stops of 6 s, and one with GPS. The
ramp was placed 10 to 20 cm off and ended up within 3 cm. The drone stayed 0.43 m from everything (0.41 m with
GPS), where the propellers reach 0.39 m. The height was at most 2 cm off (8 cm with GPS).

**Open:** with GPS, the heading on the map was once 17 degrees off for a moment. PX4's own heading was fine.

**Learned:** my first two fixes for the height passed their tests, but failed in the next flight, because I had
guessed what the readings looked like. Replaying the readings of recorded flights showed the real cause, and
tests a fix in seconds. In 72 replays the height was a step off 12 times before, and at most 3 cm off after.

## 2026-12-30: The height tracker crashed at every start (`c7f7df2`)

**Problem:** the correction of the height at the landings, added last in the step below, made
`height_tracker` crash in its first second. The drone still flew, on PX4's own height, so I missed it.

**Cause:** it compared the level of the floor before and after each reading, but until the drone has stood
still for a second there is no level yet.

**Fix:** it waits until it has a height. A new test runs the real node from its first reading.

**Result:** it reads all 14 steps, up to exactly 2.70 m, and the height is within 0.03 m on both floors.

**Learned:** the tests only covered the maths, not the node around it. And a flight that looks good does not
prove that every part was running: check the log for `process has died`.

## 2026-12-30: Two floors, and flying the stairs (`85c0c32`)

**Goal:** a map for each floor, and flying from one to the other by itself.

**Fix:**
- Each floor has its own `slam_toolbox`. A floor keeper works out from the height which floor the drone
  is on, and passes on the right map.
- You mark the stairs in RViz, like glass. That gives a narrow lane which joins the safety maps of both
  floors, so A* simply plans from any room to any other.
- Halfway up, where no floor's map fits, each scan is fitted onto the last few scans.

**Result:**

| Test | Result |
|---|---|
| Up, and back down | 24 to 29 s, and 22 s. At least 0.44 m from walls and railings |
| Position on the stairs | At most 0.05 m off. It jumped over 1 m before |
| The same with six stops on the way | Up to 0.17 m off, and then only 0.38 m from the wall |
| Up and down with GPS on | Works, 0.41 m from the wall at the closest |
| Stopping halfway for 15 s | Stayed there, then flew on |
| Explore upstairs | 71 m2 of floor in 178 s |
| From an upstairs room to the living room | 37 s, with one goal |
| Landing and taking off upstairs | Works, and it still found its way down |

**Went wrong:**
- It fell once. One scan was matched 1 m off. PX4 jumped to that position, the matcher took the jump for
  real movement, and so its next match was another metre off, and so on. Now the matcher adds up PX4's
  speed instead of using its position, and a match further away than the drone can have flown is not
  used.
- It cut the corner at the top, and passed the end of the glass railing at 0.31 m, less than a propeller
  reaches. Now the sides of marked stairs count as walls.
- It got stuck under a ceiling, because flying a few cm too high already counted as "in the way".
  Stopping now needs less room than planning.
- One flight came back with its height 0.26 m off. Each step adds a small error, and then it took the
  first step for the floor. Now the landings of marked stairs, which are floor for certain, correct it.
- My own check was wrong. It took the height of the drone's feet for that of its middle, so every
  distance above something was 0.24 m too small, and every one below too large.

**Still open:** when it is stopped between floors, its position can slip by 0.17 m.
at 2.0 m the drone is only 7 to 12 cm from a 2.5 m ceiling. Explore stays on one floor.
And the stairs have to be marked within about 5 cm, by hand.

**Learned:** never feed a corrected position back in as if it were a measurement.

## 2026-12-30: Glass, marked by hand (`f4b50c7`)

**Goal:** stop flying into glass the sensors cannot see.

**Fix:** an "Add glass" button in RViz puts a pane on the map, and its ends can be dragged into place.
The safety map and the explorer treat it as a wall. The panes are saved for each house.

**Result:** a goal in the garden is refused, where the drone crashed before. Explore stayed at least
0.5 m from all glass and finished the ground floor. With the panes moved 0.2 m on purpose it was still
0.56 m, and 71 m2 of floor. It passed 0.37 m above the table.

**Went wrong:**
- Saved panes lined up within 2 cm after the first restart, but were about 0.2 m off after another. The
  map starts where the drone is after takeoff, and it drifts a little on the way up. The drone only
  has 5 cm to spare, so that could reach the glass. Now a pane counts as 0.2 m bigger all round. Tested
  with panes moved 0.2 m on purpose.
- The same shift left a gap beside a window, and the garden was explored as part of the house, from
  the inside: 107 m2 of floor instead of 73.
- Explore stared at windows. Nothing comes back from the sky, so the floor in front stayed unseen. It
  now ignores that strip: the rooms take 40 s instead of 164 s.
- RViz would only show the ceiling. It now leaves out what is far above the drone.

**Still open:** the drone cannot warn about a pane that was not marked. And the map starts from nothing
at each launch. Finding itself on a saved map would remove the 0.2 m, and two floors need that too.

**Learned:** one good result is not a test. The second restart found what the first one hid.

## 2026-12-30: The two-storey house, and what breaks in it (`1255ed6`)

**Goal:** a test house like the real one, with two floors, stairs and glass. Then fly the drone in it
unchanged, to see what has to be fixed.

**What broke:**

| Test | What happened |
|---|---|
| A goal in the garden | Flew into the closed glass door and fell |
| Explore, downstairs | Hit a window after 43 s |
| Up the stairs by hand | Position jumped over 1 m halfway up, for about a second, on both flights |
| A goal upstairs | Refused: more than 2.0 m high |
| The map upstairs | Nothing was added: SLAM only gets scans from 0.7 to 1.5 m |

**What did not:** the height. The tracker took each step for a new surface, and was at most 0.12 m off
at the top, after climbing 2.7 m.

**Went wrong:** at first the drone would not go through the glass, which looked like good news. But the
simulated depth camera saw a transparent pane as a solid wall. Now the pane cannot be seen at all,
only its frame.

**Not proven:** upstairs it found its place again on the map of downstairs. That works because the
outside walls are in the same place on both floors. A house with a different upper floor may not be
so kind.

**Learned:** when a test goes better than expected, check the test first.

## 2026-12-29: Exploring in 3D, and a goal you can drag (`76a1ea6`)

**Goal:** complete the 3D map, not just the floor plan. And choose a goal's height in RViz instead of
with a command.

**How:** first the rooms with the lidar, as before. Then the gaps: unseen cubes next to free ones. The
drone keeps choosing the place, height and direction that shows the most gaps for the flying it
costs. In RViz a handle can be dragged to any place and height, and clicked to fly there.

**Result:** 99% of the real surfaces are in the 3D map, up from 72% after only the rooms (64% with GPS
on). It takes 3.5 to 5 minutes instead of about 40 s.

**Went wrong:**
- Choosing a view took seconds. Now a quick guess, which is never too low, puts the views in order,
  and only the promising ones are checked properly. The answer is the same.
- Exploring stopped because "someone else set a goal". That was its own: it had sent the next goal
  before it heard the last one back. It now remembers the last few it sent.
- It waited 10 s in front of a slot it cannot see into. Once it has arrived, it now waits 5 s.

**Still open:** it always takes the best view right now, so it flies back and forth between rooms.
Choosing takes 1 to 3 s on the desktop while the drone hovers, and will take longer on a Pi 5.

**Learned:** a guess that is never too low lets you skip work and still get the best answer. A* uses
the same trick, with a guess that is never too high.

## 2026-12-29: A clicked height did nothing (`29696d9`)

**Seen:** after `click_height` was changed, clicked goals often did not change the height. The drone
stopped with "cannot see enough of the way from here".

**Cause:** the height was set correctly. But the camera sees only about 29 degrees up and down, so it
had never seen the space right above the drone. The drone will not fly into unseen space, and it did
not know how to go and look. This was the "still open" point of the entry below.

**Fix:** it now picks a spot far enough away to see that space, flies there, looks for a second, and
then carries on to the goal. If a person takes over or it lands, the goal is dropped.

**Result:** the same clicks now work: 1.8 m right after takeoff took 27 s, with the look, and then
1.0 m took 13 s. It also gets under the hanging beam without being flown back by hand first.

**Also fixed:** exploring took its height from `click_height`. It now has its own `height`.

**Learned:** I had seen this in my own tests, and only wrote it down as a limit. For someone flying
it, it was the first thing that went wrong.

## 2026-12-29: Flying in 3D: over, under and stuck (`411c110`)

**Goal:** let A* choose the height too. The safety map became a stack of maps, one every 0.2 m of
height, and A* can move between them.

**Seen first:** with a low wall right across the room, there was "no route", although the way over
was clear.

**Cause:** the wall hides the space behind it from the camera, so there was no proven way down.

**Fix:** plan through unseen space at a high price, but fly only the part that has been seen. From the
top the drone sees behind the wall, and the next route goes all the way.

**Seen next:** above 1.5 m the drone stopped, because its position was out of date.

**Cause:** high scans no longer went to SLAM, so that it would not draw the tops of doorways as walls.
But slam_toolbox only sends `map -> odom` while it gets scans.

**Fix:** our scan_matcher sends it instead. It finds the position at every height.

**Seen last:** asked to go straight up, the drone was stuck. The cheapest route went straight into
unseen space, so there was no first part to fly.

**Fix:** if there is any route through seen space, take that, even if it is longer.

**Result:** it flies over a low wall and under a beam, and to goals at a chosen height, with GPS on
and off. The 3D map and exploring are as good as before.

**Still open:** if the only way is one the camera cannot see from where it is, the drone does not know
to step back and look. That belongs to exploring in 3D.

**Learned:** "not seen" is not the same as "blocked". Mixing them up makes a drone either reckless or
stuck.

## 2026-12-29: It flew into a low bookcase (`a764268`)

**Seen:** a test with a new 1.35 m bookcase. The planned route went straight through it, and the drone
got stuck against it.

**Cause:** routes only used the lidar, which sees one flat slice 1.55 m above the floor. The drone's
feet are at 1.2 m.

**Fix:** solid cubes from the 3D map that are level with any part of the drone now count as walls
too, in the safety map and when the follower decides to stop.

**Result:** it flies round the bookcase, 0.49 m or more from its centre. It also avoids a hanging lamp,
and flies over the bookcase when it is high enough.

**Went wrong on the way:** the 3D map draws walls slightly thicker than the lidar does. Those extra
squares could close a doorway, so cubes touching a lidar wall are ignored. Over 74 maps, no
room was cut off.

**Still open:**
- The explorer sometimes waits 10 s at the narrow slot behind the wardrobe, and then gives up on it. The
  slot is right at its size limit. This also happened without the 3D map.
- SLAM draws only one floor plan. After flying high, it may hold the tops of doorways as walls.

**Learned:** test the thing that should go wrong first. Without the crash, I would not know that the
test means anything.

## 2026-12-28: The 3D map kept six processor cores busy (`9c1cad0`)

**Seen:** the first version of the voxel mapper worked, but used over 6 processor cores for 5 small
images a second. A Pi 5 has 4.

**Cause:** numpy's `@` spreads a multiplication over every core and keeps them all busy, even when
the job is tiny.

**Fix:** `np.einsum` does the same sum on one core.

**Result:** about 0.4 of a core, with the same map.

**Went wrong on the way:** the first score said the map was 17 cm off. The map was right and the
score was wrong: the map is turned by about 5 degrees from Gazebo's axes, because PX4's compass
starts that way, and its height 0 is the parked drone's body, not the floor. Lined up once per
flight, the typical error is 1.5 cm.

**Learned:** measure processor use, not only the result. And when a check fails, check the check.

## 2026-12-28: Height without GPS was up to 22 cm off (`07b7f2e`)

**Seen:** without GPS the drone flew up to 22 cm lower than PX4 thought. That would smear a 3D map.

**Cause:** only the barometer gave the height, and it drifts. The rangefinder is far better, but it
measures to whatever is below. Using it directly once made the drone dive off a table's edge.

**Fix:** a new package, `drone_height`, also remembers the level of the surface below. If the
distance jumps but the drone did not move that fast, the surface changed, not the height.

**Result:** on one flight the error now varies by about 1 cm, instead of 12 to 16 cm. It crossed the
table several times, turned above it, landed on it, took off again and flew off its edge.

**Went wrong on the way:** the drone first hovered 8 cm low. PX4's height rises by about 7 cm when
the motors start, before the drone moves, and the tracker copied that. Now it follows PX4 only
slowly on the ground.

**Still open:** PX4's zero is up to 8 cm from the real floor. It is fixed for a whole flight, so the
3D map can subtract it.

**Learned:** when a reading jumps, ask what else could have changed. A second sensor settles it.

## 2026-12-28: It flew all the way round instead of through the doorway in front of it (`7a9d1e6`)

**Seen:** watching it explore, I saw it reach the third room and then fly back through the whole
house to get to the last one, when there was a doorway right there.

**Cause:** the edge of the seen area was one long line, from that doorway deep into the last room.
The explorer looked at each edge from near its middle, and the only open route to there was the
long way round (10.4 m). It never considered the near end, by the doorway.

**Fix:** edges over 1.5 m are cut into pieces. Each has its own place to look from and its own cost.

**Result:** it used the doorway in all four simulator flights since. On a quick test with a fake
lidar in the same house, from 15 starting places:

| | Before | After |
|---|---|---|
| Flight from the usual start | 21.5 m | 11.8 m |
| Average flight | 17.2 m | 15.4 m |
| Starts where the flight got more than 1 m longer | | 3 of 15 |

**Still open:** the total time in the simulator did not clearly improve. Some flights spend 20 s or
more at the end on a small shadow behind a cabinet.

**Learned:** one number for a big thing (its middle) can hide the part that matters. A replay of
the map at the moment it went wrong showed this at once.

## 2026-12-28: The explorer waited at a goal that had become unreachable (`330c0d4`)

**Seen:** on one of the first explorations, the drone hovered for 10 s doing nothing.

**Cause:** as the map grew, the place it was flying to turned out to be too close to a wall. The
planner refused it, but the explorer only gave up once the drone had stood still for 10 s.

**Fix:** the explorer checks its goal against every new map, and picks another at once.

**Learned:** a goal that was fine when it was picked can go bad later. Keep checking it.

## 2026-12-28: The drone flew into a pillar that was not on the map (`98499ae`)

**Seen:** while testing the new route follower, I put a pillar in the drone's way. It hit it, even
with a lidar check meant to stop it.

**Causes:**
- The drone takes longer to slow down than I allowed for.
- The check only looked where the drone *wanted* to go. When the route bent around the pillar,
  that way was clear, but the drone was still sliding forwards.

**Fix:** it brakes earlier (`delay` 1.2 s), and also checks the way it is *really* moving.

**Result:** the propellers stayed at least 15 cm from the pillar in every test since, including one
where it appeared while the drone flew at 0.6 m/s.

**Tried and dropped:** only allowing for a 0.5 s delay. It still hit the pillar.

**Learned:** a drone slides. Check where it is going, not only where it has been told to go.

## 2026-12-28: The drone waited for ever at a doorway (`98499ae`)

**Seen:** in 1 of about 25 test flights it stopped before a doorway it could see through, and never
went on.

**Cause:** the next room was missing from the map. SLAM only adds a scan after 0.2 m of movement or
a turn of 0.2 rad, so the map never changed while the drone stood still.

**Fix:** if it waits more than 2 s, it slowly turns once on the spot, so SLAM adds more scans.

**Still open:** the bad case has not come back, so this fix is not proven on it. I do not know why
the room was missing from the map that time.

**Learned:** when everything waits for something else to change, nothing does. ROS also keeps
its own logs in `~/.ros/log`, which is how I found this after losing mine.

## 2026-12-28: Turning moved the drone and doubled the walls (`fe1b5f1`)

**Seen:** the drone shook sideways when turning, and struggled to hold its place over the
table. A doorway I had just flown through was blocked on the safety map, so A* found no route.

**Cause:** the simulated optical flow camera averages the movement of whatever floor detail it
sees. When that detail is uneven, turning looks like sliding. PX4 corrected a slide that was not
happening. The table's plain top and edges made it worse, and upset the height too. As the
position jumped, SLAM drew the same walls several times, and the extra ones blocked the doorway.

**Fix:** PX4 trusts optical flow much less (`EKF2_OF_N_MIN` 0.15 to 1.0, `EKF2_OF_N_MAX` 0.5 to
2.0). GPS is off by default, so PX4 uses SLAM's position instead of SLAM only watching.

**Result**, on the same route with turns in every room:

| | Old settings, GPS on | New settings, GPS on | New default, GPS off |
|---|---|---|---|
| Most it moved, turning over the table | 0.88 m | 0.36 m | 0.19 m |
| Most it moved, turning elsewhere | 0.65 m | 0.28 m | 0.25 m |
| Walls on the map off by up to | 30 cm | 3 cm | 3 cm |
| Route to the table room | none | found | found |

**Tried and dropped:** switching optical flow off. PX4 then has no position before SLAM starts,
so it cannot take off.

**Still open:** it moves about 20 cm in a fast turn. If SLAM stops in mid-air, one turn moves it
0.65 m. The real sensor will need its own numbers.

**Learned:** the route planner looked broken, but the fault was three steps earlier: flow
camera, position, map, route. Check what goes into a module before blaming the module.

## 2026-12-28: RViz was empty before takeoff (`fd33b6a`)

**Seen:** RViz showed nothing but "Global Status: Error".

**Cause:** SLAM creates the `map` frame, and it only starts once the drone is in the air.

**Fix:** `scan_filter` publishes a `map` frame until SLAM takes over.

## 2026-12-26: PX4 drifted without GPS (`fb20eb5`)

**Seen:** the position was typically 12 cm wrong, and up to 33 cm, on a loop of the house.

**Cause:** optical flow only measures speed. Small errors add up, and nothing corrects them.

**Fix:** `scan_matcher` finds the drone on SLAM's map ten times a second, and PX4 uses that. The
adapter also holds position when no key is pressed.

**Result:** typically 2 cm wrong, and up to 7 cm, on the same loop.

**Learned:** speed sensors always drift. Something has to recognise fixed things, like walls.

## 2026-12-26: Ghost walls, and SLAM ignoring most scans (`008b3ab`)

**Seen:** walls on the map that do not exist, and about 800 of 1,058 scans skipped.

**Causes:**
- SLAM took its first scan on the ground, where the lidar sees different things.
- The transforms were sent in the wrong order, so SLAM did not yet know where the drone was.

**Fix:** `scan_filter` only passes on scans from above 0.8 m, and `base_footprint` is sent
before `base_link`.

**Tried and dropped:** a wider SLAM search did not help. Running SLAM more often broke the map.

## 2026-12-26: Hit the top of a doorway without GPS (`5c31090`, `008b3ab`)

**Seen:** the drone flew too high and crashed into doorway tops.

**Causes:**
- PX4 used the rangefinder for height. A table below it looks like a change in height.
- PX4 barely trusted the barometer, and flew up to 0.4 m too high.

**Fix:** the rangefinder is not used for height (`EKF2_RNG_A_HMAX` 0), the barometer is trusted
more (`EKF2_BARO_NOISE` 3.5 to 0.5), and the flying height is 1.2 m.

**Still open:** height can be 0.2 m off. The plan is to use the rangefinder again, but treat
sudden jumps as furniture. This is needed before 3D mapping.

## 2026-12-25: Could not take off again after a failed takeoff (`f391a0a`)

**Seen:** PX4 refused to arm after a failed takeoff or a landing.

**Cause:** PX4 goes back to its last mode when it disarms. That was offboard, which fails its
checks once commands stop arriving.

**Fix:** the adapter puts PX4 back in loiter mode, and reports why PX4 refused to arm.

## Ideas for later

- **Turn more while moving.** The drone slows down to turn, and nearly stops for sharp corners. It
  could keep its speed and turn on the way, which would make routes quicker. (Noticed flying
  routes by clicking goals, 2026-12-28.)
- **Plan a whole tour when exploring.** It takes the best edge right now, so it sometimes flies back
  through rooms it has already seen.

## Template

```
## Date: What happened (`commit`)

**Seen:** what it looked like.
**Cause:** why it happened.
**Fix:** what changed.
**Result:** numbers before and after.
**Tried and dropped:** what did not work, and why.
**Still open:** what is not solved.
**Learned:** what to remember next time.
```
