# Test plan

Written down on 26 December 2026 at 00:52, while the first runs were already going: seven chores of *Homes* and four cases of *ActiveDx, set 1* had finished. The homes, cases, code and rules of those two sets were fixed before their first run and were not changed. *Rooms* and *ActiveDx, set 2* had not started.

**Homes** (`homes.json`): made-up homes 201 to 220, two chores each, one try each, code frozen (hash in `results/frozen.txt`), skill saving off. The simulator judges after Astra has finished. Homes 101 to 103 were practice: they showed that "the counter" had two right answers when a sideboard stood in the same room. The wording was fixed and new homes were taken. Runs that end because of a server error are repeated and not counted.

**Rooms** (`rooms.json`): eight chores in the three hand-built kitchens, same rules. Garden and loft were used during development, galley was never tried with Astra.

**ActiveDx, set 1** (`pilot`): 20 hidden cases, 5 each of weak fingers (5 to 8% of the strength left), slippery fingertips (6 to 12% of the friction left), turned camera (5 to 8 degrees) and nothing wrong (the thing is pushed away during the grasp). Every way of examining gets the same recording of the same failed grasp. Chance is 25%. The idea holds if Astra's own tests reach 70% and are at least 20 points better than the next way. If judging from the recording alone is as good, the idea does not hold for such faults, and we say so.

**ActiveDx, set 2** (`pilot2`), added on 26 December after the first cases of set 1 had all been judged correctly from the recording alone: 20 cases with small faults that make only some grasps fail. Weak 10 to 16%, slippery 14 to 25%, camera 3 to 4.5 degrees, and nothing wrong. Everything else as in set 1.

**Changes to the test tool while it ran**: homes 208, 212 and 216 have only three chores, so chore number 3 did not exist there. The tool now counts on from the start of the list. This touches only which chore is asked, not the robot.

**ActiveDx, set 2 started late**: on the first attempt, before any verdict, all 20 cases stopped because the ChatGPT sign-in of the test server had run out. The same cases were started again on the frozen server at 02:02.

**Homes without the middle layer** (`homes_plain`), added at 02:03 on 26 December, after *Homes* had finished with 34 of 40: the same 40 chores with motion planning off and everything the robot learned about its body off. Astra, the cameras and the grasping by motor feel stay. This is a comparison added afterwards, not part of the first plan. It is reported whatever comes out.
