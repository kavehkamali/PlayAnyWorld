# Skills

Everything the robot has learned is here, one small text file per skill. Delete or edit any file freely. The robot works without them, only slower.

- `robot/` its own body, hands and gripping. Numbers allowed. Shared by all scenes.
- `robot/learned.json` what the robot measured about itself in the training rooms (Gym: hands, arms, wheels): fingertip friction (only once it was measured well enough), how fast fingers may close, which grips hold, motor delay, arm speed, wheel slip. Used in every scene. `server/robot.js` lists the only values it may hold, each within bounds. Delete it and the robot works from its plan alone.
- `scenes/<scene>/places/` how to act in that scene.
- `scenes/<scene>/tasks/` how to do chores in that scene.

A scene only ever gets its own skills, never those of another scene. Scene skills hold no numbers, no sizes and no positions.

After every chore Astra reviews what it did and how long it took, compares it with `scenes/<scene>/runs.json`, and adds, improves or drops skills by itself. A change is on trial: if the next run of the same chore is clearly slower than the best one, or does not finish, the skills of the best run are put back. The version before each change is kept in `old/`.

Astra gets the files of the robot and of the scene it is in at the start of a chore. `server/skills.js` refuses a skill that holds measurements of a room, or says where an object is; `node test/no_leak.js` checks every file again. A word check cannot catch every possible hint, so have a look now and then.

The last line of a file (`<!-- ... -->`) says who saved it. It is never sent to Astra.
