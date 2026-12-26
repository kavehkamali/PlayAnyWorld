# PlayAnyWorld

**A home robot that works in any given world, from a prompt.** Give it a room it has never seen and a chore in plain words. A large language model, GPT-6.3 Astra, steers a Unitree G1-D with cameras and motor readings only.

[**Open the playground**](https://kavehkamali.github.io/PlayAnyWorld/play/) · [Project page and results](https://kavehkamali.github.io/PlayAnyWorld/) · [Mirror on Hugging Face](https://huggingface.co/spaces/kaveh-kamali/PlayAnyWorld) · Sister project: [ActiveDx](https://github.com/kavehkamali/ActiveDx)

[![A scored run: the robot puts a pear in a wooden bowl](page/media/teaser.jpg)](https://kavehkamali.github.io/PlayAnyWorld/)

In the playground you can watch recorded Astra runs in 3D, make your own home and share it as a link, steer the robot yourself, and break it. None of that needs an account. For live Astra, bring your own OpenAI key there, or run the project on your computer and sign in with a ChatGPT plan:

```bash
npm install
```

```bash
npm run dev
```

Then open http://localhost:5241 and press **Connect ChatGPT**. Usage counts against your own plan. The login is kept by the local server in `~/.config/homebot`, readable only by you, and is never sent to the page.

## How it works

| Layer | Rate | Where |
|---|---|---|
| Astra: looks, decides, picks a skill | every few seconds | `src/agent` |
| Skills: driving, arm motion, grasping by motor feel | 50 Hz | `src/brain` |
| Physics (MuJoCo) and rendering | 500 Hz | `src/world`, `src/view` |

## What the robot is allowed to know

Astra's only inputs are the robot's three cameras (two-lens head, left wrist, right wrist) and motor feedback (position, speed, torque), plus your chat message and the robot's own body measurements.

- **Distance** is computed by comparing the pixels of the two head lenses (`src/brain/stereo.js`). No depth is taken from the simulator.
- **Map**: the robot turns once on the spot and draws a floor map from its pictures. No furniture list.
- **Position** comes from counting wheel turns, corrected by matching new pictures to that map.
- **Grip** is felt through finger motor load. No touch sensors.
- **Letting go**: the arm lowers until its motors feel the surface, the grip loosens and the thing settles flat, then the fingers open slowly. If the finger motors still feel a load on the way out, the hand goes back, shakes loose and leaves another way. Over a container the hand opens, then turns level so that nothing can lie on the fingers, and moves two fingers past each other if something is clamped between them.
- **Two arms** are solid to each other, also what they hold. The other arm moves aside when the way is tight. Among all poses that reach, the arms prefer relaxed, human-like ones: elbow low, wrist nearly straight.

The code is split to enforce this. `src/world` knows everything and hands the brain two ports: `motorPort()` and `cameraPort()` (pixels). `src/brain` and `src/agent` never import from the world. `node test/no_leak.js` checks this, and also runs two worlds that differ only in hidden object positions and requires everything returned to Astra to be identical.

To inspect a real session, press the arrows button at the top left: it shows every word and picture sent to Astra and every answer.

Simplified: camera pictures have no sensor noise or blur, lens and joint calibration is exact, and physics uses simple shapes. Lens spacing (6 cm) is assumed.

## How it moves

`src/brain/motion` is a dictionary of general motion generators. They know the robot's body and the points its cameras measured, never a task, a room or a kind of thing.

- **Arms**: `direct`, `line`, `optimal` (live optimisation), `around` (optimiser started over, beside and behind), `flow` (a small flow-matching model trained on random boxes, polished by the optimiser), `explore` (search trees). `auto` takes the quickest one that keeps clear. One timing law drives them as fast as every motor allows, and moves flow into each other.
- **Wheels**: `sweep` (turns while rolling, no stops), curves, and stop-and-turn, forwards and backwards, are checked against the camera map. Every full stop counts as 0.6 s extra, so a flowing way wins unless it is clearly slower. The way is followed with feedback and planned again when something new is seen.
- **Fingers**: close by motor feel, at speeds learned separately for fingertip pinches and whole-hand wraps.
- Astra can change style (`normal`, `careful`, `tight`, `gentle`) or generator with `set_motion`.

**Seeing and switching it** (buttons at the top left):

- *Motion planning*: switch planning off (straight moves, a stop at every point, arms do not avoid things) and show or hide the plans. Plans are drawn on a layer that the robot's cameras do not render; the cards show the chosen way, all ways it was compared with, and for drives the floor map made by the cameras.
- *What it learned*: every trained value, the untrained value next to it, where it is used and how often it was used in this room. *Use it* switches all of them off to compare.

**Training rooms** (Gym: hands, arms, wheels): press **Train**. The robot practises on plain shapes and measures itself with its own cameras and motors: closing speed, how fast to let go so that things stay put, how far the closing hand pulls a thing along, which grips hold, fingertip friction (kept only after three clean slips, otherwise a default is used), motor delay, arm speed, wheel slip. It needs no Astra. Results go to `skills/robot/learned.json` and are used in every room. Add `&untrained` to the address to try without them.

`node test/motion.js` measures speed, accuracy and smoothness; `TRAINED=1` uses the learned values. `node test/flow.js` compares the arm generators. `tools/flow` makes practice data and trains the model.

## Any world

`src/world/make.js` turns a number, or a plan drawn in the playground, into a home: furniture, things, a place for the robot, chores, and a test for each chore. Add `?world=123` to the address to open home 123. The robot gets none of this; it has to look.

## Scored runs

| Test, 26 December 2026 | Chores done |
|---|---|
| 20 made-up homes, new to Astra and the robot, one try each | 34 of 40 (85%, 95% range 71 to 93%) |
| The same 40 chores without motion planning and learned body numbers | 31 of 40 (a difference too small to prove anything) |
| Three hand-built kitchens, two of them used during development | 6 of 8 |

All in simulation. The plan, its changes and every single run are in [`bench`](bench/PLAN.md).

```bash
node bench/run.js homes bench/homes.json 1
```

runs real Astra chores in unseen homes in a hidden Chrome (server on port 5251: `PORT=5251 npm run dev`). `src/world/score.js` decides from the simulator, after Astra has finished, whether the chore was done. The verdict goes to `bench/results` and never to the robot or to Astra. The tables on the project page are made from these files.

## Checks and assets

`npm test` runs the leak test, builds many made-up homes and checks that everything stands still and no chore is done from the start, and measures speed, accuracy and smoothness of the motions. `npm run site` builds the public pages into `dist/`.

`tools/` rebuilds everything in `public/`: `fetch_*.sh` download sources into `assets-src/`, `build_model.py` writes the physics model, `build_robot_glb.py` the robot mesh, and `build_scene.py` models the rooms and bakes their light in Blender.

## Limits

This is a simulation; nothing here has been tested on a real robot. "Any world" is the goal and the way the test is set up, not a proven claim. Astra is a paid closed model, so results can change when it changes.

## Credits and licences

- Robot: Unitree G1-D and Dex3-1 models, Unitree Robotics, BSD-3-Clause. This project is not affiliated with Unitree, NVIDIA or OpenAI.
- Kitchen appliances and props: [NVIDIA PhysicalAI Kitchen assets](https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF), CC BY 4.0, modified.
- Textures, scanned things and skies: [Poly Haven](https://polyhaven.com), CC0.
- MuJoCo (Apache 2.0), three.js, postprocessing and n8ao.

The project's own code is under the [MIT licence](LICENSE): use it for anything, also commercially, if you keep the copyright notice. The third-party parts above keep their own licences, see [THIRD_PARTY.md](THIRD_PARTY.md).
