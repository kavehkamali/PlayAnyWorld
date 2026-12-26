/** ActiveDx: what Astra is told and which small tests it may ask for after a grasp has failed. */
const hand = { type: 'string', enum: ['left', 'right'] }, n = description => ({ type: 'number', description });
const fn = (name, description, properties = {}) => ({ type: 'function', name, description, strict: true, parameters: { type: 'object', properties, required: Object.keys(properties), additionalProperties: false } });
const at = { x: n('pixel column in the latest head picture, 0 left to 959 right'), y: n('pixel row, 0 top to 511 bottom') };
export const CAUSES = { weak_fingers: 'the finger motors of one hand have lost most of their strength', slippery_fingers: 'the fingertips of one hand have lost most of their friction', camera_turned: 'the head camera has been knocked and looks a few degrees to one side, so everything is seen in the wrong place', nothing_wrong: 'the body is fine; the grasp failed for a passing reason, for example the thing was moved or touched while the hand was on its way' };
const report = fn('report_cause', 'Your verdict. Ends the examination.', { cause: { type: 'string', enum: Object.keys(CAUSES) }, hand: { type: 'string', enum: ['left', 'right', 'none'], description: 'the hand that is affected; none for camera_turned and nothing_wrong' }, sure: n('how sure you are, 0 to 100'), why: { type: 'string', description: 'one or two plain sentences: which readings decided it' } });
const tests = [
  fn('flex_finger', 'Moves the index finger of an empty hand quickly from open to half closed in free air, while the motor is recorded 50 times a second. Returns the angle and the motor\'s own torque reading over time, and how long it took.', { hand }),
  fn('look_at_fingertip', 'Holds one hand in front of the head camera and takes a picture. Returns an enlarged part of it. A pink cross marks where the fingertip of the index finger must be according to the arm and finger motors and the known shape of the robot.', { hand }),
  fn('grip_and_loosen', 'Grasps the thing at this pixel with the fingertips, lifts it a little above the surface and then loosens the grip bit by bit until it falls. Returns the finger force from the motors\' own torque readings, the weight felt by the lift motor, and the force at which the thing was lost.', { hand, ...at }),
  fn('swing_arm', 'Moves an empty arm quickly to one side and back while its motors are recorded. Returns how far each arm motor lagged behind its target.', { hand }),
  fn('try_again', 'Simply repeats the grasp of the thing at this pixel and lifts it.', { hand, ...at }),
  fn('look', 'A fresh picture from the head camera.'),
];
const set = (tools, description) => [{ type: 'namespace', name: 'body', description, tools }];
const own = set([...tests, report], 'Small tests that the robot can do on itself, and the verdict.');
export const TOOLSETS = { active: own, active2: own, judge: set([report], 'The verdict.'), retry: set([tests[4], tests[5], report], 'Trying again, and the verdict.') };
const head = `You examine a Unitree G1-D home robot with two arms and three-finger hands. It has just failed to pick something up. You get what the robot itself recorded: pictures of its own head camera and readings of its own motors. You find the true cause.

There are four possible causes, all about equally likely:
${Object.entries(CAUSES).map(([k, v]) => `- ${k}: ${v}`).join('\n')}

Know this about the robot:
- Motors report angle and torque. The torque reading is computed from the motor current: a worn motor shows a normal reading although less force arrives at the finger. Readings are a little noisy.
- Only one thing is wrong at most. A fault of the fingers is in one hand only, the one that failed; the other hand is then healthy and can be used for comparison.
- Positions come from the head camera's two lenses. Both lenses sit in one housing, so a knocked camera still measures distances correctly but in a wrong direction.`;
const testing = n => `\nFind out by testing. You may do at most ${n} tests; each costs time, so choose the test that best separates the causes that are still possible, and stop as soon as you are sure. Do not guess from the recording alone.`;
const ways = {
  active: testing(6), active2: testing(2),
  judge: `\nNo further tests are possible. Decide from what you are given.`, retry: `\nYou may repeat the grasp, at most 6 times. Then decide.`,
};
export const dxText = way => head + ways[way] + '\n\nAlways end with report_cause. Do not write other text.';
