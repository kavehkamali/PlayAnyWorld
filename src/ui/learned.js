// What each trained value means, in plain words, and where the robot puts it to use. `plain` is what an untrained robot assumes.
const times = v => `${(+v).toFixed(2).replace(/\.?0+$/, '')}×`, cms = v => `${(v * 100).toFixed(0)} cm/s`, pct = v => `${Math.round(v * 100)}%`;
export const LEARNED = {
  hands: { title: 'Hands', gym: 'gym_hands', rows: [
    { id: 'wrap', name: 'Closing around a thing', plain: .07, show: cms, use: 'Speed of the fingers whenever the whole hand takes hold' },
    { id: 'touch', name: 'Fingertip pinch', plain: .07, show: cms, use: 'Speed of the fingertips whenever they pinch something small' },
    { id: 'let', name: 'Letting go', plain: .6, show: v => `${(+v).toFixed(1)} rad/s`, use: 'How fast the fingers open in the first moment of a release, so that the thing stays where it stands' },
    { id: 'draw', name: 'Pull of the closing hand', plain: 0, show: v => `${(v * 100).toFixed(1)} cm`, use: 'Where a thing really sits in the hand after the fingers closed, so that it is set down on the right spot' },
    { id: 'grips', name: 'Which grip holds best', use: 'The robot prefers grips that held more often when it chooses how to pick', bars: { curl: 'Whole hand', two: 'Two fingers', one: 'One finger' }, show: pct },
    { id: 'friction', name: 'Fingertip friction', plain: .9, show: v => (+v).toFixed(2), use: 'How hard the fingers press', none: 'No reliable measurement yet, the standard 0.9 is used' } ] },
  arms: { title: 'Arms', gym: 'gym_arms', rows: [
    { id: 'quick', name: 'Free arm speed', plain: 1, show: times, use: 'Top speed of every arm move that is not close to a touch' },
    { id: 'clear', name: 'Distance to things', plain: .05, show: v => `${(v * 100).toFixed(0)} cm`, use: 'Room the arm planner keeps when it goes around something' },
    { id: 'follow', name: 'Motor delay', show: v => { const m = Math.max(...Object.values(v)) * 1000; return m < 1 ? 'under 1 ms' : `up to ${m.toFixed(0)} ms`; }, use: 'Every arm motor aims ahead by its own delay, so the hand stays on its path' } ] },
  wheels: { title: 'Wheels', gym: 'gym_wheels', rows: [
    { id: 'a', name: 'Push-off without slipping', plain: 1, show: v => `${(+v).toFixed(2)} m/s²`, use: 'How hard every drive speeds up and brakes' },
    { id: 'turn', name: 'Real turn per counted turn', plain: 1, show: v => `${(v * 100).toFixed(1)}%`, use: 'Corrects the heading on every drive' },
    { id: 'roll', name: 'Real metre per counted metre', plain: 1, show: v => `${(v * 100).toFixed(1)}%`, use: 'Corrects the distance on every drive' } ] },
};
/** Names of the planners' ways, for people. */
export const WAYS = { direct: 'Straight', line: 'Straight line', optimal: 'Optimised', around: 'Around', flow: 'Learned flow', explore: 'Searched', sweep: 'Flowing', 'sweep back': 'Flowing, backwards', corners: 'Stop and turn', 'corners back': 'Stop and turn, backwards', straight: 'Straight' };
export const wayName = k => WAYS[k] ?? (/^curve/.test(k) ? `Curve${/back/.test(k) ? ', backwards' : ''}` : k);
