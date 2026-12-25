import type { DimName } from '../lang/units';

/**
 * The type of a setting. "length", "mass" ... are quantities. "vec:X" is a triple,
 * "range:X" is lo..hi, "size" is one length or three.
 */
export type PropType = DimName | 'number' | 'bool' | 'text' | 'color' | 'material' | 'direction' | 'supply' | 'size' | 'place' | `vec:${DimName}` | `range:${DimName}`;
export interface PropSpec { type: PropType; def?: string; doc: string; required?: boolean }
export type Props = Record<string, PropSpec>;
export type KindName =
  | 'Block' | 'Tube' | 'Servo' | 'Motor' | 'Axle' | 'Slider' | 'Wheel' | 'Caster' | 'Foot' | 'Gripper'
  | 'Battery' | 'WallSupply' | 'Regulator' | 'Board' | 'Camera' | 'Lidar' | 'Distance' | 'Imu'
  | 'Box' | 'Ball' | 'Can' | 'Floor' | 'Marker';
export interface Kind { doc: string; where: 'robot' | 'scene'; group: string; props: Props }

const place: Props = {
  at: { type: 'place', doc: 'Where it is attached. Leave out to stack on the parent. A face (top, bottom, front, back, left, right, center) or a position measured from the middle of the parent.' },
  aim: { type: 'direction', def: 'up', doc: 'Which way the part points, seen from its parent: up, down, forward, back, left, right.' },
  turn: { type: 'vec:angle', def: '(0, 0, 0)', doc: 'Extra rotation: roll, pitch, yaw.' },
  color: { type: 'color', doc: 'Colour in the 3D view.' },
};
const heft = (m: string, size: string): Props => ({
  mass: { type: 'mass', def: m, doc: 'Mass.' },
  size: { type: 'size', def: size, doc: 'Outer size: (x, y, z), or one length for a cube.' },
});
const electric: Props = {
  voltage: { type: 'range:voltage', doc: 'Voltages it accepts.' },
  power: { type: 'supply', doc: 'The battery or regulator that feeds it. Leave out to let RoboGL choose one that fits.' },
};
const actuator: Props = {
  ...electric,
  at_voltage: { type: 'voltage', doc: 'Voltage at which stall, speed and stall_current were measured.' },
  stall: { type: 'torque', required: true, doc: 'Torque at which it stops turning.' },
  speed: { type: 'spin', required: true, doc: 'Speed without load.' },
  stall_current: { type: 'current', def: '1A', doc: 'Current drawn when stalled.' },
  idle_current: { type: 'current', def: '50mA', doc: 'Current drawn when turning freely.' },
  continuous: { type: 'number', def: '33%', doc: 'Share of stall torque it may hold for a long time.' },
  rotor: { type: 'number', def: '0.004', doc: 'Inertia of the spinning motor seen at the output, in kg*m^2.' },
  friction: { type: 'number', def: '3%', doc: 'Gear friction as a share of stall torque.' },
  source: { type: 'text', doc: 'Where the numbers come from.' },
};

export const KINDS: Record<KindName, Kind> = {
  Block: { group: 'Structure', where: 'robot', doc: 'A solid piece: a base, a chassis plate, a bracket or ballast.', props: {
    ...place, size: { type: 'size', def: '5cm', doc: 'Outer size: (x, y, z), or one length for a cube.' }, mass: { type: 'mass', doc: 'Mass. Leave out to work it out from the material.' },
    material: { type: 'material', def: 'pla', doc: 'pla, petg, abs, aluminium, steel, carbon, wood, acrylic, rubber or foam.' }, fill: { type: 'number', def: '35%', doc: 'How much of the volume is solid.' },
    round: { type: 'bool', def: 'no', doc: 'A cylinder instead of a box.' }, anchored: { type: 'bool', def: 'no', doc: 'Bolted to the ground.' }, grip: { type: 'number', def: '0.5', doc: 'Friction of its surface.' } } },
  Tube: { group: 'Structure', where: 'robot', doc: 'A hollow link. The next part attaches at its far end.', props: {
    ...place, length: { type: 'length', required: true, doc: 'Length.' }, diameter: { type: 'length', def: '20mm', doc: 'Outer diameter.' }, wall: { type: 'length', def: '2mm', doc: 'Wall thickness.' },
    material: { type: 'material', def: 'aluminium', doc: 'pla, petg, abs, aluminium, steel, carbon, wood or acrylic.' }, mass: { type: 'mass', doc: 'Mass. Leave out to work it out from the material.' }, grip: { type: 'number', def: '0.4', doc: 'Friction of its surface.' } } },
  Servo: { group: 'Motion', where: 'robot', doc: 'A joint with limits that moves to an angle and holds it.', props: {
    ...place, ...heft('55g', '(40mm, 20mm, 40mm)'), ...actuator,
    axis: { type: 'direction', def: 'side', doc: 'What it turns about: up, side or forward.' }, range: { type: 'range:angle', def: '-90deg..90deg', doc: 'Allowed angles.' }, home: { type: 'angle', def: '0', doc: 'Angle at the start.' },
    feedback: { type: 'bool', def: 'no', doc: 'Reports its angle, speed and load.' }, droop: { type: 'angle', def: '4deg', doc: 'How far it is off target when it pushes with full force.' } } },
  Motor: { group: 'Motion', where: 'robot', doc: 'A gearmotor that spins freely. Nest a Wheel in it.', props: {
    ...place, ...actuator, mass: { type: 'mass', def: '100g', doc: 'Mass.' }, diameter: { type: 'length', def: '25mm', doc: 'Body diameter.' }, length: { type: 'length', def: '50mm', doc: 'Body length.' },
    encoder: { type: 'bool', def: 'no', doc: 'Can measure how far it has turned.' } } },
  Axle: { group: 'Motion', where: 'robot', doc: 'A free-spinning axle without a motor.', props: { ...place, mass: { type: 'mass', def: '20g', doc: 'Mass.' }, diameter: { type: 'length', def: '8mm', doc: 'Diameter.' }, length: { type: 'length', def: '20mm', doc: 'Length.' } } },
  Slider: { group: 'Motion', where: 'robot', doc: 'A linear actuator or lift that moves along a line.', props: {
    ...place, ...electric, ...heft('200g', '(40mm, 40mm, 40mm)'), axis: { type: 'direction', def: 'up', doc: 'Direction of travel.' }, range: { type: 'range:length', def: '0cm..10cm', doc: 'Allowed travel.' }, home: { type: 'length', def: '0', doc: 'Position at the start.' },
    at_voltage: { type: 'voltage', doc: 'Voltage at which force and speed were measured.' }, force: { type: 'force', required: true, doc: 'Force at which it stops.' }, speed: { type: 'speed', required: true, doc: 'Speed without load.' }, stall_current: { type: 'current', def: '1A', doc: 'Current drawn when stalled.' }, idle_current: { type: 'current', def: '50mA', doc: 'Current drawn without load.' },
    continuous: { type: 'number', def: '50%', doc: 'Share of full force it may hold for a long time.' }, rotor: { type: 'mass', def: '500g', doc: 'Inertia of the motor seen as moving mass.' }, friction: { type: 'number', def: '5%', doc: 'Friction as a share of full force.' }, feedback: { type: 'bool', def: 'yes', doc: 'Reports its position.' }, droop: { type: 'length', def: '1mm', doc: 'How far it is off target at full force.' }, source: { type: 'text', doc: 'Where the numbers come from.' } } },
  Wheel: { group: 'Motion', where: 'robot', doc: 'A wheel. Goes inside a Motor or an Axle.', props: { color: place.color, diameter: { type: 'length', def: '65mm', doc: 'Diameter.' }, width: { type: 'length', def: '26mm', doc: 'Width.' }, mass: { type: 'mass', def: '40g', doc: 'Mass.' }, grip: { type: 'number', def: '0.9', doc: 'Friction of the tyre.' }, gap: { type: 'length', def: '5mm', doc: 'Distance from the motor.' } } },
  Caster: { group: 'Motion', where: 'robot', doc: 'A ball that rolls or slides in any direction, for balance.', props: { ...place, diameter: { type: 'length', def: '20mm', doc: 'Diameter.' }, mass: { type: 'mass', def: '20g', doc: 'Mass.' }, grip: { type: 'number', def: '0.02', doc: 'Friction. Low for a rolling ball.' } } },
  Foot: { group: 'Motion', where: 'robot', doc: 'A round rubber foot for the end of a leg.', props: { ...place, diameter: { type: 'length', def: '20mm', doc: 'Diameter.' }, mass: { type: 'mass', def: '10g', doc: 'Mass.' }, grip: { type: 'number', def: '1.0', doc: 'Friction.' } } },
  Gripper: { group: 'Motion', where: 'robot', doc: 'Two fingers that open and close together.', props: {
    ...place, ...electric, mass: { type: 'mass', def: '90g', doc: 'Mass with fingers.' }, palm: { type: 'size', def: '(30mm, 70mm, 30mm)', doc: 'Size of the palm.' }, finger: { type: 'length', def: '50mm', doc: 'Finger length.' }, opening: { type: 'length', def: '60mm', doc: 'Widest gap between the fingers.' },
    force: { type: 'force', def: '10N', doc: 'Squeezing force of each finger.' }, speed: { type: 'speed', def: '80mm/s', doc: 'Finger speed.' }, grip: { type: 'number', def: '1.0', doc: 'Friction of the finger pads.' }, stall_current: { type: 'current', def: '0.8A', doc: 'Current while squeezing.' }, starts: { type: 'text', def: '"open"', doc: '"open" or "closed" at the start.' } } },
  Battery: { group: 'Electronics', where: 'robot', doc: 'Stores energy. Everything electric needs one, or a WallSupply.', props: { ...place, ...heft('180g', '(100mm, 34mm, 24mm)'), voltage: { type: 'voltage', required: true, doc: 'Nominal voltage.' }, capacity: { type: 'charge', required: true, doc: 'Capacity.' }, max_current: { type: 'current', required: true, doc: 'Most current it may deliver for long.' }, resistance: { type: 'resistance', def: '0.03ohm', doc: 'Internal resistance.' }, charge: { type: 'number', def: '100%', doc: 'Charge at the start.' } } },
  WallSupply: { group: 'Electronics', where: 'robot', doc: 'A mains adapter with a cable. Never runs empty.', props: { voltage: { type: 'voltage', required: true, doc: 'Output voltage.' }, max_current: { type: 'current', required: true, doc: 'Rated current.' } } },
  Regulator: { group: 'Electronics', where: 'robot', doc: 'Turns the battery voltage into another one.', props: { ...place, ...heft('20g', '(40mm, 20mm, 12mm)'), output: { type: 'voltage', required: true, doc: 'Output voltage.' }, max_current: { type: 'current', required: true, doc: 'Rated output current.' }, efficiency: { type: 'number', def: '90%', doc: 'Share of power that gets through.' }, power: electric.power } },
  Board: { group: 'Electronics', where: 'robot', doc: 'A controller or computer.', props: { ...place, ...heft('25g', '(70mm, 50mm, 12mm)'), ...electric, draw: { type: 'power', def: '1W', doc: 'Power it uses.' } } },
  Camera: { group: 'Sensors', where: 'robot', doc: 'Sees objects in its cone and reports where they are, with noise. Looks along its up direction.', props: { ...place, ...heft('12g', '(25mm, 24mm, 9mm)'), view: { type: 'angle', def: '62deg', doc: 'Full width of the view cone.' }, reach: { type: 'length', def: '1.5m', doc: 'How far it can recognise objects.' }, noise: { type: 'length', def: '2mm', doc: 'Typical position error.' }, rate: { type: 'frequency', def: '30Hz', doc: 'Pictures per second.' } } },
  Lidar: { group: 'Sensors', where: 'robot', doc: 'Measures distance all around in a flat plane.', props: { ...place, ...heft('170g', '(76mm, 76mm, 41mm)'), reach: { type: 'length', def: '8m', doc: 'Longest distance.' }, rays: { type: 'number', def: '72', doc: 'Rays per turn that are simulated.' }, noise: { type: 'length', def: '10mm', doc: 'Typical error.' }, rate: { type: 'frequency', def: '10Hz', doc: 'Turns per second.' } } },
  Distance: { group: 'Sensors', where: 'robot', doc: 'Measures distance straight ahead, along its up direction. Use `aim: forward`.', props: { ...place, ...heft('9g', '(20mm, 45mm, 15mm)'), reach: { type: 'length', def: '4m', doc: 'Longest distance.' }, cone: { type: 'angle', def: '2deg', doc: 'Width of the beam. It reports the nearest thing inside.' }, noise: { type: 'length', def: '3mm', doc: 'Typical error.' }, rate: { type: 'frequency', def: '30Hz', doc: 'Readings per second.' } } },
  Imu: { group: 'Sensors', where: 'robot', doc: 'Measures tilt and turning speed.', props: { ...place, ...heft('3g', '(20mm, 15mm, 3mm)'), noise: { type: 'angle', def: '0.3deg', doc: 'Typical tilt error.' }, rate: { type: 'frequency', def: '200Hz', doc: 'Readings per second.' } } },
  Box: { group: 'Scene', where: 'scene', doc: 'A box. It can be moved if it has a mass, otherwise it is part of the scenery.', props: { at: { type: 'vec:length', def: '(0, 0, 0)', doc: 'Position of the middle of its underside.' }, turn: place.turn, size: { type: 'size', def: '5cm', doc: 'Size: (x, y, z), or one length for a cube.' }, mass: { type: 'mass', doc: 'Mass. Leave out for something fixed, such as a wall, table or ramp.' }, grip: { type: 'number', def: '0.6', doc: 'Friction.' }, bounce: { type: 'number', def: '0', doc: '0 stays down, 1 bounces back fully.' }, color: place.color } },
  Ball: { group: 'Scene', where: 'scene', doc: 'A ball.', props: { at: { type: 'vec:length', def: '(0, 0, 0)', doc: 'Position of its lowest point.' }, diameter: { type: 'length', def: '4cm', doc: 'Diameter.' }, mass: { type: 'mass', doc: 'Mass. Leave out for something fixed.' }, grip: { type: 'number', def: '0.6', doc: 'Friction.' }, bounce: { type: 'number', def: '0.4', doc: '0 stays down, 1 bounces back fully.' }, color: place.color } },
  Can: { group: 'Scene', where: 'scene', doc: 'An upright cylinder: a can, a cup, a post.', props: { at: { type: 'vec:length', def: '(0, 0, 0)', doc: 'Position of the middle of its underside.' }, turn: place.turn, diameter: { type: 'length', def: '6cm', doc: 'Diameter.' }, height: { type: 'length', def: '10cm', doc: 'Height.' }, mass: { type: 'mass', doc: 'Mass. Leave out for something fixed.' }, grip: { type: 'number', def: '0.6', doc: 'Friction.' }, bounce: { type: 'number', def: '0', doc: '0 stays down, 1 bounces back fully.' }, color: place.color } },
  Floor: { group: 'Scene', where: 'scene', doc: 'The ground. Every scene has one; write it down to change it.', props: { grip: { type: 'number', def: '0.8', doc: 'Friction.' }, color: place.color } },
  Marker: { group: 'Scene', where: 'scene', doc: 'A flat coloured spot to aim for. Nothing collides with it.', props: { at: { type: 'vec:length', def: '(0, 0, 0)', doc: 'Position.' }, diameter: { type: 'length', def: '8cm', doc: 'Diameter.' }, color: place.color } },
};
export const ROBOT_PROPS: Props = {
  payload: { type: 'mass', def: '0', doc: 'Heaviest thing it must carry at the gripper, or on top if it has none. Buildability checks assume this load.' },
  climb: { type: 'angle', def: '0', doc: 'Steepest slope it must drive up.' },
  balances: { type: 'bool', def: 'no', doc: 'It keeps upright by itself, so the tip-over check is skipped.' },
};
export const ROBOT_PLACE: Props = {
  at: { type: 'vec:length', def: '(0, 0, 0)', doc: 'Position on the floor.' },
  heading: { type: 'angle', def: '0', doc: 'Which way it faces.' },
};
export const SCENE_PROPS: Props = {
  gravity: { type: 'accel', def: '1gee', doc: 'Gravity. The Moon is 0.165gee, Mars 0.38gee.' },
  wind: { type: 'vec:speed', def: '(0, 0, 0)', doc: 'Wind that pushes on every body.' },
  step: { type: 'time', def: '1ms', doc: 'Time step of the physics.' },
  noise: { type: 'number', def: '100%', doc: 'Scales the noise of all sensors.' },
};

export interface Material { density: number; E: number; yield: number }
export const MATERIALS: Record<string, Material> = {
  pla: { density: 1240, E: 3.3e9, yield: 50e6 }, petg: { density: 1270, E: 2.1e9, yield: 45e6 }, abs: { density: 1040, E: 2.1e9, yield: 38e6 },
  aluminium: { density: 2700, E: 69e9, yield: 240e6 }, steel: { density: 7850, E: 200e9, yield: 250e6 }, carbon: { density: 1600, E: 70e9, yield: 500e6 },
  wood: { density: 600, E: 9e9, yield: 40e6 }, acrylic: { density: 1180, E: 3.0e9, yield: 65e6 }, rubber: { density: 1100, E: 0.05e9, yield: 10e6 }, foam: { density: 30, E: 0.02e9, yield: 0.5e6 },
};
export const COLORS: Record<string, string> = {
  red: '#d9483b', orange: '#e8842c', yellow: '#e9b92f', green: '#3f9c62', teal: '#1f9c94', blue: '#3a76d0', purple: '#7b5cc4', pink: '#d9689b',
  white: '#eef0f2', silver: '#b9c0c7', gray: '#7d868f', grey: '#7d868f', black: '#23282d', brown: '#8d6644', graphite: '#3b4249', cream: '#ece3cf',
};
export const DIRECTIONS: Record<string, [number, number, number]> = { up: [0, 0, 1], down: [0, 0, -1], forward: [1, 0, 0], back: [-1, 0, 0], left: [0, 1, 0], right: [0, -1, 0], side: [0, 1, 0] };
export const FACES = ['top', 'bottom', 'front', 'back', 'left', 'right', 'center'];
