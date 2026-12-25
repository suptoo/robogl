export interface Span { start: number; end: number; line: number; col: number; file?: string }
export type Severity = 'error' | 'warning' | 'info';
export interface Diagnostic {
  code: string;
  severity: Severity;
  message: string;
  /** What to do about it, in one sentence. */
  fix?: string;
  span: Span;
}
export const NOSPAN: Span = { start: 0, end: 0, line: 1, col: 1 };

export class RoboError extends Error {
  /** How far a target was missed, when that is what went wrong. */
  miss?: number;
  constructor(public code: string, message: string, public span: Span = NOSPAN, public fix?: string) {
    super(message);
  }
  toDiagnostic(): Diagnostic {
    return { code: this.code, severity: 'error', message: this.message, fix: this.fix, span: this.span };
  }
}

export class Diagnostics {
  list: Diagnostic[] = [];
  private seen = new Set<string>();
  add(severity: Severity, code: string, span: Span, message: string, fix?: string) {
    const key = `${code}|${span.file}|${span.start}|${message}`;
    if (this.seen.has(key)) return;
    this.seen.add(key);
    this.list.push({ code, severity, message, fix, span });
  }
  error(code: string, span: Span, message: string, fix?: string) { this.add('error', code, span, message, fix); }
  warn(code: string, span: Span, message: string, fix?: string) { this.add('warning', code, span, message, fix); }
  info(code: string, span: Span, message: string, fix?: string) { this.add('info', code, span, message, fix); }
  get hasErrors() { return this.list.some((d) => d.severity === 'error'); }
}

/** Closest known word, for "did you mean". */
export function closest(word: string, options: Iterable<string>): string | undefined {
  let best: string | undefined;
  let bestD = Math.max(1, Math.floor(word.length / 3)) + 1;
  for (const o of options) {
    const d = editDistance(word.toLowerCase(), o.toLowerCase(), bestD);
    if (d < bestD) { bestD = d; best = o; }
  }
  return best;
}
function editDistance(a: string, b: string, cap: number): number {
  if (Math.abs(a.length - b.length) >= cap) return cap;
  let prev = Array.from({ length: b.length + 1 }, (_, i) => i);
  for (let i = 1; i <= a.length; i++) {
    const cur = [i];
    for (let j = 1; j <= b.length; j++) cur[j] = Math.min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (a[i - 1] === b[j - 1] ? 0 : 1));
    prev = cur;
  }
  return prev[b.length];
}

/** Long explanations, shown by `robogl explain CODE` and in the Studio. */
export const EXPLAIN: Record<string, { title: string; body: string }> = {
  L001: { title: 'Unexpected character or word', body: 'The parser found something it cannot fit into the language here. Check for a missing closing brace, a missing ":" between a setting and its value, or a misspelled keyword.' },
  T101: { title: 'Wrong kind of quantity', body: 'Every number in RoboGL carries its physical dimension. A length cannot be used where a mass is wanted, and a turning speed (rad/s) cannot be used where a driving speed (m/s) is wanted. To turn wheel spin into driving speed, multiply it by the wheel radius.' },
  T102: { title: 'Number without a unit', body: 'A bare number such as 30 is ambiguous: 30 degrees and 30 radians are very different robots. Write the unit next to the number: 30deg, 12cm, 250g, 1.5Nm. Zero needs no unit.' },
  T103: { title: 'Unknown name', body: 'Nothing with this name exists here. Names are case-sensitive.' },
  T104: { title: 'Unknown setting', body: 'This part has no setting with that name. `robogl parts NAME` lists all settings a part understands.' },
  T105: { title: 'Setting is missing', body: 'The part cannot be built without this setting and there is no sensible default.' },
  T106: { title: 'Wrong kind of value', body: 'A setting, command or function got a value of the wrong kind, for example text where a position was wanted.' },
  T107: { title: 'Name used twice', body: 'Two things in the same robot or scene have the same name, so a behaviour could not tell them apart.' },
  T108: { title: 'Part cannot go here', body: 'Some parts only make sense in certain places. A Wheel has to be nested in a Motor or Axle so something can spin it.' },
  S201: { title: 'Behaviour peeks at the simulator', body: 'A simulator knows where everything is. A real robot does not. This behaviour reads a value that no sensor on the robot provides, so it will work here and fail on a bench. Use a sensor (Camera, Lidar, Distance, Imu, a servo with feedback, a motor with encoder), or pass the value in as a known constant. Verify blocks may read anything, because they are the referee and not the robot.' },
  S202: { title: 'Joint gives no feedback', body: 'Hobby PWM servos move to the angle you ask for but never report where they are. Reading their angle, speed or load works in simulation only. Use a bus servo such as ST3215 or XM430 if the behaviour needs feedback.' },
  S203: { title: 'Driving a distance needs encoders', body: 'Without encoders a robot cannot know how far its wheels have turned. Use motors with encoders, or drive for a time instead: `steer rover at 0.2m/s` and then `wait 2s`.' },
  B301: { title: 'Joint is too weak', body: 'With the arm in its worst pose, gravity asks this joint for more torque than the motor can produce even when stalled. The robot would sag or fall. RoboGL finds the worst pose inside the joint limits, with the declared payload at the tip.' },
  B302: { title: 'Joint has little margin', body: 'The joint can hold the worst pose, but it would run above its continuous rating (one third of stall unless the part says otherwise). It will get hot, sag and move slowly.' },
  B303: { title: 'No power', body: 'The robot has motors but nothing that supplies electricity. Add a Battery or a WallSupply.' },
  B304: { title: 'Voltage does not fit', body: 'No supply on this robot gives a voltage the part accepts. Too much voltage destroys electronics; too little and it will not start. Add a Regulator or choose another part.' },
  B305: { title: 'Supply cannot deliver the current', body: 'When the motors work hard together they draw more current than the supply is rated for. The voltage drops and controllers reset, which looks like a random software bug.' },
  B306: { title: 'Robot can tip over', body: 'In some pose the centre of mass leaves the area spanned by the points that touch the floor. Make the base wider or heavier, move heavy parts down, or bolt it down with `anchored: yes`.' },
  B307: { title: 'Not enough traction or torque to drive', body: 'The wheels cannot push the robot up the slope it is meant to climb, either because the motors stall or because the tyres slip.' },
  B308: { title: 'Tube bends or breaks', body: 'Bending stress in the tube under the worst load is too close to what the material can take, or the tip sags visibly.' },
  B309: { title: 'Target is out of reach', body: 'The point the behaviour asks for is farther away than the arm is long.' },
  B310: { title: 'Gripper cannot hold this', body: 'Either the object is wider than the gripper opens, or friction times squeezing force is less than the weight of the object.' },
  B311: { title: 'Nothing touches the floor correctly', body: 'The robot is free to move but has fewer than three contact points, so it falls over unless a behaviour balances it.' },
  B312: { title: 'Casters steal the grip', body: 'A stiff robot with two wheels and a caster at each end touches the floor in four points. It rests on whichever are lowest, and that is easily the casters. The driven wheels then have little weight on them and slip, and the odometry is wrong. RoboGL found this in its own AMR-2 design.' },
  R401: { title: 'Behaviour failed while running', body: 'The simulation reached a state the behaviour could not handle. The message says what happened and when.' },
};
