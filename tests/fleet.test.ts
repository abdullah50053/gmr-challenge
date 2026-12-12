import { describe, expect, it } from 'vitest';
import { Fleet } from '../src/truth/fleet.js';

describe('robot-to-robot collisions (Rule 17)', () => {
  it('flags two ground robots whose paths cross at the same time', () => {
    const clocks: Record<string, number> = { a: 0, b: 0 };
    const f = new Fleet((id) => clocks[id]);
    f.start('a', 'tls', [-10, 0, 0], 0);
    f.start('b', 'tls', [0, -10, 0], 0);
    clocks.a = 40;
    f.move('a', 'tls', 0, 40, [[-10, 0, 0], [10, 0, 0]]);
    clocks.b = 40;
    const ev = f.move('b', 'tls', 0, 40, [[0, -10, 0], [0, 10, 0]]);
    expect(ev.length).toBe(1);
    expect(ev[0].part).toBe('robot');
    expect(ev[0].with).toBe('a');
  });

  it('does not flag the same crossing at different times', () => {
    const clocks: Record<string, number> = { a: 0, b: 0 };
    const f = new Fleet((id) => clocks[id]);
    f.start('a', 'tls', [-10, 0, 0], 0);
    f.start('b', 'tls', [0, -10, 0], 0);
    clocks.a = 40;
    f.move('a', 'tls', 0, 40, [[-10, 0, 0], [10, 0, 0]]);
    clocks.b = 140;
    expect(f.move('b', 'tls', 100, 140, [[0, -10, 0], [0, 10, 0]])).toHaveLength(0);
  });

  it('flags a drone hovering low over a working arm unit, not one well above it', () => {
    const clocks: Record<string, number> = { u: 100, d: 0 };
    const f = new Fleet((id) => clocks[id]);
    f.start('u', 'ground', [0, 0, 0], 0); // parked, arm out (3.4 m tall)
    f.start('d', 'drone', [20, 0, 0.75], 0);
    clocks.d = 30;
    expect(f.move('d', 'drone', 0, 30, [[20, 0, 3], [0.5, 0, 3]])).toHaveLength(1);
    const g = new Fleet((id) => clocks[id]);
    g.start('u', 'ground', [0, 0, 0], 0);
    g.start('d', 'drone', [20, 0, 0.75], 0);
    expect(g.move('d', 'drone', 0, 30, [[20, 0, 6], [0.5, 0, 6]])).toHaveLength(0);
  });

  it('the fleet-manager query sees a parked robot in the way', () => {
    const f = new Fleet(() => 0);
    f.start('a', 'ground', [5, 0, 0], 0);
    expect(f.wouldConflict('b', 'ground', 0, 20, [[0, 0, 0], [5.5, 0, 0]], 120)).toBe(true);
    expect(f.wouldConflict('b', 'ground', 0, 20, [[0, 0, 0], [0, 8, 0]], 120)).toBe(false);
  });
});
