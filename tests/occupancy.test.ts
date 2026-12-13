import { describe, expect, it } from 'vitest';
import { OccupancyGrid, FREE, OCC, UNKNOWN } from '../src/pipeline/occupancy.js';

describe('occupancy free-space carving (collision regressions)', () => {
  const g = new OccupancyGrid(0.15);
  // the cell holding (0.05, 0.05, 0.40): centre at the middle of its 15 cm cube
  const [i, j, k] = [g.ix(0.05), g.iy(0.05), g.iz(0.4)];
  const [cx, cy, cz] = g.center(i, j, k);

  it('a ray through the cell centre clears it', () => {
    g.integrateRay(cx - 3, cy, cz, cx + 3, cy, cz, true);
    expect(g.state(i, j, k)).toBe(FREE);
  });

  it('rays clipping a cell that returned a hit do not clear it (a thin leg or rail may fill the rest)', () => {
    const h = new OccupancyGrid(0.15);
    // one return from the cell (a thin leg), then many rays passing 7 cm from its centre in y and z
    h.integrateRay(cx - 3, cy, cz, cx, cy, cz, true);
    for (let n = 0; n < 20; n++) h.integrateRay(cx - 3, cy + 0.07, cz + 0.07, cx + 3, cy + 0.07, cz + 0.07, true);
    expect(h.state(i, j, k)).toBe(OCC);
  });

  it('off-centre rays clear a never-hit cell for the drone only (ground robots still see it as unknown)', () => {
    const h = new OccupancyGrid(0.15);
    h.integrateRay(cx - 3, cy + 0.07, cz + 0.07, cx + 3, cy + 0.07, cz + 0.07, true);
    expect(h.state(i, j, k)).toBe(UNKNOWN);
    expect(h.stateAirIdx(h.idx(i, j, k))).toBe(FREE);
  });
});
