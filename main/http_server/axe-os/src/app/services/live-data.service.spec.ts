import { LiveDataService } from './live-data.service';

describe('LiveDataService', () => {
  it('keeps unchanged autotune fields when a partial update arrives', () => {
    const merge = (LiveDataService.prototype as any).mergeInfo;
    const full = { power: 20, autotune: { state: 'holding', reason: 'performance_hold', powerW: 20 } };

    const merged = merge(full, { autotune: { powerW: 21 } });

    expect(merged.power).toBe(20);
    expect(merged.autotune).toEqual({ state: 'holding', reason: 'performance_hold', powerW: 21 });
  });
});
