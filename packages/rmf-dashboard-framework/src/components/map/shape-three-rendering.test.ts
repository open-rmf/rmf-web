import { afterEach, describe, expect, it, vi } from 'vitest';

import { debounce } from './shape-three-rendering';

describe('debounce', () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it('invokes callback once after delay when called repeatedly', () => {
    vi.useFakeTimers();
    const callback = vi.fn();
    const debounced = debounce(callback, 300);

    debounced();
    vi.advanceTimersByTime(150);
    debounced();
    vi.advanceTimersByTime(150);
    expect(callback).not.toHaveBeenCalled();

    vi.advanceTimersByTime(150);
    expect(callback).toHaveBeenCalledTimes(1);
  });

  it('cancels pending callback when cancel() is called', () => {
    vi.useFakeTimers();
    const callback = vi.fn();
    const debounced = debounce(callback, 300);

    debounced();
    debounced.cancel();
    vi.advanceTimersByTime(500);
    expect(callback).not.toHaveBeenCalled();
  });
});
