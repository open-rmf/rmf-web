import { Canvas } from '@react-three/fiber';
import { render } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { debounce, ShapeThreeRendering } from './shape-three-rendering';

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

  it('handles cancel() when no timer is pending and allows re-invoking afterward', () => {
    vi.useFakeTimers();
    const callback = vi.fn();
    const debounced = debounce(callback, 300);

    expect(() => debounced.cancel()).not.toThrow();

    debounced();
    debounced.cancel();
    vi.advanceTimersByTime(300);
    expect(callback).not.toHaveBeenCalled();

    debounced();
    vi.advanceTimersByTime(300);
    expect(callback).toHaveBeenCalledTimes(1);
  });
});

describe('ShapeThreeRendering', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it('renders and cleans up without crashing on unmount', () => {
    vi.stubGlobal(
      'ResizeObserver',
      class {
        observe() {}
        unobserve() {}
        disconnect() {}
      },
    );
    const root = render(
      <Canvas>
        <ShapeThreeRendering position={[0, 0, 0]} color="#ff0000" circleShape={true} />
      </Canvas>,
    );
    root.unmount();
  });
});
