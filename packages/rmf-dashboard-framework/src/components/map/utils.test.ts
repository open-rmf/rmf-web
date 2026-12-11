import type { AffineImage } from 'api-client';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { loadAffineImage } from './utils';

function makeAffineImage(overrides: Partial<AffineImage> = {}): AffineImage {
  return {
    name: 'test_map',
    data: 'https://example.com/map.png',
    encoding: 'png',
    scale: 1,
    x_offset: 0,
    y_offset: 0,
    yaw: 0,
    ...overrides,
  };
}

function createMockImageClass(options: {
  onSetSrc?: (img: EventTarget) => void;
  complete?: boolean;
  naturalWidth?: number;
} = {}) {
  const instances: Array<{
    img: EventTarget;
    addSpy: ReturnType<typeof vi.spyOn>;
    removeSpy: ReturnType<typeof vi.spyOn>;
  }> = [];

  class MockImage extends EventTarget {
    complete = options.complete ?? false;
    naturalWidth = options.naturalWidth ?? 0;
    private _src = '';

    constructor() {
      super();
      const addSpy = vi.spyOn(this as EventTarget, 'addEventListener');
      const removeSpy = vi.spyOn(this as EventTarget, 'removeEventListener');
      instances.push({ img: this, addSpy, removeSpy });
    }

    get src() {
      return this._src;
    }

    set src(value: string) {
      this._src = value;
      options.onSetSrc?.(this);
    }
  }

  return { MockImage, instances };
}

describe('loadAffineImage', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it('rejects immediately when image data is empty', async () => {
    const { MockImage, instances } = createMockImageClass();
    vi.stubGlobal('Image', MockImage);

    await expect(loadAffineImage(makeAffineImage({ data: '' }))).rejects.toThrow(
      'Failed to load affine image: test_map (empty image data)',
    );
    expect(instances).toHaveLength(0);
  });

  it('resolves on load and removes both load and error listeners', async () => {
    const { MockImage, instances } = createMockImageClass();
    vi.stubGlobal('Image', MockImage);

    const promise = loadAffineImage(makeAffineImage());
    expect(instances).toHaveLength(1);
    const { img, addSpy, removeSpy } = instances[0];

    expect(addSpy).toHaveBeenCalledWith('load', expect.any(Function));
    expect(addSpy).toHaveBeenCalledWith('error', expect.any(Function));

    img.dispatchEvent(new Event('load'));
    await expect(promise).resolves.toBe(img);

    expect(removeSpy).toHaveBeenCalledWith('load', expect.any(Function));
    expect(removeSpy).toHaveBeenCalledWith('error', expect.any(Function));
  });

  it('attaches listeners before src is assigned (handles synchronous load)', async () => {
    const { MockImage, instances } = createMockImageClass({
      onSetSrc: (img) => img.dispatchEvent(new Event('load')),
    });
    vi.stubGlobal('Image', MockImage);

    const promise = loadAffineImage(makeAffineImage());
    await expect(promise).resolves.toBe(instances[0].img);
    expect(instances[0].removeSpy).toHaveBeenCalledWith('load', expect.any(Function));
    expect(instances[0].removeSpy).toHaveBeenCalledWith('error', expect.any(Function));
  });

  it('resolves immediately when image is already complete after setting src', async () => {
    const { MockImage, instances } = createMockImageClass({
      complete: true,
      naturalWidth: 100,
    });
    vi.stubGlobal('Image', MockImage);

    const promise = loadAffineImage(makeAffineImage());
    await expect(promise).resolves.toBe(instances[0].img);
    expect(instances[0].removeSpy).toHaveBeenCalledWith('load', expect.any(Function));
    expect(instances[0].removeSpy).toHaveBeenCalledWith('error', expect.any(Function));
  });

  it('rejects on error, cleans up listeners, and uses <unnamed> fallback when name is empty', async () => {
    const { MockImage, instances } = createMockImageClass();
    vi.stubGlobal('Image', MockImage);

    const promise = loadAffineImage(makeAffineImage({ name: '' }));
    const { img, removeSpy } = instances[0];

    img.dispatchEvent(new Event('error'));
    await expect(promise).rejects.toThrow('Failed to load affine image: <unnamed>');

    expect(removeSpy).toHaveBeenCalledWith('load', expect.any(Function));
    expect(removeSpy).toHaveBeenCalledWith('error', expect.any(Function));
  });
});
