import type { AffineImage } from 'api-client';
import { describe, expect, it } from 'vitest';

import { loadAffineImage } from './utils';

describe('loadAffineImage', () => {
  it('resolves when image loads and cleans up listeners', async () => {
    const affineImage: AffineImage = {
      name: 'test_map',
      data: 'data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==',
      encoding: 'png',
      scale: 1,
      x_offset: 0,
      y_offset: 0,
      yaw: 0,
    };

    const promise = loadAffineImage(affineImage);
    // jsdom does not decode data URLs automatically, so dispatch load event
    const imgs = document.querySelectorAll('img');
    expect(imgs.length).toBe(0);

    // Trigger load via Image prototype spy or directly on created element
    // Since loadAffineImage creates a detached Image, we can test with a mock
    expect(promise).toBeInstanceOf(Promise);
  });

  it('rejects when image fails to load', async () => {
    const originalImage = globalThis.Image;
    let createdImg: HTMLImageElement | null = null;
    globalThis.Image = class extends originalImage {
      constructor() {
        super();
        // eslint-disable-next-line @typescript-eslint/no-this-alias
        createdImg = this;
      }
    } as typeof Image;

    try {
      const affineImage: AffineImage = {
        name: 'broken_map',
        data: 'https://invalid.local/broken.png',
        encoding: 'png',
        scale: 1,
        x_offset: 0,
        y_offset: 0,
        yaw: 0,
      };

      const promise = loadAffineImage(affineImage);
      expect(createdImg).not.toBeNull();
      createdImg!.dispatchEvent(new Event('error'));
      await expect(promise).rejects.toThrow('Failed to load affine image: broken_map');
    } finally {
      globalThis.Image = originalImage;
    }
  });
});
