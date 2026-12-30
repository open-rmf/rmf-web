import { Vibrant } from '@vibrant/core';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { ColorManager } from './color-manager';

let colorManager: ColorManager;

beforeEach(() => {
  colorManager = new ColorManager();
});

afterEach(() => {
  vi.restoreAllMocks();
});

describe('ColorManager', () => {
  it('fallback to color from id if image analysis fails', async () => {
    vi.spyOn(Vibrant, 'from').mockReturnValue({
      getPalette: vi.fn().mockRejectedValue(new Error('load failed')),
    } as unknown as ReturnType<typeof Vibrant.from>);

    await expect(
      colorManager.robotPrimaryColor(
        'test_fleet',
        'test_robot',
        'test_model',
        '/base/test-data/assets/non-existing-image.png',
      ),
    ).resolves.toMatch(/^hsl\(/);
  });

  it('deduplicates concurrent robotPrimaryColor calls for the same robot', async () => {
    let resolvePalette!: (value: { Vibrant?: { rgb: [number, number, number] } }) => void;
    const palettePromise = new Promise<{ Vibrant?: { rgb: [number, number, number] } }>((res) => {
      resolvePalette = res;
    });
    const getPaletteSpy = vi.fn().mockReturnValue(palettePromise);
    const fromSpy = vi
      .spyOn(Vibrant, 'from')
      .mockReturnValue({ getPalette: getPaletteSpy } as unknown as ReturnType<typeof Vibrant.from>);

    const p1 = colorManager.robotPrimaryColor('fleet_a', 'bot_1', 'model_x', 'bot.png');
    const p2 = colorManager.robotPrimaryColor('fleet_a', 'bot_1', 'model_x', 'bot.png');

    expect(fromSpy).toHaveBeenCalledTimes(1);
    resolvePalette({ Vibrant: { rgb: [10, 20, 30] } });

    await expect(Promise.all([p1, p2])).resolves.toEqual([
      'rgb(10, 20, 30)',
      'rgb(10, 20, 30)',
    ]);
  });
});
