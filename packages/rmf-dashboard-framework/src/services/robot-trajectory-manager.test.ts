import { describe, expect, it, vi } from 'vitest';

import { DefaultTrajectoryManager } from './robot-trajectory-manager';

describe('DefaultTrajectoryManager', () => {
  const createManagerWithResponse = (payload: string) => {
    const manager = new DefaultTrajectoryManager({} as WebSocket);
    vi.spyOn(
      manager as unknown as { send: (req: string, ws: WebSocket) => Promise<MessageEvent> },
      'send',
    ).mockResolvedValue({ data: payload } as MessageEvent);
    return manager;
  };

  it('returns empty trajectory values and conflicts when latestTrajectory receives malformed JSON', async () => {
    const consoleSpy = vi.spyOn(console, 'error').mockImplementation(() => {});
    const manager = createManagerWithResponse('{invalid-json');

    const result = await manager.latestTrajectory({
      request: 'trajectory',
      param: { map_name: 'L1', duration: 60000, trim: true },
    });

    expect(result.values).toEqual([]);
    expect(result.conflicts).toEqual([]);
    expect(consoleSpy).toHaveBeenCalled();
    consoleSpy.mockRestore();
  });

  it('returns parsed trajectory data when latestTrajectory receives valid JSON', async () => {
    const validResponse = {
      response: 'trajectory',
      values: [
        {
          id: 1,
          shape: 'circle',
          dimensions: 0.5,
          segments: [],
          map_name: 'L1',
          robot_name: 'tinyRobot1',
          fleet_name: 'tinyRobot',
        },
      ],
      conflicts: [],
    };
    const manager = createManagerWithResponse(JSON.stringify(validResponse));

    const result = await manager.latestTrajectory({
      request: 'trajectory',
      param: { map_name: 'L1', duration: 60000, trim: true },
    });

    expect(result).toEqual(validResponse);
  });

  it('throws descriptive error when serverTime receives malformed JSON', async () => {
    const consoleSpy = vi.spyOn(console, 'error').mockImplementation(() => {});
    const manager = createManagerWithResponse('not-json');

    await expect(
      manager.serverTime({
        request: 'time',
        param: { map_name: 'L1' },
      }),
    ).rejects.toThrow('Invalid serverTime response');
    consoleSpy.mockRestore();
  });

  it('throws error message when serverTime receives an error response', async () => {
    const consoleSpy = vi.spyOn(console, 'error').mockImplementation(() => {});
    const manager = createManagerWithResponse(
      JSON.stringify({ response: 'time', error: 'unknown map' }),
    );

    await expect(
      manager.serverTime({
        request: 'time',
        param: { map_name: 'L1' },
      }),
    ).rejects.toThrow('unknown map');
    consoleSpy.mockRestore();
  });

  it('returns parsed time response when serverTime receives valid JSON', async () => {
    const validTime = { response: 'time', values: [123456] };
    const manager = createManagerWithResponse(JSON.stringify(validTime));

    const result = await manager.serverTime({
      request: 'time',
      param: { map_name: 'L1' },
    });

    expect(result).toEqual(validTime);
  });
});
