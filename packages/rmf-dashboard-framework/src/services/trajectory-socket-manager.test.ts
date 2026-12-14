import { describe, expect, it, vi } from 'vitest';

import TrajectorySocketManager from './trajectory-socket-manager';

class TestTrajectorySocketManager extends TrajectorySocketManager {
  sendRequest(payload: string, webSocket: WebSocket | undefined) {
    return this.send(payload, webSocket);
  }
}

describe('TrajectorySocketManager', () => {
  it('throws if webSocket is undefined', async () => {
    const manager = new TestTrajectorySocketManager();
    await expect(manager.sendRequest('ping', undefined)).rejects.toThrow(
      'Websocket not initialized!',
    );
  });

  it('removes message listener after receiving a response so it only fires once', async () => {
    const manager = new TestTrajectorySocketManager();
    const sendSpy = vi.fn();
    const fakeSocket = Object.assign(new EventTarget(), {
      send: sendSpy,
    }) as unknown as WebSocket;

    const addSpy = vi.spyOn(fakeSocket as unknown as EventTarget, 'addEventListener');
    const removeSpy = vi.spyOn(fakeSocket as unknown as EventTarget, 'removeEventListener');

    const firstPromise = manager.sendRequest('req-1', fakeSocket);
    expect(sendSpy).toHaveBeenCalledWith('req-1');
    expect(addSpy).toHaveBeenCalledTimes(1);

    const registeredListener = addSpy.mock.calls[0][1];

    const firstEvent = new MessageEvent('message', { data: 'res-1' });
    (fakeSocket as unknown as EventTarget).dispatchEvent(firstEvent);
    await expect(firstPromise).resolves.toBe(firstEvent);

    expect(removeSpy).toHaveBeenCalledWith('message', registeredListener);

    // Subsequent message should not invoke the removed listener again
    const secondEvent = new MessageEvent('message', { data: 'res-2' });
    (fakeSocket as unknown as EventTarget).dispatchEvent(secondEvent);
    expect(removeSpy).toHaveBeenCalledTimes(1);
  });
});
