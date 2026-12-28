import { renderHook } from '@testing-library/react';
import React from 'react';
import { describe, expect, it, vi } from 'vitest';

import { useAsync } from './use-async';

describe('useAsync', () => {
  it('resolves if component is still mounted', async () => {
    const hook = renderHook(() => useAsync());
    const safeAsync = hook.result.current;
    await expect(safeAsync(Promise.resolve(true))).resolves.toBe(true);
  });

  it('throws if component is unmounted', async () => {
    const hook = renderHook(() => useAsync(true));
    const safeAsync = hook.result.current;
    hook.unmount();
    await expect(safeAsync(Promise.resolve(true))).rejects.toThrow();
  });

  it('throws original error when promise is rejected', async () => {
    const hook = renderHook(() => useAsync(true));
    const safeAsync = hook.result.current;
    await expect(safeAsync(Promise.reject('test error'))).rejects.toBe('test error');
  });

  it('referentially equal across renders', async () => {
    const hook = renderHook(() => useAsync(true));
    const first = hook.result.current;
    hook.rerender();
    expect(hook.result.current).toBe(first);
  });

  it('resolves properly under React.StrictMode remounts', async () => {
    const hook = renderHook(() => useAsync(), {
      wrapper: ({ children }: React.PropsWithChildren) => (
        <React.StrictMode>{children}</React.StrictMode>
      ),
    });
    const safeAsync = hook.result.current;
    await expect(safeAsync(Promise.resolve('ok'))).resolves.toBe('ok');
  });

  it('does not settle rejected promise after unmount when throwOnUnmounted is false', async () => {
    const hook = renderHook(() => useAsync(false));
    const safeAsync = hook.result.current;
    const onSettled = vi.fn();

    let rejectInner!: (err: Error) => void;
    const inner = new Promise((_, rej) => {
      rejectInner = rej;
    });

    safeAsync(inner).then(onSettled, onSettled);
    hook.unmount();
    rejectInner(new Error('late failure'));
    await inner.catch(() => {});
    await Promise.resolve();

    expect(onSettled).not.toHaveBeenCalled();
  });
});
