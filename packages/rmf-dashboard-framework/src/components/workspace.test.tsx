import { render } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { TestProviders } from '../utils/test-utils.test';
import { LocallyPersistentWorkspace } from './workspace';

describe('LocallyPersistentWorkspace', () => {
  afterEach(() => {
    localStorage.clear();
    vi.restoreAllMocks();
  });

  it('falls back to defaultWindows when localStorage contains invalid JSON', () => {
    localStorage.setItem('test_workspace_key', '{corrupted');
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});

    expect(() =>
      render(
        <TestProviders>
          <LocallyPersistentWorkspace storageKey="test_workspace_key" defaultWindows={[]} />
        </TestProviders>,
      ),
    ).not.toThrow();
    expect(warnSpy).toHaveBeenCalledTimes(1);
  });
});
