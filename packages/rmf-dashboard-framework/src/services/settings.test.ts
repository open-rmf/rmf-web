import { afterEach, describe, expect, it, vi } from 'vitest';

import { loadSettings, saveSettings } from './settings';

describe('settings', () => {
  afterEach(() => {
    localStorage.clear();
    vi.restoreAllMocks();
  });

  it('saves and loads valid settings', () => {
    saveSettings({ themeMode: 'dark', microAppSettings: { foo: 1 } });
    expect(loadSettings()).toEqual({ themeMode: 'dark', microAppSettings: { foo: 1 } });
  });

  it('falls back to default settings when localStorage contains invalid JSON', () => {
    localStorage.setItem('settings', '{invalid json');
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});
    expect(loadSettings()).toEqual({ themeMode: 'default', microAppSettings: {} });
    expect(warnSpy).toHaveBeenCalledTimes(1);
  });
});
