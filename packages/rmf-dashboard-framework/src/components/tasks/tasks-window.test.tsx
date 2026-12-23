import { fireEvent, screen } from '@testing-library/react';
import React, { act } from 'react';
import { describe, expect, it, vi } from 'vitest';

import { AppControllerProvider, RmfApiProvider } from '../../hooks';
import {
  makeMockAppController,
  MockRmfApi,
  render,
  TestProviders,
} from '../../utils/test-utils.test';
import { AppEvents } from '../app-events';
import { makeTaskState } from './make-tasks.test';
import { TasksWindow } from './tasks-window';

vi.mock('../app-events', () => ({
  AppEvents: {
    refreshTaskApp: {
      subscribe: vi.fn(() => ({ unsubscribe: vi.fn() })),
      next: vi.fn(),
    },
  },
}));

describe('Tasks window', () => {
  const rmfApi = new MockRmfApi();
  rmfApi.tasksApi.queryTaskStatesTasksGet = vi.fn().mockResolvedValue({ data: [] });

  const Base = (props: React.PropsWithChildren<{}>) => {
    return (
      <TestProviders>
        <RmfApiProvider value={rmfApi}>{props.children}</RmfApiProvider>
      </TestProviders>
    );
  };

  it('renders without crashing', () => {
    const root = render(
      <Base>
        <TasksWindow />
      </Base>,
    );
    expect(root.getByText('Tasks')).toBeTruthy();
  });

  it('triggers task refresh when Refresh button is clicked', () => {
    render(<TasksWindow onClose={() => {}} />);
    const refreshButton = screen.getByTestId('refresh-button');
    act(() => {
      fireEvent.click(refreshButton);
    });
    expect(AppEvents.refreshTaskApp.next).toHaveBeenCalled();
  });

  it('ignores rejected task query if unmounted before request settles', async () => {
    let rejectQuery!: (reason?: unknown) => void;
    const pendingQuery = new Promise((_, rej) => {
      rejectQuery = rej;
    });
    const localRmfApi = new MockRmfApi();
    localRmfApi.tasksApi.queryTaskStatesTasksGet = vi.fn().mockReturnValue(pendingQuery);
    const controller = makeMockAppController();
    controller.showAlert = vi.fn();

    const root = render(
      <TestProviders>
        <AppControllerProvider value={controller}>
          <RmfApiProvider value={localRmfApi}>
            <TasksWindow />
          </RmfApiProvider>
        </AppControllerProvider>
      </TestProviders>,
    );

    root.unmount();
    await act(async () => {
      rejectQuery(new Error('network error'));
      await pendingQuery.catch(() => {});
    });
    expect(controller.showAlert).not.toHaveBeenCalled();
  });

  it('ignores stale task query response when a newer query resolves first', async () => {
    let resolveOld!: (value: { data: unknown[] }) => void;
    const oldQuery = new Promise<{ data: unknown[] }>((res) => {
      resolveOld = res;
    });
    const oldRmfApi = new MockRmfApi();
    oldRmfApi.tasksApi.queryTaskStatesTasksGet = vi.fn().mockReturnValue(oldQuery);

    let resolveNew!: (value: { data: unknown[] }) => void;
    const newQuery = new Promise<{ data: unknown[] }>((res) => {
      resolveNew = res;
    });
    const newRmfApi = new MockRmfApi();
    newRmfApi.tasksApi.queryTaskStatesTasksGet = vi.fn().mockReturnValue(newQuery);

    const controller = makeMockAppController();
    const root = render(
      <TestProviders>
        <AppControllerProvider value={controller}>
          <RmfApiProvider value={oldRmfApi}>
            <TasksWindow />
          </RmfApiProvider>
        </AppControllerProvider>
      </TestProviders>,
    );

    root.rerender(
      <TestProviders>
        <AppControllerProvider value={controller}>
          <RmfApiProvider value={newRmfApi}>
            <TasksWindow />
          </RmfApiProvider>
        </AppControllerProvider>
      </TestProviders>,
    );

    await act(async () => {
      resolveNew({ data: [makeTaskState('new_task_1')] });
      await newQuery;
    });
    expect(root.getByText('new_task_1')).toBeTruthy();

    await act(async () => {
      resolveOld({ data: [makeTaskState('old_task_1')] });
      await oldQuery;
    });
    expect(root.getByText('new_task_1')).toBeTruthy();
    expect(root.queryByText('old_task_1')).toBeNull();
  });
});
