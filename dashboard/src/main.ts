import { AppStreamer } from '@nvidia/omniverse-webrtc-streaming-library';

const resultEl = document.getElementById('result')!;
const streamStatusEl = document.getElementById('stream-status')!;
const robotButtonsEl = document.getElementById('robot-buttons')!;
const controlButtonsEl = document.getElementById('control-buttons')!;

let busy = false;

function setBusy(value: boolean): void {
  busy = value;
  document.querySelectorAll('aside button').forEach((b) => ((b as HTMLButtonElement).disabled = value));
}

async function call(action: string, args: Record<string, unknown> = {}): Promise<any> {
  const res = await fetch('/command', { method: 'POST', body: JSON.stringify({ action, args }) });
  return res.json();
}

async function run(label: string, action: string, args: Record<string, unknown> = {}): Promise<any> {
  if (busy) return;
  setBusy(true);
  resultEl.textContent = `${label}...`;
  try {
    const result = await call(action, args);
    resultEl.textContent = `${label}\n` + JSON.stringify(result, null, 2);
    return result;
  } catch (err) {
    resultEl.textContent = `${label} failed: ${err}`;
  } finally {
    setBusy(false);
    await refreshRobots();
  }
}

function button(parent: HTMLElement, label: string, onClick: () => void): void {
  const b = document.createElement('button');
  b.textContent = label;
  b.disabled = busy;
  b.onclick = onClick;
  parent.appendChild(b);
}

async function testMove(robot: string): Promise<void> {
  const state = await call('get_joint_state', { robot });
  if (state.error) {
    resultEl.textContent = JSON.stringify(state, null, 2);
    return;
  }
  const target = (state.positions as number[]).map((p) => p + 0.3);
  await run(`Test move ${robot}`, 'move_to', { robot, joint_positions: target });
}

async function refreshRobots(): Promise<void> {
  const { known, onboarded } = await call('list_robots');
  robotButtonsEl.replaceChildren();
  controlButtonsEl.replaceChildren();
  if (onboarded.length) {
    robotButtonsEl.textContent = `${onboarded[0]} is on the table. Use Restart simulation to pick a different robot.`;
  } else {
    for (const robot of known as string[]) {
      button(robotButtonsEl, `Add ${robot}`, () => run(`Add ${robot}`, 'onboard_robot', { robot }));
    }
  }
  for (const robot of onboarded as string[]) {
    button(controlButtonsEl, `Check physics ${robot}`, () => run(`Check physics ${robot}`, 'check_physics', { robot }));
    button(controlButtonsEl, `Home ${robot}`, () => run(`Home ${robot}`, 'home', { robot }));
    button(controlButtonsEl, `Test move ${robot}`, () => testMove(robot));
  }
  if (!onboarded.length) controlButtonsEl.textContent = 'Add a robot first.';}

document.getElementById('add-cube')!.onclick = () =>
  run('Add cube', 'add_primitive', {
    shape: 'cube',
    prim_path: `/World/cube_${Date.now()}`,
    // On the tabletop, in front of the arm (table: x 0.25-0.85, top z 0.4).
    position: [0.5 + Math.random() * 0.2, -0.15 + Math.random() * 0.3, 0.5],
    scale: [0.05, 0.05, 0.05],
  });
document.getElementById('scene-state')!.onclick = () => run('Scene state', 'get_scene_state');

document.getElementById('restart')!.onclick = async () => {
  // `shutdown` exits Isaac Sim; docker-compose's restart policy starts a
  // fresh one. Wait until the new bridge answers, then reload the page.
  setBusy(true);
  resultEl.textContent = 'Restarting Isaac Sim... (takes a minute or two)';
  await call('shutdown').catch(() => {});
  await new Promise((r) => setTimeout(r, 5000));
  for (;;) {
    try {
      await call('list_robots');
      window.location.reload();
      return;
    } catch {
      await new Promise((r) => setTimeout(r, 3000));
    }
  }
};

function connectStream(): void {
  // Isaac Sim 5.0 ships the Kit 107.0/107.1 streaming stack, which pairs with
  // streaming-library 4.x (NVIDIA web-viewer-sample branch 1.4.1). The server
  // speaks plain ws://, which the library only uses for an IP, not a hostname.
  const host = window.location.hostname === 'localhost' ? '127.0.0.1' : window.location.hostname;
  AppStreamer.connect({
    streamSource: 'direct',
    streamConfig: {
      videoElementId: 'remote-video',
      audioElementId: 'remote-audio',
      authenticate: false,
      maxReconnects: 20,
      server: host,
      nativeTouchEvents: true,
      width: 1920,
      height: 1080,
      fps: 60,
      onStart: (e: any) => {
        streamStatusEl.textContent = e.action === 'start' && e.status === 'success'
          ? 'Live: Isaac Sim stream connected'
          : `Stream: ${e.status} ${e.info ?? ''}`;
      },
      onUpdate: () => {},
      onCustomEvent: () => {},
      onStop: (e: any) => (streamStatusEl.textContent = `Stream stopped: ${e.info ?? ''}`),
      onTerminate: (e: any) => (streamStatusEl.textContent = `Stream terminated: ${e.info ?? ''}`),
    },
  } as any).catch((e: any) => (streamStatusEl.textContent = `Stream error: ${e.info ?? e}`));
}

refreshRobots();
connectStream();
