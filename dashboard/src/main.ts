import { AppStreamer } from '@nvidia/omniverse-webrtc-streaming-library';

const resultEl = document.getElementById('result')!;
const streamStatusEl = document.getElementById('stream-status')!;
const robotButtonsEl = document.getElementById('robot-buttons')!;
const jointPanelEl = document.getElementById('joint-panel')!;
const controlButtonsEl = document.getElementById('control-buttons')!;

const stepsEl = document.getElementById('steps')!;
const achievedEl = document.getElementById('achieved')!;
let lastStepId = 0;

function stepItem(status: string, time: string, text: string): HTMLLIElement {
  const li = document.createElement('li');
  li.className = status;
  const t = document.createElement('span');
  t.className = 'time';
  t.textContent = time;
  li.append(t, text);
  return li;
}

// Show what the session is doing, step by step -- for actions started here
// and for actions started by an agent over MCP (both go through the bridge).
async function pollSteps(): Promise<void> {
  try {
    const { steps } = await (await fetch(`/steps?since=${lastStepId}`)).json();
    if (!steps.length) return;
    if (lastStepId === 0) {
      stepsEl.replaceChildren();
      achievedEl.replaceChildren();
    }
    for (const s of steps) {
      const time = new Date(s.t * 1000).toLocaleTimeString([], { hour12: false });
      const mark = { start: '\u25B6 ', ok: '\u2714 ', error: '\u2716 ', info: '' }[s.status as string] ?? '';
      stepsEl.appendChild(stepItem(s.status, time, mark + s.message));
      // Only the bridge logs ok/error, once per finished action: that is what the agent has achieved.
      if (s.status === 'ok' || s.status === 'error') achievedEl.appendChild(stepItem(s.status, time, mark + s.message));
      lastStepId = s.id;
    }
    achievedEl.scrollTop = achievedEl.scrollHeight;
    stepsEl.scrollTop = stepsEl.scrollHeight;
  } catch {
    // bridge restarting -- ids start over on the next session
    lastStepId = 0;
  }
}
setInterval(pollSteps, 500);

let busy = false;

function setBusy(value: boolean): void {
  busy = value;
  document.querySelectorAll('aside button, aside input, aside select').forEach((b) => ((b as HTMLButtonElement).disabled = value));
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
  // Nudge revolute joints only; a prismatic joint (gripper) would jump 0.3 m.
  const target = (state.positions as number[]).map((p, i) => (state.units[i] === 'rad' ? p + 0.3 : p));
  await run(`Test move ${robot}`, 'move_to', { robot, joint_positions: target });
}

const ROBOT_LABELS: Record<string, string> = { so101: 'SO-101', rebot_rs: 'reBot arm with camera', rebot_rs_new: 'reBot arm' };

// One slider per joint, limited to the joint's range. Releasing a slider
// moves the arm to the pose shown by all the sliders.
async function renderJointPanel(robot: string | undefined): Promise<void> {
  if (!robot) {
    jointPanelEl.textContent = 'Add a robot first.';
    return;
  }
  const state = await call('get_joint_state', { robot });
  if (state.error) {
    jointPanelEl.textContent = state.error;
    return;
  }
  const sliders: HTMLInputElement[] = [];
  jointPanelEl.replaceChildren();
  (state.joint_names as string[]).forEach((name, i) => {
    const row = document.createElement('div');
    row.className = 'joint';
    const text = document.createElement('label');
    const value = document.createElement('span');
    text.append(name, value);
    const slider = document.createElement('input');
    slider.type = 'range';
    slider.min = String(state.lower[i]);
    slider.max = String(state.upper[i]);
    slider.step = String((state.upper[i] - state.lower[i]) / 200);
    slider.value = String(Math.min(Math.max(state.positions[i], state.lower[i]), state.upper[i]));
    slider.disabled = busy;
    const show = () => (value.textContent = `${Number(slider.value).toFixed(state.units[i] === 'rad' ? 2 : 3)} ${state.units[i]}`);
    show();
    slider.oninput = show;
    slider.onchange = () =>
      run(`Move ${robot} joints`, 'move_to', { robot, joint_positions: sliders.map((s) => Number(s.value)), duration_s: 1.0 });
    sliders.push(slider);
    row.append(text, slider);
    jointPanelEl.appendChild(row);
  });
}

async function refreshRobots(): Promise<void> {
  const { robots, onboarded } = await call('list_robots');
  robotButtonsEl.replaceChildren();
  controlButtonsEl.replaceChildren();
  if (onboarded.length) {
    robotButtonsEl.textContent = `${onboarded[0]} is on the table. Use Restart simulation to pick a different robot.`;
  } else {
    for (const r of robots as { key: string; display_name: string }[]) {
      // Built-in robots have short dashboard names; uploaded ones use the name the user gave.
      const label = ROBOT_LABELS[r.key] ?? r.display_name;
      button(robotButtonsEl, `Add ${label}`, () => run(`Add ${label}`, 'onboard_robot', { robot: r.key }));
    }
  }
  for (const robot of onboarded as string[]) {
    button(controlButtonsEl, `Check physics ${robot}`, () => run(`Check physics ${robot}`, 'check_physics', { robot }));
    button(controlButtonsEl, `Home ${robot}`, () => run(`Home ${robot}`, 'home', { robot }));
    button(controlButtonsEl, `Test move ${robot}`, () => testMove(robot));
  }
  if (!onboarded.length) controlButtonsEl.textContent = 'Add a robot first.';
  await renderJointPanel(onboarded[0]);
}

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

const exitBtn = document.getElementById('exit')!;
let exitArmed: number | undefined;
exitBtn.onclick = async () => {
  // Two clicks: the first arms the button, the second closes Isaac Sim for good.
  if (exitArmed === undefined) {
    exitBtn.textContent = 'Click again to confirm exit';
    exitArmed = window.setTimeout(() => {
      exitArmed = undefined;
      exitBtn.textContent = 'Exit simulation';
    }, 4000);
    return;
  }
  window.clearTimeout(exitArmed);
  setBusy(true);
  resultEl.textContent = 'Closing Isaac Sim...';
  await call('exit').catch(() => {});
  resultEl.textContent = 'Isaac Sim stopped. Start it again with `docker compose up`.';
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

// ---- Upload a robot (+ camera) and build the final USD -------------------------------------------
const MAX_FILE_BYTES = 200 * 1024 * 1024; // keep in step with lib/agentic_robotics/upload.py
const UPLOAD_EXT = new Set(['.urdf', '.stl', '.obj', '.dae', '.mtl', '.png', '.jpg', '.jpeg', '.usd', '.usda', '.usdc', '.usdz']);
const robotFolderEl = document.getElementById('robot-folder') as HTMLInputElement;
const cameraFileEl = document.getElementById('camera-file') as HTMLInputElement;
const uploadStatusEl = document.getElementById('upload-status')!;
const buildFormEl = document.getElementById('build-form')!;
const buildNameEl = document.getElementById('build-name') as HTMLInputElement;
const buildLinkEl = document.getElementById('build-link') as HTMLSelectElement;
const buildReplaceEl = document.getElementById('build-replace') as HTMLInputElement;
const buildXyzEl = document.getElementById('build-xyz') as HTMLInputElement;
const buildRpyEl = document.getElementById('build-rpy') as HTMLInputElement;
let currentUpload: { id: string; urdf: string; camera?: string; gripperLinks: string[] } | undefined;

const extOf = (name: string): string => name.slice(name.lastIndexOf('.')).toLowerCase();

async function sendFile(uploadId: string, path: string, file: File): Promise<string | undefined> {
  const res = await fetch(`/upload?upload=${encodeURIComponent(uploadId)}&path=${encodeURIComponent(path)}`, {
    method: 'POST',
    body: file,
  });
  if (res.ok) return undefined;
  return (await res.json().catch(() => ({ error: `HTTP ${res.status}` }))).error as string;
}

async function uploadAndInspect(): Promise<void> {
  const folder = Array.from(robotFolderEl.files ?? []);
  if (!folder.length) return;
  buildFormEl.hidden = true;
  setBusy(true);
  try {
    const uploadId = `u${Date.now().toString(36)}`;
    const wanted = folder.filter((f) => UPLOAD_EXT.has(extOf(f.name)) && f.size <= MAX_FILE_BYTES);
    const skipped = folder.length - wanted.length;
    let done = 0;
    for (const f of wanted) {
      const error = await sendFile(uploadId, f.webkitRelativePath || f.name, f);
      if (error) {
        uploadStatusEl.textContent = `Upload stopped at ${f.webkitRelativePath || f.name}:\n${error}`;
        return;
      }
      uploadStatusEl.textContent = `Uploading ${++done}/${wanted.length}...`;
    }
    const camera = cameraFileEl.files?.[0];
    let cameraPath: string | undefined;
    if (camera) {
      cameraPath = `camera/${camera.name}`;
      const error = await sendFile(uploadId, cameraPath, camera);
      if (error) {
        uploadStatusEl.textContent = `Camera upload failed:\n${error}`;
        return;
      }
    }
    const info = await call('inspect_upload', { upload_id: uploadId });
    if (info.error) {
      uploadStatusEl.textContent = info.error;
      return;
    }
    currentUpload = { id: uploadId, urdf: info.urdf, camera: cameraPath, gripperLinks: info.gripper_links ?? [] };
    buildLinkEl.replaceChildren();
    for (const link of info.links as string[]) {
      const opt = document.createElement('option');
      opt.value = link;
      opt.textContent = link === info.end_effector ? `${link} (detected end effector)` : link;
      buildLinkEl.appendChild(opt);
    }
    buildLinkEl.value = info.end_effector ?? buildLinkEl.value;
    buildNameEl.value = info.suggested_key;
    buildReplaceEl.checked = false;
    buildReplaceEl.disabled = !cameraPath || !currentUpload.gripperLinks.length;
    const notes = [
      `${info.robot}: ${info.movable_joints.length} movable joints, end effector ${info.end_effector ?? 'unclear: pick it below'}.`,
      cameraPath ? `Camera: ${camera!.name}.` : 'No camera chosen: the robot is built without one.',
      skipped ? `${skipped} file(s) skipped (not a mesh, image, URDF or USD).` : '',
      ...(info.warnings as string[]),
    ].filter(Boolean);
    uploadStatusEl.textContent = notes.join('\n');
    buildFormEl.hidden = false;
  } catch (err) {
    uploadStatusEl.textContent = `Upload failed: ${err}`;
  } finally {
    setBusy(false);
  }
}

robotFolderEl.onchange = uploadAndInspect;
cameraFileEl.onchange = () => {
  if (robotFolderEl.files?.length) uploadAndInspect();
};

document.getElementById('build-robot')!.onclick = async () => {
  if (!currentUpload) return;
  const result = await run('Build robot', 'build_robot', {
    upload_id: currentUpload.id,
    urdf: currentUpload.urdf,
    key: buildNameEl.value.trim(),
    display_name: buildNameEl.value.trim(),
    mount_link: buildLinkEl.value,
    camera_usd: currentUpload.camera,
    replace_gripper: buildReplaceEl.checked,
    xyz: buildXyzEl.value,
    rpy: buildRpyEl.value,
  });
  if (result && !result.error) {
    uploadStatusEl.textContent = `Built ${result.robot}. Final USD: ${result.usd_path}\nIt is now in the Add robot list.`;
    buildFormEl.hidden = true;
  } else if (result?.error) {
    uploadStatusEl.textContent = result.error;
  }
};

document.getElementById('agent-build')!.onclick = async () => {
  if (!currentUpload) return;
  const result = await run('Agent build', 'agent_build', {
    upload_id: currentUpload.id,
    request: (document.getElementById('agent-request') as HTMLTextAreaElement).value,
  });
  if (!result) return;
  if (result.built) {
    uploadStatusEl.textContent = `The agent built ${result.robot} in ${result.steps} step(s). Final USD: ${result.usd_path}\n${result.final}`;
    buildFormEl.hidden = true;
  } else {
    uploadStatusEl.textContent = result.needs_input ? `The agent asks: ${result.needs_input}` : (result.error ?? 'The agent did not finish.');
  }
};
