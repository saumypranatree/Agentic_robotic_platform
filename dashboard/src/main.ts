import { AppStreamer } from '@nvidia/omniverse-webrtc-streaming-library';

const streamStatusEl = document.getElementById('stream-status')!;
const robotButtonsEl = document.getElementById('robot-buttons')!;
const robotNoteEl = document.getElementById('robot-note')!;
const robotSelectEl = document.getElementById('robot-select') as HTMLSelectElement;
const jointPanelEl = document.getElementById('joint-panel')!;
const controlButtonsEl = document.getElementById('control-buttons')!;

const activityEl = document.getElementById('activity')!;
let lastStepId = 0;

// Clears the view only. The pollers keep their position, so old lines do not come back.
const emptyActivity = activityEl.innerHTML; // the "Nothing yet" line the page starts with
document.getElementById('clear-activity')!.onclick = () => (activityEl.innerHTML = emptyActivity);

const nowTime = (): string => new Date().toLocaleTimeString([], { hour12: false });

// One log for everything: the sim's steps, the agents' own lines, and the raw result of each action.
function addEntry(entry: HTMLElement): void {
  if (activityEl.children.length === 1 && activityEl.firstElementChild!.classList.contains('placeholder')) activityEl.replaceChildren();
  const stick = activityEl.scrollTop + activityEl.clientHeight >= activityEl.scrollHeight - 30; // keep following unless scrolled up
  activityEl.appendChild(entry);
  if (stick) activityEl.scrollTop = activityEl.scrollHeight;
}

function logLine(status: string, text: string, time: string = nowTime()): void {
  const li = document.createElement('li');
  li.className = status;
  const t = document.createElement('span');
  t.className = 'time';
  t.textContent = time;
  li.appendChild(t);
  const tagged = status === 'agent' ? /^\[([^\]]+)\] (.*)$/s.exec(text) : null;
  if (tagged) {
    const who = document.createElement('span');
    who.className = 'who' + (tagged[1] === 'robot-orchestrator-agent' ? ' orchestrator' : '');
    who.textContent = tagged[1].replace(/-agent$/, '');
    li.appendChild(who);
    const skill = /^(?:Stage \d+\/\d+ \(\w+\): )?skill: (.*)$/.exec(tagged[2]);
    if (skill) {
      const name = document.createElement('span');
      name.className = 'skill';
      const stageText = /^(Stage \d+\/\d+ \(\w+\)): /.exec(tagged[2]);
      name.textContent = `${stageText ? stageText[1] + ' · ' : ''}skill: ${skill[1]}`;
      li.appendChild(name);
    } else {
      li.append(tagged[2]);
    }
  } else {
    li.append(text);
  }
  addEntry(li);
}

// The raw result of an action, folded away under its label.
function logResult(label: string, result: unknown): void {
  const li = document.createElement('li');
  const details = document.createElement('details');
  const summary = document.createElement('summary');
  summary.textContent = `${label}: raw result`;
  const pre = document.createElement('pre');
  pre.textContent = JSON.stringify(result, null, 2);
  details.append(summary, pre);
  li.appendChild(details);
  addEntry(li);
}

// Show what the session is doing, step by step -- for actions started here
// and for actions started by an agent (all go through the bridge).
async function pollSteps(): Promise<void> {
  try {
    const { steps } = await (await fetch(`/steps?since=${lastStepId}`)).json();
    for (const s of steps) {
      const mark = { start: '\u25B6 ', ok: '\u2714 ', error: '\u2716 ', info: '' }[s.status as string] ?? '';
      logLine(s.status, mark + s.message, new Date(s.t * 1000).toLocaleTimeString([], { hour12: false }));
      lastStepId = s.id;
    }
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
  if (!value) syncRobotPathButton(); // "Add robot" stays idle until a path is pasted
}

async function call(action: string, args: Record<string, unknown> = {}): Promise<any> {
  const res = await fetch('/command', { method: 'POST', body: JSON.stringify({ action, args }) });
  return res.json();
}

async function run(label: string, action: string, args: Record<string, unknown> = {}): Promise<any> {
  if (busy) return;
  setBusy(true);
  logLine('info', `${label}...`);
  try {
    const result = await call(action, args);
    logResult(label, result);
    return result;
  } catch (err) {
    logLine('error', `${label} failed: ${err}`);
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
    logResult('Test move', state);
    return;
  }
  // Nudge revolute joints only; a prismatic joint (gripper) would jump 0.3 m.
  const target = (state.positions as number[]).map((p, i) => (state.units[i] === 'rad' ? p + 0.3 : p));
  await run(`Test move ${robot}`, 'move_to', { robot, joint_positions: target });
}

// One slider per joint, limited to the joint's range. Releasing a slider
// moves the arm to the pose shown by all the sliders.
async function renderJointPanel(robot: string | undefined): Promise<void> {
  if (!robot) {
    jointPanelEl.replaceChildren();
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

let shownRobots = '';

// Looking through the robot's camera: any camera the robot carries (a camera prim in its USD, or a camera device
// that was attached to it). With several camera prims there is a list to choose from.
async function cameraControls(robot: string): Promise<void> {
  const info = await call('camera_info', { robot });
  if (!info.has_camera) return;
  const wrap = document.createElement('div');
  wrap.id = 'camera-view';
  const prims = (info.camera_prims as string[]) ?? [];
  let choice: HTMLSelectElement | undefined;
  if (prims.length > 1) {
    choice = document.createElement('select');
    for (const p of prims) choice.appendChild(new Option(p.split('/').slice(-2).join('/'), p));
    wrap.appendChild(choice);
  }
  button(wrap, 'View camera', async () => {
    const result = await run('View camera', 'view_camera', { robot, ...(choice ? { camera: choice.value } : {}) });
    if (result?.error) logLine('error', result.error);
    for (const note of (result?.notes as string[]) ?? []) logLine('info', note);
  });
  button(wrap, 'Back to normal view', () => run('Back to normal view', 'view_reset'));
  controlButtonsEl.appendChild(wrap);
}

async function refreshRobots(): Promise<void> {
  const { onboarded } = await call('list_robots');
  shownRobots = (onboarded as string[]).join(',');
  robotButtonsEl.hidden = onboarded.length > 0;
  robotNoteEl.textContent = onboarded.length
    ? `${onboarded[0]} is on the table. Use Restart simulation to pick a different robot.`
    : '';
  controlButtonsEl.replaceChildren();
  for (const robot of onboarded as string[]) {
    button(controlButtonsEl, `Check physics ${robot}`, () => run(`Check physics ${robot}`, 'check_physics', { robot }));
    button(controlButtonsEl, `Home ${robot}`, () => run(`Home ${robot}`, 'home', { robot }));
    button(controlButtonsEl, `Test move ${robot}`, () => testMove(robot));
    await cameraControls(robot);
  }
  document.getElementById('controls')!.hidden = !onboarded.length;
  await renderJointPanel(onboarded[0]);
}

document.getElementById('add-robot')!.onclick = () => {
  const label = robotSelectEl.selectedOptions[0].textContent;
  run(`Add ${label}`, 'onboard_robot', { robot: robotSelectEl.value });
};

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
  logLine('info', 'Restarting Isaac Sim... (takes a minute or two)');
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
  logLine('info', 'Closing Isaac Sim...');
  await call('exit').catch(() => {});
  logLine('info', 'Isaac Sim stopped. Start it again with `docker compose up`.');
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

// ---- Upload a robot (URDF or USD) and a camera; the agents do the rest ------------------------------------
// 1. the robot folder is uploaded and inspected, 2. the camera (a USD file or a URDF folder) is
// uploaded and the job is queued: a host watcher runs the orchestrator agent, which attaches the camera
// at the end effector, builds the final USD, onboards the robot and validates it.
const MAX_FILE_BYTES = 200 * 1024 * 1024; // keep in step with lib/agentic_robotics/upload.py
const UPLOAD_EXT = new Set(['.urdf', '.stl', '.obj', '.dae', '.mtl', '.png', '.jpg', '.jpeg', '.usd', '.usda', '.usdc', '.usdz']);
const robotFolderEl = document.getElementById('robot-folder') as HTMLInputElement;
const cameraStepEl = document.getElementById('camera-step')!;
const cameraUsdEl = document.getElementById('camera-usd') as HTMLInputElement;
const cameraUrdfEl = document.getElementById('camera-urdf') as HTMLInputElement;
const cameraPathEl = document.getElementById('camera-path') as HTMLInputElement;
const uploadStatusEl = document.getElementById('upload-status')!;
let uploadId: string | undefined;
let stagedCamera: { path: string; kind: string } | undefined;
const mountOptionsEl = document.getElementById('mount-options')!;
const simStepEl = document.getElementById('sim-step')!;
const mountLinkEl = document.getElementById('mount-link') as HTMLSelectElement;
const mountModeEls = Array.from(document.querySelectorAll<HTMLInputElement>('input[name=mount]'));
let jobRunning = false;

const extOf = (name: string): string => name.slice(name.lastIndexOf('.')).toLowerCase();
const pathOf = (f: File): string => f.webkitRelativePath || f.name;

function syncRobotPathButton(): void {
  const el = document.getElementById('robot-path') as HTMLInputElement;
  (document.getElementById('robot-path-go') as HTMLButtonElement).disabled = !el.value.trim() || jobRunning;
}

function setUploadInputs(enabled: boolean): void {
  for (const id of ['add-to-sim', 'mount-xyz', 'auto-place', 'replace-gripper', 'camera-mass', 'robot-folder', 'camera-usd', 'camera-urdf', 'robot-path', 'robot-path-go', 'camera-path', 'camera-path-go']) {
    (document.getElementById(id) as HTMLInputElement | HTMLButtonElement).disabled = !enabled;
  }
  if (enabled) syncRobotPathButton();
}

async function sendFile(id: string, path: string, file: File): Promise<string | undefined> {
  const res = await fetch(`/upload?upload=${encodeURIComponent(id)}&path=${encodeURIComponent(path)}`, {
    method: 'POST',
    body: file,
  });
  if (res.ok) return undefined;
  return (await res.json().catch(() => ({ error: `HTTP ${res.status}` }))).error as string;
}

// Sends the files one by one; returns an error message, or undefined when all went through.
async function sendAll(id: string, files: File[], prefix: string, what: string): Promise<string | undefined> {
  const wanted = files.filter((f) => UPLOAD_EXT.has(extOf(f.name)) && f.size <= MAX_FILE_BYTES);
  let done = 0;
  for (const f of wanted) {
    const error = await sendFile(id, prefix + pathOf(f), f);
    if (error) return `Upload stopped at ${pathOf(f)}:\n${error}`;
    uploadStatusEl.textContent = `Uploading ${what} ${++done}/${wanted.length}...`;
  }
  if (!wanted.length) return `No mesh, image, URDF or USD files found in the ${what}.`;
  return undefined;
}

async function afterRobotUploaded(id: string): Promise<void> {
  const info = await call('inspect_upload', { upload_id: id });
  if (info.error) {
    uploadStatusEl.textContent = info.error;
    return;
  }
  uploadId = id;
  stagedCamera = undefined;
  mountOptionsEl.hidden = true;
  simStepEl.hidden = false;
  mountLinkEl.replaceChildren(...(info.links as string[]).map((l) => new Option(l, l, false, l === info.end_effector)));
  uploadStatusEl.textContent = [
    `${info.robot}: ${info.movable_joints.length} movable joints.`,
    info.end_effector ? `End effector: ${info.end_effector}.` : 'End effector unclear: the agents will say what they need.',
    'Add the robot to the simulation now, or give a camera first (optional): it is merged into the robot first.',
    ...(info.warnings as string[]),
  ].join('\n');
  cameraUsdEl.value = '';
  cameraUrdfEl.value = '';
  cameraPathEl.value = '';
  cameraStepEl.hidden = false;
}

async function uploadRobot(): Promise<void> {
  const folder = Array.from(robotFolderEl.files ?? []);
  if (!folder.length || jobRunning) return;
  cameraStepEl.hidden = true;
  simStepEl.hidden = true;
  setBusy(true);
  try {
    const id = `u${Date.now().toString(36)}`;
    const error = await sendAll(id, folder, '', 'robot folder');
    if (error) {
      uploadStatusEl.textContent = error;
      return;
    }
    await afterRobotUploaded(id);
  } catch (err) {
    uploadStatusEl.textContent = `Upload failed: ${err}`;
  } finally {
    setBusy(false);
  }
}

// The camera is only staged here: nothing starts until the user says where it goes and presses the button.
function stageCamera(cameraPath: string, kind: string): void {
  stagedCamera = { path: cameraPath, kind };
  cameraPathEl.value = '';
  mountOptionsEl.hidden = false;
  uploadStatusEl.textContent = `Camera ready (${cameraPath.replace(/^camera\//, '')}). Choose where it goes, then press "Add robot to the simulation".`;
}

async function addToSim(): Promise<void> {
  if (!uploadId || jobRunning) return;
  // A camera path still sitting in its box was typed but not loaded: load it, and let the user say where it
  // goes before anything starts. (Without this the robot was added with no camera and no word about it.)
  if (cameraPathEl.value.trim()) {
    (document.getElementById('camera-path-go') as HTMLButtonElement).click();
    return;
  }
  const mode = mountModeEls.find((el) => el.checked)?.value ?? 'end_effector';
  setBusy(true);
  try {
    const job = await call('submit_job', {
      upload_id: uploadId,
      ...(stagedCamera
        ? {
            camera: stagedCamera.path,
            xyz: (document.getElementById('mount-xyz') as HTMLInputElement).value,
            auto_place: (document.getElementById('auto-place') as HTMLInputElement).checked,
            replace_gripper: (document.getElementById('replace-gripper') as HTMLInputElement).checked,
            ...(/\.usd[acz]?$/i.test(stagedCamera.path) && (document.getElementById('camera-mass') as HTMLInputElement).value.trim()
              ? { camera_mass_kg: Number((document.getElementById('camera-mass') as HTMLInputElement).value) }
              : {}),
            mount_mode: mode,
            ...(mode === 'link' ? { mount_link: mountLinkEl.value } : {}),
          }
        : {}),
    });
    if (job.error) {
      uploadStatusEl.textContent = job.error;
      return;
    }
    mountOptionsEl.hidden = true;
    simStepEl.hidden = true;
    uploadStatusEl.textContent = stagedCamera
      ? `Agents started for ${job.robot_key}: camera (${stagedCamera.kind}) ${mode === 'link' ? `on ${mountLinkEl.value}` : 'on the end effector'}.`
      : `Agents started for ${job.robot_key} (no camera).`;
    followJob(job.job_id);
  } catch (err) {
    uploadStatusEl.textContent = `Could not start the agents: ${err}`;
  } finally {
    setBusy(false);
    if (jobRunning) setUploadInputs(false);
  }
}

async function uploadCameraAndStart(files: File[], kind: 'usd' | 'urdf'): Promise<void> {
  if (!files.length || !uploadId || jobRunning) return;
  setBusy(true);
  try {
    let cameraPath: string;
    if (kind === 'usd') {
      cameraPath = `camera/${files[0].name}`;
      const error = await sendFile(uploadId, cameraPath, files[0]);
      if (error) {
        uploadStatusEl.textContent = `Camera upload failed:\n${error}`;
        return;
      }
    } else {
      const urdfs = files.filter((f) => extOf(f.name) === '.urdf');
      if (urdfs.length !== 1) {
        uploadStatusEl.textContent = `The camera folder must hold exactly one .urdf file (found ${urdfs.length}).`;
        return;
      }
      const error = await sendAll(uploadId, files, 'camera/', 'camera folder');
      if (error) {
        uploadStatusEl.textContent = error;
        return;
      }
      cameraPath = `camera/${pathOf(urdfs[0])}`;
    }
    stageCamera(cameraPath, kind);
  } catch (err) {
    uploadStatusEl.textContent = `Camera upload failed: ${err}`;
  } finally {
    setBusy(false);
    if (jobRunning) setUploadInputs(false);
  }
}

function followJob(jobId: string): void {
  jobRunning = true;
  setUploadInputs(false);
  let shown = 0; // agent log lines already in the activity list
  const timer = window.setInterval(async () => {
    try {
      const job = await call('job_status', { job_id: jobId });
      if (job.error) throw new Error(job.error);
      const lines = job.log as string[];
      if (lines.length < shown) shown = 0; // the log is a tail: start over if it rotated
      for (const line of lines.slice(shown)) logLine('agent', line, '');
      shown = lines.length;
      // The robot is added to the sim in the middle of the job: show its controls as soon as it is there.
      const { onboarded } = await call('list_robots');
      if ((onboarded as string[]).join(',') !== shownRobots) await refreshRobots();
      if (job.status === 'queued' || job.status === 'running') {
        uploadStatusEl.textContent = job.status === 'queued'
          ? 'Waiting for the agent watcher (is agent-robo-start running it?)...'
          : `Agents running: stage ${job.stage}`;
        return;
      }
      window.clearInterval(timer);
      jobRunning = false;
      setUploadInputs(true);
      uploadStatusEl.textContent = `${job.status.toUpperCase()}: ${job.summary}`;
      await refreshRobots();
    } catch (err) {
      window.clearInterval(timer);
      jobRunning = false;
      setUploadInputs(true);
      uploadStatusEl.textContent = `Could not read the job status: ${err}. If the sim stopped, check "docker logs" and jobs/${jobId}/agent.log.`;
    }
  }, 1500);
}

robotFolderEl.onchange = uploadRobot;
cameraUsdEl.onchange = () => uploadCameraAndStart(Array.from(cameraUsdEl.files ?? []), 'usd');
cameraUrdfEl.onchange = () => uploadCameraAndStart(Array.from(cameraUrdfEl.files ?? []), 'urdf');

// A path typed or pasted from the file manager: the sim reads it from your (read-only) home folder.
function pathButton(inputEl: HTMLInputElement, go: (path: string) => Promise<void>): void {
  const button = document.getElementById(inputEl.id + '-go') as HTMLButtonElement;
  const submit = async () => {
    const path = inputEl.value.trim();
    if (!path || jobRunning) return;
    setBusy(true);
    try {
      await go(path);
    } catch (err) {
      uploadStatusEl.textContent = `Could not use that path: ${err}`;
    } finally {
      setBusy(false);
      if (jobRunning) setUploadInputs(false);
    }
  };
  button.onclick = submit;
  // The button reads "Add robot" for the robot path and stays idle until something is pasted.
  if (inputEl.id === 'robot-path') {
    const sync = () => (button.disabled = !inputEl.value.trim() || jobRunning);
    inputEl.oninput = sync;
    sync();
  }
  inputEl.onkeydown = (e) => { if (e.key === 'Enter') submit(); };
}

pathButton(document.getElementById('robot-path') as HTMLInputElement, async (path) => {
  cameraStepEl.hidden = true;
  simStepEl.hidden = true;
  uploadStatusEl.textContent = 'Reading the folder...';
  const got = await call('import_path', { path, kind: 'robot' });
  if (got.error) {
    uploadStatusEl.textContent = got.error;
    return;
  }
  await afterRobotUploaded(got.upload_id);
});

pathButton(cameraPathEl, async (path) => {
  if (!uploadId) return;
  uploadStatusEl.textContent = 'Reading the camera...';
  const got = await call('import_path', { path, kind: 'camera', upload_id: uploadId });
  if (got.error) {
    uploadStatusEl.textContent = got.error;
    return;
  }
  stageCamera(got.camera, extOf(got.camera) === '.urdf' ? 'urdf' : 'usd');
});

document.getElementById('add-to-sim')!.onclick = addToSim;
for (const el of mountModeEls) el.onchange = () => (mountLinkEl.disabled = mountModeEls.find((r) => r.checked)?.value !== 'link');
