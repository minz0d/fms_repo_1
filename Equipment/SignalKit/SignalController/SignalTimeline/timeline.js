const heads = [
  { id: 'A', position: '상단', direction: '오른쪽 → 왼쪽', x: 40.91, y: 48.08 },
  { id: 'B', position: '왼쪽 하단', direction: '위 → 아래', x: 40.24, y: 68.77 },
  { id: 'C', position: '오른쪽 하단', direction: '왼쪽 → 오른쪽', x: 59.09, y: 69.42 },
];
const colors = { green: '녹색', yellow: '황색', red: '적색' };
const defaults = { greenA: 10, greenB: 10, greenC: 10, yellow: 3, allRed: 2 };

function buildPlan(timing) {
  let total = 0;
  const phases = heads.flatMap(head => {
    const stages = [
      ['green', timing[`green${head.id}`]],
      ['yellow', timing.yellow],
      ['red', timing.allRed],
    ];
    return stages.map(([color, duration]) => {
      const start = total;
      total += duration;
      return { head, color, duration, start, end: total };
    });
  });
  return { phases, total };
}

function getColor(phase, head) {
  return phase.head.id === head.id ? phase.color : 'red';
}

function getSignal(plan, phaseIndex, time, head) {
  const current = getColor(plan.phases[phaseIndex], head);
  const count = plan.phases.length;
  for (let step = 1; step <= count; step++) {
    const nextIndex = phaseIndex + step;
    const next = plan.phases[nextIndex % count];
    if (getColor(next, head) !== current) {
      const nextStart = next.start + (nextIndex >= count ? plan.total : 0);
      return { color: current, remaining: nextStart - time };
    }
  }
  throw new Error(`No subsequent state for signal ${head.id}`);
}

function element(tag, className, text) {
  const node = document.createElement(tag);
  node.className = className;
  if (text !== undefined) node.textContent = text;
  return node;
}

function clock(seconds, decimals = false) {
  const minutes = Math.floor(seconds / 60).toString().padStart(2, '0');
  const subMinute = seconds % 60;
  const shown = decimals
    ? (Math.floor(subMinute * 10) / 10).toFixed(1).padStart(4, '0')
    : Math.floor(subMinute).toString().padStart(2, '0');
  return `${minutes}:${shown}`;
}

const byId = id => document.getElementById(id);
const controls = Object.fromEntries([
  'signals', 'map-signals', 'row-labels', 'phase-band', 'lanes', 'time-ticks',
  'timing-form', 'cycle-time', 'active-stage', 'next-head', 'playhead',
  'play-time', 'play', 'rewind', 'restore', 'scrubber',
].map(id => [id, byId(id)]));
const timing = { ...defaults };
let plan = buildPlan(timing);
let playTime = 0;
let playing = false;
let lastFrame = null;
let animationFrame = null;
let phaseButtons = [];

function seek(seconds) {
  playTime = Math.min(Math.max(seconds, 0), plan.total - .01);
  lastFrame = null;
  render();
  queueTimelineColor();
}

function setPlaying(value) {
  playing = value;
  controls.play.textContent = value ? 'Ⅱ 일시정지' : '▶ 재생';
  lastFrame = null;
  if (animationFrame !== null) cancelAnimationFrame(animationFrame);
  animationFrame = value ? requestAnimationFrame(advance) : null;
  if (value) queueTimelineColor();
}

function advance(timestamp) {
  const previousPhase = phaseAt(playTime);
  if (lastFrame !== null) playTime = (playTime + (timestamp - lastFrame) / 1000) % plan.total;
  lastFrame = timestamp;
  render();
  if (phaseAt(playTime) !== previousPhase) queueTimelineColor(false);
  animationFrame = requestAnimationFrame(advance);
}

function phaseAt(time) {
  return plan.phases.find(phase => time < phase.end);
}

const indicators = heads.map(head => {
  const marker = element('button', 'marker', head.id);
  marker.type = 'button';
  marker.style.left = `${head.x}%`;
  marker.style.top = `${head.y}%`;
  marker.title = `${head.id} · ${head.position} · ${head.direction}, 녹색 단계로 이동`;
  marker.setAttribute('aria-label', marker.title);
  marker.addEventListener('click', () => {
    setPlaying(false);
    seek(plan.phases.find(phase => phase.head.id === head.id && phase.color === 'green').start);
  });
  controls['map-signals'].append(marker);

  const card = element('article', 'signal');
  card.id = `signal-${head.id}`;
  const label = element('div', 'signal-label');
  label.append(element('div', 'signal-position', head.position), element('div', 'signal-direction', head.direction));
  const value = element('div', 'signal-value');
  const color = element('div', 'signal-color');
  const remaining = element('span', 'signal-remaining');
  value.append(color, remaining, element('span', 'unit', '초'));
  card.append(element('span', 'signal-id', head.id), label, value);
  controls.signals.append(card);
  controls['row-labels'].append(element('span', '', `${head.id} ${head.position}`));
  return { head, marker, card, color, remaining };
});

const inputs = Object.fromEntries([
  ...heads.map(head => [`green${head.id}`, `${head.id} 녹색`]),
  ['yellow', '황색 유지'], ['allRed', '전 방향 적색 유지'],
].map(([key, name]) => {
  const input = element('input', '');
  input.id = key;
  input.type = 'number';
  input.min = '1';
  input.max = '120';
  input.step = '1';
  input.value = timing[key];
  const label = element('label', '', `${name} (초)`);
  label.append(input);
  controls['timing-form'].append(label);
  input.addEventListener('input', () => {
    if (input.value && input.validity.valid) applyTiming(key, input.valueAsNumber);
  });
  input.addEventListener('change', () => { input.value = timing[key]; });
  return [key, input];
}));

function applyTiming(key, value) {
  const index = plan.phases.findIndex(phase => playTime < phase.end);
  const stage = plan.phases[index];
  const fraction = (playTime - stage.start) / stage.duration;
  timing[key] = value;
  plan = buildPlan(timing);
  buildTimeline();
  const editedStage = plan.phases[index];
  seek(editedStage.start + fraction * editedStage.duration);
}

function buildTimeline() {
  phaseButtons = plan.phases.map(phase => {
    const phaseName = phase.color === 'red' ? '전 방향 적색' : `${phase.head.id} ${colors[phase.color]}`;
    const shortName = phase.color === 'red' ? '전적색' : phaseName;
    const button = element('button', 'phase', phase.duration / plan.total >= .036 ? shortName : '');
    button.type = 'button';
    button.dataset.color = phase.color;
    button.style.setProperty('--share', phase.duration);
    button.title = `${phaseName} · ${phase.start}–${phase.end}초`;
    button.setAttribute('aria-label', button.title);
    button.addEventListener('click', () => {
      setPlaying(false);
      seek(phase.start);
    });
    return button;
  });
  controls['phase-band'].replaceChildren(...phaseButtons);

  const lanes = heads.map(head => {
    const lane = element('div', 'lane');
    lane.setAttribute('aria-hidden', 'true');
    const segments = [];
    for (const phase of plan.phases) {
      const color = getColor(phase, head);
      const last = segments.at(-1);
      if (last?.color === color) last.duration += phase.duration;
      else segments.push({ color, duration: phase.duration });
    }
    for (const segment of segments) {
      const block = element('span', 'segment');
      block.dataset.color = segment.color;
      block.style.setProperty('--share', segment.duration);
      lane.append(block);
    }
    return lane;
  });
  controls.lanes.replaceChildren(...lanes);
  controls.scrubber.max = (plan.total - .1).toFixed(1);
  controls['cycle-time'].textContent = `${plan.total}초`;
  controls['time-ticks'].replaceChildren(...[0, 1 / 3, 2 / 3, 1].map(part =>
    element('span', '', clock(Math.round(plan.total * part)))));
}

function render() {
  const index = plan.phases.findIndex(phase => playTime < phase.end);
  const phase = plan.phases[index];
  controls['active-stage'].textContent = phase.color === 'red' ? '전 방향 적색' : `${phase.head.id} ${colors[phase.color]}`;
  const nextHead = heads[(heads.indexOf(phase.head) + 1) % heads.length];
  controls['next-head'].textContent = `${nextHead.id} ${nextHead.position}`;
  controls['play-time'].textContent = `${clock(playTime, true)} / ${clock(plan.total)}`;
  controls.playhead.style.left = `${100 * playTime / plan.total}%`;
  controls.scrubber.value = Math.min(playTime, Number(controls.scrubber.max)).toFixed(1);
  phaseButtons.forEach((button, position) => button.setAttribute('aria-current', String(position === index)));
  for (const indicator of indicators) {
    const { color, remaining } = getSignal(plan, index, playTime, indicator.head);
    indicator.card.dataset.color = indicator.marker.dataset.color = color;
    indicator.color.textContent = colors[color];
    indicator.remaining.textContent = (Math.ceil(remaining * 10) / 10).toFixed(1);
  }
}

controls.scrubber.addEventListener('input', () => {
  setPlaying(false);
  seek(controls.scrubber.valueAsNumber);
});
controls.play.addEventListener('click', () => setPlaying(!playing));
controls.rewind.addEventListener('click', () => seek(0));
controls.restore.addEventListener('click', () => {
  setPlaying(false);
  Object.assign(timing, defaults);
  for (const [key, input] of Object.entries(inputs)) input.value = defaults[key];
  plan = buildPlan(timing);
  buildTimeline();
  seek(0);
});
controls['timing-form'].addEventListener('submit', event => event.preventDefault());
buildTimeline();
render();

const liveMessage = byId('live-message');
const followLamp = byId('follow-lamp');
const followMessage = byId('follow-message');
const liveActions = [
  ['ARM HIGH', '출력 켜기'], ['RED', '적색', 'red'], ['YELLOW', '황색', 'yellow'],
  ['GREEN', '녹색', 'green'], ['OFF', '소등'], ['DISARM', '출력 끄기'],
];
let liveStates = {};
let automatic = false;
let sending = false;
let commandVersion = 0;
let timelineTimer = null;
let queuedTimeline = null;

const liveRows = heads.map(head => {
  const row = element('article', 'live-row');
  row.dataset.head = head.id;
  const title = element('div', 'live-row-title');
  const status = element('span', 'live-status', '연결 확인 중');
  title.append(element('h3', '', `${head.id} 신호등 · ${head.position}`), status);
  const buttons = element('div', 'live-controls');
  buttons.setAttribute('aria-label', `${head.id} 신호등 실물 제어`);
  const actions = liveActions.map(([command, label, color]) => {
    const button = element('button', '', label);
    button.type = 'button';
    button.disabled = true;
    button.dataset.command = command;
    if (color) button.dataset.color = color;
    button.addEventListener('click', () => sendManual(head.id, command));
    buttons.append(button);
    return { command, color, button };
  });
  row.append(title, buttons);
  byId('live-heads').append(row);
  return { id: head.id, status, actions };
});

function stateFor(id) {
  return liveStates[id] ?? { online: false };
}

function canArm(state) {
  return state.online && state.mode === 'DISARMED' &&
    (state.command === 'STARTUP' || state.command === 'AGENT_LOST');
}

function canFollow(state, allowArm) {
  return state.online && (state.mode === 'ARMED_HIGH' || (allowArm && canArm(state)));
}

function cancelTimelineCommand() {
  if (timelineTimer !== null) clearTimeout(timelineTimer);
  timelineTimer = null;
  queuedTimeline = null;
}

function queueTimelineColor(allowArm = true) {
  if (!followLamp.checked) return;
  const phase = phaseAt(playTime);
  const desired = heads.map(head => ({ id: head.id, command: getColor(phase, head).toUpperCase() }));
  const key = desired.map(target => target.command).join('/');
  if (queuedTimeline?.key === key && (queuedTimeline.allowArm || !allowArm)) return;
  cancelTimelineCommand();
  if (!sending && !desired.some(({ id, command }) => {
    const state = stateFor(id);
    return canFollow(state, allowArm) && state.color !== command;
  })) return;
  queuedTimeline = { key, desired, allowArm };
  timelineTimer = setTimeout(() => {
    timelineTimer = null;
    sendQueuedColors();
  }, 90);
}

function sendQueuedColors() {
  if (sending || timelineTimer !== null || queuedTimeline === null || !followLamp.checked) return;
  const { desired, allowArm } = queuedTimeline;
  queuedTimeline = null;
  // Confirm red commands before sending this phase's green or yellow command.
  desired.sort((a, b) => Number(b.command === 'RED') - Number(a.command === 'RED'));
  runCommands(async () => {
    const changed = [];
    for (const { id, command } of desired) {
      if (queuedTimeline || !followLamp.checked) break;
      const state = stateFor(id);
      if (!canFollow(state, allowArm) || state.color === command) continue;
      await setColor(id, command, allowArm);
      changed.push(id);
    }
    return changed.length ? `${changed.join(', ')} 신호등 상태를 확인했습니다.` : null;
  });
}

function showLive() {
  followLamp.disabled = automatic;
  if (automatic) followLamp.checked = false;
  for (const { id, status, actions } of liveRows) {
    const state = stateFor(id);
    const armed = state.mode === 'ARMED_HIGH';
    const lamp = colors[state.color?.toLowerCase()] ?? '소등';
    status.dataset.online = String(state.online);
    status.textContent = state.online ? `연결됨 · ${state.mode === 'DISARMED' ? '출력 꺼짐' : lamp}` : 'ESP32 연결 끊김';
    for (const { command, color, button } of actions) {
      const allowed = command === 'ARM HIGH' ? state.mode === 'DISARMED'
        : command === 'OFF' || armed || (canArm(state) && color);
      button.disabled = automatic || !state.online || sending || !allowed;
      if (color) button.setAttribute('aria-pressed', String(state.online && armed && state.color === command));
    }
  }
  const available = heads.filter(head => canFollow(stateFor(head.id), true)).map(head => head.id);
  const followStatus = automatic
    ? '서버 자동 운전 · 타임라인은 미리보기입니다. 실제 출력은 위 상태를 확인하세요.'
    : !followLamp.checked ? '미리보기' : available.length
    ? `${available.join(', ')} 신호등을 연동했습니다. 타임라인을 이동하거나 재생하면 실물 신호가 바뀝니다.`
    : '제어 가능한 신호등이 없습니다. 타임라인은 미리보기로 동작합니다.';
  if (followMessage.textContent !== followStatus) followMessage.textContent = followStatus;
}

async function refreshLive() {
  if (!sending) {
    const version = commandVersion;
    try {
      const response = await fetch('/api/lights', { cache: 'no-store' });
      if (!response.ok) throw new Error();
      const value = await response.json();
      if (!sending && version === commandVersion) {
        liveStates = value;
        automatic = value._automatic === true;
      }
    } catch {
      if (!sending && version === commandVersion) liveStates = {};
    }
    showLive();
  }
  setTimeout(refreshLive, 500);
}

async function postLive(id, command) {
  const response = await fetch('/api/light', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ head: id, command }),
  }).catch(() => { throw new Error('제어 서비스에 연결할 수 없습니다.'); });
  const state = await response.json().catch(() => { throw new Error('제어 서비스의 응답을 읽을 수 없습니다.'); });
  if (typeof state.online === 'boolean') liveStates[id] = state;
  if (!response.ok) {
    throw new Error(state.error ?? (state.result === 'DISARMED' ? `${id} 신호등 출력을 먼저 켜세요.` : `${id} 신호등이 명령을 거부했습니다.`));
  }
}

async function setColor(id, command, allowArm) {
  if (allowArm && canArm(stateFor(id)) && colors[command.toLowerCase()]) {
    await postLive(id, 'ARM HIGH');
  }
  await postLive(id, command);
}

async function runCommands(action) {
  if (sending) return;
  sending = true;
  commandVersion++;
  showLive();
  try {
    const message = await action();
    if (message) liveMessage.textContent = message;
  } catch (error) {
    liveMessage.textContent = error.message || '제어 서비스에 연결할 수 없습니다.';
  } finally {
    sending = false;
    showLive();
    sendQueuedColors();
  }
}

function sendManual(id, command) {
  if (sending) return;
  if (followLamp.checked) setPlaying(false);
  cancelTimelineCommand();
  liveMessage.textContent = `${id} 신호등 응답 대기 중…`;
  runCommands(async () => {
    await setColor(id, command, true);
    return `${id} 신호등 상태를 확인했습니다.`;
  });
}

followLamp.addEventListener('change', () => {
  cancelTimelineCommand();
  if (followLamp.checked) queueTimelineColor();
  showLive();
});
if (location.protocol === 'file:') {
  const link = element('a', '', '이 컴퓨터의 실물 제어 화면 열기');
  link.href = 'http://127.0.0.1:8766/';
  followLamp.checked = false;
  followLamp.disabled = true;
  showLive();
  liveMessage.append(link);
} else {
  refreshLive();
}
setPlaying(true);
