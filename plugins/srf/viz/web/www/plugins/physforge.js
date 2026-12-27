import { element, button, buttonRow, input, select, row, setLevel } from './util.js';
import { COLOR, lineChart, tidy } from './physforge_chart.js';

// Sim2Real 탭: 실물 기록과 시뮬의 차이로 물리 값을 찾아 (PhysForge) 켜진 시뮬에 넣는다.
//   웹 서버의 physforge/* RPC 를 부른다 (viz/web/physforge_web_plugin.cpp). 녹화 · 넣기는 헤더에서 고른 로봇에게 간다
const STYLE = `
.s2r { position: absolute; inset: 0; overflow: auto; padding: 10px; display: grid; gap: 10px; grid-template-columns: repeat(auto-fit, minmax(min(460px, 100%), 1fr)); align-items: start; align-content: start; font-size: 12.5px; color-scheme: dark; }
.s2r [hidden] { display: none !important; }
.s2r button:disabled { opacity: 0.4; cursor: default; }
.s2r > .wide { grid-column: 1 / -1; }
.s2r-column { display: grid; grid-template-columns: minmax(0, 1fr); gap: 10px; min-width: 0; }
.s2r-box { background: var(--panel); border: 1px solid var(--line); border-radius: 6px; padding: 10px 12px; display: grid; grid-template-columns: minmax(0, 1fr); gap: 8px; min-width: 0; }
.s2r-box h3 { margin: 0; font-size: 13px; font-weight: 600; }
.s2r-line-box { display: flex; flex-wrap: wrap; gap: 6px 10px; align-items: center; min-width: 0; }
.s2r-line-box label { display: inline-flex; gap: 5px; align-items: center; color: var(--muted); }
.s2r-scroll { overflow-x: auto; }
.s2r table { width: 100%; border-collapse: collapse; }
.s2r th { color: var(--muted); font-weight: 500; font-size: 11.5px; white-space: nowrap; }
.s2r th, .s2r td { text-align: left; padding: 4px 6px; border-bottom: 1px solid var(--line); vertical-align: middle; }
.s2r td.number, .s2r th.number { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
.s2r td.name { overflow-wrap: anywhere; min-width: 130px; }
.s2r-line-box > span { min-width: 0; overflow-wrap: anywhere; }
.s2r td .sub { color: var(--muted); font-size: 11px; }
.s2r input[type=number] { width: 84px; }
.s2r .ok { color: var(--accent); }
.s2r .warn { color: var(--warn); }
.s2r .bad { color: var(--bad); }
.s2r .off td { opacity: 0.55; }
.s2r ul { margin: 0; padding-left: 18px; }
.s2r details summary { cursor: pointer; color: var(--muted); }
.s2r details > :not(summary) { margin-top: 6px; }
.s2r progress { width: 100%; height: 6px; accent-color: #54d18c; }
.s2r-chart { position: relative; min-width: 0; }
.s2r-chart canvas { width: 100%; display: block; }
.s2r-legend { display: flex; flex-wrap: wrap; gap: 4px 14px; color: var(--muted); font-size: 11.5px; }
.s2r-legend > span { display: inline-flex; gap: 6px; align-items: center; }
.s2r-line { width: 18px; display: inline-block; }
.s2r-mark { width: 8px; height: 8px; border-radius: 50%; display: inline-block; margin-right: 6px; }
.s2r-tip { position: absolute; top: 34px; background: #11161f; border: 1px solid #31425a; border-radius: 6px; padding: 5px 8px; font-size: 11.5px; pointer-events: none; white-space: nowrap; }
.s2r-tip b { font-variant-numeric: tabular-nums; }
`;

const FIELD = {
  damping: '점성 저항', frictionloss: '마른 마찰', armature: '회전자 관성', friction: '마찰 계수', radius: '반지름', mass: '질량',
  com_x: '무게중심 x', com_y: '무게중심 y', com_z: '무게중심 z', pos_x: '자리 x', pos_y: '자리 y', pos_z: '자리 z',
  kp: '위치 이득', kv: '속도 이득', force: '힘 한계', lag: '늦게 따라옴', impratio: '접촉 버티기',
};
const VERDICT = { determined: ['정해짐', 'ok'], group: ['묶음으로만', 'warn'], undetermined: ['안 정해짐', 'muted'] };

export function valueName(path) {
  const first = path.indexOf('.'), last = path.lastIndexOf('.');
  if (first < 0) return path;
  const field = FIELD[path.slice(last + 1)] ?? path.slice(last + 1);
  return first === last ? field : `${path.slice(first + 1, last).replace(/^floor$/, '바닥').replace(/^contact$/, '접촉')} ${field}`;
}

// 다른 풀이가 이번 95 % 구간 밖을 가리키는 값들. 구간이 없으면 견줄 수 없다
export function disagreements(result) {
  const out = new Map();
  for (const p of result.parameters ?? []) {
    if (p.verdict !== 'determined' || !p.ci95 || p.tied_to) continue;
    const far = (result.others ?? []).filter((o) => p.path in o.values && (o.values[p.path] < p.ci95[0] || o.values[p.path] > p.ci95[1]));
    if (far.length) out.set(p.path, far);
  }
  return out;
}

const mega = (bytes) => `${(bytes / 1e6).toFixed(1)} MB`;
const cell = (tr, text, className = '') => { const td = element('td', className, text); tr.append(td); return td; };
function table(parent, names) {  // names: '이름' 또는 '#이름' (숫자 칸)
  const scroll = element('div', 's2r-scroll'), node = element('table'), head = element('tr'), body = element('tbody');
  for (const name of names) head.append(element('th', name.startsWith('#') ? 'number' : '', name.replace('#', '')));
  const top = element('thead');
  top.append(head);
  node.append(top, body);
  scroll.append(node);
  parent.append(scroll);
  return body;
}
const remembered = (key, fallback) => { try { return JSON.parse(localStorage.getItem(`physforge:${key}`)) ?? fallback; } catch { return fallback; } };
const remember = (key, value) => { try { localStorage.setItem(`physforge:${key}`, JSON.stringify(value)); } catch { /* 이번만 */ } };

export function init(host) {
  const style = element('style');
  style.textContent = STYLE;
  document.head.append(style);

  const rpc = (name, params = {}, timeout = 15000) => host.rpc(`physforge/${name}`, params, timeout);
  const robot = () => host.focusRobot?.() || '';
  const toRobot = (name, params = {}, app = robot()) => rpc(name, { ...params, app });
  const view = host.addView({ id: 'sim2real', title: 'Sim2Real', robots: 'target' });
  const root = element('div', 's2r');
  view.panel.append(root);
  const box = (parent, title, className = '') => { const node = element('section', `s2r-box ${className}`); node.append(element('h3', '', title)); parent.append(node); return node; };
  const line = (parent) => { const node = element('div', 's2r-line-box'); parent.append(node); return node; };

  // 오른쪽 패널: 한눈에 보는 상태
  const side = host.addPanel('Sim2Real');
  const sideProgram = row(side, 'PhysForge'), sideRun = row(side, '계산'), sideSim = row(side, '시뮬에 넣은 값');
  button(buttonRow(side), 'Sim2Real 화면 열기', () => view.open(), 'primary');

  // ① 연결
  const link = box(root, 'PhysForge 연결', 'wide');
  const linkLine = line(link), linkState = element('span'), linkFolder = element('span', 'muted');
  linkLine.append(linkState, linkFolder);
  button(linkLine, '새로고침', () => refresh());
  const left = element('div', 's2r-column'), right = element('div', 's2r-column');
  root.append(left, right);

  // ② 기록
  const records = box(left, '① 기록');
  const recordLine = line(records), recordName = input(recordLine, '기록 이름 (비우면 날짜)');
  const recordButton = button(recordLine, '녹화 시작', toggleRecording, 'primary');
  const recordState = element('span', 'muted');
  recordLine.append(recordState);
  const onRobot = element('div', 's2r-line-box');
  records.append(onRobot);
  const recordTable = table(records, ['기록', '#움직임', '#시간 (초)', '쓰임새']);
  const recordNote = element('div', 'muted');
  records.append(recordNote);

  // ③ 찾을 값
  const wanted = box(left, '② 찾을 값');
  const setupLine = line(wanted), setupLabel = element('label', '', '설정');
  setupLine.append(setupLabel);
  const setupSelect = select(setupLabel);
  const setupNote = element('details'), setupText = element('div', 'muted');
  setupNote.append(element('summary', '', '설정 설명'), setupText);
  wanted.append(setupNote);
  const valueTable = table(wanted, ['찾기', '값', '#지금 시뮬', '처음 값', '최소', '최대']);

  // ④ 실행
  const running = box(right, '③ 값 찾기');
  const runLine = line(running);
  const startButton = button(runLine, '찾기 시작', start, 'primary');
  const stopButton = button(runLine, '멈춤', () => rpc('stop').then(poll).catch(fail), 'danger');
  const jobsLabel = element('label', '', '동시 계산');
  runLine.append(jobsLabel);
  const jobs = input(jobsLabel, '자동');
  Object.assign(jobs, { type: 'number', min: '1', value: remembered('jobs', '') });
  jobs.addEventListener('change', () => remember('jobs', jobs.value));
  const runState = element('div', 'muted', '아직 계산하지 않았습니다'), runBar = element('progress'), runError = element('div', 'bad');
  runBar.max = 1;
  runBar.hidden = true;
  running.append(runState, runBar, runError);
  const errorChart = lineChart(running, 170);
  errorChart.box.hidden = true;

  // ⑤ 결과
  const results = box(right, '④ 결과');
  const resultLine = line(results), resultSelect = select(resultLine);
  const resumeButton = button(resultLine, '이어서 계산', () => launch({ resume: resultSelect.value }));
  const verdict = element('div'), reasons = element('ul', 'bad'), errors = element('div', 'muted');
  results.append(verdict, reasons, errors);
  const foundTable = table(results, ['값', '#전 → 후', '#95 % 구간', '판정', '다른 풀이']);
  const doubt = element('div', 'warn'), applyLine = line(results);
  const applyButton = button(applyLine, '시뮬에 넣기', () => change('apply', { name: resultSelect.value }), 'primary');
  const revertButton = button(applyLine, '되돌리기', () => change('sim', { op: 'revert' }));
  const simState = element('span', 'muted');
  applyLine.append(simState);
  const simNotes = element('div', 'muted');
  results.append(doubt, applyLine, simNotes);
  const curveLine = line(results), curveSegment = select(curveLine), curveColumn = select(curveLine), curveNote = element('span', 'muted');
  curveSegment.setAttribute('aria-label', '움직임');
  curveColumn.setAttribute('aria-label', '잰 값');
  curveLine.append(curveNote);
  const curveChart = lineChart(results, 230);
  const more = element('details'), moreList = element('ul');
  more.append(element('summary', '', '알아 둘 것 · 다음에 기록할 움직임'), moreList);
  results.append(more);

  let state = null, run = { active: false }, history = [], recording = false, recorder = '', sim = null, simOf = '', shown = '';
  let uses = remembered('uses', {});
  const edits = new Map();  // 설정 이름 → 줄마다의 고친 값

  const fail = (error) => host.toast(error.message);
  const spell = (error) => (/^no peer serves 'physforge\//.test(error.message) ? '' : error.message);  // 고른 로봇에 그 서비스가 없다 (srf-engine 의 말)

  // ---- 기록 ----
  const defaultName = () => { const d = new Date(), two = (n) => String(n).padStart(2, '0'); return `rec_${d.getFullYear()}${two(d.getMonth() + 1)}${two(d.getDate())}_${two(d.getHours())}${two(d.getMinutes())}${two(d.getSeconds())}`; };
  // 단추는 화면에 상태가 보이는 로봇의 것이다. 헤더에서 막 다른 로봇을 골랐으면 새로 읽기만 한다
  async function still(app, read) {
    if (app === robot()) return true;
    await read();
    host.toast('로봇이 바뀌어 상태를 새로 읽었습니다. 다시 누르세요');
    return false;
  }
  async function toggleRecording() {
    const app = recorder;  // 답을 기다리는 사이 다른 로봇을 골라도 끝까지 이 로봇에게
    if (!await still(app, pollRecording)) return;
    try {
      if (!recording) {
        await toRobot('record', { op: 'start', name: recordName.value.trim() || defaultName() }, app);
      } else {
        const reply = await toRobot('record', { op: 'stop' }, app);
        if (reply.error) host.toast(reply.error);
        else await fetchRecord(reply.name, app);
      }
    } catch (error) { fail(error); }
    await pollRecording();
  }
  async function fetchRecord(name, app) {
    try { await toRobot('fetch', { name }, app); run = { active: true }; await poll(); } catch (error) { fail(error); }
  }
  async function pollRecording() {
    const app = robot();
    let reply = null, why = '';
    try { reply = await toRobot('record', { op: 'state' }, app); } catch (error) { why = spell(error); }
    if (app !== robot()) return;  // 그 사이 다른 로봇을 골랐다: 곧 그 로봇 것을 읽는다
    recorder = app;
    recording = Boolean(reply?.on);
    recordButton.disabled = !reply;
    recordButton.textContent = recording ? '녹화 끝내기' : '녹화 시작';
    recordButton.className = recording ? 'danger' : 'primary';
    recordName.disabled = recording || !reply;
    if (!reply) setLevel(recordState, why || '고른 로봇에 녹화 스위치가 없습니다', '');
    else if (reply.error) setLevel(recordState, reply.error, 'bad');
    else setLevel(recordState, recording ? `${reply.name} 녹화 중 · ${reply.seconds.toFixed(0)}초 · ${mega(reply.bytes)}` : '', recording ? 'ok' : '');
    const have = new Set((state?.measurements ?? []).map((m) => m.name));
    onRobot.replaceChildren();
    for (const name of reply?.records ?? []) {
      if (have.has(name) || (recording && name === reply.name)) continue;
      onRobot.append(element('span', 'muted', `로봇에 있는 기록 ${name}`));
      button(onRobot, '가져오기', () => fetchRecord(name, app)).disabled = run.active;
    }
  }
  function showRecords() {
    recordTable.replaceChildren();
    for (const m of state.measurements) {
      const tr = element('tr');
      cell(tr, m.name, 'name');
      const count = cell(tr, String(m.fit + m.holdout), 'number');
      if (m.fit && m.holdout) count.append(element('div', 'sub', `확인용 ${m.holdout} 포함`));
      cell(tr, m.seconds.toFixed(0), 'number');
      const use = select(cell(tr, ''), [{ value: 'fit', label: '맞추기' }, { value: 'holdout', label: '확인용' }, { value: 'skip', label: '안 씀' }]);
      use.setAttribute('aria-label', `${m.name} 쓰임새`);
      use.disabled = !m.fit && !m.holdout;  // 움직임이 하나도 없는 기록
      use.value = use.disabled ? 'skip' : m.fit ? uses[m.name] ?? 'fit' : uses[m.name] === 'skip' ? 'skip' : 'holdout';
      if (!m.fit) use.options[0].disabled = true;  // 기록 파일이 통째로 확인용이다
      use.addEventListener('change', () => { uses = { ...uses, [m.name]: use.value }; remember('uses', uses); showRecordNote(); });
      tr.dataset.name = m.name;
      recordTable.append(tr);
    }
    showRecordNote();
  }
  const picked = () => [...recordTable.rows].map((tr) => ({ name: tr.dataset.name, use: tr.querySelector('select').value })).filter((m) => m.use !== 'skip');
  function showRecordNote() {
    const list = picked(), byName = new Map(state.measurements.map((m) => [m.name, m]));
    const kept = list.some((m) => m.use === 'holdout' || byName.get(m.name).holdout > 0);
    if (!state.measurements.length) setLevel(recordNote, `아직 기록이 없습니다. 녹화하거나, 옛 ROS 2 기록을 convert/ros2_bag.py 로 바꿔 ${state.folder}/measurements 에 두세요`);
    else if (!list.length) setLevel(recordNote, '쓸 기록을 고르세요', 'warn');
    else setLevel(recordNote, kept ? '' : '확인용이 하나도 없습니다. 맞추기에 안 쓴 기록에서 확인하지 못하면 결과를 채택하지 않습니다', 'warn');
  }

  // ---- 찾을 값 ----
  const setup = () => state?.setups.find((s) => s.name === setupSelect.value);
  function showSetups() {
    const before = setupSelect.value || remembered('setup', '');
    setupSelect.replaceChildren(...state.setups.map((s) => new Option(s.example ? `${s.name} (예제)` : s.name, s.name)));
    if (state.setups.some((s) => s.name === before)) setupSelect.value = before;
    showValues();
  }
  function showValues() {
    const now = setup();
    valueTable.replaceChildren();
    setupNote.hidden = !now?.note;
    setupText.textContent = now?.note ?? '';
    if (!now) return;
    if (!edits.has(now.name)) edits.set(now.name, now.unknowns.map((u) => ({ path: u.path, stage: u.stage, find: true, initial: u.initial ?? null, min: u.min ?? null, max: u.max ?? null })));
    now.unknowns.forEach((u, i) => {
      const edit = edits.get(now.name)[i], tr = element('tr');
      const find = element('input');
      find.type = 'checkbox';
      find.checked = edit.find;
      find.title = '끄면 찾지 않고 처음 값으로 고정합니다';
      find.setAttribute('aria-label', `${valueName(u.path)} 찾기`);
      find.addEventListener('change', () => { edit.find = find.checked; tr.classList.toggle('off', !find.checked); });
      tr.classList.toggle('off', !edit.find);
      cell(tr, '').append(find);
      const name = cell(tr, valueName(u.path), 'name');
      name.title = [u.path, ...(u.also ?? []).map((a) => a.path ?? a)].join('\n');
      const extra = [u.stage && `단계 ${u.stage}`, u.also?.length && `함께 ${u.also.map((a) => valueName(a.path ?? a)).join(', ')}`, u.prior && `미리 아는 값 ${tidy(u.prior.value)} ± ${tidy(u.prior.sigma)}`].filter(Boolean);
      if (extra.length) name.append(element('div', 'sub', extra.join(' · ')));
      cell(tr, '-', 'number').dataset.path = u.path;
      for (const key of ['initial', 'min', 'max']) {
        const box = input(cell(tr, ''), key === 'initial' ? '시뮬 값' : '자동');
        Object.assign(box, { type: 'number', step: 'any', value: edit[key] ?? '' });
        box.setAttribute('aria-label', `${valueName(u.path)} ${{ initial: '처음 값', min: '최소', max: '최대' }[key]}`);
        box.addEventListener('change', () => { edit[key] = box.value === '' ? null : Number(box.value); });
      }
      valueTable.append(tr);
    });
    showSimValues();
  }
  setupSelect.addEventListener('change', () => { remember('setup', setupSelect.value); showValues(); });
  function showSimValues() {
    const values = new Map((sim?.values ?? []).map((v) => [v.path, v]));
    for (const td of valueTable.querySelectorAll('[data-path]')) {
      const v = values.get(td.dataset.path);
      td.textContent = v ? tidy(v.value) : '-';
      td.title = v?.unit ?? '고른 로봇이 시뮬이 아니거나 이 값이 없습니다';
    }
  }

  // ---- 계산 ----
  function start() { launch({ setup: setupSelect.value, measurements: picked(), unknowns: edits.get(setupSelect.value) ?? [] }); }
  async function launch(request) {
    try {
      await rpc('start', { ...request, jobs: Number(jobs.value) || 0 }, 30000);
      history = [];
      run = { active: true };
      await poll();
    } catch (error) { fail(error); }
  }
  async function poll() {
    let next;
    try { next = await rpc('progress', { since: history.length }); } catch { return; }
    if (next.name !== run.name || next.since !== history.length) history = [];  // 다른 계산이다: 처음부터 다시 받는다
    if (next.since === history.length) history.push(...next.history);
    const was = run.active;
    run = next;
    showRun();
    if (was && !run.active) {
      if (run.kind === 'identify') shown = '', resultSelect.dataset.want = run.name;
      await refresh();
    }
  }
  function showRun() {
    const identify = run.kind === 'identify';
    startButton.disabled = run.active || !state?.setups.length;
    stopButton.disabled = !run.active || run.stopping;
    resumeButton.disabled = run.active;
    if (!run.name) return;
    const last = history.at(-1);
    const count = identify && run.points ? ` · 계산 ${run.points}번 · 남은 오차 잡음의 ${tidy(last?.[1], 3)}배` : '';
    runState.textContent = `${run.name}: ${run.part && run.active ? `[${run.part}] ` : ''}${run.message}${count}`;
    runBar.hidden = !run.active;
    if (run.fraction === undefined) runBar.removeAttribute('value'); else runBar.value = run.fraction;
    runError.textContent = run.error;
    const parts = [...new Set(history.map((h) => h[2]))];
    errorChart.box.hidden = !identify || history.length < 2;
    errorChart.show({
      xName: '계산 횟수', unit: '남은 오차 (잡음의 배수)',
      series: parts.map((part, i) => { const list = history.filter((h) => h[2] === part); return { name: part || '남은 오차', color: [COLOR.real, COLOR.model][i] ?? COLOR.before, x: list.map((h) => h[0]), y: list.map((h) => h[1]) }; }),
    });
    setLevel(sideRun, run.active ? `${identify ? '계산 중' : '기록 가져오는 중'}${last && identify ? ` · 오차 ${tidy(last[1], 3)}` : ''}` : run.error ? '실패' : '쉬는 중', run.error ? 'bad' : run.active ? 'ok' : '');
  }

  // ---- 결과 ----
  function showResults() {
    const want = resultSelect.dataset.want || resultSelect.value, list = [...state.results].reverse();
    delete resultSelect.dataset.want;
    const mark = (r) => (r.status === 'stopped' ? '멈춤' : r.status === 'failed' ? '실패' : r.accepted ? '채택' : '채택 안 함');
    resultSelect.replaceChildren(...list.map((r) => new Option(`${r.name} — ${mark(r)}`, r.name)));
    if (list.some((r) => r.name === want)) resultSelect.value = want;
    showResult();
  }
  let result = null;
  async function showResult() {
    const name = resultSelect.value, about = state.results.find((r) => r.name === name);
    resumeButton.hidden = about?.status !== 'stopped';
    if (name === shown) return;
    shown = name;
    result = null;
    for (const node of [reasons, foundTable, moreList]) node.replaceChildren();
    errors.textContent = doubt.textContent = '';
    const foundBox = foundTable.closest('.s2r-scroll');
    foundBox.hidden = more.hidden = curveLine.hidden = curveChart.box.hidden = true;
    setLevel(verdict, !name ? '아직 결과가 없습니다' : about.status === 'stopped' ? '도중에 멈춘 계산입니다' : about.error ?? '', about?.status === 'failed' ? 'bad' : '');
    showApply();
    if (!name || about.status === 'stopped' || about.status === 'failed') return;
    try {
      const got = await rpc('result', { name });
      if (shown !== name) return;  // 그 사이 다른 결과를 골랐다
      result = got;
    } catch (error) { shown = ''; fail(error); return; }
    const good = result.accepted;
    setLevel(verdict, good ? (result.rejected_because.length ? '채택 — 일부 단계만' : '채택 — 맞추기에 안 쓴 기록에서도 나아졌습니다') : '채택하지 않음 — 시뮬에 넣지 않습니다', good ? 'ok' : 'bad');
    reasons.replaceChildren(...result.rejected_because.map((text) => element('li', '', text)));
    const change = (e) => (e?.before != null && e?.after != null ? `${tidy(e.before, 3)} → ${tidy(e.after, 3)}` : '-');
    errors.textContent = `남은 오차 (잡음의 배수): 맞추기 ${change(result.error?.fit)} · 확인용 ${change(result.error?.holdout)}${result.error?.holdout?.of ? ` (움직임 ${result.error.holdout.of}개 중 ${result.error.holdout.improved}개가 나아짐)` : ''}`;
    const apart = disagreements(result);
    for (const p of result.parameters) {
      if (p.tied_to) continue;  // 짝은 주인 줄에 함께 적는다
      const pairs = result.parameters.filter((o) => o.tied_to === p.path);
      const tr = element('tr');
      tr.classList.toggle('off', p.verdict === 'undetermined');
      const label = cell(tr, valueName(p.path), 'name');
      label.title = [p, ...pairs].map((o) => `${o.path}: ${tidy(o.initial)} → ${tidy(o.value)} ${o.unit}`).join('\n');
      if (pairs.length) label.append(element('div', 'sub', `함께 ${pairs.map((o) => valueName(o.path)).join(', ')}`));
      cell(tr, `${tidy(p.initial)} → ${tidy(p.value)}`, 'number').title = p.unit;
      cell(tr, p.ci95 ? `${tidy(p.ci95[0])} ~ ${tidy(p.ci95[1])}` : '-', 'number');
      const [text, level] = VERDICT[p.verdict] ?? [p.verdict, ''];
      const judged = cell(tr, text, level);
      if (p.verdict === 'determined' && !p.apply) judged.append(element('div', 'sub', '넣지 않음'));
      if (p.note) judged.title = p.note;
      const others = result.others.filter((o) => p.path in o.values);
      cell(tr, others.length ? others.slice(-4).map((o) => tidy(o.values[p.path])).join(' · ') : '-', apart.has(p.path) ? 'warn' : 'muted').title = others.map((o) => `${o.name}: ${tidy(o.values[p.path])}`).join('\n');
      foundTable.append(tr);
    }
    const names = [...apart.keys()].map(valueName);
    doubt.textContent = names.length ? `같은 설정의 다른 풀이가 이 구간 밖을 가리킵니다: ${names.join(', ')}. 넣기 전에 어느 쪽이 맞는지 확인하세요` : '';
    const notes = [...result.warnings, ...result.groups.map((g) => g.note), ...result.next_experiments.map((n) => `다음 기록: ${n.description}${n.determines?.length ? ` → ${n.determines.map(valueName).join(', ')} 이(가) 정해짐` : ''}`)];
    if (good && !result.others.length) notes.unshift('채택된 값도 틀릴 수 있습니다. 바퀴 마찰처럼 결과가 떨리는 값은 처음 값을 바꿔 두세 번 풀어 보고, 서로 다르면 넣지 마세요 (다른 풀이 칸에 나란히 나옵니다)');
    moreList.replaceChildren(...notes.map((text) => element('li', '', text)));
    more.hidden = !notes.length;
    foundBox.hidden = false;
    showApply();
    showCurve(true);
  }
  resultSelect.addEventListener('change', showResult);
  async function showCurve(first = false) {
    const name = shown;
    let curve;
    try { curve = await rpc('curve', { name, segment: first ? '' : curveSegment.value, column: first ? '' : curveColumn.value }); } catch (error) { if (!first) fail(error); return; }
    if (shown !== name) return;
    const of = (key, only) => [...new Set(curve.choices.filter(only ?? (() => true)).map((c) => c[key]))];
    const kept = new Set(curve.choices.filter((c) => c.use === 'holdout').map((c) => c.segment));
    curveSegment.replaceChildren(...of('segment').map((s) => new Option(kept.has(s) ? `${s} (확인용)` : s, s)));
    curveSegment.value = curve.segment;
    curveColumn.replaceChildren(...of('column', (c) => c.segment === curve.segment).map((c) => new Option(c, c)));
    curveColumn.value = curve.column;
    curveNote.textContent = `숫자: ${state.folder}/results/${name}/comparison.csv`;
    curveLine.hidden = curveChart.box.hidden = false;
    curveChart.show({
      xName: '초', unit: curve.unit ?? '',
      series: [
        { name: '처음 모형', color: COLOR.before, dash: [5, 4], width: 1.5, x: curve.t, y: curve.before },
        { name: '실물', color: COLOR.real, x: curve.t, y: curve.measured },
        { name: '바꾼 모형', color: COLOR.model, x: curve.t, y: curve.after },
      ],
    });
  }
  curveSegment.addEventListener('change', () => showCurve());
  curveColumn.addEventListener('change', () => showCurve());

  // ---- 시뮬에 넣기 ----
  async function change(method, params) {
    const app = simOf;
    if (!await still(app, pollSim)) return;
    try {
      const reply = await toRobot(method, params, app);
      simNotes.textContent = reply.notes.join(' · ');
      host.toast(reply.ok ? (method === 'apply' ? '시뮬에 넣었습니다' : '되돌렸습니다') : reply.error);
    } catch (error) { host.toast(spell(error) || '고른 로봇에는 값을 넣을 수 없습니다'); }
    await pollSim();
  }
  async function pollSim() {
    const app = robot();
    let next = null, why = '';
    try { next = await toRobot('sim', { op: 'values' }, app); } catch (error) { why = spell(error); }
    if (app !== robot()) return;
    sim = next, simOf = app;
    showSimValues();
    showApply(why);
  }
  function showApply(why = '') {
    const last = sim?.applied.at(-1);
    applyButton.disabled = !sim || !result?.accepted;
    revertButton.disabled = !last;
    const text = !sim ? why || '고른 로봇에는 값을 넣는 곳이 없습니다 (실물이거나 시뮬에 SimTuning 을 안 달았습니다)' : last ? `지금 넣은 값: ${last.source} (${last.changes.length}개)${sim.applied.length > 1 ? ` 외 ${sim.applied.length - 1}번` : ''}` : '시뮬은 처음 값입니다';
    setLevel(simState, text, last ? 'ok' : '');
    simState.title = last ? last.changes.map((c) => `${c.path}: ${tidy(c.before)} → ${tidy(c.after)}`).join('\n') : '';
    setLevel(sideSim, !sim ? '-' : last ? `${last.changes.length}개` : '없음 (처음 값)', last ? 'ok' : '');
  }

  // ---- 처음 · 되풀이 ----
  async function refresh() {
    try { state = await rpc('state', {}, 30000); } catch (error) { setLevel(linkState, error.message, 'bad'); return; }
    setLevel(linkState, state.ok ? `연결됨 · PhysForge ${state.version}` : state.error, state.ok ? 'ok' : 'bad');
    linkFolder.textContent = state.ok ? `작업 폴더 ${state.folder}${state.forward ? '' : ' · srf_forward 를 찾지 못했습니다 (환경 변수 PHYSFORGE_SRF_FORWARD)'}` : '환경 변수 PHYSFORGE 에 PhysForge 실행 파일이나 main.py 가 있는 폴더를 적고 웹 서버를 다시 켜세요';
    setLevel(sideProgram, state.ok ? state.version : '연결 안 됨', state.ok ? 'ok' : 'bad');
    left.hidden = right.hidden = !state.ok;
    if (!state.ok) return;
    showRecords();
    showSetups();
    showResults();
    showRun();
    await Promise.all([pollRecording(), pollSim()]);
  }
  let ticks = 0, busy = false;
  setInterval(async () => {
    const visible = view.panel.classList.contains('active') && !document.hidden;
    if (busy || !(visible || run.active)) return;
    busy = true;
    try {
      if (!state) await refresh();
      if (run.active || ticks % 5 === 0) await poll();  // 다른 브라우저가 시작한 계산도 보인다
      if (visible && state?.ok) {
        if (recorder !== robot() || simOf !== robot()) await Promise.all([pollRecording(), pollSim()]);  // 화면에 보이는 것이 다른 로봇의 상태다
        else if (recording) await pollRecording();
        else if (ticks % 5 === 0) await Promise.all([pollRecording(), pollSim()]);
      }
      ticks += 1;
    } finally { busy = false; }
  }, 1000);
  view.tab.addEventListener('click', () => { if (!busy) refresh(); });
  refresh().then(poll);
  return { refresh };
}
