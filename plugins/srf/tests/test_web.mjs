// Sim2Real 탭의 셈 시험 (화면은 브라우저로 본다): node test_web.mjs <www/plugins 폴더>
import { cpSync, mkdtempSync, renameSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const folder = mkdtempSync(join(tmpdir(), 'physforge_web_'));
cpSync(process.argv[2], folder, { recursive: true });
writeFileSync(join(folder, 'package.json'), '{"type": "module"}');
writeFileSync(join(folder, 'util.js'), 'export const element = 0, button = 0, buttonRow = 0, input = 0, select = 0, row = 0, setLevel = 0;');  // srf-viz 것의 자리
const { valueName, disagreements } = await import(join(folder, 'physforge.js'));
const { ticks, extent, tidy } = await import(join(folder, 'physforge_chart.js'));
rmSync(folder, { recursive: true });

let failed = 0;
const same = (got, want, what) => { const ok = JSON.stringify(got) === JSON.stringify(want); console.log(`${ok ? '통과' : '실패'} ${what}${ok ? '' : `: ${JSON.stringify(got)}`}`); failed += !ok; };

same(['world.floor.friction', 'joint.wheel_left_joint.damping', 'world.contact.impratio', 'timestep', 'a.b.새것'].map(valueName), ['바닥 마찰 계수', 'wheel_left_joint 점성 저항', '접촉 접촉 버티기', 'timestep', 'b 새것'], '값의 이름');
const p = (path, value, more = {}) => ({ path, value, ci95: [value - 0.1, value + 0.1], verdict: 'determined', ...more });
const result = {
  parameters: [p('a', 1), p('b', 1), p('c', 1, { verdict: 'undetermined' }), p('d', 1, { ci95: null }), p('e', 1, { tied_to: 'a' }), p('f', 1)],
  others: [{ name: '하나', values: { a: 1.05, b: 1.3, c: 9, d: 9, e: 9 } }, { name: '둘', values: { a: 0.95, b: 1.0 } }],
};
same([...disagreements(result)].map(([path, list]) => [path, list.map((o) => o.name)]), [['b', ['하나']]], '다른 풀이가 구간 밖을 가리키는 값만 알린다 (안 정해진 값 · 짝 · 구간 없는 값은 빼고)');
same(ticks(0, 1, 4), [0, 0.5, 1], '눈금은 딱 떨어지는 수');
same(ticks(-0.135, -0.105, 4), [-0.13, -0.12, -0.11], '작은 범위의 눈금');
same([ticks(3, 3, 4), extent([{ y: [2, 2, null] }], (s) => s.y), extent([{ y: [null] }], (s) => s.y)], [[3], [1.9, 2.1], null], '한 값뿐이거나 비어도 그린다');
same([tidy(0.60051), tidy(null), tidy(1234567), tidy(NaN)], ['0.6005', '-', '1235000', '-'], '숫자 다듬기');

// ---- 화면의 일 순서: 흉내 낸 화면에서 단추를 누르고, 웹 서버로 가는 말을 본다 ----
class Node {
  constructor(tag) { Object.assign(this, { tag, children: [], dataset: {}, style: {}, names: {}, events: {}, text: '', chosen: undefined }); }
  classList = { contains: () => true, add() {}, remove() {}, toggle() {} };
  append(...nodes) { this.children.push(...nodes); }
  replaceChildren(...nodes) { this.children = nodes; }
  get textContent() { return this.text; }
  set textContent(text) { this.text = text; this.children = []; }
  get value() { return this.chosen ?? (this.tag === 'select' ? this.children[0]?.value ?? '' : ''); }
  set value(value) { this.chosen = String(value); }
  get options() { return this.children; }
  get rows() { return this.children; }
  setAttribute(name, value) { this.names[name] = value; }
  removeAttribute() {}
  addEventListener(name, work) { this.events[name] = work; }
  all() { return [this, ...this.children.flatMap((c) => c.all?.() ?? [])]; }
  querySelector(tag) { return this.all().find((n) => n.tag === tag); }
  querySelectorAll() { return this.all().filter((n) => 'path' in n.dataset); }
  closest() { return new Node('div'); }
}
const page = new Node('page'), stage = mkdtempSync(join(tmpdir(), 'physforge_web_'));
globalThis.document = { createElement: (tag) => new Node(tag), head: new Node('head'), hidden: false };
globalThis.Option = class extends Node { constructor(label, value) { super('option'); this.text = label; this.value = value; } };
globalThis.localStorage = { getItem: () => null, setItem() {} };
let beat;
globalThis.setInterval = (work) => { beat = work; };
cpSync(process.argv[2], stage, { recursive: true });
writeFileSync(join(stage, 'package.json'), '{"type": "module"}');
writeFileSync(join(stage, 'physforge_chart.js'), 'export const COLOR = {}, tidy = String, lineChart = () => ({ box: {}, show() {} });');
writeFileSync(join(stage, 'util.js'), `const put = (parent, node) => { parent.append(node); return node; };
export const element = (tag, name = '', text = '') => Object.assign(document.createElement(tag), text ? { textContent: text } : {});
export const button = (parent, label, work) => { const node = put(parent, element('button', '', label)); node.addEventListener('click', work); return node; };
export const buttonRow = (parent) => put(parent, element('div')), input = (parent) => put(parent, element('input')), row = buttonRow;
export const select = (parent, options = []) => { const node = put(parent, element('select')); for (const o of options) node.append(new Option(o.label, o.value)); return node; };
export const setLevel = (node, text) => { node.textContent = text; };`);
const sent = [], said = [];
let chosen = '가', hold = null, late = null;
const host = {
  focusRobot: () => chosen, toast: (text) => said.push(text), addPanel: () => new Node('div'), addView: () => ({ panel: page, tab: new Node('button'), open() {} }),
  async rpc(name, params) {
    const what = name.replace('physforge/', '');
    if (['start', 'fetch', 'apply'].includes(what) || ['start', 'stop', 'revert'].includes(params.op)) sent.push([what, params.op ?? '', params.app ?? '']), sent.last = params;
    if (params.op === 'stop') await new Promise((go) => { hold = go; });
    if (what === 'state') return { ok: true, version: '1', folder: '/w', forward: 'f', measurements: [{ name: '기록', fit: 1, holdout: 0, seconds: 1 }], results: [], setups: [{ name: '설정', unknowns: [{ path: 'joint.a.damping', stage: '몸', initial: 1, min: 0.1, max: 10 }] }] };
    if (late && params.app === '가') await new Promise((go) => { late.push(go); });
    if (what === 'record') return { on: params.app === '가', name: '하나', seconds: 1, bytes: 1, records: ['하나', `${params.app}의 것`], error: '' };
    if (what === 'sim') return { ok: true, notes: [], values: [], applied: [{ source: params.app, changes: [] }] };
    return { active: false, history: [], since: 0, name: '', kind: '', message: '', error: '', notes: [], ok: true };
  },
};
const settle = async () => { for (let i = 0; i < 20; ++i) await new Promise(setImmediate); };
const press = (label) => page.all().find((n) => n.tag === 'button' && n.text === label).events.click();
(await import(join(stage, 'physforge.js'))).init(host);
rmSync(stage, { recursive: true });
await settle();
for (const n of page.all().filter((n) => /처음 값|최소/.test(n.names['aria-label'] ?? ''))) n.value = '', n.events.change();
await press('찾기 시작');
same(sent.last.unknowns, [{ path: 'joint.a.damping', stage: '몸', find: true, initial: null, min: null, max: 10 }], '비운 칸은 비었다고 보낸다');
sent.length = 0;
const ending = press('녹화 끝내기');
await settle();
chosen = '나';
hold();
await ending;
same(sent, [['record', 'stop', '가'], ['fetch', '', '가']], '끝내기를 기다리는 사이 다른 로봇을 골라도 녹화한 로봇에서 가져온다');
await beat();
same(page.all().some((n) => n.text === '로봇에 있는 기록 나의 것') && page.all().some((n) => n.text === '녹화 시작'), true, '새로 고른 로봇의 상태로 바뀐다');
sent.length = said.length = 0;
chosen = '가';  // 화면에는 아직 '나' 의 상태가 보인다
await press('녹화 시작');
await press('되돌리기');
same([sent, said.length], [[], 2], '막 바꾼 로봇에게는 남의 상태를 보고 누른 일을 시키지 않는다');
await press('되돌리기');
same(sent, [['sim', 'revert', '가']], '새로 읽은 뒤에는 고른 로봇에게 간다');
chosen = '나';
await beat();
chosen = '가', late = [];
const slow = press('새로고침');
await settle();
chosen = '나';
for (const go of late) go();
late = null;
await slow;
same([page.all().some((n) => n.text === '로봇에 있는 기록 나의 것'), page.all().some((n) => n.text.startsWith('지금 넣은 값: 나'))], [true, true], '늦게 온 답이 새로 고른 로봇의 상태를 덮지 않는다');
process.exit(failed ? 1 : 0);
