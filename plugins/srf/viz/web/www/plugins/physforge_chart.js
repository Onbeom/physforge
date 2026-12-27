import { element } from './util.js';

// 겹쳐 그리는 선 그래프 하나 (x 는 아무 숫자). 마우스를 대면 그 자리의 값들을 보인다
//   const chart = lineChart(parent, 220);
//   chart.show({ series: [{ name, color, dash, width, x: [], y: [] }], xName: '초', unit: 'rad' });   // y 의 null 은 끊긴 곳
export const COLOR = { real: '#3987e5', model: '#d95926', before: '#7f8ea3' };

export function ticks(low, high, count) {
  if (!(high > low)) return [low];
  const raw = (high - low) / Math.max(count, 1), power = 10 ** Math.floor(Math.log10(raw));
  const step = power * [1, 2, 5, 10].find((f) => f * power >= raw * (1 - 1e-9));
  const out = [];
  for (let i = Math.ceil(low / step - 1e-9); i * step <= high + step * 1e-9; ++i) out.push(Number((i * step).toPrecision(12)));
  return out;
}

export function extent(series, pick) {
  let low = Infinity, high = -Infinity;
  for (const line of series) for (const v of pick(line)) if (Number.isFinite(v)) { low = Math.min(low, v); high = Math.max(high, v); }
  if (low > high) return null;
  if (low === high) { const room = Math.abs(low) * 0.05 || 1; return [low - room, high + room]; }
  return [low, high];
}

export const tidy = (v, digits = 4) => (Number.isFinite(v) ? String(Number(v.toPrecision(digits))) : '-');

export function lineChart(parent, height = 220) {
  const box = element('div', 's2r-chart');
  const legend = element('div', 's2r-legend');
  const canvas = element('canvas');
  const tip = element('div', 's2r-tip');
  canvas.style.height = `${height}px`;
  tip.hidden = true;
  box.append(legend, canvas, tip);
  parent.append(box);
  let data = { series: [], xName: '', unit: '' }, pointer = null;

  function draw() {
    const width = canvas.clientWidth, ratio = window.devicePixelRatio || 1;
    if (!width) return;  // 가려진 탭
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    const c = canvas.getContext('2d');
    c.scale(ratio, ratio);
    c.font = '11px system-ui, sans-serif';
    const xs = extent(data.series, (s) => s.x), ys = extent(data.series, (s) => s.y);
    tip.hidden = true;
    if (!xs || !ys) return;
    const room = (ys[1] - ys[0]) * 0.06, low = ys[0] - room, high = ys[1] + room;
    const area = { left: 56, right: width - 12, top: 18, bottom: height - 30 };
    const px = (x) => area.left + (x - xs[0]) / (xs[1] - xs[0]) * (area.right - area.left);
    const py = (y) => area.bottom - (y - low) / (high - low) * (area.bottom - area.top);
    c.fillStyle = '#7f8ea3';
    c.strokeStyle = '#1f2a3a';
    c.lineWidth = 1;
    c.textAlign = 'right';
    c.textBaseline = 'middle';
    for (const y of ticks(low, high, 4)) {
      c.beginPath(); c.moveTo(area.left, Math.round(py(y)) + 0.5); c.lineTo(area.right, Math.round(py(y)) + 0.5); c.stroke();
      c.fillText(tidy(y), area.left - 6, py(y));
    }
    c.textAlign = 'center';
    c.textBaseline = 'top';
    for (const x of ticks(xs[0], xs[1], Math.max(2, Math.floor(width / 110)))) c.fillText(tidy(x, 6), px(x), area.bottom + 5);
    c.textAlign = 'right';
    c.fillText(data.xName, area.right, area.bottom + 17);
    c.textAlign = 'left';
    c.fillText(data.unit, 4, 2);
    c.lineJoin = 'round';
    for (const line of data.series) {
      c.strokeStyle = line.color;
      c.lineWidth = line.width ?? 2;
      c.setLineDash(line.dash ?? []);
      c.beginPath();
      let pen = false;
      line.x.forEach((x, i) => {
        const y = line.y[i];
        if (!Number.isFinite(y)) { pen = false; return; }
        if (pen) c.lineTo(px(x), py(y)); else c.moveTo(px(x), py(y));
        pen = true;
      });
      c.stroke();
      if (line.x.length === 1 && Number.isFinite(line.y[0])) { c.beginPath(); c.arc(px(line.x[0]), py(line.y[0]), 4, 0, 7); c.fillStyle = line.color; c.fill(); }
    }
    c.setLineDash([]);
    if (pointer === null || pointer < area.left || pointer > area.right) return;
    const at = xs[0] + (pointer - area.left) / (area.right - area.left) * (xs[1] - xs[0]);
    tip.replaceChildren();
    let where = null;
    for (const line of data.series) {
      let best = -1;
      line.x.forEach((x, i) => { if (Number.isFinite(line.y[i]) && (best < 0 || Math.abs(x - at) < Math.abs(line.x[best] - at))) best = i; });
      if (best < 0) continue;
      where ??= line.x[best];
      c.beginPath(); c.arc(px(line.x[best]), py(line.y[best]), 4, 0, 7);
      c.fillStyle = line.color; c.fill();
      c.strokeStyle = '#0c0f14'; c.lineWidth = 2; c.stroke();
      const row = element('div');
      const mark = element('span', 's2r-mark');
      mark.style.background = line.color;
      row.append(mark, element('span', '', `${line.name} `), element('b', '', tidy(line.y[best])));
      tip.append(row);
    }
    if (where === null) return;
    tip.prepend(element('div', 'muted', `${tidy(where, 6)} ${data.xName}`));
    tip.hidden = false;
    tip.style.left = `${Math.min(Math.max(px(where) + 10, 0), Math.max(0, width - tip.offsetWidth - 4))}px`;
  }

  canvas.addEventListener('pointermove', (event) => { pointer = event.offsetX; draw(); });
  canvas.addEventListener('pointerleave', () => { pointer = null; draw(); });
  new ResizeObserver(draw).observe(canvas);
  return {
    box,
    show(next) {
      data = next;
      legend.replaceChildren();
      if (data.series.length > 1) {
        for (const line of data.series) {
          const item = element('span');
          const mark = element('span', 's2r-line');
          mark.style.borderTop = `2px ${line.dash ? 'dashed' : 'solid'} ${line.color}`;
          item.append(mark, document.createTextNode(line.name));
          legend.append(item);
        }
      }
      draw();
    },
  };
}
