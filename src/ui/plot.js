// Line charts of a planned move, one per quantity, drawn on a canvas.
import { el } from './dom.js';

export const SERIES = ['#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b', '#0aac23'];

function niceStep(span, ticks) {
  const raw = span / ticks;
  const unit = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 2.5, 5, 10].find((m) => m * unit >= raw) * unit;
}

/**
 * data: { times: [...], series: [[...] x6] }. limits: dashed horizontal lines.
 * Returns an element holding the chart and its hover readout.
 */
export function lineChart({ title, unit, data, limits = [] }) {
  const canvas = el('canvas', { role: 'img', 'aria-label': `${title}, one line per joint` });
  const readout = el('div', { class: 'readout' }, 'Point at the chart to read values.');
  const root = el('figure', { class: 'chart' }, el('figcaption', {}, title), canvas, readout);
  const pad = { left: 40, right: 8, top: 8, bottom: 20 };
  const values = data.series.flat().concat(limits);
  let lo = Math.min(...values, 0), hi = Math.max(...values, 0);
  const margin = (hi - lo || 1) * 0.08;
  lo -= margin;
  hi += margin;
  const end = data.times.at(-1) || 1;
  let cursor = null;

  function draw() {
    const width = canvas.clientWidth, height = 170;
    if (!width) return;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = width * ratio;
    canvas.height = height * ratio;
    const g = canvas.getContext('2d');
    g.scale(ratio, ratio);
    const X = (t) => pad.left + (t / end) * (width - pad.left - pad.right);
    const Y = (v) => pad.top + ((hi - v) / (hi - lo)) * (height - pad.top - pad.bottom);
    g.font = '11px system-ui, sans-serif';
    g.lineWidth = 1;
    const line = (x1, y1, x2, y2) => {
      g.beginPath();
      g.moveTo(x1, y1);
      g.lineTo(x2, y2);
      g.stroke();
    };
    const stepY = niceStep(hi - lo, 4);
    for (let v = Math.ceil(lo / stepY) * stepY; v <= hi; v += stepY) {
      g.strokeStyle = Math.abs(v) < 1e-9 ? '#5a6577' : '#2b333f';
      line(pad.left, Y(v), width - pad.right, Y(v));
      g.fillStyle = '#9aa7b8';
      g.textAlign = 'right';
      g.fillText(`${+v.toFixed(2)}`, pad.left - 5, Y(v) + 4);
    }
    const stepX = niceStep(end, 5);
    g.textAlign = 'center';
    for (let t = 0; t <= end + 1e-9; t += stepX) g.fillText(`${+t.toFixed(2)} s`, Math.min(X(t), width - 16), height - 6);
    g.setLineDash([5, 4]);
    g.strokeStyle = '#c5cfdd';
    for (const limit of limits) line(pad.left, Y(limit), width - pad.right, Y(limit));
    g.setLineDash([]);
    g.lineWidth = 2;
    g.lineJoin = 'round';
    data.series.forEach((series, j) => {
      g.strokeStyle = SERIES[j];
      g.beginPath();
      series.forEach((v, i) => (i ? g.lineTo(X(data.times[i]), Y(v)) : g.moveTo(X(data.times[i]), Y(v))));
      g.stroke();
    });
    if (cursor !== null) {
      g.strokeStyle = '#e8edf4';
      g.lineWidth = 1;
      line(X(data.times[cursor]), pad.top, X(data.times[cursor]), height - pad.bottom);
    }
  }

  canvas.addEventListener('pointermove', (event) => {
    const box = canvas.getBoundingClientRect();
    const t = ((event.clientX - box.left - pad.left) / (box.width - pad.left - pad.right)) * end;
    cursor = data.times.reduce((best, v, i) => (Math.abs(v - t) < Math.abs(data.times[best] - t) ? i : best), 0);
    readout.textContent = `t = ${data.times[cursor].toFixed(2)} s   `
      + data.series.map((s, j) => `J${j + 1} ${s[cursor].toFixed(1)}${unit}`).join('  ');
    draw();
  });
  new ResizeObserver(draw).observe(canvas);
  return root;
}

export function legend() {
  return el('div', { class: 'legend' }, ...SERIES.map((color, j) =>
    el('span', {}, el('i', { style: `background:${color}` }), `J${j + 1}`)));
}
