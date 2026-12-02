/* Week 9 dashboard: one page app, hash routes.  No external libraries (works offline in the lab).
   Pages: live, nodes, algorithms, test, results, report, system. */
"use strict";
(function () {

// ============================================================ basics
const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => Array.from(el.querySelectorAll(s));
const esc = s => String(s == null ? "" : s).replace(/[&<>"']/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const fin = v => typeof v === "number" && isFinite(v);
const fmt = (v, d = 1, unit = "") => fin(v) ? v.toFixed(d) + unit : "–";
const cm = (v, d = 0) => fin(v) ? (100 * v).toFixed(d) + " cm" : "–";
const sgn = (v, d = 1) => fin(v) ? (v >= 0 ? "+" : "") + v.toFixed(d) : "–";
const wrap360 = a => ((a % 360) + 360) % 360;
const angdiff = (a, b) => ((a - b + 540) % 360) - 180;
const median = a => { if (!a.length) return null; const s = [...a].sort((x, y) => x - y), m = s.length >> 1; return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; };
const when = t => t ? new Date(t * 1000).toLocaleString([], { day: "numeric", month: "short", hour: "2-digit", minute: "2-digit" }) : "–";

let TOKEN = null;
try { TOKEN = new URLSearchParams(location.search).get("token") || sessionStorage.getItem("esw-token"); if (TOKEN) sessionStorage.setItem("esw-token", TOKEN); } catch (e) { }
async function api(path) {
  const r = await fetch(path, { headers: TOKEN ? { "X-Token": TOKEN } : {}, cache: "no-store" });
  if (!r.ok) throw new Error((await r.json().catch(() => ({}))).error || r.statusText);
  return r.json();
}
async function post(path, body) {
  const h = { "Content-Type": "application/json" };
  if (TOKEN) h["X-Token"] = TOKEN;
  const r = await fetch(path, { method: "POST", headers: h, body: JSON.stringify(body || {}) });
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.error || r.statusText);
  return j;
}
const cssv = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

let CFG = null;
const ALG = {
  gcc: { name: "GCC-PHAT", v: "--alg-gcc", dash: [7, 4] },
  srp: { name: "SRP-PHAT", v: "--alg-srp", dash: [] },
  combined: { name: "Combined", v: "--alg-combined", dash: [2, 3] },
  tracker: { name: "Kalman tracker", v: "--alg-tracker", dash: [10, 4] },
};
const nodeIdx = n => Math.max(0, CFG.names.indexOf(n));
const nodeColor = n => cssv("--node-" + (nodeIdx(n) % 6 + 1));
const algColor = a => cssv(ALG[a].v);

// ============================================================ tooltip
const tip = $("#tip");
function showTip(html, x, y) {
  tip.innerHTML = html; tip.hidden = false;
  const r = tip.getBoundingClientRect();
  let left = x + 14, top = y + 14;
  if (left + r.width > innerWidth - 8) left = x - r.width - 14;
  if (top + r.height > innerHeight - 8) top = y - r.height - 14;
  tip.style.left = Math.max(4, left) + "px"; tip.style.top = Math.max(4, top) + "px";
}
const hideTip = () => { tip.hidden = true; };

// ============================================================ canvas helpers
function canvas(host, h) {
  let cv = host.querySelector("canvas");
  if (!cv) { cv = document.createElement("canvas"); host.appendChild(cv); }
  const w = Math.max(200, host.clientWidth), dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); cv.style.height = h + "px";
  }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  ctx.font = "12px ui-sans-serif, -apple-system, Segoe UI, sans-serif";
  return { cv, ctx, w, h };
}
function niceStep(span, n) {
  const raw = span / Math.max(1, n), p = Math.pow(10, Math.floor(Math.log10(raw))), f = raw / p;
  return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
}
function ticks(a, b, n) { const s = niceStep(b - a, n), out = []; for (let v = Math.ceil(a / s) * s; v <= b + 1e-9; v += s) out.push(+v.toFixed(10)); return out; }
function hoverable(cv, onMove) {
  cv.onmousemove = e => { const r = cv.getBoundingClientRect(); onMove(e.clientX - r.left, e.clientY - r.top, e); };
  cv.onmouseleave = () => { hideTip(); onMove(null, null); };
}

/* line chart.  o: {series:[{label,color,dash,pts:[[x,y]],width,wrap}], xmin,xmax,ymin,ymax,xlabel,ylabel,
   xfmt,yfmt,hlines:[{y,color,dash,label}], h, band:{y0,y1,color}} */
function lineChart(host, o) {
  const H = o.h || 200, { cv, ctx, w } = canvas(host, H);
  const pad = { l: 46, r: 12, t: 10, b: o.xlabel ? 34 : 22 };
  const all = o.series.flatMap(s => s.pts.filter(p => fin(p[1])));
  let xmin = o.xmin, xmax = o.xmax, ymin = o.ymin, ymax = o.ymax;
  if (xmin == null) xmin = all.length ? Math.min(...all.map(p => p[0])) : 0;
  if (xmax == null) xmax = all.length ? Math.max(...all.map(p => p[0])) : 1;
  if (ymin == null || ymax == null) {
    const ys = all.map(p => p[1]).concat((o.hlines || []).map(l => l.y));
    let lo = ys.length ? Math.min(...ys) : 0, hi = ys.length ? Math.max(...ys) : 1;
    if (hi - lo < (o.minSpan || 1e-6)) { const c = (hi + lo) / 2, s = (o.minSpan || 1) / 2; lo = c - s; hi = c + s; }
    const m = (hi - lo) * 0.08;
    if (ymin == null) ymin = lo - m; if (ymax == null) ymax = hi + m;
  }
  if (xmax <= xmin) xmax = xmin + 1;
  const X = v => pad.l + (v - xmin) / (xmax - xmin) * (w - pad.l - pad.r);
  const Y = v => H - pad.b - (v - ymin) / (ymax - ymin) * (H - pad.t - pad.b);
  ctx.strokeStyle = cssv("--grid"); ctx.fillStyle = cssv("--text-3"); ctx.lineWidth = 1;
  ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (const t of ticks(ymin, ymax, 4)) { ctx.beginPath(); ctx.moveTo(pad.l, Y(t)); ctx.lineTo(w - pad.r, Y(t)); ctx.stroke(); ctx.fillText((o.yfmt || String)(t), pad.l - 6, Y(t)); }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (const t of ticks(xmin, xmax, Math.max(3, Math.floor(w / 90)))) ctx.fillText((o.xfmt || String)(t), X(t), H - pad.b + 5);
  if (o.xlabel) { ctx.fillStyle = cssv("--text-2"); ctx.fillText(o.xlabel, (pad.l + w - pad.r) / 2, H - 15); }
  if (o.ylabel) { ctx.save(); ctx.translate(11, (pad.t + H - pad.b) / 2); ctx.rotate(-Math.PI / 2); ctx.fillStyle = cssv("--text-2"); ctx.textBaseline = "middle"; ctx.fillText(o.ylabel, 0, 0); ctx.restore(); }
  if (o.band) { ctx.fillStyle = o.band.color; ctx.fillRect(X(o.band.x0 ?? xmin), pad.t, X(o.band.x1 ?? xmax) - X(o.band.x0 ?? xmin), H - pad.t - pad.b); }
  for (const l of o.hlines || []) {
    if (!fin(l.y) || l.y < ymin || l.y > ymax) continue;
    ctx.strokeStyle = l.color || cssv("--text-3"); ctx.setLineDash(l.dash || [4, 4]); ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(pad.l, Y(l.y)); ctx.lineTo(w - pad.r, Y(l.y)); ctx.stroke(); ctx.setLineDash([]);
    if (l.label) { ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "right"; ctx.textBaseline = "bottom"; ctx.fillText(l.label, w - pad.r - 2, Y(l.y) - 2); }
  }
  for (const l of o.vlines || []) {
    ctx.strokeStyle = l.color || cssv("--text-3"); ctx.setLineDash(l.dash || [3, 3]); ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(X(l.x), pad.t); ctx.lineTo(X(l.x), H - pad.b); ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.save(); ctx.beginPath(); ctx.rect(pad.l, pad.t - 2, w - pad.l - pad.r, H - pad.t - pad.b + 4); ctx.clip();
  for (const s of o.series) {
    ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 2; ctx.setLineDash(s.dash || []); ctx.lineJoin = "round";
    if (s.dots) {
      ctx.fillStyle = s.color;
      for (const p of s.pts) if (fin(p[1])) { ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), s.r || 2.2, 0, 7); ctx.fill(); }
      continue;
    }
    ctx.beginPath(); let pen = false, prev = null;
    for (const p of s.pts) {
      if (!fin(p[1]) || (s.wrap && prev && Math.abs(p[1] - prev[1]) > 180) || (s.gap && prev && p[0] - prev[0] > s.gap)) { pen = false; }
      if (fin(p[1])) { pen ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])); pen = true; }
      prev = fin(p[1]) ? p : prev;
    }
    ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.restore();
  hoverable(cv, (mx, my, e) => {
    if (mx == null) return;
    if (mx < pad.l || mx > w - pad.r) { hideTip(); return; }
    const xv = xmin + (mx - pad.l) / (w - pad.l - pad.r) * (xmax - xmin);
    const rows = [];
    for (const s of o.series) {
      let best = null;
      for (const p of s.pts) if (fin(p[1]) && (!best || Math.abs(p[0] - xv) < Math.abs(best[0] - xv))) best = p;
      if (best && Math.abs(best[0] - xv) <= (o.snap || (xmax - xmin) / 25)) rows.push(`<span class="line-sw" style="border-color:${s.color}"></span>${esc(s.label)}: <b>${(o.yfmt || String)(best[1])}${o.yunit || ""}</b>`);
    }
    if (!rows.length) { hideTip(); return; }
    showTip(`<div class="muted">${esc(o.xname || o.xlabel || "x")}: ${(o.xfmt || String)(+xv.toFixed(2))}</div>${rows.join("<br>")}`, e.clientX, e.clientY);
  });
}

/* map in world metres, equal aspect.  o: {h, pts (to fit), room, layers(ctx,T), onNode(name)} */
function mapChart(host, o) {
  const H = o.h || 420, { cv, ctx, w } = canvas(host, H);
  const fit = [...(o.pts || [])];
  for (const n of CFG.names) fit.push(CFG.nodes[n].origin);
  let x0 = Math.min(...fit.map(p => p[0])), x1 = Math.max(...fit.map(p => p[0]));
  let y0 = Math.min(...fit.map(p => p[1])), y1 = Math.max(...fit.map(p => p[1]));
  const m = o.margin ?? 0.7; x0 -= m; x1 += m; y0 -= m; y1 += m;
  const pad = 26, s = Math.min((w - 2 * pad) / (x1 - x0), (H - 2 * pad) / (y1 - y0));
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const T = { s, x: v => w / 2 + (v - cx) * s, y: v => H / 2 - (v - cy) * s, hits: [] };
  T.inv = (px, py) => [cx + (px - w / 2) / s, cy - (py - H / 2) / s];
  // grid: 0.5 m lines, labels every metre
  const [wx0, wy1] = T.inv(0, 0), [wx1, wy0] = T.inv(w, H);
  ctx.lineWidth = 1;
  for (let v = Math.ceil(wx0 * 2) / 2; v <= wx1; v += 0.5) { ctx.strokeStyle = cssv("--grid"); ctx.beginPath(); ctx.moveTo(T.x(v), 0); ctx.lineTo(T.x(v), H); ctx.stroke(); }
  for (let v = Math.ceil(wy0 * 2) / 2; v <= wy1; v += 0.5) { ctx.strokeStyle = cssv("--grid"); ctx.beginPath(); ctx.moveTo(0, T.y(v)); ctx.lineTo(w, T.y(v)); ctx.stroke(); }
  ctx.fillStyle = cssv("--text-3"); ctx.textAlign = "center"; ctx.textBaseline = "bottom";
  for (let v = Math.ceil(wx0); v <= wx1; v++) ctx.fillText(v + " m", T.x(v), H - 3);
  ctx.textAlign = "left"; ctx.textBaseline = "middle";
  for (let v = Math.ceil(wy0); v <= wy1; v++) if (T.y(v) < H - 16) ctx.fillText(v + " m", 3, T.y(v));
  const r = CFG.room;
  if (r) { ctx.strokeStyle = cssv("--text-3"); ctx.setLineDash([6, 4]); ctx.strokeRect(T.x(r.xmin), T.y(r.ymax), (r.xmax - r.xmin) * s, (r.ymax - r.ymin) * s); ctx.setLineDash([]); }
  if (o.under) o.under(ctx, T);
  // nodes
  for (const n of CFG.names) {
    const c = CFG.nodes[n], col = nodeColor(n);
    ctx.fillStyle = cssv("--text-3");
    for (const mp of c.mics) { ctx.beginPath(); ctx.arc(T.x(mp[0]), T.y(mp[1]), 1.8, 0, 7); ctx.fill(); }
    const [ox, oy] = [T.x(c.origin[0]), T.y(c.origin[1])];
    ctx.fillStyle = col; ctx.strokeStyle = cssv("--surface"); ctx.lineWidth = 2;
    ctx.beginPath(); ctx.rect(ox - 7, oy - 7, 14, 14); ctx.fill(); ctx.stroke();
    ctx.fillStyle = cssv("--text"); ctx.font = "bold 13px ui-sans-serif, -apple-system, sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "bottom";
    ctx.fillText(n, ox + 9, oy - 6); ctx.font = "12px ui-sans-serif, -apple-system, sans-serif";
    T.hits.push({ x: ox, y: oy, r: 12, node: n, html: `<b>Node ${esc(n)}</b><br>array centre (${fmt(c.origin[0], 2)}, ${fmt(c.origin[1], 2)}) m<br>heading ${fmt(c.heading, 0)}°${o.onNode ? "<br><span class=muted>click for details</span>" : ""}` });
  }
  if (o.layers) o.layers(ctx, T);
  cv.style.cursor = "crosshair";
  hoverable(cv, (mx, my, e) => {
    if (mx == null) { cv.style.cursor = "crosshair"; return; }
    let best = null, bd = 1e9;
    for (const h of T.hits) { const d = Math.hypot(h.x - mx, h.y - my); if (d < (h.r || 8) && d < bd) { bd = d; best = h; } }
    const [wx, wy] = T.inv(mx, my);
    cv.style.cursor = best && best.node && o.onNode ? "pointer" : "crosshair";
    showTip((best ? best.html + "<br>" : "") + `<span class="muted">cursor (${wx.toFixed(2)}, ${wy.toFixed(2)}) m</span>`, e.clientX, e.clientY);
  });
  cv.onclick = e => {
    if (!o.onNode) return;
    const rc = cv.getBoundingClientRect(), mx = e.clientX - rc.left, my = e.clientY - rc.top;
    const h = T.hits.find(h => h.node && Math.hypot(h.x - mx, h.y - my) < 14);
    if (h) o.onNode(h.node);
  };
  return T;
}
function drawRay(ctx, T, origin, bearing, sigma, color, len = 12, wedge = true, dash = []) {
  const ox = T.x(origin[0]), oy = T.y(origin[1]), L = len * T.s;
  if (wedge && fin(sigma)) {
    const a0 = -(bearing - 2 * sigma) * Math.PI / 180, a1 = -(bearing + 2 * sigma) * Math.PI / 180;
    ctx.fillStyle = color; ctx.globalAlpha = 0.10; ctx.beginPath(); ctx.moveTo(ox, oy); ctx.arc(ox, oy, L, a1, a0); ctx.closePath(); ctx.fill(); ctx.globalAlpha = 1;
  }
  const a = bearing * Math.PI / 180;
  ctx.strokeStyle = color; ctx.lineWidth = 1.8; ctx.setLineDash(dash);
  ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox + Math.cos(a) * L, oy - Math.sin(a) * L); ctx.stroke(); ctx.setLineDash([]);
}
function drawPlus(ctx, x, y, r, color, lw = 2.2) { ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath(); ctx.moveTo(x - r, y); ctx.lineTo(x + r, y); ctx.moveTo(x, y - r); ctx.lineTo(x, y + r); ctx.stroke(); }
function drawDot(ctx, x, y, r, fill, ring = true) { ctx.fillStyle = fill; ctx.beginPath(); ctx.arc(x, y, r, 0, 7); ctx.fill(); if (ring) { ctx.strokeStyle = cssv("--surface"); ctx.lineWidth = 2; ctx.stroke(); } }

/* polar SRP curve: values 0..1 at angles step*i (node-local deg) */
function polarChart(host, o) {
  const H = o.h || 300, { cv, ctx, w } = canvas(host, H);
  const cx = w / 2, cy = H / 2, R = Math.min(w, H) / 2 - 26;
  ctx.strokeStyle = cssv("--grid"); ctx.lineWidth = 1;
  for (const f of [0.25, 0.5, 0.75, 1]) { ctx.beginPath(); ctx.arc(cx, cy, R * f, 0, 7); ctx.stroke(); }
  ctx.fillStyle = cssv("--text-3"); ctx.textAlign = "center"; ctx.textBaseline = "middle";
  for (let a = 0; a < 360; a += 30) {
    const r = a * Math.PI / 180; ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(r) * R, cy - Math.sin(r) * R); ctx.stroke();
    ctx.fillText(a + "°", cx + Math.cos(r) * (R + 14), cy - Math.sin(r) * (R + 14));
  }
  ctx.fillText("0.5", cx + 3, cy - R * 0.5 - 7);
  const y = o.y || [], step = o.step || 1, mx = Math.max(1e-6, ...y.map(v => Math.max(0, v)));
  const scale = o.norm === "peak" ? 1 / mx : 1;
  if (y.length) {
    ctx.beginPath();
    y.forEach((v, i) => { const a = (i * step) * Math.PI / 180, rr = R * Math.max(0, Math.min(1, v * scale)); i ? ctx.lineTo(cx + Math.cos(a) * rr, cy - Math.sin(a) * rr) : ctx.moveTo(cx + Math.cos(a) * rr, cy - Math.sin(a) * rr); });
    ctx.closePath(); ctx.fillStyle = o.color; ctx.globalAlpha = 0.14; ctx.fill(); ctx.globalAlpha = 1;
    ctx.strokeStyle = o.color; ctx.lineWidth = 2; ctx.stroke();
  }
  for (const m of o.marks || []) {
    if (!fin(m.deg)) continue;
    const a = m.deg * Math.PI / 180;
    ctx.strokeStyle = m.color; ctx.lineWidth = 2; ctx.setLineDash(m.dash || []);
    ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(a) * R, cy - Math.sin(a) * R); ctx.stroke(); ctx.setLineDash([]);
  }
  hoverable(cv, (mx, my, e) => {
    if (mx == null || !y.length) return;
    const a = wrap360(Math.atan2(cy - my, mx - cx) * 180 / Math.PI), i = Math.round(a / step) % y.length;
    showTip(`local angle <b>${(i * step).toFixed(0)}°</b><br>SRP power <b>${fmt(y[i], 3)}</b><span class=muted> (1 = all pairs coherent)</span>`, e.clientX, e.clientY);
  });
}

/* horizontal bars: rows [{label, v, v2, color, title}] */
function barChart(host, o) {
  const rows = o.rows, rh = 26, H = rows.length * rh + 34, { cv, ctx, w } = canvas(host, H);
  const pad = { l: 78, r: 56, t: 6, b: 26 };
  const vmax = o.max || Math.max(1e-6, ...rows.map(r => Math.max(r.v || 0, r.v2 || 0))) * 1.08;
  const X = v => pad.l + v / vmax * (w - pad.l - pad.r);
  ctx.strokeStyle = cssv("--grid"); ctx.fillStyle = cssv("--text-3"); ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (const t of ticks(0, vmax, Math.max(2, Math.floor((w - pad.l - pad.r) / 70)))) { ctx.beginPath(); ctx.moveTo(X(t), pad.t); ctx.lineTo(X(t), H - pad.b); ctx.stroke(); ctx.fillText((o.tfmt || o.fmt || String)(t), X(t), H - pad.b + 5); }
  rows.forEach((r, i) => {
    const y = pad.t + i * rh;
    ctx.fillStyle = cssv("--text"); ctx.textAlign = "right"; ctx.textBaseline = "middle"; ctx.fillText(r.label, pad.l - 8, y + rh / 2);
    if (fin(r.v)) {
      ctx.fillStyle = r.color || cssv("--accent"); const x1 = X(r.v), bh = rh - 10;
      ctx.beginPath(); ctx.roundRect ? ctx.roundRect(pad.l, y + 5, Math.max(1, x1 - pad.l), bh, [0, 4, 4, 0]) : ctx.rect(pad.l, y + 5, x1 - pad.l, bh); ctx.fill();
      if (fin(r.v2)) { ctx.strokeStyle = cssv("--text-2"); ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(X(r.v2), y + 3); ctx.lineTo(X(r.v2), y + rh - 3); ctx.stroke(); }
      ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "left"; ctx.fillText((o.fmt || String)(r.v), Math.max(x1, fin(r.v2) ? X(r.v2) : 0) + 6, y + rh / 2);
    }
  });
  hoverable(cv, (mx, my, e) => {
    if (my == null) return;
    const i = Math.floor((my - pad.t) / rh);
    if (i < 0 || i >= rows.length) { hideTip(); return; }
    showTip(rows[i].title || `${esc(rows[i].label)}: ${(o.fmt || String)(rows[i].v)}`, e.clientX, e.clientY);
  });
}

/* scatter: pts [{x,y,color,label,html,shape}] */
function scatterChart(host, o) {
  const H = o.h || 260, { cv, ctx, w } = canvas(host, H);
  const pad = { l: 50, r: 14, t: 12, b: 38 };
  const xs = o.pts.map(p => p.x), ys = o.pts.map(p => p.y).concat((o.hlines || []).map(l => l.y));
  const xmin = o.xmin ?? Math.min(...xs) - 0.2, xmax = o.xmax ?? Math.max(...xs) + 0.2;
  const ymin = o.ymin ?? Math.min(0, ...ys), ymax = o.ymax ?? Math.max(...ys) * 1.1 + 1e-6;
  const X = v => pad.l + (v - xmin) / (xmax - xmin || 1) * (w - pad.l - pad.r);
  const Y = v => H - pad.b - (v - ymin) / (ymax - ymin || 1) * (H - pad.t - pad.b);
  ctx.strokeStyle = cssv("--grid"); ctx.fillStyle = cssv("--text-3"); ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (const t of ticks(ymin, ymax, 4)) { ctx.beginPath(); ctx.moveTo(pad.l, Y(t)); ctx.lineTo(w - pad.r, Y(t)); ctx.stroke(); ctx.fillText((o.yfmt || String)(t), pad.l - 6, Y(t)); }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  if (o.xcats) o.xcats.forEach((c, i) => ctx.fillText(c, X(i), H - pad.b + 5));
  else for (const t of ticks(xmin, xmax, 6)) ctx.fillText((o.xfmt || String)(t), X(t), H - pad.b + 5);
  ctx.fillStyle = cssv("--text-2");
  if (o.xlabel) ctx.fillText(o.xlabel, (pad.l + w - pad.r) / 2, H - 16);
  if (o.ylabel) { ctx.save(); ctx.translate(12, (pad.t + H - pad.b) / 2); ctx.rotate(-Math.PI / 2); ctx.textBaseline = "middle"; ctx.fillText(o.ylabel, 0, 0); ctx.restore(); }
  for (const l of o.hlines || []) {
    ctx.strokeStyle = l.color || cssv("--text-3"); ctx.setLineDash(l.dash || [5, 4]); ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(pad.l, Y(l.y)); ctx.lineTo(w - pad.r, Y(l.y)); ctx.stroke(); ctx.setLineDash([]);
    if (l.label) { ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "left"; ctx.textBaseline = "bottom"; ctx.fillText(l.label, pad.l + 4, Y(l.y) - 2); }
  }
  for (const ln of o.lines || []) {
    ctx.strokeStyle = ln.color; ctx.lineWidth = 1.5; ctx.globalAlpha = 0.6; ctx.beginPath();
    ln.pts.forEach((p, i) => i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1]))); ctx.stroke(); ctx.globalAlpha = 1;
  }
  const hits = [];
  for (const p of o.pts) {
    const px = X(p.x), py = Y(p.y);
    if (p.err != null) { ctx.strokeStyle = p.color; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(px, Y(p.y - p.err)); ctx.lineTo(px, Y(p.y + p.err)); ctx.stroke(); }
    drawDot(ctx, px, py, p.r || 5, p.color);
    hits.push({ x: px, y: py, html: p.html });
  }
  hoverable(cv, (mx, my, e) => {
    if (mx == null) return;
    let b = null, bd = 12; for (const h of hits) { const d = Math.hypot(h.x - mx, h.y - my); if (d < bd) { bd = d; b = h; } }
    b && b.html ? showTip(b.html, e.clientX, e.clientY) : hideTip();
  });
}

const legend = items => `<div class="legend">${items.map(i => `<span>${i.line ? `<span class="line-sw" style="border-color:${i.color};border-top-style:${i.style || "solid"}"></span>` : `<span class="swatch" style="background:${i.color}"></span>`}${esc(i.label)}</span>`).join("")}</div>`;

// ============================================================ router / pages
const app = $("#app");
let page = null, timers = [];
const every = (ms, f) => { f(); timers.push(setInterval(f, ms)); };
function stopTimers() { timers.forEach(clearInterval); timers = []; }
const PAGES = {};
function route() {
  stopTimers(); hideTip();
  const parts = (location.hash || "#/live").slice(2).split("/");
  const name = PAGES[parts[0]] ? parts[0] : "live";
  $$("#nav a").forEach(a => a.classList.toggle("active", a.dataset.page === name));
  page = PAGES[name];
  page.render(parts.slice(1));
  window.scrollTo(0, 0);
}
function redraw() { if (page && page.draw) page.draw(); }
let rT = null; addEventListener("resize", () => { clearTimeout(rT); rT = setTimeout(redraw, 120); });
const go = h => { location.hash = h; };

// theme
$("#themeBtn").onclick = () => {
  const cur = document.documentElement.dataset.theme || (matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light");
  const nxt = cur === "dark" ? "light" : "dark";
  document.documentElement.dataset.theme = nxt;
  try { localStorage.setItem("esw-theme", nxt); } catch (e) { }
  redraw();
};
matchMedia("(prefers-color-scheme: dark)").addEventListener?.("change", redraw);

// ============================================================ LIVE
PAGES.live = (() => {
  let st = null, hist = [];
  const render = () => {
    app.innerHTML = `
      <div class="page-head"><div><h1>Live tracking</h1><p>Where the sound is now, from the bearings of all nodes. Click a node on the map or its card for its GCC / SRP data.</p></div></div>
      <div class="kpis" id="kp"></div>
      <div class="grid g-main">
        <div class="card"><h3>Room map <span class="muted">grid 0.5 m · rays ±2σ</span></h3>
          ${legend([{ label: "track (Kalman)", color: cssv("--alg-tracker") }, { label: "snapshot fix", color: cssv("--text-3") }, { label: "true position", color: cssv("--critical") }])}
          <div class="chart" id="map"></div></div>
        <div class="grid">
          <div class="nodes" id="nodes"></div>
          <div class="card"><h3>Events</h3><div id="ev" class="small" style="max-height:190px;overflow:auto"></div></div>
        </div>
      </div>
      <div class="grid g2 section">
        <div class="card"><h3>Position <span class="muted">last 60 s</span></h3><div id="lgPos"></div><div class="chart" id="cPos"></div></div>
        <div class="card"><h3>Bearing per node <span class="muted">world degrees, last 60 s</span></h3><div id="lgB"></div><div class="chart" id="cB"></div></div>
      </div>`;
    api("/api/series").then(s => {
      const ci = k => s.cols.indexOf(k);
      hist = s.rows.map(r => ({ wall: r[ci("wall")], x: r[ci("x")], y: r[ci("y")], b: Object.fromEntries(CFG.names.map(n => [n, r[ci("bearing_" + n)]])) }));
    }).catch(() => { });
    every(250, poll);
  };
  async function poll() {
    try { st = await api("/api/state"); } catch (e) { return; }
    if (st.wall) {
      hist.push({ wall: st.wall, x: st.track && st.track.x, y: st.track && st.track.y, b: Object.fromEntries(CFG.names.map(n => [n, st.nodes[n] && st.nodes[n].fresh ? st.nodes[n].bearing : null])) });
      while (hist.length && hist[0].wall < st.wall - 60) hist.shift();
    }
    draw();
  }
  function draw() {
    if (!st || !$("#map")) return;
    const tr = st.track, nodes = st.nodes || {};
    const online = CFG.names.filter(n => nodes[n] && nodes[n].age != null && nodes[n].age < 2).length;
    const stateCls = !tr ? "st-bad" : tr.state === "confirmed" ? "st-good" : "st-warn";
    $("#kp").innerHTML = [
      [`<span class="${stateCls}"><span class="dot"></span>${tr ? esc(tr.state) : "no track"}</span>`, "Track state", tr ? "" : esc(st.fix_reason || "")],
      [tr ? `${fmt(tr.x, 2)}, ${fmt(tr.y, 2)}` : "–", "Position (m)", "x, y"],
      [tr ? fmt(tr.speed, 2) : "–", "Speed (m/s)", ""],
      [tr ? cm(2 * tr.std) : "–", "Uncertainty", "2σ radius"],
      [st.err != null ? cm(st.err) : "–", "Error vs truth", st.truth ? `truth (${fmt(st.truth[0], 2)}, ${fmt(st.truth[1], 2)})` : "fuse --truth x,y to show"],
      [`${online} / ${CFG.names.length}`, "Nodes online", ""],
    ].map(k => `<div class="kpi"><div class="v">${k[0]}</div><div class="l">${k[1]}</div><div class="s">${k[2]}</div></div>`).join("");
    $("#nodes").innerHTML = CFG.names.map(n => {
      const d = nodes[n] || {}, inf = d.info || {}, on = d.age != null && d.age < 2;
      const vp = d.n_msgs ? Math.round(100 * d.n_valid / d.n_msgs) : null;
      return `<div class="card node-card" tabindex="0" data-n="${esc(n)}"><div class="head"><span class="name"><span class="swatch" style="background:${nodeColor(n)}"></span>Node ${esc(n)}</span>
        <span class="badge ${on ? (d.fresh ? "good" : "warn") : "bad"}">${on ? (d.fresh ? "bearing" : "no bearing") : "offline"}</span></div>
        <div class="big">${d.fresh ? fmt(d.bearing, 1) + "°" : "–"} <span class="muted small">${d.fresh ? "±" + fmt(d.sigma, 1) + "°" : esc(inf.reason || "")}</span></div>
        <dl class="kv"><dt>SNR</dt><dd>${fmt(inf.snr_db, 0)} dB</dd><dt>Rate</dt><dd>${fmt(d.rate, 1)} /s</dd><dt>Valid</dt><dd>${vp == null ? "–" : vp + " %"}</dd><dt>Used by</dt><dd>${esc(inf.used || "–")}</dd></dl>
        ${d.warn ? `<div class="small" style="color:var(--warning)">${esc(d.warn)}</div>` : ""}</div>`;
    }).join("");
    $$("#nodes .node-card").forEach(c => { c.onclick = () => go("#/nodes/" + c.dataset.n); c.onkeydown = e => { if (e.key === "Enter") go("#/nodes/" + c.dataset.n); }; });
    $("#ev").innerHTML = (st.events || []).slice().reverse().map(e => `<div><span class="muted num">${fmt(e[0], 1)} s ago</span> · ${esc(e[1])}</div>`).join("") || `<span class="muted">nothing yet</span>`;
    const fitPts = [];
    if (tr) fitPts.push([tr.x, tr.y]); if (st.truth) fitPts.push(st.truth);
    mapChart($("#map"), {
      h: 440, pts: fitPts, onNode: n => go("#/nodes/" + n),
      layers: (ctx, T) => {
        for (const n of CFG.names) { const d = nodes[n]; if (d && d.fresh && fin(d.bearing)) drawRay(ctx, T, CFG.nodes[n].origin, d.bearing, d.sigma, nodeColor(n)); }
        const trail = st.trail || [];
        if (trail.length > 1) { ctx.strokeStyle = cssv("--alg-tracker"); ctx.globalAlpha = 0.35; ctx.lineWidth = 2; ctx.beginPath(); trail.forEach((p, i) => i ? ctx.lineTo(T.x(p[1]), T.y(p[2])) : ctx.moveTo(T.x(p[1]), T.y(p[2]))); ctx.stroke(); ctx.globalAlpha = 1; }
        for (const f of st.fixes || []) { ctx.strokeStyle = cssv("--text-3"); ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(T.x(f[1]), T.y(f[2]), 2.5, 0, 7); ctx.stroke(); }
        if (st.truth) { drawPlus(ctx, T.x(st.truth[0]), T.y(st.truth[1]), 9, cssv("--critical")); T.hits.push({ x: T.x(st.truth[0]), y: T.y(st.truth[1]), r: 10, html: `<b>True position</b> (${fmt(st.truth[0], 2)}, ${fmt(st.truth[1], 2)})` }); }
        if (tr) {
          const [a, b, ang] = tr.ellipse || [0, 0, 0];
          ctx.save(); ctx.translate(T.x(tr.x), T.y(tr.y)); ctx.rotate(-ang * Math.PI / 180);
          ctx.strokeStyle = cssv("--alg-tracker"); ctx.lineWidth = 1.2; ctx.setLineDash([4, 3]); ctx.beginPath(); ctx.ellipse(0, 0, Math.max(2, a * T.s), Math.max(2, b * T.s), 0, 0, 7); ctx.stroke(); ctx.setLineDash([]); ctx.restore();
          drawDot(ctx, T.x(tr.x), T.y(tr.y), 7, cssv("--alg-tracker"));
          T.hits.push({ x: T.x(tr.x), y: T.y(tr.y), r: 10, html: `<b>Track</b> (${fmt(tr.x, 2)}, ${fmt(tr.y, 2)}) m<br>${esc(tr.state)}, ±${cm(2 * tr.std)} (2σ)<br>speed ${fmt(tr.speed, 2)} m/s` });
        }
      },
    });
    const t0 = st.wall;
    $("#lgPos").innerHTML = legend([{ label: "x", color: cssv("--node-6"), line: 1 }, { label: "y", color: cssv("--node-4"), line: 1, style: "dashed" }]);
    lineChart($("#cPos"), {
      h: 190, xmin: -60, xmax: 0, xfmt: v => v + " s", yfmt: v => v.toFixed(1), xname: "time", yunit: " m", gap: 1.5,
      series: [{ label: "x", color: cssv("--node-6"), pts: hist.map(r => [r.wall - t0, r.x]), gap: 1.5 }, { label: "y", color: cssv("--node-4"), dash: [6, 4], pts: hist.map(r => [r.wall - t0, r.y]), gap: 1.5 }],
    });
    $("#lgB").innerHTML = legend(CFG.names.map(n => ({ label: "Node " + n, color: nodeColor(n), line: 1 })));
    lineChart($("#cB"), {
      h: 190, xmin: -60, xmax: 0, ymin: 0, ymax: 360, xfmt: v => v + " s", yfmt: v => v.toFixed(0), yunit: "°", xname: "time",
      series: CFG.names.map(n => ({ label: "Node " + n, color: nodeColor(n), wrap: true, gap: 1.5, pts: hist.map(r => [r.wall - t0, r.b[n]]) })),
    });
  }
  return { render, draw };
})();

// ============================================================ NODES
PAGES.nodes = (() => {
  let name = null, d = null;
  const render = args => {
    name = CFG.names.includes(args[0]) ? args[0] : CFG.names[0];
    app.innerHTML = `
      <div class="page-head"><div><h1>Node ${esc(name)}</h1><p>What this node hears and how each algorithm turns it into a direction. Angles on this page are <b>node-local</b> (0° = Mic1 → Mic2) unless marked world.</p></div>
        <div class="chips">${CFG.names.map(n => `<a class="chip ${n === name ? "active" : ""}" href="#/nodes/${esc(n)}"><span class="swatch" style="background:${nodeColor(n)}"></span>Node ${esc(n)}</a>`).join("")}</div></div>
      <div class="kpis" id="kp"></div>
      <div class="grid g2">
        <div class="card"><h3>SRP-PHAT power by direction <span class="muted" id="srpAge"></span></h3>
          ${legend([{ label: "SRP power", color: algColor("srp") }, { label: "chosen bearing", color: cssv("--text"), line: 1 }, { label: "true direction", color: cssv("--critical"), line: 1, style: "dashed" }])}
          <div class="chart" id="polar"></div>
          <p class="note">SRP-PHAT steers the array to every direction and adds up how well all three mic pairs agree there. The biggest lobe is the bearing; a second big lobe means an ambiguous estimate.</p></div>
        <div class="card"><h3>GCC-PHAT cross-correlation per mic pair</h3>
          ${legend([{ label: "correlation", color: algColor("gcc"), line: 1 }, { label: "measured delay", color: cssv("--text"), line: 1 }, { label: "delay the bearing predicts", color: cssv("--critical"), line: 1, style: "dashed" }])}
          <div id="gcc"></div>
          <p class="note">Each curve is one pair's correlation against delay (samples at 12 kHz; 1 sample = 2.9 cm of sound path). The shaded part is outside the physically possible delay for that spacing.</p></div>
      </div>
      <div class="grid g-main section">
        <div class="card"><h3>Bearing per algorithm <span class="muted">world degrees, last 60 s</span></h3><div id="lgA"></div><div class="chart" id="cA"></div></div>
        <div class="grid">
          <div class="card"><h3>Algorithm stability <span class="muted">last 10 s</span></h3><div class="tbl-wrap" id="tA"></div></div>
          <div class="card"><h3>Mic geometry <span class="muted">node frame</span></h3><div class="chart" id="geo"></div></div>
        </div>
      </div>`;
    every(500, poll);
  };
  async function poll() {
    try { d = await api("/api/node/" + encodeURIComponent(name)); } catch (e) { return; }
    draw();
  }
  function draw() {
    if (!d || !$("#polar")) return;
    const g = d.diag, s = d.status || {}, inf = s.info || {}, c = CFG.nodes[name], hd = d.heading || 0;
    const cal = d.node_cal || c.cal;
    const used = Object.entries(d.used || {}).sort((a, b) => b[1] - a[1]).map(([k, v]) => `${esc(k)} ×${v}`).join(", ");
    $("#kp").innerHTML = [
      [s.fresh ? fmt(s.bearing, 1) + "°" : "–", "Bearing (world)", s.fresh ? "±" + fmt(s.sigma, 1) + "°" : esc(inf.reason || "no bearing")],
      [fmt(inf.snr_db, 0) + " dB", "Signal vs noise floor", ""],
      [g && g.rms_ch ? g.rms_ch.map(v => fmt(v, 0)).join(" · ") : "–", "Mic levels (rms)", "Mic1 · Mic2 · Mic3"],
      [cal ? cal.map(v => fmt(v, 2)).join(", ") : "–", "Calibration (samples)", d.node_cal ? "as used by the node" : "from this laptop's calib.json"],
      [s.n_msgs ? Math.round(100 * s.n_valid / s.n_msgs) + " %" : "–", "Valid bearings", `${s.n_msgs || 0} messages`],
      [used || "–", "Decided by", "combined estimator, last 60 s"],
    ].map(k => `<div class="kpi"><div class="v" style="font-size:${String(k[0]).length > 12 ? 17 : 24}px">${k[0]}</div><div class="l">${k[1]}</div><div class="s">${k[2]}</div></div>`).join("");
    $("#srpAge").textContent = g ? `updated ${fmt(g.age, 1)} s ago` : "";
    const expLocal = fin(d.expect) ? wrap360(d.expect - hd) : null;
    if (g && g.srp) polarChart($("#polar"), { h: 320, y: g.srp.y, step: g.srp.step, color: algColor("srp"), marks: [{ deg: g.local, color: cssv("--text") }, { deg: expLocal, color: cssv("--critical"), dash: [5, 4] }] });
    else $("#polar").innerHTML = `<div class="empty">No curves yet. Nodes send them twice a second once sound is detected (week 9 node code).</div>`;
    const pairs = [["Mic1", "Mic2"], ["Mic1", "Mic3"], ["Mic2", "Mic3"]];
    const gh = $("#gcc");
    if (g && g.gcc) {
      if (gh.children.length !== 3) gh.innerHTML = pairs.map((p, i) => `<div class="small muted" style="margin-top:4px">${p[0]} – ${p[1]}</div><div class="chart" id="g${i}"></div>`).join("");
      g.gcc.forEach((q, i) => {
        const pts = q.y.map((v, k) => [q.lag0 + k * q.dlag, v]);
        const vl = [];
        if (g.taus && fin(g.taus[i])) vl.push({ x: g.taus[i], color: cssv("--text"), dash: [] });
        if (g.taus_expect && fin(g.taus_expect[i])) vl.push({ x: g.taus_expect[i], color: cssv("--critical"), dash: [5, 4] });
        const xmin = pts[0][0], xmax = pts[pts.length - 1][0];
        lineChart($("#g" + i), {
          h: 92, xmin, xmax, series: [{ label: "correlation", color: algColor("gcc"), pts }], vlines: vl, xfmt: v => v.toFixed(0), yfmt: v => v.toFixed(1),
          xname: "delay (samples)", band: null,
        });
        const cv = $("#g" + i + " canvas"), ctx = cv.getContext("2d"), w = cv.clientWidth, H = 92;
        const X = v => 46 + (v - xmin) / (xmax - xmin) * (w - 58);
        ctx.fillStyle = cssv("--text-3"); ctx.globalAlpha = 0.12;
        ctx.fillRect(46, 10, X(-q.max) - 46, H - 32); ctx.fillRect(X(q.max), 10, w - 12 - X(q.max), H - 32); ctx.globalAlpha = 1;
      });
    } else gh.innerHTML = `<div class="empty">No GCC curves yet.</div>`;
    $("#lgA").innerHTML = legend(["gcc", "srp", "combined"].map(a => ({ label: ALG[a].name, color: algColor(a), line: 1, style: a === "gcc" ? "dashed" : a === "combined" ? "dotted" : "solid" })).concat(fin(d.expect) ? [{ label: "true direction", color: cssv("--critical"), line: 1, style: "dashed" }] : []));
    lineChart($("#cA"), {
      h: 230, xmin: -60, xmax: 0, xfmt: v => v + " s", yfmt: v => v.toFixed(0), yunit: "°", xname: "time", minSpan: 10,
      hlines: fin(d.expect) ? [{ y: d.expect, color: cssv("--critical"), dash: [5, 4], label: "true now " + fmt(d.expect, 1) + "°" }] : [],
      series: ["gcc", "srp", "combined"].map(a => ({ label: ALG[a].name, color: algColor(a), dash: ALG[a].dash, wrap: true, gap: 1.5, pts: (d.series[a] || []).filter(p => p[2]).map(p => [p[0], p[1]]) })),
    });
    $("#tA").innerHTML = `<table class="t"><thead><tr><th>Algorithm</th><th>Valid</th><th>Jitter (1σ)</th></tr></thead><tbody>${["gcc", "srp", "combined"].map(a => { const v = d.stats[a] || {}; return `<tr><td><span class="line-sw" style="border-color:${algColor(a)}"></span>${ALG[a].name}</td><td>${v.valid_pct == null ? "–" : v.valid_pct + " %"}</td><td>${fmt(v.std, 2)}°</td></tr>`; }).join("")}</tbody></table>
      <p class="note">Jitter is the spread of the bearings over 10 s: meaningful only while the source is still.</p>`;
    // geometry
    const m = c.mics_local || [[0, 0], [0.1365, 0], [0.1365, -0.081]];
    const { ctx, w } = canvas($("#geo"), 170), H = 170;
    const xs = m.map(p => p[0]), ys = m.map(p => p[1]);
    const cx0 = (Math.min(...xs) + Math.max(...xs)) / 2, cy0 = (Math.min(...ys) + Math.max(...ys)) / 2;
    const sc = Math.min((w - 120) / (Math.max(...xs) - Math.min(...xs) || 0.1), (H - 60) / (Math.max(...ys) - Math.min(...ys) || 0.1));
    const P = p => [w / 2 + (p[0] - cx0) * sc, H / 2 - (p[1] - cy0) * sc];
    ctx.strokeStyle = cssv("--border"); ctx.lineWidth = 1.5; ctx.beginPath(); m.forEach((p, i) => { const q = P(p); i ? ctx.lineTo(...q) : ctx.moveTo(...q); }); ctx.closePath(); ctx.stroke();
    const cen = P([xs.reduce((a, b) => a + b) / 3, ys.reduce((a, b) => a + b) / 3]);
    drawPlus(ctx, cen[0], cen[1], 5, cssv("--text-3"), 1.5);
    ctx.fillStyle = cssv("--text"); ctx.textAlign = "center";
    m.forEach((p, i) => { const q = P(p); drawDot(ctx, q[0], q[1], 6, nodeColor(name)); ctx.fillStyle = cssv("--text"); ctx.fillText("Mic" + (i + 1), q[0], q[1] + (i === 2 ? 18 : -12)); });
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) {
      const a = P(m[i]), b = P(m[j]), L = Math.hypot(m[i][0] - m[j][0], m[i][1] - m[j][1]);
      ctx.fillStyle = cssv("--text-3"); ctx.fillText((100 * L).toFixed(1) + " cm", (a[0] + b[0]) / 2 + (i === 0 && j === 2 ? -26 : 0), (a[1] + b[1]) / 2 + (j === 2 && i === 1 ? 0 : -4));
    }
    ctx.strokeStyle = cssv("--accent"); ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(cen[0], cen[1]); ctx.lineTo(cen[0] + 34, cen[1]); ctx.stroke();
    ctx.fillStyle = cssv("--accent"); ctx.textAlign = "left"; ctx.fillText("0°", cen[0] + 37, cen[1] + 4);
    ctx.beginPath(); ctx.moveTo(cen[0], cen[1]); ctx.lineTo(cen[0], cen[1] - 30); ctx.stroke(); ctx.fillText("90°", cen[0] + 3, cen[1] - 33);
  }
  return { render, draw };
})();

// ============================================================ ALGORITHMS
const ALG_TEXT = {
  gcc: ["Generalised Cross-Correlation with PHAT weighting.",
    "For each of the 3 mic pairs it finds the delay at which the two signals line up best (peak of the cross-correlation, after PHAT keeps only the phase so every frequency counts equally). Three delays → least-squares fit of one direction.",
    "Fast and simple; each pair is decided on its own, so one pair picking a wrong peak (echo, noise) pulls the whole answer off."],
  srp: ["Steered Response Power with PHAT weighting.",
    "Tries every direction (1° steps, and 11 tilts up to 50° so a raised speaker does not bias it) and adds the PHAT cross-power of all pairs at the delays that direction would cause. The direction with the most power wins.",
    "Uses all pairs jointly and enforces a geometrically consistent answer, so it is more robust to noise and reverberation; about 5× the CPU of GCC on the laptop (1.0 vs 0.2 ms per bearing)."],
  combined: ["What the nodes actually send (config METHOD = combined).",
    "SRP-PHAT is the primary estimate; GCC-PHAT checks it. If they agree the SRP bearing is sent; if they disagree and SRP is clearly peaked, SRP is sent with a wider uncertainty; GCC is the fallback when SRP is not decisive.",
    "Gets SRP's robustness and flags estimates the two methods disagree on."],
  tracker: ["Constant-velocity Kalman filter (fusion laptop).",
    "Takes every node's bearing as it arrives (not only simultaneous triplets), predicts the motion between them, rejects outliers with a χ² gate and keeps a track through short silences.",
    "Smooth and continuous; it lags a little behind sudden turns."],
};
PAGES.algorithms = (() => {
  let sub = "overview", d = null;
  const render = args => {
    sub = ALG[args[0]] ? args[0] : "overview";
    const tabs = [["overview", "Overview"], ...Object.keys(ALG).map(a => [a, ALG[a].name])];
    app.innerHTML = `
      <div class="page-head"><div><h1>Algorithms</h1><p>The same audio, processed by each method side by side. Fixes here are made from that method's bearings alone, so they can be compared directly.</p></div>
        <div class="chips">${tabs.map(([k, l]) => `<a class="chip ${k === sub ? "active" : ""}" href="#/algorithms/${k}">${esc(l)}</a>`).join("")}</div></div>
      ${sub === "overview" ? overviewHtml() : detailHtml(sub)}`;
    every(500, poll);
  };
  const overviewHtml = () => `
      <div class="grid g-main"><div class="card"><h3>Fix of each algorithm <span class="muted">dots = last 20 s</span></h3><div id="lg"></div><div class="chart" id="map"></div></div>
        <div class="card"><h3>Comparison <span class="muted">last 10 s</span></h3><div class="tbl-wrap" id="tbl"></div>
          <p class="note">Availability: share of the time the method produced a fix. Spread: how much its fix jumps around (source still). Error columns appear when the true position is known (fuse <code>--truth x,y</code>, or the simulator).</p></div></div>
      <div class="grid g2 section">${Object.keys(ALG).map(a => `<div class="card"><h3><span><span class="line-sw" style="border-color:${algColor(a)}"></span>${ALG[a].name}</span><a class="small" href="#/algorithms/${a}">open →</a></h3><p><b>${esc(ALG_TEXT[a][0])}</b></p><p class="note">${esc(ALG_TEXT[a][1])}</p><p class="note"><b>Trade-off:</b> ${esc(ALG_TEXT[a][2])}</p></div>`).join("")}</div>`;
  const detailHtml = a => `
      <div class="callout"><b>${esc(ALG_TEXT[a][0])}</b> ${esc(ALG_TEXT[a][1])} <i>${esc(ALG_TEXT[a][2])}</i></div>
      <div class="kpis section" id="kp"></div>
      <div class="grid g-main"><div class="card"><h3>${ALG[a].name}: fix and rays <span class="muted">dots = last 20 s</span></h3><div class="chart" id="map"></div></div>
        <div class="card"><h3>Per node <span class="muted">last 10 s</span></h3><div class="tbl-wrap" id="tbl"></div></div></div>
      ${a !== "tracker" ? `<div class="card section"><h3>${ALG[a].name} bearings per node <span class="muted">world degrees, last 60 s</span></h3><div id="lgB"></div><div class="chart" id="cB"></div></div>` : ""}`;
  async function poll() { try { d = await api("/api/algos"); } catch (e) { return; } draw(); }
  function draw() {
    if (!d || !$("#map")) return;
    const truth = d.truth, list = sub === "overview" ? Object.keys(ALG) : [sub];
    const fitPts = []; list.forEach(a => { const f = d.algs[a].now && d.algs[a].now.fix; if (f) fitPts.push(f); });
    if (truth) fitPts.push(truth);
    mapChart($("#map"), {
      h: 420, pts: fitPts, onNode: n => go("#/nodes/" + n),
      layers: (ctx, T) => {
        if (sub !== "overview" && sub !== "tracker") {
          const b = (d.algs[sub].now || {}).bearings || {};
          for (const n in b) if (b[n][2]) drawRay(ctx, T, CFG.nodes[n].origin, b[n][0], b[n][1], nodeColor(n), 12, true, ALG[sub].dash);
        }
        for (const a of list) {
          const col = algColor(a), path = d.algs[a].path.filter(p => p[0] > -20);
          ctx.fillStyle = col; ctx.globalAlpha = 0.35;
          for (const p of path) { ctx.beginPath(); ctx.arc(T.x(p[1]), T.y(p[2]), 2.2, 0, 7); ctx.fill(); }
          ctx.globalAlpha = 1;
          const f = d.algs[a].now && d.algs[a].now.fix;
          if (f) { drawDot(ctx, T.x(f[0]), T.y(f[1]), 7, col); T.hits.push({ x: T.x(f[0]), y: T.y(f[1]), r: 10, html: `<b>${ALG[a].name}</b> (${fmt(f[0], 2)}, ${fmt(f[1], 2)}) m<br>1σ ${cm(f[2])}` }); }
        }
        if (truth) drawPlus(ctx, T.x(truth[0]), T.y(truth[1]), 9, cssv("--critical"));
      },
    });
    if ($("#lg")) $("#lg").innerHTML = legend(Object.keys(ALG).map(a => ({ label: ALG[a].name, color: algColor(a) })).concat(truth ? [{ label: "true position", color: cssv("--critical") }] : []));
    const hasT = !!truth;
    if (sub === "overview") {
      $("#tbl").innerHTML = `<table class="t"><thead><tr><th>Method</th><th>Available</th><th>Spread</th><th>1σ</th>${hasT ? "<th>Median err</th><th>RMSE</th>" : ""}</tr></thead><tbody>${Object.keys(ALG).map(a => {
        const s = d.algs[a].stats || {}; return `<tr><td><span class="line-sw" style="border-color:${algColor(a)}"></span>${ALG[a].name}</td><td>${s.avail == null ? "–" : s.avail + " %"}</td><td>${cm(s.spread, 1)}</td><td>${cm(s.std, 1)}</td>${hasT ? `<td>${cm(s.err_median, 1)}</td><td>${cm(s.err_rmse, 1)}</td>` : ""}</tr>`;
      }).join("")}</tbody></table>`;
      return;
    }
    const A = d.algs[sub], s = A.stats || {}, now = A.now || {};
    $("#kp").innerHTML = [
      [now.fix ? `${fmt(now.fix[0], 2)}, ${fmt(now.fix[1], 2)}` : "–", "Current fix (m)", now.fix ? "" : esc(now.reason || "")],
      [s.avail == null ? "–" : s.avail + " %", "Available", "last 10 s"],
      [cm(s.spread, 1), "Spread", "fix jitter"],
      [cm(s.std, 1), "Reported 1σ", ""],
      [hasT ? cm(s.err_median, 1) : "–", "Median error", hasT ? "vs truth" : "needs --truth"],
    ].map(k => `<div class="kpi"><div class="v">${k[0]}</div><div class="l">${k[1]}</div><div class="s">${k[2]}</div></div>`).join("");
    $("#tbl").innerHTML = sub === "tracker" ? `<p class="note">The tracker fuses every node's combined bearing; see the Live page for the per-node view.</p>` :
      `<table class="t"><thead><tr><th>Node</th><th>Now</th><th>Valid</th><th>Jitter</th>${hasT ? "<th>RMS err</th>" : ""}</tr></thead><tbody>${CFG.names.map(n => {
        const v = A.nodes[n] || {}, b = (now.bearings || {})[n];
        return `<tr><td><span class="swatch" style="background:${nodeColor(n)}"></span>${esc(n)}</td><td>${b && b[2] ? fmt(b[0], 1) + "°" : "–"}</td><td>${v.valid_pct == null ? "–" : v.valid_pct + " %"}</td><td>${fmt(v.std, 2)}°</td>${hasT ? `<td>${fmt(v.rms_err, 2)}°</td>` : ""}</tr>`;
      }).join("")}</tbody></table>`;
    if (sub !== "tracker") {
      $("#lgB").innerHTML = legend(CFG.names.map(n => ({ label: "Node " + n, color: nodeColor(n), line: 1 })));
      lineChart($("#cB"), {
        h: 220, xmin: -60, xmax: 0, xfmt: v => v + " s", yfmt: v => v.toFixed(0), yunit: "°", xname: "time", minSpan: 10,
        series: CFG.names.map(n => ({ label: "Node " + n, color: nodeColor(n), wrap: true, gap: 1.5, pts: ((d.bearings[n] || {})[sub] || []).filter(p => p[2]).map(p => [p[0], p[1]]) })),
      });
    }
  }
  return { render, draw };
})();

// ============================================================ TEST
let beepCtx = null;
function beep(f = 880, ms = 160) {
  try { beepCtx = beepCtx || new AudioContext(); const o = beepCtx.createOscillator(), g = beepCtx.createGain(); o.frequency.value = f; g.gain.value = 0.08; o.connect(g); g.connect(beepCtx.destination); o.start(); o.stop(beepCtx.currentTime + ms / 1000); } catch (e) { }
}
PAGES.test = (() => {
  let t = null, st = null, lastPhase = null, busy = false;
  const render = () => {
    app.innerHTML = `<div class="page-head"><div><h1>Accuracy test</h1><p>Put the speaker (playing white noise) on known points; the website records where the tracker puts it and builds the report. Results appear under <a href="#/results">Results</a>.</p></div></div><div id="body"></div>`;
    lastPhase = null;
    every(300, poll);
  };
  async function poll() {
    try { [t, st] = await Promise.all([api("/api/test"), api("/api/state")]); } catch (e) { return; }
    if (t.active && t.phase !== lastPhase) {
      if (lastPhase && ["record", "walk"].includes(t.phase)) beep(990); else if (lastPhase && t.phase === "ready") beep(660, 260);
      lastPhase = t.phase; build();
    } else if (!t.active && lastPhase !== "none") { lastPhase = "none"; build(); }
    draw();
  }
  async function act(a, body) {
    if (busy) return; busy = true;
    try { t = await post("/api/test/" + a, body); lastPhase = null; await poll(); }
    catch (e) { alert(e.message); }
    finally { busy = false; }
  }
  const where = (p, tile) => `(${fmt(p[0], 2)}, ${fmt(p[1], 2)}) m` + (tile && tile !== 1 ? ` · tile corner (${+(p[0] / tile).toFixed(2)}, ${+(p[1] / tile).toFixed(2)})` : "");
  function build() {
    const b = $("#body"); if (!b) return;
    if (!t || !t.active) {
      b.innerHTML = `<div class="grid g2"><div class="card"><h3>New test</h3>
        <div class="form-row">
          <label class="f">Plan<select id="plan"><option value="default">Default: 7 points + 3 walks around the triangle</option><option value="range">Range: plan_range.txt (outside the triangle)</option><option value="custom">Custom (type below)</option></select></label>
          <label class="f">Tile size (m)<input id="tile" type="number" step="0.01" value="0.30"></label>
          <label class="f">Record per point (s)<input id="secs" type="number" step="1" value="15"></label>
          <label class="f">Settle (s)<input id="settle" type="number" step="1" value="3"></label>
        </div>
        <label class="f" style="margin-top:10px">Name of this test<input id="label" type="text" placeholder="e.g. after recalibration, demo for prof"></label>
        <div id="customBox" hidden style="margin-top:10px"><label class="f">Custom plan (numbers are tile corners)<textarea id="custom">point centre 4 3\npoint P1 2 2\nwalk W1 2 2 6 2</textarea></label></div>
        <div class="btns" style="margin-top:14px"><button class="btn primary big" id="start">Start test</button></div></div>
        <div class="card"><h3>How it works</h3><ol class="instructions">
          <li>Start fuse with <code>--web</code> and all nodes; play white noise at board height.</li>
          <li>Each step shows where to put the speaker. Press <b>Go</b> and keep still: it settles, then records.</li>
          <li>Walks: hold the speaker over START, press <b>Go</b>, wait for the beep, carry it steadily to END and press <b>Arrived</b>.</li>
          <li><b>Redo</b> repeats the current or previous step, <b>Skip</b> leaves one out, <b>Finish</b> saves everything done so far.</li></ol>
          <p class="note">A beep sounds when recording starts and when a step is done.</p></div></div>`;
      $("#plan").onchange = () => { $("#customBox").hidden = $("#plan").value !== "custom"; };
      $("#start").onclick = () => { beep(1, 1); act("start", { plan: $("#plan").value, tile: +$("#tile").value, secs: +$("#secs").value, settle: +$("#settle").value, label: $("#label").value, text: $("#custom").value }); };
      return;
    }
    const s = t.step, ph = t.phase;
    const phaseText = { ready: "Ready", settle: "Hold still – settling", record: "Recording – keep still", walk: "Walk now – steady pace", end: "All steps done", saving: "Saving & building the report…", saved: "Saved" }[ph] || ph;
    let instr = "";
    if (s && s.kind === "point") instr = `Put the speaker centre exactly over this point, at board height. Then press Go.`;
    else if (s) instr = `1. Hold the speaker over <b>START</b>. 2. Press Go and keep still. 3. At the beep, carry it in a straight line to <b>END</b> (${fmt(Math.hypot(s.b[0] - s.a[0], s.b[1] - s.a[1]), 2)} m, about ${Math.max(1, Math.round(Math.hypot(s.b[0] - s.a[0], s.b[1] - s.a[1]) / 0.25))} s). 4. Press Arrived the moment you are there.`;
    b.innerHTML = `<div class="grid g-main"><div class="grid">
      <div class="card step-card"><div class="phase">${esc(phaseText)}</div>
        ${s && !["end", "saving", "saved"].includes(ph) ? `<div class="muted">Step ${t.i + 1} of ${t.n} · ${s.kind === "point" ? "fixed point" : "walk"} <b>${esc(s.name)}</b></div>
          <div class="where">${s.kind === "point" ? where(s.xy, t.tile) : `START ${where(s.a, t.tile)}<br>END&nbsp;&nbsp;&nbsp;${where(s.b, t.tile)}`}</div>
          <p class="note">${instr}</p>` : ph === "saved" ? `<p>Report ready. <a href="#/results/${esc(t.run_id)}">Open the results →</a></p>` : t.error ? `<div class="callout warn">${esc(t.error)}</div>` : `<p>${t.done.length} step(s) recorded. Press Finish to save them and build the report.</p>`}
        <div class="count" id="count"></div><div class="small muted" id="live"></div>
        <div class="btns">
          ${ph === "ready" ? `<button class="btn primary big" data-a="go">Go</button>` : ""}
          ${ph === "walk" ? `<button class="btn primary big" data-a="arrived">Arrived</button>` : ""}
          ${["ready", "settle", "record", "walk", "end"].includes(ph) ? `<button class="btn" data-a="redo">Redo</button>` : ""}
          ${["ready", "settle", "record", "walk"].includes(ph) ? `<button class="btn" data-a="skip">Skip</button>` : ""}
          ${t.done.length && !["saving", "saved"].includes(ph) ? `<button class="btn" data-a="finish">Finish &amp; save</button>` : ""}
          <button class="btn danger" data-a="cancel">${ph === "saved" ? "Close" : "Cancel test"}</button>
        </div></div>
      ${t.last ? `<div class="card"><h3>Last step: ${esc(t.last.name)}</h3><p class="num">${esc(t.last.text)}</p></div>` : ""}
      <div class="card"><h3>Where to stand <span class="muted">red + = target, black = tracker now</span></h3><div class="chart" id="tmap"></div></div>
      </div>
      <div class="card"><h3>Plan <span class="muted">${t.done.length} / ${t.n} done</span></h3><ul class="plan-list">${t.plan.map((p, i) => `<li class="${i === t.i && !["end", "saving", "saved"].includes(ph) ? "cur" : t.done.includes(p.name) ? "done" : ""}"><span class="ic">${t.done.includes(p.name) ? "✓" : i === t.i ? "▸" : "·"}</span><span>${esc(p.name)}</span><span class="muted small">${p.kind === "point" ? where(p.xy, t.tile) : "walk"}</span></li>`).join("")}</ul></div></div>`;
    $$("#body [data-a]").forEach(btn => btn.onclick = () => {
      const a = btn.dataset.a;
      if (a === "cancel" && ph !== "saved" && t.done.length && !confirm("Cancel the test? Steps not saved with Finish are lost.")) return;
      act(a, {});
    });
  }
  function draw() {
    if (!t || !t.active || !$("#tmap")) return;
    $("#count").textContent = t.left != null ? Math.ceil(t.left) + " s" : t.elapsed != null ? t.elapsed.toFixed(0) + " s" : "";
    const tr = st && st.track, s = t.step;
    let target = null;
    if (s) target = s.kind === "point" ? s.xy : (t.phase === "walk" ? s.b : s.a);
    $("#live").textContent = tr && target ? `tracker at (${fmt(tr.x, 2)}, ${fmt(tr.y, 2)}) m · ${cm(Math.hypot(tr.x - target[0], tr.y - target[1]))} from the ${s.kind === "point" ? "point" : t.phase === "walk" ? "END" : "START"}` : tr ? "" : "no track yet";
    const pts = t.plan.flatMap(p => p.kind === "point" ? [p.xy] : [p.a, p.b]);
    mapChart($("#tmap"), {
      h: 340, pts, margin: 0.4,
      layers: (ctx, T) => {
        for (const p of t.plan) {
          ctx.fillStyle = cssv("--text-3"); ctx.strokeStyle = cssv("--text-3"); ctx.lineWidth = 1;
          if (p.kind === "point") { ctx.beginPath(); ctx.arc(T.x(p.xy[0]), T.y(p.xy[1]), 3, 0, 7); ctx.fill(); }
          else { ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.moveTo(T.x(p.a[0]), T.y(p.a[1])); ctx.lineTo(T.x(p.b[0]), T.y(p.b[1])); ctx.stroke(); ctx.setLineDash([]); }
        }
        if (s && s.kind === "walk") { ctx.strokeStyle = cssv("--critical"); ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(T.x(s.a[0]), T.y(s.a[1])); ctx.lineTo(T.x(s.b[0]), T.y(s.b[1])); ctx.stroke(); }
        if (target) drawPlus(ctx, T.x(target[0]), T.y(target[1]), 11, cssv("--critical"), 3);
        if (tr) drawDot(ctx, T.x(tr.x), T.y(tr.y), 7, cssv("--alg-tracker"));
      },
    });
  }
  return { render, draw };
})();

// ============================================================ RESULTS
function rangeAnalysis(run, thr = 0.30) {
  const O = run.config.names.map(n => run.config.nodes[n].origin);
  const G = [O.reduce((a, p) => a + p[0], 0) / O.length, O.reduce((a, p) => a + p[1], 0) / O.length];
  const inside = p => {
    if (O.length < 3) return false;
    const s = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    const d = O.map((o, i) => s(o, O[(i + 1) % O.length], p)); return d.every(v => v >= 0) || d.every(v => v <= 0);
  };
  const pts = run.steps.filter(r => r.kind === "point" && r.n > 0).map(r => ({
    name: r.name, d: Math.hypot(r.truth[0] - G[0], r.truth[1] - G[1]), med: r.median, bias: r.bias, spread: r.spread,
    tracked: r.tracked_pct, inside: inside(r.truth), group: r.name.replace(/\d+$/, "") || r.name,
  }));
  const groups = {};
  for (const p of pts) if (!p.inside) (groups[p.group] = groups[p.group] || []).push(p);
  const bounds = Object.entries(groups).filter(([, v]) => v.length >= 2).map(([g, v]) => {
    v.sort((a, b) => a.d - b.d); let last = null, fail = null;
    for (const p of v) { if (p.med <= thr && p.tracked >= 80) last = p; else { fail = p; break; } }
    return { group: g, last, fail, n: v.length, all: v };
  });
  const insideMed = median(pts.filter(p => p.inside).map(p => p.med));
  return { G, pts, bounds, insideMed, thr };
}
function causeHtml(causes) {
  return Object.entries(causes || {}).map(([n, c]) => {
    const f = c.fits || {}, ok = /^good/.test(c.verdict || "");
    return `<div class="verdict"><span class="badge ${ok ? "good" : "warn"}"><span class="swatch" style="background:${nodeColor(n)};margin:0"></span>${esc(n)}</span><div><b>${esc(c.verdict)}</b>
      ${f.raw != null ? `<div class="small muted num">RMS bearing error ${fmt(f.raw, 1)}° · remaining after fitting: rotation ${fmt(f.rotation && f.rotation.rms, 1)}°, position ${fmt(f.position && f.position.rms, 1)}°, calibration ${fmt(f.calib && f.calib.rms, 1)}° · noise ${fmt(c.noise, 1)}°</div>` : ""}</div></div>`;
  }).join("") || `<p class="muted">Not enough fixed points.</p>`;
}
const CAUSE_NOTE = `How to read this: the mean bearing error of each node at every point is fitted with three models. <b>Rotation</b> (same error in every direction) means the board is turned or heading_deg is wrong. <b>Position</b> (error grows when the source is close) means the node is not where config.py says. <b>Calibration</b> (error that changes sign with direction) means a mic delay or mic spacing is off. Wiring faults look different again: errors of 90–180° or no bearing at all. Tilt of a few degrees changes bearings by well under 1°.`;

PAGES.results = (() => {
  let runs = [], cur = null, id = null;
  const render = async args => {
    id = args[0] || null;
    app.innerHTML = `<div class="page-head"><div><h1>Results</h1><p>Every saved accuracy test: true vs calculated positions, errors, bearing errors per node and the likely cause of the error. Tick points off to leave them out (e.g. a point you could not place).</p></div></div>
      <div class="grid" style="grid-template-columns:minmax(220px,280px) minmax(0,1fr)" id="lay"><div><div class="run-list" id="runs"></div></div><div id="detail"><p class="muted">Loading…</p></div></div>`;
    if (innerWidth < 900) $("#lay").style.gridTemplateColumns = "minmax(0,1fr)";
    try { runs = await api("/api/runs"); } catch (e) { $("#detail").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    if (!runs.length) { $("#runs").innerHTML = ""; $("#detail").innerHTML = `<div class="empty">No saved tests yet. Run one on the <a href="#/test">Test</a> page.</div>`; return; }
    if (!id || !runs.find(r => r.id === id)) id = runs[0].id;
    $("#runs").innerHTML = runs.map(r => {
      const o = r.overall || {};
      return `<button class="run-item ${r.id === id ? "active" : ""}" data-id="${esc(r.id)}"><div class="t">${esc(r.label && r.label !== "default" ? r.label : r.id.replace("accuracy_", "Test "))}</div>
        <div class="small muted">${when(r.started)} · ${o.n_points || 0} points${o.n_walks ? ", " + o.n_walks + " walks" : ""}${r.mode && r.mode !== "live" ? " · " + esc(r.mode) : ""}</div>
        <div class="small num">median ${cm(o.static_median)} · 95 % ${cm(o.static_p95)}</div></button>`;
    }).join("");
    $$("#runs .run-item").forEach(b => b.onclick = () => go("#/results/" + b.dataset.id));
    load();
  };
  async function load() {
    try { cur = await api("/api/run/" + encodeURIComponent(id)); } catch (e) { $("#detail").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    build();
  }
  function build() {
    const r = cur, o = r.overall || {}, live = r.config.mode === "live";
    const pts = r.steps.filter(s => s.kind === "point"), walks = r.steps.filter(s => s.kind === "walk");
    const ra = rangeAnalysis(r);
    $("#detail").innerHTML = `
      <div class="page-head" style="margin-top:0"><div><h2>${esc(r.label && r.label !== "default" ? r.label : r.id)}</h2><div class="muted small">${when(r.started)} · ${esc(r.id)}${r.has_report ? ` · <a href="/runs/${esc(r.id)}/report.html${TOKEN ? "?token=" + encodeURIComponent(TOKEN) : ""}" target="_blank" rel="noopener">static report.html</a>` : ""}</div></div></div>
      ${live ? "" : `<div class="callout warn">Recorded in “${esc(r.config.mode)}” mode, not on hardware.</div>`}
      <div class="kpis section" style="margin-top:10px">${[
        [cm(o.static_median), "Median position error", "fixed points"], [cm(o.static_p95), "95 % within", ""], [cm(o.mean_bias), "Average bias", "repeatable offset"],
        [cm(o.mean_spread), "Average jitter", "noise"], [o.tracked_pct != null ? Math.round(o.tracked_pct) + " %" : "–", "Tracked", "confirmed track"],
        ...(o.walk_cross_rmse != null ? [[cm(o.walk_cross_rmse), "Walks: off the path", "RMS"]] : [])].map(k => `<div class="kpi"><div class="v">${k[0]}</div><div class="l">${k[1]}</div><div class="s">${k[2]}</div></div>`).join("")}</div>
      <div class="card"><h3>True vs calculated position <span class="muted">hover for details</span></h3>${legend([{ label: "true position", color: cssv("--text") }, { label: "average estimate", color: cssv("--alg-srp") }, { label: "every estimate", color: cssv("--accent-line") }])}<div class="chart" id="rmap"></div></div>
      <div class="card section"><h3>Every point <span class="muted">untick to leave a point out, then Save</span></h3><div class="tbl-wrap"><table class="t"><thead><tr><th>Use</th><th>Point</th><th>True (m)</th><th>Mean estimate (m)</th><th>Bias</th><th>Jitter</th><th>Median</th><th>95 %</th><th>Tracked</th></tr></thead><tbody>
        ${r.all_steps.map(nm => { const s = r.steps.find(x => x.name === nm), off = r.skip.includes(nm), plan = (r.plan || []).find(p => p.name === nm) || {};
          return `<tr class="${off ? "off" : ""}"><td><input type="checkbox" data-nm="${esc(nm)}" ${off ? "" : "checked"} aria-label="use ${esc(nm)}"></td><td>${esc(nm)}</td>${s && s.kind === "point" ? `<td>(${fmt(s.truth[0], 2)}, ${fmt(s.truth[1], 2)})</td><td>${s.n ? `(${fmt(s.mean[0], 2)}, ${fmt(s.mean[1], 2)})` : "no track"}</td><td>${cm(s.bias)}</td><td>${cm(s.spread)}</td><td>${cm(s.median)}</td><td>${cm(s.p95)}</td><td>${fmt(s.tracked_pct, 0)} %</td>`
            : s ? `<td colspan="2">walk ${fmt(s.length, 2)} m in ${fmt(s.duration, 1)} s</td><td colspan="2">off path RMS ${cm(s.cross_rmse)}</td><td>max ${cm(s.cross_max)}</td><td></td><td>${fmt(s.tracked_pct, 0)} %</td>` : `<td colspan="7" class="muted l">${plan.xy ? `(${fmt(plan.xy[0], 2)}, ${fmt(plan.xy[1], 2)}) – ` : ""}left out</td>`}</tr>`; }).join("")}
        </tbody></table></div><div class="btns" style="margin-top:10px"><button class="btn primary" id="saveSkip" disabled>Save and rebuild report</button><span class="small muted" id="skipMsg"></span></div></div>
      <div class="grid g2 section">
        <div class="card"><h3>Median error per point <span class="muted">tick = 95 %</span></h3><div class="chart" id="bars"></div></div>
        <div class="card"><h3>All samples: error distribution</h3><div class="chart" id="cdf"></div></div>
      </div>
      <div class="card section"><h3>Range: error vs distance from the triangle centre <span class="muted">dashed = ${ra.thr * 100} cm limit</span></h3><div id="lgR"></div><div class="chart" id="range"></div><div id="bounds"></div></div>
      <div class="card section"><h3>Bearing error per node at each point <span class="muted">mean ± 1σ</span></h3>${legend(r.config.names.map(n => ({ label: "Node " + n, color: nodeColor(n) })))}<div class="chart" id="berr"></div></div>
      <div class="card section"><h3>Why is there error? <span class="muted">per node</span></h3>${causeHtml(r.causes)}<p class="note">${CAUSE_NOTE}</p></div>
      ${walks.length ? `<div class="card section"><h3>Walks: taped path vs track</h3><div class="chart" id="wmap"></div></div>` : ""}`;
    // skip editing
    const box = $$("#detail input[type=checkbox]");
    const want = () => box.filter(b => !b.checked).map(b => b.dataset.nm);
    box.forEach(b => b.onchange = () => { $("#saveSkip").disabled = JSON.stringify(want()) === JSON.stringify(r.skip); });
    $("#saveSkip").onclick = async () => {
      $("#saveSkip").disabled = true; $("#skipMsg").textContent = "rebuilding…";
      try { cur = await post(`/api/run/${encodeURIComponent(id)}/skip`, { skip: want() }); build(); } catch (e) { $("#skipMsg").textContent = e.message; }
    };
    draw();
  }
  function draw() {
    if (!cur || !$("#rmap")) return;
    const r = cur, pts = r.steps.filter(s => s.kind === "point"), walks = r.steps.filter(s => s.kind === "walk");
    mapChart($("#rmap"), {
      h: 460, pts: pts.flatMap(p => p.n ? [p.truth, p.mean] : [p.truth]), margin: 0.4,
      layers: (ctx, T) => {
        for (const p of pts) {
          ctx.fillStyle = cssv("--accent-line"); ctx.globalAlpha = 0.45;
          for (const q of p.pts || []) { ctx.beginPath(); ctx.arc(T.x(q[0]), T.y(q[1]), 1.6, 0, 7); ctx.fill(); }
          ctx.globalAlpha = 1;
        }
        for (const p of pts) {
          const tx = T.x(p.truth[0]), ty = T.y(p.truth[1]);
          if (p.n) { const mx = T.x(p.mean[0]), my = T.y(p.mean[1]); ctx.strokeStyle = cssv("--text-2"); ctx.lineWidth = 1.3; ctx.beginPath(); ctx.moveTo(tx, ty); ctx.lineTo(mx, my); ctx.stroke(); drawDot(ctx, mx, my, 5.5, cssv("--alg-srp")); }
          drawPlus(ctx, tx, ty, 8, cssv("--text"));
          ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "left"; ctx.textBaseline = "top"; ctx.fillText(p.name, tx + 7, ty + 4);
          T.hits.push({ x: tx, y: ty, r: 12, html: `<b>${esc(p.name)}</b><br>true (${fmt(p.truth[0], 2)}, ${fmt(p.truth[1], 2)}) m<br>${p.n ? `estimate (${fmt(p.mean[0], 2)}, ${fmt(p.mean[1], 2)}) m<br>error ${cm(p.bias)} · jitter ${cm(p.spread)}<br>tracked ${fmt(p.tracked_pct, 0)} %` : "no track"}` });
        }
      },
    });
    const ok = pts.filter(p => p.n);
    barChart($("#bars"), { rows: ok.map(p => ({ label: p.name, v: 100 * p.median, v2: 100 * p.p95, color: p.median > 0.3 ? cssv("--serious") : cssv("--accent"), title: `<b>${esc(p.name)}</b><br>median ${cm(p.median)} · 95 % ${cm(p.p95)}` })), fmt: v => Math.round(v) + " cm", tfmt: v => String(Math.round(v)) });
    const c = r.cdf || [];
    lineChart($("#cdf"), { h: 220, ymin: 0, ymax: 100, xmin: 0, xlabel: "position error (cm)", xname: "error", yfmt: v => v.toFixed(0), yunit: " % below", xfmt: v => v.toFixed(0),
      series: [{ label: "samples", color: cssv("--accent"), pts: c.map((v, i) => [100 * v, 100 * (i + 1) / c.length]) }],
      vlines: [o2(r.overall.static_median), o2(r.overall.static_p95)].filter(Boolean) });
    function o2(v) { return fin(v) ? { x: 100 * v, color: cssv("--text-3") } : null; }
    // range
    const ra = rangeAnalysis(r), groups = [...new Set(ra.pts.map(p => p.inside ? "inside" : p.group))];
    const gcol = g => g === "inside" ? cssv("--text-3") : cssv("--node-" + ((groups.filter(x => x !== "inside").indexOf(g)) % 6 + 1));
    $("#lgR").innerHTML = legend(groups.map(g => ({ label: g === "inside" ? "inside the triangle" : "direction " + g, color: gcol(g) })));
    if (ra.pts.length) scatterChart($("#range"), {
      h: 270, xmin: 0, xlabel: "distance from the centre of the node triangle (m)", ylabel: "median error (cm)", xfmt: v => v.toFixed(1), yfmt: v => v.toFixed(0),
      hlines: [{ y: 100 * ra.thr, label: `${100 * ra.thr} cm`, color: cssv("--serious") }],
      lines: ra.bounds.map(b => ({ color: gcol(b.group), pts: b.all.map(p => [p.d, 100 * p.med]) })),
      pts: ra.pts.map(p => ({ x: p.d, y: 100 * p.med, color: gcol(p.inside ? "inside" : p.group), html: `<b>${esc(p.name)}</b><br>${fmt(p.d, 2)} m from centre${p.inside ? " (inside)" : ""}<br>median ${cm(p.med)} · tracked ${fmt(p.tracked, 0)} %` })),
    });
    $("#bounds").innerHTML = ra.bounds.length ? `<p class="note"><b>Boundary per direction</b> (last point with median under ${100 * ra.thr} cm and tracked ≥ 80 %): ${ra.bounds.map(b => `${esc(b.group)}: ${b.last ? fmt(b.last.d, 1) + " m" : "fails at the first point"}${b.fail ? "" : " (limit not reached)"}`).join(" · ")}${ra.insideMed != null ? ` · inside the triangle: median ${cm(ra.insideMed)}` : ""}.</p>` : `<p class="note">Range needs points that go outward in steps with names like AB1, AB2, AB3 (see plan_range.txt).</p>`;
    // bearing errors
    const bp = [];
    pts.forEach((p, i) => r.config.names.forEach((n, k) => { const b = p.bearing && p.bearing[n]; if (b && fin(b.mean)) bp.push({ x: i + (k - (r.config.names.length - 1) / 2) * 0.18, y: b.mean, err: b.std, color: nodeColor(n), r: 4.5, html: `<b>Node ${esc(n)} at ${esc(p.name)}</b><br>true bearing ${fmt(b.expected, 1)}° · range ${fmt(b.range, 2)} m<br>error ${sgn(b.mean)}° ± ${fmt(b.std, 1)}°` }); }));
    if (bp.length) scatterChart($("#berr"), { h: 260, xmin: -0.6, xmax: pts.length - 0.4, xcats: pts.map(p => p.name), ylabel: "bearing error (°)", yfmt: v => v.toFixed(0), ymin: Math.min(-2, ...bp.map(p => p.y - (p.err || 0))) - 0.5, ymax: Math.max(2, ...bp.map(p => p.y + (p.err || 0))) + 0.5, hlines: [{ y: 0, dash: [], color: cssv("--text-3") }], pts: bp });
    if (walks.length && $("#wmap")) mapChart($("#wmap"), {
      h: 380, pts: walks.flatMap(w => [w.a, w.b]), margin: 0.4,
      layers: (ctx, T) => walks.forEach(w => {
        ctx.strokeStyle = cssv("--text-2"); ctx.setLineDash([6, 4]); ctx.lineWidth = 1.6; ctx.beginPath(); ctx.moveTo(T.x(w.a[0]), T.y(w.a[1])); ctx.lineTo(T.x(w.b[0]), T.y(w.b[1])); ctx.stroke(); ctx.setLineDash([]);
        drawDot(ctx, T.x(w.a[0]), T.y(w.a[1]), 4, cssv("--text-2"), false);
        if (w.pts && w.pts.length > 1) { ctx.strokeStyle = cssv("--alg-srp"); ctx.lineWidth = 2; ctx.beginPath(); w.pts.forEach((q, i) => i ? ctx.lineTo(T.x(q[0]), T.y(q[1])) : ctx.moveTo(T.x(q[0]), T.y(q[1]))); ctx.stroke(); }
        T.hits.push({ x: T.x((w.a[0] + w.b[0]) / 2), y: T.y((w.a[1] + w.b[1]) / 2), r: 14, html: `<b>${esc(w.name)}</b><br>off the path: RMS ${cm(w.cross_rmse)}, max ${cm(w.cross_max)}<br>${fmt(w.duration, 1)} s at ${fmt(w.speed, 2)} m/s` });
      }),
    });
  }
  return { render, draw };
})();

// ============================================================ LAYOUTS (node-layout study, simulated)
const LAYOUT_VERDICT = {
  current: ["ok", "Works", "Good all-round: every point is within about 2 m of two nodes whose bearing lines cross at a wide angle."],
  right_angle: ["ok", "Works", "About as good as the current triangle; a good alternative if the room shape suits an L."],
  large: ["mid", "Works, with a caveat", "Biggest usable area, but roughly 2× the error in the middle: a fixed angle error grows with distance. In a real room the far nodes also hear less and more echo, so expect it to be worse than shown."],
  flat: ["mid", "Partly", "Points along the long side get worse: the bearing lines there are close to parallel."],
  line: ["bad", "Fails on the line", "For any point on the line all three bearings point along it, so they cannot cross: a blind strip through the middle of the room."],
  small: ["mid", "Only a small area", "Very accurate close to the cluster, poor beyond about 1.5 m: from far away the three nodes see almost the same direction."],
  very_close: ["bad", "Doesn't work for a room", "Effectively one big node: the bearing lines are nearly parallel everywhere except right next to the cluster."],
};
function heatColor(v) {
  if (v == null) return cssv("--heat-none");
  const t = Math.max(0, Math.min(1, v / 50));
  const hex = h => [1, 3, 5].map(i => parseInt(h.slice(i, i + 2), 16));
  const lo = hex(cssv("--heat-lo")), mid = hex(cssv("--heat-mid")), hi = hex(cssv("--heat-hi"));
  const [a, b, u] = t < 0.5 ? [lo, mid, t / 0.5] : [mid, hi, (t - 0.5) / 0.5];
  return `rgb(${a.map((x, i) => Math.round(x + (b[i] - x) * u)).join(",")})`;
}
function heatChart(host, D, name) {
  const g = D.grid, cmg = g.cm[name], W = host.clientWidth || 260, H = W;
  const { cv, ctx, w } = canvas(host, H);
  const x1 = g.x0 + (g.nx - 1) * g.step, y1 = g.y0 + (g.ny - 1) * g.step;
  const pad = 22, s = Math.min((w - pad - 6) / (x1 - g.x0 + g.step), (H - pad - 6) / (y1 - g.y0 + g.step));
  const X = v => pad + (v - g.x0 + g.step / 2) * s, Y = v => H - pad - (v - g.y0 + g.step / 2) * s;
  const cs = s * g.step;
  ctx.strokeStyle = cssv("--text-3"); ctx.lineWidth = 1;
  for (let i = 0; i < g.ny; i++) for (let j = 0; j < g.nx; j++) {
    const cx = X(g.x0 + j * g.step) - cs / 2, cy = Y(g.y0 + i * g.step) - cs / 2, v = cmg[i][j];
    ctx.fillStyle = heatColor(v);
    ctx.fillRect(cx, cy, cs + 0.6, cs + 0.6);
    if (v == null) { ctx.globalAlpha = 0.55; ctx.beginPath(); ctx.moveTo(cx, cy + cs); ctx.lineTo(cx + cs, cy); ctx.stroke(); ctx.globalAlpha = 1; }   // hatch = no fix
  }
  ctx.fillStyle = cssv("--text-3"); ctx.font = "11px ui-sans-serif, -apple-system, sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (let v = Math.ceil(g.x0); v <= x1; v++) ctx.fillText(v + "", X(v), H - pad + 5);
  ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (let v = Math.ceil(g.y0); v <= y1; v++) ctx.fillText(v + "", pad - 5, Y(v));
  const hits = [];
  for (const [k, [tx, ty]] of D.points) {
    const px = X(tx * D.tile), py = Y(ty * D.tile);
    drawPlus(ctx, px, py, 4.5, cssv("--critical"), 1.6);
    const r = D.results.find(r => r.layout === name), v = r && r.per[k];
    hits.push({ x: px, y: py, r: 8, html: `<b>Test point ${esc(k)}</b> (${fmt(tx * D.tile, 2)}, ${fmt(ty * D.tile, 2)}) m<br>${v && v[0] != null ? `median error ${fmt(v[0], 1)} cm, fix ${v[1]} %` : "no reliable fix"}` });
  }
  if (D.speaker1) {
    const sx = X(D.speaker1[0]), sy = Y(D.speaker1[1]);
    ctx.fillStyle = cssv("--text"); ctx.font = "16px sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText("★", sx, sy);
    hits.push({ x: sx, y: sy, r: 9, html: `<b>Speaker 1</b> (${fmt(D.speaker1[0], 2)}, ${fmt(D.speaker1[1], 2)}) m` });
  }
  Object.entries(D.origins[name]).forEach(([n, o], i) => {
    ctx.fillStyle = cssv("--node-" + (i + 1)); ctx.strokeStyle = cssv("--surface"); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.rect(X(o[0]) - 5, Y(o[1]) - 5, 10, 10); ctx.fill(); ctx.stroke();
    hits.push({ x: X(o[0]), y: Y(o[1]), r: 8, html: `<b>Node ${esc(n)}</b> centre (${fmt(o[0], 2)}, ${fmt(o[1], 2)}) m` });
  });
  hoverable(cv, (mx, my, e) => {
    if (mx == null) return;
    let b = null; for (const h of hits) if (Math.hypot(h.x - mx, h.y - my) < h.r) b = h;
    if (b) return showTip(b.html, e.clientX, e.clientY);
    const wx = g.x0 + (mx - pad) / s - g.step / 2, wy = g.y0 + (H - pad - my) / s - g.step / 2;
    const j = Math.round((wx - g.x0) / g.step), i = Math.round((wy - g.y0) / g.step);
    if (i < 0 || j < 0 || i >= g.ny || j >= g.nx) return hideTip();
    const v = cmg[i][j];
    showTip(`(${fmt(wx, 2)}, ${fmt(wy, 2)}) m${D.speaker1 ? " = speaker 2 here" : ""}<br>${v == null ? "no reliable fix" : D.speaker1 ? `fix lands <b>${fmt(v, 1)} cm</b> from speaker 1` : `median error <b>${fmt(v, 1)} cm</b>`}`, e.clientX, e.clientY);
  });
}
function layoutTable(D) {
  return `<div class="tbl-wrap"><table class="t"><thead><tr><th>Layout</th><th class="l">Arrangement</th><th>Sides (m)</th><th>Area &lt;15 cm</th><th>Area &lt;30 cm</th><th>No-fix area</th><th>Inner 9 points</th><th>Worst test point</th><th>Points with a fix</th><th class="l">Verdict</th></tr></thead><tbody>
    ${D.results.map(r => { const v = LAYOUT_VERDICT[r.layout] || ["mid", "–", ""]; return `<tr><td>${esc(r.layout)}</td><td class="l">${esc(r.text)}</td><td>${esc(r.sides)}</td><td>${r.area15} m²</td><td>${r.area30} m²</td><td>${r.nofix} m²</td><td>${fmt(r.inner_med_cm, 1)} cm</td><td>${fmt(r.worst_known_cm, 0)} cm</td><td>${r.fixed_known}/${r.n_known}</td><td class="l"><b class="verdict-${v[0]}">${esc(v[1])}</b></td></tr>`; }).join("")}
    </tbody></table></div>`;
}
const LAYOUT_WHY = [
  ["Position comes from where the bearing lines cross.", "Each bearing is off by a few degrees. Lines crossing at a wide angle (about 60–120°) turn that into a few cm; nearly parallel lines turn it into tens of cm, or no fix at all."],
  ["Nodes in a line:", "for any point on that line all three bearings lie along it, so they cannot cross."],
  ["Nodes very close together:", "all three see a distant source from almost the same direction, so their lines are nearly parallel."],
  ["Nodes too far apart:", "a fixed angle error grows with distance, so the middle gets worse; real far nodes also hear less and more echo."],
  ["Why about 2 m (our layout):", "every point in the room stays within about 1.5–2 m of at least two nodes, with good crossing angles: the balance between the two problems above."],
];
function layoutNote(D) {
  return `<div class="callout warn"><b>Simulated predictions, not measurements.</b> Each node's bearing gets ${D.sigma_deg}° of random noise plus up to ±${D.bias_deg}° of fixed bias (like our calibrated hardware) and goes through the live system's triangulation. Our hardware errors run about 2× the simulated ones, so read this for the <b>ranking between layouts</b>, not the exact numbers. Hardware runs (<code>layouts.py compare</code>) will replace it.</div>`;
}
PAGES.layouts = (() => {
  let D = null;
  const render = async () => {
    app.innerHTML = `<div class="page-head"><div><h1>Node layouts</h1><p>Which arrangement of the three nodes works best? Seven layouts on the same 11 test points. Hover a map for the error at any spot.</p></div></div><div id="body"><p class="muted">Loading…</p></div>`;
    try { D = await api("/api/layouts"); } catch (e) { $("#body").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    $("#body").innerHTML = `${layoutNote(D)}
      <div class="card section"><h3>Summary <span class="muted">usable area inside a 6 m × 6 m floor</span></h3>${layoutTable(D)}</div>
      <div class="grid g2 section"><div class="card"><h3>Usable area per layout <span class="muted">bar = error &lt;30 cm, tick = &lt;15 cm</span></h3><div class="chart" id="lbars"></div></div>
        <div class="card"><h3>Why</h3>${LAYOUT_WHY.map(([a, b]) => `<p><b>${esc(a)}</b> ${esc(b)}</p>`).join("")}<p class="note"><b>Recommendation:</b> a triangle (or L) with sides of 2–3 m, the sound source inside or near it; never put the nodes in a line.</p></div></div>
      <div class="card section"><h3>Error maps <span class="muted">median position error; squares = nodes, red + = test points</span></h3>
        <div class="heat-scale"><span>0 cm</span><span class="bar"></span><span>50 cm or more</span><span class="none" style="margin-left:12px"></span><span>no reliable fix (hatched)</span></div>
        <div class="heat-grid section">${D.results.map(r => { const v = LAYOUT_VERDICT[r.layout] || ["mid", "", ""]; return `<div><div class="small"><b>${esc(r.layout)}</b> · ${esc(r.text)}</div><div class="small verdict-${v[0]}"><b>${esc(v[1])}</b></div><div class="chart" data-heat="${esc(r.layout)}"></div><p class="note">${esc(v[2])}</p></div>`; }).join("")}</div></div>
      <div class="card section"><h3>Test it on hardware</h3><ol class="instructions">
        <li><code>uv run layouts.py show line</code> prints where each node goes and the config.py lines for the fuse laptop.</li>
        <li><code>uv run record_session.py --label line --plan layouts/plan_points.txt</code>, then attach the WAVs.</li>
        <li><code>uv run layouts.py compare sessions/&lt;current&gt; sessions/&lt;line&gt; sessions/&lt;small&gt;</code></li></ol></div>`;
    draw();
  };
  function draw() {
    if (!D || !$("#lbars")) return;
    const order = [...D.results].sort((a, b) => b.area30 - a.area30);
    barChart($("#lbars"), { rows: order.map(r => ({ label: r.layout, v: r.area30, v2: r.area15, color: (LAYOUT_VERDICT[r.layout] || ["mid"])[0] === "bad" ? cssv("--serious") : cssv("--accent"), title: `<b>${esc(r.layout)}</b><br>error &lt;30 cm: ${r.area30} m²<br>error &lt;15 cm: ${r.area15} m²` })), fmt: v => v.toFixed(0) + " m²", tfmt: v => String(Math.round(v)) });
    $$("[data-heat]").forEach(h => heatChart(h, D, h.dataset.heat));
  }
  return { render, draw };
})();

// ============================================================ WHAT-IF STUDIES (scenarios.py, simulated)
// Height (source above the nodes), Speakers (several at once), Levels (nodes at different heights / tilted).
function scenNote(D, what) {
  return `<div class="callout warn"><b>Simulated predictions, not measurements.</b> ${what} Real audio is rendered for every spot
    (true 3-D distances, wall echoes, mic noise, ${D.snr_db} dB at 1 m, white noise) and goes through the live DSP and the live triangulation,
    with today's node positions from config.py. Our hardware errors run about 2× the simulated ones, so read it for the <b>trend</b>, not the exact cm.
    Not modelled: floor/ceiling echoes, the speaker's directivity, the Kalman tracker.</div>`;
}
function scenVerdict(r, base) {
  const f = base && base.area30 ? r.area30 / base.area30 : 1;
  return f >= 0.9 ? ["ok", "Works"] : f >= 0.7 ? ["mid", "Somewhat worse"] : ["bad", "Much worse"];
}
function scenTable(D, notes) {
  const base = D.results[0], N = Object.keys(D.nodes);
  return `<div class="tbl-wrap"><table class="t"><thead><tr><th class="l">Case</th><th>Area &lt;15 cm</th><th>Area &lt;30 cm</th><th>No-fix area</th><th>Median over map</th><th>Inner 9 points</th><th>Worst test point</th><th>Points with a fix</th><th>Bearing error ${N.join(" / ")}</th><th>Bearings valid ${N.join(" / ")}</th><th class="l">Verdict</th></tr></thead><tbody>
    ${D.results.map(r => { const v = scenVerdict(r, base); return `<tr><td class="l">${esc(r.text)}</td><td>${r.area15} m²</td><td>${r.area30} m²</td><td>${r.nofix} m²</td><td>${fmt(r.map_med_cm, 1)} cm</td><td>${fmt(r.inner_med_cm, 1)} cm</td><td>${fmt(r.worst_known_cm, 0)} cm</td><td>${r.fixed_known}/${r.n_known}</td>
      <td>${N.map(n => fmt(r.bearing_med_deg[n], 1) + "°").join(" / ")}</td><td>${N.map(n => r.node_valid_pct[n] + " %").join(" / ")}</td><td class="l"><b class="verdict-${v[0]}">${v[1]}</b>${notes && notes[r.layout] ? `<div class="small muted">${esc(notes[r.layout])}</div>` : ""}</td></tr>`; }).join("")}
    </tbody></table></div>`;
}
function scenMaps(D, notes) {
  const base = D.results[0];
  return `<div class="card section"><h3>Error maps <span class="muted">median position error over the floor; squares = nodes, red + = test points; hover for values</span></h3>
    <div class="heat-scale"><span>0 cm</span><span class="bar"></span><span>50 cm or more</span><span class="none" style="margin-left:12px"></span><span>no reliable fix (hatched)</span></div>
    <div class="heat-grid section">${D.results.map(r => { const v = scenVerdict(r, base); return `<div><div class="small"><b>${esc(r.text)}</b></div><div class="small verdict-${v[0]}"><b>${v[1]}</b> · &lt;30 cm: ${r.area30} m² of ${r.area_total} m²</div><div class="chart" data-heat="${esc(r.layout)}"></div>${notes && notes[r.layout] ? `<p class="note">${esc(notes[r.layout])}</p>` : ""}</div>`; }).join("")}</div></div>`;
}
function scenBars(host, D) {
  const base = D.results[0];
  barChart(host, { rows: D.results.map(r => ({ label: r.layout, v: r.area30, v2: r.area15, color: scenVerdict(r, base)[0] === "bad" ? cssv("--serious") : scenVerdict(r, base)[0] === "mid" ? cssv("--warning") : cssv("--accent"), title: `<b>${esc(r.text)}</b><br>error &lt;30 cm: ${r.area30} m²<br>error &lt;15 cm: ${r.area15} m²<br>no fix: ${r.nofix} m²` })), fmt: v => v.toFixed(0) + " m²", tfmt: v => String(Math.round(v)) });
}
const whyList = items => items.map(([a, b]) => `<p><b>${esc(a)}</b> ${b}</p>`).join("");

const HEIGHT_NOTES = {
  h000: "Baseline: speaker in the nodes' plane.",
  h030: "No visible change: every node sees the source at a small elevation.",
  h060: "Still fine except right next to a node, where that node sees the source steeply above it.",
  h100: "Small 'cones' around each node where the elevation is too steep; the other two nodes still fix it.",
  h150: "The cones grow (≈ 1.3 m radius); points between two nodes can lose two bearings at once.",
  h200: "Near every node the source is now steeper than the 50° search: inside and close to the triangle gets worse.",
};
const HEIGHT_WHY = [
  ["Each node measures horizontal direction only.", "Its three mics lie in one flat plane. A source above that plane at elevation φ makes every mic-pair delay shorter by cos φ (cos 30° = 0.87, cos 60° = 0.5)."],
  ["SRP-PHAT searches tilts of 0–50°,", "so it absorbs that shortening and keeps the horizontal bearing correct; GCC-PHAT's fit rejects itself once the delays drop below 0.6× (≈ 53°). Without the elevation search the bearing error grows quickly (red curve)."],
  ["What matters is the angle each node sees,", "φ = atan(height difference ÷ horizontal distance). 1 m up is 34° from 1.5 m away (fine) but 63° from 0.5 m away. So around each node there is a cone of radius ≈ 0.84 × height where that node fails; the fix then rests on the other two nodes."],
  ["Above and below are the same.", "A flat 3-mic array cannot tell up from down (mirror image, identical delays): 1 m below behaves like 1 m above. The system reports x, y only; measuring height needs a 4th mic out of the plane."],
];
PAGES.height = (() => {
  let D = null;
  const render = async () => {
    app.innerHTML = `<div class="page-head"><div><h1>Sound source at different heights</h1><p>What happens when the speaker is raised above (or lowered below) the nodes? Six heights, today's node layout, the same 11 test points as the Layouts page.</p></div></div><div id="body"><p class="muted">Loading…</p></div>`;
    try { D = await api("/api/scenario/height"); } catch (e) { $("#body").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    const sw = D.sweep.rows;
    const l = sw.live, f = sw.flat, at = el => l.find(r => r.el === el) || {};
    $("#body").innerHTML = `${scenNote(D, "Nodes all at one level (0 m), source raised by the given height.")}
      <div class="card section"><h3>Summary <span class="muted">usable area in a ${fmt(D.grid.nx * D.grid.step, 1)} m × ${fmt(D.grid.ny * D.grid.step, 1)} m square around the nodes</span></h3>${scenTable(D, HEIGHT_NOTES)}</div>
      <div class="grid g2 section">
        <div class="card"><h3>Usable area per height <span class="muted">bar = error &lt;30 cm, tick = &lt;15 cm</span></h3><div class="chart" id="hbars"></div></div>
        <div class="card"><h3>Why</h3>${whyList(HEIGHT_WHY)}<p class="note"><b>Rule of thumb:</b> keep the source within about ±45° of every node (horizontal distance ≥ height difference). Up to about 0.6 m above or below the nodes is practically free; at 2 m the area near the nodes suffers.</p></div></div>
      <div class="grid g2 section">
        <div class="card"><h3>One node: bearing error vs elevation <span class="muted">source ${D.sweep.d} m away, 12 directions</span></h3><div class="chart" id="hel"></div>
          ${legend([{ label: "live DSP (searches 0–50°)", color: cssv("--accent"), line: true }, { label: "no elevation search", color: cssv("--critical"), line: true }])}
          <p class="note">At 30°: ${fmt(at(30).med, 1)}° live vs ${fmt((f.find(r => r.el === 30) || {}).med, 1)}° without the search. At 60°: ${fmt(at(60).med, 1)}° live. Shaded band = searched elevations.</p></div>
        <div class="card"><h3>One node: how often it gives a bearing</h3><div class="chart" id="hval"></div>
          ${legend([{ label: "live DSP", color: cssv("--accent"), line: true }, { label: "no elevation search", color: cssv("--critical"), line: true }])}
          <p class="note">Bearings with a large spread or a weak peak are not sent, so a node that cannot see the source drops out rather than sending a wrong direction.</p></div></div>
      ${scenMaps(D, HEIGHT_NOTES)}
      <div class="card section"><h3>Test it on hardware</h3><ol class="instructions">
        <li>Record a baseline: <code>uv run record_session.py --label flat --plan layouts/plan_points.txt</code> (speaker on the floor like the nodes).</li>
        <li>Raise the speaker (stool / table) and record again: <code>uv run record_session.py --label src_1m --source-z 1.0 --plan layouts/plan_points.txt</code>; attach the WAVs.</li>
        <li><code>uv run study.py sessions/&lt;flat&gt; sessions/&lt;src_1m&gt; --only height</code> compares them.</li></ol></div>`;
    draw();
  };
  function draw() {
    if (!D || !$("#hbars")) return;
    scenBars($("#hbars"), D);
    const sw = D.sweep.rows, band = { x0: 0, x1: Math.max(...D.elevations), color: cssv("--accent-soft") };
    lineChart($("#hel"), { h: 220, series: [{ label: "live DSP", color: cssv("--accent"), pts: sw.live.map(r => [r.el, r.med]) }, { label: "no elevation search", color: cssv("--critical"), pts: sw.flat.map(r => [r.el, r.med]) }], xlabel: "elevation of the source seen from the node (°)", xname: "elevation", yfmt: v => v.toFixed(0), yunit: "°", ymin: 0, band });
    lineChart($("#hval"), { h: 220, series: [{ label: "live DSP", color: cssv("--accent"), pts: sw.live.map(r => [r.el, r.valid]) }, { label: "no elevation search", color: cssv("--critical"), pts: sw.flat.map(r => [r.el, r.valid]) }], xlabel: "elevation of the source seen from the node (°)", xname: "elevation", yfmt: v => v.toFixed(0), yunit: " %", ymin: 0, ymax: 105, band });
    $$("[data-heat]").forEach(h => heatChart(h, D, h.dataset.heat));
  }
  return { render, draw };
})();

const LEVEL_NOTES = {};
const LEVEL_WHY = [
  ["Different heights hardly matter by themselves.", "Fusion works on the floor plan and each node reports a horizontal bearing; a higher or lower node just sees the source at an elevation angle, which the 0–50° search absorbs. It only fails when the source is steeply above or below that node (horizontal distance below ≈ 0.84 × the height difference)."],
  ["Measure x, y on the floor below the board.", "config.py positions are floor-plan positions: a node on a table goes in at the point straight below its Mic1, not where a tape along the table edge says."],
  ["A tilted board is worse per degree.", "The mic plane no longer matches the flat plane the DSP assumes, so some directions are reported a few degrees off, and the error changes with direction (calibrating at 90° cannot remove it)."],
  ["Tilt alone is mild, tilt + height is not.", "With the source level with the board the worst error is about tilt² ÷ 115 degrees (10° tilt → under 1°). With the source also above or below it grows like tilt × tan(elevation): 10° tilt at 30° elevation → about 5–6°."],
];
PAGES.levels = (() => {
  let D = null;
  const render = async () => {
    app.innerHTML = `<div class="page-head"><div><h1>Nodes not on the same level</h1><p>What if the nodes stand at different heights (tables, floor, shelves), or a board is not levelled? Today's layout, the same 11 test points.</p></div></div><div id="body"><p class="muted">Loading…</p></div>`;
    try { D = await api("/api/scenario/levels"); } catch (e) { $("#body").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    const e0 = D.sweep.rows.el0, e30 = D.sweep.rows.el30, at = (rows, t) => rows.find(r => r.tilt === t) || {};
    const hgt = { ...D, results: D.results.filter(r => r.group === "height") }, tlt = { ...D, results: [D.results[0], ...D.results.filter(r => r.group === "tilt")] };
    $("#body").innerHTML = `${scenNote(D, "Heights are of each node's mic plane and of the source (metres); x, y of the nodes unchanged.")}
      <div class="card section"><h3>Nodes at different heights</h3>${scenTable(hgt, LEVEL_NOTES)}</div>
      <div class="card section"><h3>Tilted (not levelled) boards</h3>${scenTable(tlt, LEVEL_NOTES)}</div>
      <div class="grid g2 section">
        <div class="card"><h3>Usable area per case <span class="muted">bar = error &lt;30 cm, tick = &lt;15 cm</span></h3><div class="chart" id="lbars2"></div></div>
        <div class="card"><h3>One tilted node: bearing error <span class="muted">source ${D.sweep.d} m away, 18 directions; worst direction</span></h3><div class="chart" id="ltilt"></div>
          ${legend([{ label: "source level with the board", color: cssv("--accent"), line: true }, { label: "source at 30° elevation", color: cssv("--warning"), line: true }, { label: "theory (dashed)", color: cssv("--text-3"), line: true, style: "dashed" }])}
          <p class="note">10° tilt: worst direction ${fmt(at(e0, 10).worst_dir, 1)}° with the source level, ${fmt(at(e30, 10).worst_dir, 1)}° with it 30° up. 20° tilt: ${fmt(at(e0, 20).worst_dir, 1)}° / ${fmt(at(e30, 20).worst_dir, 1)}°.</p></div></div>
      <div class="card section"><h3>Why</h3>${whyList(LEVEL_WHY)}<p class="note"><b>Practical rule:</b> heights may differ freely as long as the source stays within about ±45° of every node; level every board to within about 5° (a phone level app on the PCB), and measure each node's x, y on the floor below its Mic1.</p></div>
      ${scenMaps(D, LEVEL_NOTES)}
      <div class="card section"><h3>Test it on hardware</h3><ol class="instructions">
        <li>Baseline with every node on the floor: <code>uv run record_session.py --label level --plan layouts/plan_points.txt</code>.</li>
        <li>Put node C on a chair / table (keep its x, y: plumb line from Mic1 to the tile corner) and record: <code>uv run record_session.py --label c_up --node-z A=0,B=0,C=0.5 --plan layouts/plan_points.txt</code>.</li>
        <li>Tilt test: wedge one side of a board (a book under one edge, ≈ 10°) and record again.</li>
        <li><code>uv run study.py sessions/&lt;level&gt; sessions/&lt;c_up&gt; sessions/&lt;tilt&gt; --only height</code> compares them.</li></ol></div>`;
    draw();
  };
  function draw() {
    if (!D || !$("#lbars2")) return;
    scenBars($("#lbars2"), D);
    const s = D.sweep.rows;
    lineChart($("#ltilt"), { h: 220, series: [
      { label: "level source", color: cssv("--accent"), pts: s.el0.map(r => [r.tilt, r.worst_dir]) },
      { label: "level source, theory", color: cssv("--accent"), dash: [5, 4], width: 1.3, pts: s.el0.map(r => [r.tilt, r.theory]) },
      { label: "source 30° up", color: cssv("--warning"), pts: s.el30.map(r => [r.tilt, r.worst_dir]) },
      { label: "source 30° up, theory", color: cssv("--warning"), dash: [5, 4], width: 1.3, pts: s.el30.map(r => [r.tilt, r.theory]) }],
      xlabel: "board tilt (°)", xname: "tilt", yfmt: v => v.toFixed(0), yunit: "°", ymin: 0 });
    $$("[data-heat]").forEach(h => heatChart(h, D, h.dataset.heat));
  }
  return { render, draw };
})();

/* small floor map: nodes, true speakers, today's fixes (equal aspect) */
function fixMap(host, D, ex) {
  const H = 300, { cv, ctx, w } = canvas(host, H);
  const N = Object.entries(D.nodes);
  const all = [...N.map(([, v]) => v.origin), ...ex.truths];
  const xs = all.map(p => p[0]), ys = all.map(p => p[1]);
  const x0 = Math.min(...xs) - 0.6, x1 = Math.max(...xs) + 0.6, y0 = Math.min(...ys) - 0.6, y1 = Math.max(...ys) + 0.6;
  const s = Math.min((w - 20) / (x1 - x0), (H - 20) / (y1 - y0)), ox = (w - s * (x1 - x0)) / 2, oy = (H - s * (y1 - y0)) / 2;
  const X = v => ox + (v - x0) * s, Y = v => H - oy - (v - y0) * s;
  ctx.strokeStyle = cssv("--grid"); ctx.lineWidth = 1;
  for (let v = Math.ceil(x0); v <= x1; v++) { ctx.beginPath(); ctx.moveTo(X(v), Y(y0)); ctx.lineTo(X(v), Y(y1)); ctx.stroke(); }
  for (let v = Math.ceil(y0); v <= y1; v++) { ctx.beginPath(); ctx.moveTo(X(x0), Y(v)); ctx.lineTo(X(x1), Y(v)); ctx.stroke(); }
  const hits = [];
  for (const p of ex.fixes) { ctx.globalAlpha = 0.7; drawDot(ctx, X(p[0]), Y(p[1]), 5, cssv("--critical"), true); ctx.globalAlpha = 1; hits.push({ x: X(p[0]), y: Y(p[1]), html: `today's fix (${fmt(p[0], 2)}, ${fmt(p[1], 2)}) m` }); }
  ex.truths.forEach((t, i) => {
    drawPlus(ctx, X(t[0]), Y(t[1]), 9, cssv("--text"), 2.4);
    ctx.fillStyle = cssv("--text-2"); ctx.font = "12px ui-sans-serif, -apple-system, sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "top"; ctx.fillText(`speaker ${i + 1}`, X(t[0]) + 8, Y(t[1]) + 6);
    hits.push({ x: X(t[0]), y: Y(t[1]), html: `<b>speaker ${i + 1}</b> (${fmt(t[0], 2)}, ${fmt(t[1], 2)}) m` });
  });
  N.forEach(([n, v], i) => {
    ctx.fillStyle = cssv("--node-" + (i + 1)); ctx.strokeStyle = cssv("--surface"); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.rect(X(v.origin[0]) - 6, Y(v.origin[1]) - 6, 12, 12); ctx.fill(); ctx.stroke();
    ctx.fillStyle = cssv("--text"); ctx.font = "bold 12px ui-sans-serif, -apple-system, sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "bottom"; ctx.fillText(n, X(v.origin[0]) + 8, Y(v.origin[1]) - 4);
    hits.push({ x: X(v.origin[0]), y: Y(v.origin[1]), html: `<b>Node ${esc(n)}</b>` });
  });
  hoverable(cv, (mx, my, e) => {
    if (mx == null) return;
    let b = null, bd = 10; for (const h of hits) { const d = Math.hypot(h.x - mx, h.y - my); if (d < bd) { bd = d; b = h; } }
    b ? showTip(b.html, e.clientX, e.clientY) : hideTip();
  });
}
/* stacked 100 % columns: rows [{label, parts: {key: pct}}], cats [{key, label, color}] */
function stackChart(host, o) {
  const H = o.h || 220, { cv, ctx, w } = canvas(host, H);
  const pad = { l: 40, r: 8, t: 8, b: o.xlabel ? 38 : 22 }, n = o.rows.length;
  const cw = (w - pad.l - pad.r) / n, Y = v => H - pad.b - v / 100 * (H - pad.t - pad.b);
  ctx.strokeStyle = cssv("--grid"); ctx.fillStyle = cssv("--text-3"); ctx.textAlign = "right"; ctx.textBaseline = "middle"; ctx.font = "11px ui-sans-serif, -apple-system, sans-serif";
  for (const t of [0, 25, 50, 75, 100]) { ctx.beginPath(); ctx.moveTo(pad.l, Y(t)); ctx.lineTo(w - pad.r, Y(t)); ctx.stroke(); ctx.fillText(t + " %", pad.l - 4, Y(t)); }
  o.rows.forEach((r, i) => {
    let acc = 0; const x = pad.l + i * cw + cw * 0.15, bw = cw * 0.7;
    for (const c of o.cats) { const v = r.parts[c.key] || 0; ctx.fillStyle = c.color; ctx.fillRect(x, Y(acc + v), bw, Y(acc) - Y(acc + v)); acc += v; }
    ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "center"; ctx.textBaseline = "top"; ctx.fillText(r.label, x + bw / 2, H - pad.b + 5);
  });
  if (o.xlabel) { ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "center"; ctx.fillText(o.xlabel, (pad.l + w - pad.r) / 2, H - 16); }
  hoverable(cv, (mx, my, e) => {
    if (mx == null) return;
    const i = Math.floor((mx - pad.l) / cw); if (i < 0 || i >= n) return hideTip();
    const r = o.rows[i];
    showTip(`<b>${esc(o.xname || "")} ${esc(r.label)}</b><br>` + o.cats.map(c => `<span class="swatch" style="background:${c.color}"></span>${esc(c.label)}: <b>${r.parts[c.key] ?? 0} %</b>`).join("<br>"), e.clientX, e.clientY);
  });
}
const OUTCOME_CATS = () => [
  { key: "at1", label: "fix at speaker 1", color: cssv("--node-1") },
  { key: "at2", label: "fix at speaker 2", color: cssv("--node-2") },
  { key: "ghost", label: "ghost (fix at nobody)", color: cssv("--critical") },
  { key: "none", label: "no fix (refused)", color: cssv("--heat-none") }];
const outcomeParts = r => ({ at1: r.at1_pct, at2: r.at2_pct, ghost: r.ghost_pct, none: r.none_pct });
const SPEAKER_WHY = [
  ["Today's system assumes one source.", "Each node sends its single strongest direction (SRP-PHAT, checked by GCC-PHAT). PHAT whitening makes every frequency vote for whichever speaker is stronger <i>at that node</i>, so each node locks onto its nearest or loudest speaker."],
  ["Nodes that disagree give no fix or a ghost.", "If the three nodes lock onto different speakers, the outlier test drops one bearing and the fix lands on the speaker the other two agree on. If no two agree, or the lines cross badly, the fix is refused (most common) or lands where nobody stands (a ghost)."],
  ["Loudness decides who wins.", "About 6–10 dB quieter (half the loudness or less) and the second speaker is simply ignored; speaker 1 is tracked as if alone."],
  ["Where speaker 2 stands matters.", "On the maps, the damage is worst where speaker 2 is closer than speaker 1 to one or two nodes (near a node, or between speaker 1 and a node). Far away, behind the nodes, it barely matters."],
  ["The same sound from two speakers is worse.", "One track through two speakers looks like one source with a strong echo: the nodes see a blend of both directions and the fix lands between them or is refused."],
];
PAGES.speakers = (() => {
  let D = null;
  const render = async () => {
    app.innerHTML = `<div class="page-head"><div><h1>More than one speaker</h1><p>What does today's system (SRP-PHAT + GCC-PHAT, one fix) do when a second speaker plays at the same time? Where can a second speaker stand without breaking the tracking, and how quiet must it be?</p></div></div><div id="body"><p class="muted">Loading…</p></div>`;
    try { D = await api("/api/scenario/speakers"); } catch (e) { $("#body").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    const cats = OUTCOME_CATS(), N = Object.keys(D.nodes);
    $("#body").innerHTML = `${scenNote(D, "Independent white-noise speakers unless stated. Every 0.17 s window the fix is classed as at speaker 1 (within 50 cm), at speaker 2, a ghost (at nobody) or no fix.")}
      <div class="card section"><h3>Summary <span class="muted">speaker 1 fixed at (${D.speaker1.join(", ")}) m; speaker 2 placed at every spot of the floor</span></h3>
        <div class="tbl-wrap"><table class="t"><thead><tr><th class="l">Case</th><th>Area where speaker 1 stays &lt;15 cm</th><th>&lt;30 cm</th><th>No-fix area</th><th>Fix at speaker 1 / 2 / ghost / none</th><th>Bearing error to speaker 1 ${N.join(" / ")}</th><th class="l">Verdict</th></tr></thead><tbody>
        ${D.results.map(r => { const v = scenVerdict(r, D.results[0]), o = r.outcome_pct || {}; return `<tr><td class="l">${esc(r.text)}</td><td>${r.area15} m²</td><td>${r.area30} m²</td><td>${r.nofix} m²</td><td>${o.at1} / ${o.at2} / ${o.ghost} / ${o.none} %</td><td>${N.map(n => fmt(r.bearing_med_deg[n], 1) + "°").join(" / ")}</td><td class="l"><b class="verdict-${v[0]}">${v[1]}</b></td></tr>`; }).join("")}</tbody></table></div></div>
      <div class="grid g2 section">
        <div class="card"><h3>Usable area per case <span class="muted">where speaker 2 can stand; bar = &lt;30 cm, tick = &lt;15 cm</span></h3><div class="chart" id="sbars"></div></div>
        <div class="card"><h3>Where the fix lands <span class="muted">over the whole map</span></h3><div class="chart" id="smapstack"></div>${legend(cats)}</div></div>
      <div class="grid g2 section">
        <div class="card"><h3>Two equal speakers: how far apart? <span class="muted">different sounds</span></h3><div class="chart" id="ssep"></div>${legend(cats)}</div>
        <div class="card"><h3>Two equal speakers playing the SAME sound</h3><div class="chart" id="ssame"></div>${legend(cats)}</div></div>
      <div class="grid g2 section">
        <div class="card"><h3>Second speaker quieter <span class="muted">1.2 m apart</span></h3><div class="chart" id="sloud"></div>${legend(cats)}</div>
        <div class="card"><h3>How far the fix moves from speaker 1 <span class="muted">1.2 m apart; median of the fixes it gives</span></h3><div class="chart" id="sloudcm"></div></div></div>
      <div class="grid g3 section">
        <div class="card"><h3>One, two, three equal speakers <span class="muted">0.75 m circle</span></h3><div class="chart" id="scount"></div>${legend([{ label: "fix at one of them", color: cssv("--node-1") }, cats[2], cats[3]])}</div>
        ${D.examples.map(ex => `<div class="card"><h3>Example: ${ex.gain_db ? `speaker 2 ${-ex.gain_db} dB quieter` : "equally loud"}, ${ex.sep} m apart</h3><div class="chart" data-fixmap="${esc(ex.name)}"></div>
          <p class="note">${ex.windows} windows: ${ex.at1} at speaker 1, ${ex.at2} at speaker 2, ${ex.ghost} ghost, ${ex.none} no fix.</p></div>`).join("")}</div>
      <div class="card section"><h3>Why</h3>${whyList(SPEAKER_WHY)}<p class="note"><b>Bottom line:</b> the week 9 system tracks one source. A second, equally loud speaker usually makes it refuse a fix (or report a ghost), worst when that speaker is near a node. Keep other sound sources at least about 6–10 dB quieter (roughly half as loud, or twice as far away) and away from the nodes. Tracking several speakers needs a new algorithm (several directions per node + matching in fusion).</p></div>
      <div class="card section"><h3>Error maps <span class="muted">colour = how far today's fix lands from speaker 1 (★) when speaker 2 stands on that spot; hatched = no fix</span></h3>
        <div class="heat-scale"><span>0 cm</span><span class="bar"></span><span>50 cm or more</span><span class="none" style="margin-left:12px"></span><span>no reliable fix (hatched)</span></div>
        <div class="heat-grid section">${D.results.map(r => { const v = scenVerdict(r, D.results[0]); return `<div><div class="small"><b>${esc(r.text)}</b></div><div class="small verdict-${v[0]}"><b>${v[1]}</b> · &lt;30 cm: ${r.area30} m² of ${r.area_total} m²</div><div class="chart" data-heat="${esc(r.layout)}"></div></div>`; }).join("")}</div></div>
      <div class="card section"><h3>Test it on hardware</h3><ol class="instructions">
        <li>Record test points one after another as usual (<code>record_session.py</code>), then <code>uv run study.py sessions/&lt;folder&gt; --only two</code>: it adds the recordings of two points together (sound adds linearly), which is what the mics hear with both speakers on.</li>
        <li>Live: play <b>two different</b> noise files on two speakers (phone + laptop), first equally loud, then one turned down, and watch the Live page.</li></ol></div>`;
    draw();
  };
  function draw() {
    if (!D || !$("#sbars")) return;
    const cats = OUTCOME_CATS();
    scenBars($("#sbars"), D);
    stackChart($("#smapstack"), { cats, rows: D.results.map(r => ({ label: r.layout, parts: r.outcome_pct || {} })), xname: "case" });
    stackChart($("#ssep"), { cats, rows: D.separation.filter(r => !r.same).map(r => ({ label: r.sep + " m", parts: outcomeParts(r) })), xlabel: "distance between the speakers", xname: "apart" });
    stackChart($("#ssame"), { cats, rows: D.separation.filter(r => r.same).map(r => ({ label: r.sep + " m", parts: outcomeParts(r) })), xlabel: "distance between the speakers", xname: "apart" });
    stackChart($("#sloud"), { cats, rows: D.loudness.map(r => ({ label: r.gain_db + " dB", parts: outcomeParts(r) })), xlabel: "speaker 2 level relative to speaker 1", xname: "speaker 2" });
    lineChart($("#sloudcm"), { h: 220, series: [{ label: "median distance from speaker 1", color: cssv("--accent"), pts: D.loudness.map(r => [r.gain_db, r.err1_med_cm]) }],
      hlines: [{ y: 30, label: "30 cm" }], xlabel: "speaker 2 level relative to speaker 1 (dB)", xname: "level (dB)", yfmt: v => v.toFixed(0), yunit: " cm", ymin: 0 });
    stackChart($("#scount"), { cats: [{ key: "any", label: "fix at one of them", color: cssv("--node-1") }, cats[2], cats[3]], rows: D.count.map(r => ({ label: String(r.speakers), parts: { any: r.at_any_pct, ghost: r.ghost_pct, none: r.none_pct } })), xlabel: "number of speakers", xname: "speakers" });
    $$("[data-fixmap]").forEach(h => fixMap(h, D, D.examples.find(e => e.name === h.dataset.fixmap)));
    $$("[data-heat]").forEach(h => heatChart(h, D, h.dataset.heat));
  }
  return { render, draw };
})();

// ============================================================ REPORT
const QA = [
  ["What is the range (minimum / maximum)?", `Minimum: about 0.5 m from a node (closer than 0.25 m is rejected: the plane-wave model breaks down and the bearing changes too fast). Maximum measured: the source was tracked 100 % of the time at every test point out to 3.6 m from the centre of the triangle (about 5 m from the farthest node), so loudness was not the limit. Accuracy is: about 4–10 cm inside the triangle, under 15 cm to about 2 m from the centre, under 30 cm to about 2.8–3.6 m on three sides, and about 70 cm just behind node A. A louder source or a bigger triangle extends it.`],
  ["Can the source be at a different height (z)? Over what range?", `Yes, but the system only reports x and y. The three mics of a node lie in one flat plane, so a node measures horizontal direction only: a sound above or below the plane shortens every delay by cos(elevation), and SRP-PHAT searches elevations 0–50° so the horizontal bearing stays correct. Up and down give identical delays (mirror symmetry), so the height itself cannot be measured. Practical limit: elevation up to about 50° (at 2 m horizontal distance, about ±2.4 m), best within about ±30° (about ±1.1 m at 2 m).`],
  ["Why is the processing not done on the ESP32?", `The SRP-PHAT search alone is about 30 million floating-point operations per bearing (360 directions × 11 tilts × 3 pairs × ~316 frequency bins), about 180 MFLOP/s at 6 bearings per second. That is at or beyond the limit of the ESP32's 240 MHz single-precision FPU, which also has to run the I2S capture and USB link. The laptop also lets us record raw audio, calibrate, plot, and change algorithms without reflashing. GCC-PHAT alone would fit on an ESP32 (or an ESP32-S3 with its vector unit), which is the route to removing the laptops: the board would send only bearings over Wi-Fi.`],
  ["Is SRP-PHAT better than GCC-PHAT?", `In noise and echo, yes. GCC-PHAT decides each mic pair's delay separately and then fits a direction, so one pair picking a wrong peak drags the result. SRP-PHAT tests every direction against all pairs at once, so only geometrically consistent answers score high; it also searches elevation. It costs about 5× the CPU on the laptop (1.0 vs 0.2 ms per bearing). In the simulator benchmark both have a 0.6° median error with a loud source; at +3 dB signal-to-noise SRP's 95th-percentile error is 3.0° against GCC's 3.7°, so the gain shows in the bad cases (noise, echo near walls). The nodes use SRP as the main estimate with GCC as a check (combined); the Algorithms page compares them live.`],
  ["Why is white noise the best test sound?", `It has equal energy at every frequency in the 300–4000 Hz band, so every frequency bin contributes to the delay estimate and the correlation peak is sharp. It never repeats, so there is exactly one delay where the mics line up (a pure tone repeats every period and gives several equally good answers). It is continuous, so every 0.6 s analysis window has signal (a clap gives only a few frames; speech has gaps).`],
  ["How would this be used in real life?", `Locating gunshots or explosions in cities, finding leaks and faulty machines in factories by their sound, pointing a camera at whoever speaks in a meeting room, giving robots or drones a sense of where a sound comes from, monitoring wildlife calls, finding people calling for help in search and rescue, and security alarms that report where glass broke.`],
  ["Why do the mics need spacing, and how much?", `Direction comes from time differences, and the largest possible difference is spacing ÷ speed of sound. At 12 kHz one sample is 2.9 cm of sound path; with 13.65 cm the whole ±90° swing is only ±4.8 samples, and we resolve about 0.05–0.1 sample, which is about 1–2°. The angle error grows as 1/spacing: 5 cm would be about 3× worse (5°+), 3 cm about 5× worse. Wider spacing gives finer angles but (a) above c/(2·spacing) (1.3 kHz for 13.65 cm) the phase wraps and side lobes appear, which PHAT on broadband sound tolerates but noise exposes; (b) the mics hear less similar signals in a reverberant room; (c) the board gets big. A practical range is about 5–30 cm. Equal sides help: our short 8.1 cm pair is the weak one.`],
  ["How can the project scale, and how are nodes added?", `Each node is the same hardware and firmware. Add it to NODES in config.py (Mic1 position, heading, mic coordinates), copy secret.key, start it with --name D --send <fuse>, and run fuse with --nodes A,B,C,D. The fusion already accepts any number of nodes and drops outliers when 3 or more see the source. Each node sends about 8 small UDP messages per second, so a Wi-Fi network carries dozens. For a large area, tile it with triangles about 3 m apart so every point is inside one, and let each fix use the nearest nodes. Moving the DSP onto the boards (or a Raspberry Pi per node) removes the laptops.`],
  ["Would mics at different heights in one node help?", `For x and y tracking, no. For 3D, yes: if the mics are not all in one plane (for example a 4th mic raised above the other three, a tetrahedron), the delays differ for sounds above and below, so each node measures elevation as well as direction and two or more nodes can triangulate height (z). With only 3 mics a tilted plane still has an above/below mirror ambiguity, and the processing would need 3D mic coordinates and a 3D search grid.`],
];
PAGES.report = (() => {
  let R = null;
  const render = async () => {
    app.innerHTML = `<div class="report"><div class="page-head noprint"><div><h1>Project report</h1><p>Everything in one document: system, setup, accuracy, range, algorithms, security, answers and references. Use Print to save it as a PDF.</p></div>
      <div class="btns"><button class="btn primary" onclick="window.print()">Print / save PDF</button></div></div><div id="doc"><p class="muted">Collecting data…</p></div></div>`;
    try { R = await api("/api/report"); } catch (e) { $("#doc").innerHTML = `<div class="empty">${esc(e.message)}</div>`; return; }
    try { R.layouts = await api("/api/layouts"); } catch (e) { R.layouts = null; }
    build();
  };
  function build() {
    const c = R.config, dsp = c.dsp, runs = R.runs || [];
    // hardware runs first; simulator runs only if there is nothing else
    const live = runs.filter(r => r.config.mode === "live"), pool = live.length ? live : runs;
    const rangeRun = pool.find(r => rangeAnalysis(r).bounds.length);
    const insideRun = pool.find(r => r !== rangeRun && r.steps.filter(s => s.kind === "point").length >= 3) || pool.find(r => r !== rangeRun) || null;
    R.rangeRun = rangeRun;
    const sec = (id, t, body) => `<section id="${id}"><h2>${t}</h2>${body}</section>`;
    const A = R.algos && R.algos.algs;
    const algRows = A ? Object.keys(ALG).map(a => { const s = A[a].stats || {}; return [ALG[a].name, s.avail == null ? "–" : s.avail + " %", cm(s.spread, 1), cm(s.std, 1), cm(s.err_median, 1)]; }) : [];
    const anyAlg = A && Object.values(A).some(a => a.stats && a.stats.avail);
    $("#doc").innerHTML = `
      <h1>Acoustic source localisation with three microphone nodes</h1>
      <p class="muted">ESW project report · generated ${new Date(R.generated * 1000).toLocaleString()} · ${esc(c.mode)} session</p>
      <div class="card" style="margin-top:14px"><b>Contents</b><ol class="toc"><li><a href="#r-sum">Summary</a></li><li><a href="#r-sys">System</a></li><li><a href="#r-setup">Setup and calibration</a></li><li><a href="#r-acc">Accuracy</a></li><li><a href="#r-range">Range and boundary</a></li><li><a href="#r-layout">Node layout</a></li><li><a href="#r-cause">Error causes</a></li><li><a href="#r-alg">Algorithms</a></li><li><a href="#r-sec">Security</a></li><li><a href="#r-qa">Questions and answers</a></li><li><a href="#r-lim">Limitations and next steps</a></li><li><a href="#r-ref">References</a></li></ol></div>
      ${sec("r-sum", "1. Summary", summaryHtml(insideRun, rangeRun))}
      ${sec("r-sys", "2. System", `${archSvg()}
        <p>Each node is an ESP32 with three INMP441 MEMS microphones sampled together at ${dsp.fs / 1000} kHz and streamed over USB (${dsp.baud.toLocaleString()} baud) to a laptop. The laptop computes the direction of the sound (${esc(dsp.method)}: SRP-PHAT with a GCC-PHAT check) every ${dsp.update_s} s from a ${dsp.window_s} s window of ${dsp.frame}-sample FFT frames (${dsp.fmin}–${dsp.fmax} Hz). Bearings go over Wi-Fi as signed UDP messages to the fusion laptop, which triangulates them and tracks the source with a Kalman filter. This website shows everything live.</p>
        <div class="tbl-wrap">${tbl(["Setting", "Value"], c.settings)}</div>`)}
      ${sec("r-setup", "3. Setup and calibration", `<div class="tbl-wrap">${tbl(["Node", "Mic1 position (m)", "Heading", "Array centre (m)", "Mic spacing (cm)", "Calibration (samples)"], c.names.map(n => {
        const d = c.nodes[n], m = d.mics_local || [], sp = m.length === 3 ? [[0, 1], [1, 2], [0, 2]].map(([i, j]) => (100 * Math.hypot(m[i][0] - m[j][0], m[i][1] - m[j][1])).toFixed(1)).join(" / ") : "–";
        const cal = (R.node_cal && R.node_cal[n]) || d.cal; return [n, `(${fmt(d.pos[0], 2)}, ${fmt(d.pos[1], 2)})`, fmt(d.heading, 0) + "°", `(${fmt(d.origin[0], 2)}, ${fmt(d.origin[1], 2)})`, sp, (cal || []).map(v => fmt(v, 2)).join(", ")];
      }))}</div><p class="note">Bearings are measured from the array centre (mean of the three mic holes); 0° is the Mic1 → Mic2 direction. Each ESP32 boot can shift Mic2/Mic3 by one whole sample, so every node is calibrated at start-up with <code>--calib 90 --int-cal --run</code> (whole-sample offsets).</p>`)}
      ${sec("r-acc", "4. Accuracy", runs.length ? runs.filter(r => r === insideRun || r === rangeRun).map(r => runSection(r)).join("") : `<p class="muted">No saved tests yet.</p>`)}
      ${sec("r-range", "5. Range and boundary", rangeRun ? `<div class="card"><div id="rr"></div><div class="chart" id="rrc"></div><div id="rrb"></div></div>` : `<p class="muted">No range test (points going outward, e.g. plan_range.txt) has been saved yet.</p>`)}
      ${sec("r-layout", "6. Node layout (simulated)", R.layouts ? `${layoutNote(R.layouts)}<div class="section">${layoutTable(R.layouts)}</div>
        <div class="heat-scale section"><span>0 cm</span><span class="bar"></span><span>50 cm or more</span><span class="none" style="margin-left:12px"></span><span>no reliable fix (hatched)</span></div>
        <div class="heat-grid section">${R.layouts.results.map(r => `<div class="card"><div class="small"><b>${esc(r.layout)}</b> · ${esc(r.text)}</div><div class="chart" data-heat="${esc(r.layout)}"></div></div>`).join("")}</div>
        ${LAYOUT_WHY.map(([a, b]) => `<p><b>${esc(a)}</b> ${esc(b)}</p>`).join("")}` : `<p class="muted">Run <code>uv run layouts.py simulate</code> to add the layout study.</p>`)}
      ${sec("r-cause", "7. Why is there error?", [insideRun, rangeRun].filter(Boolean).map(r => `<h3>${esc(r.label && r.label !== "default" ? r.label : r.id)}</h3>${causeHtml(r.causes)}`).join("") + `<p class="note">${CAUSE_NOTE}</p>`)}
      ${sec("r-alg", "8. Algorithms", `${Object.keys(ALG).map(a => `<p><b>${ALG[a].name}.</b> ${esc(ALG_TEXT[a][1])} <i>${esc(ALG_TEXT[a][2])}</i></p>`).join("")}
        ${anyAlg ? `<h3>Live comparison (last 10 s of this session)</h3>${tbl(["Method", "Available", "Spread", "1σ", "Median error"], algRows)}<p class="note">Error needs a known source position (fuse --truth). Spread is only meaningful with a still source.</p>` : `<p class="note">Live algorithm statistics appear here while nodes are sending.</p>`}`)}
      ${sec("r-sec", "9. Security", `<p>Network: <b>${esc(c.security.signing)}</b>.</p><ul>
        <li>Every node → fuse message carries an HMAC-SHA256 tag made with a shared key (secret.key, same file on every laptop). Forged or altered bearings are rejected.</li>
        <li>Every message carries a time-based nonce; repeated, old (over ${c.security.skew_s} s) or out-of-window messages are rejected, so recorded traffic cannot be replayed.</li>
        <li>At most ${c.security.rate_limit} datagrams per second per IP address are processed; message size and every field are validated.</li>
        <li>The dashboard answers other machines only with a token in the link; POST requests must be same-origin JSON; responses carry Content-Security-Policy, X-Frame-Options, nosniff and no-referrer headers; only whitelisted files can be read.</li>
        <li>Not provided: encryption (bearings are not secret) and per-node keys (one shared key).</li></ul>`)}
      ${sec("r-qa", "10. Questions and answers", `<dl class="qa">${QA.map(([q, a]) => `<dt>${esc(q)}</dt><dd>${esc(a)}</dd>`).join("")}</dl>`)}
      ${sec("r-lim", "11. Limitations and next steps", `<ul>
        <li>Two dimensions only; height needs a non-planar mic array (see 10).</li>
        <li>Accuracy falls quickly outside the node triangle (shallow crossing angles); behind a node is the weakest area.</li>
        <li>Each test point is one 15 s recording in one session; repeat runs would give confidence intervals.</li>
        <li>True positions come from floor tiles (±1–2 cm).</li>
        <li>The Mic2/Mic3 one-sample offset after each ESP32 boot is handled by calibrating at start-up; the firmware fix is not yet verified on hardware.</li>
        <li>Next: GCC-PHAT on the ESP32 to remove the laptops; a 4th node; a 4th raised mic for height.</li></ul>`)}
      ${sec("r-ref", "12. References", `<p class="note">Full list with links and how each was used: <code>Resources/references.txt</code> in the repository.</p><ol class="small">
        <li>C. H. Knapp, G. C. Carter, “The generalized correlation method for estimation of time delay,” IEEE Trans. ASSP 24(4), 1976 (GCC-PHAT).</li>
        <li>J. H. DiBiase, “A high-accuracy, low-latency technique for talker localization in reverberant environments using microphone arrays,” PhD thesis, Brown University, 2000 (SRP-PHAT).</li>
        <li>M. Brandstein, D. Ward (eds.), <i>Microphone Arrays</i>, Springer, 2001.</li>
        <li>R. E. Kalman, “A new approach to linear filtering and prediction problems,” J. Basic Eng. 82(1), 1960.</li>
        <li>Y. Bar-Shalom, X. R. Li, T. Kirubarajan, <i>Estimation with Applications to Tracking and Navigation</i>, Wiley, 2001.</li>
        <li>J. B. Allen, D. A. Berkley, “Image method for efficiently simulating small-room acoustics,” JASA 65(4), 1979 (simulator).</li>
        <li>D. L. Mills, “Internet time synchronization: the Network Time Protocol,” IEEE Trans. Commun. 39(10), 1991 (clock sync).</li>
        <li>H. Krawczyk, M. Bellare, R. Canetti, “HMAC: Keyed-Hashing for Message Authentication,” RFC 2104, 1997.</li>
        <li>TDK InvenSense INMP441 datasheet; Espressif ESP32 Technical Reference Manual (I2S).</li></ol>`)}`;
    draw();
  }
  const tbl = (h, rows) => `<table class="t"><thead><tr>${h.map(x => `<th>${esc(x)}</th>`).join("")}</tr></thead><tbody>${rows.map(r => `<tr>${r.map(x => `<td>${esc(x)}</td>`).join("")}</tr>`).join("")}</tbody></table>`;
  function summaryHtml(ins, rng) {
    const o = (ins && ins.overall) || {};
    const ra = rng ? rangeAnalysis(rng) : null;
    const reach = ra && ra.bounds.filter(b => b.last).map(b => b.last.d);
    return `<div class="kpis">${[
      [cm(o.static_median), "median position error", ins ? "inside test, " + (o.n_points || 0) + " points" : "no test"],
      [cm(o.static_p95), "95 % of samples within", ""],
      [o.walk_cross_rmse != null ? cm(o.walk_cross_rmse) : "–", "moving source: off the path", "RMS"],
      [reach && reach.length ? `${fmt(Math.min(...reach), 1)}–${fmt(Math.max(...reach), 1)} m` : "–", "range for < 30 cm error", "from the triangle centre"],
      [`${R.config.names.length}`, "nodes", "3 mics each"],
    ].map(k => `<div class="kpi"><div class="v">${k[0]}</div><div class="l">${k[1]}</div><div class="s">${k[2]}</div></div>`).join("")}</div>
      <p>Three nodes, each an ESP32 with three microphones, estimate the direction of a sound; a fusion laptop triangulates the directions and tracks the source. ${ins ? `In the test inside the node triangle the median position error was <b>${cm(o.static_median)}</b> with about ${cm(o.mean_spread)} of jitter.` : ""} ${ra && ra.bounds.length ? `Outside the triangle the error stays under 30 cm up to ${ra.bounds.map(b => `${b.last ? fmt(b.last.d, 1) + " m" : "<0.9 m"} (${esc(b.group)})`).join(", ")} from the centre; the source was tracked at every point tested.` : ""}</p>`;
  }
  function runSection(r) {
    const o = r.overall, pts = r.steps.filter(s => s.kind === "point");
    return `<h3>${esc(r.label && r.label !== "default" ? r.label : r.id)} <span class="muted small">${when(r.started)}${r.skip.length ? " · left out: " + esc(r.skip.join(", ")) : ""}</span></h3>
      <div class="card"><div class="chart" data-rmap="${esc(r.id)}"></div></div>
      <div class="tbl-wrap section" style="margin-top:10px">${tbl(["Point", "True (m)", "Estimate (m)", "Bias", "Jitter", "Median", "95 %", "Tracked"], pts.map(p => [p.name, `(${fmt(p.truth[0], 2)}, ${fmt(p.truth[1], 2)})`, p.n ? `(${fmt(p.mean[0], 2)}, ${fmt(p.mean[1], 2)})` : "no track", cm(p.bias), cm(p.spread), cm(p.median), cm(p.p95), fmt(p.tracked_pct, 0) + " %"]))}</div>
      <p class="note">Median ${cm(o.static_median)}, 95 % within ${cm(o.static_p95)}, average bias ${cm(o.mean_bias)}, jitter ${cm(o.mean_spread)}${o.walk_cross_rmse != null ? `; walks: ${cm(o.walk_cross_rmse)} RMS from the taped path` : ""}. Bearing error per node: ${Object.entries(r.bearing || {}).map(([n, b]) => `${esc(n)} ${sgn(b.mean)}° ± ${fmt(b.std, 1)}°`).join(", ")}.</p>`;
  }
  function draw() {
    if (!R || !$("#doc")) return;
    for (const host of $$("[data-rmap]")) {
      const r = R.runs.find(x => x.id === host.dataset.rmap); if (!r) continue;
      const pts = r.steps.filter(s => s.kind === "point");
      mapChart(host, { h: 360, pts: pts.flatMap(p => p.n ? [p.truth, p.mean] : [p.truth]), margin: 0.3, layers: (ctx, T) => {
        for (const p of pts) {
          const tx = T.x(p.truth[0]), ty = T.y(p.truth[1]);
          if (p.n) { ctx.strokeStyle = cssv("--text-2"); ctx.lineWidth = 1.3; ctx.beginPath(); ctx.moveTo(tx, ty); ctx.lineTo(T.x(p.mean[0]), T.y(p.mean[1])); ctx.stroke(); drawDot(ctx, T.x(p.mean[0]), T.y(p.mean[1]), 5, cssv("--alg-srp")); }
          drawPlus(ctx, tx, ty, 7, cssv("--text")); ctx.fillStyle = cssv("--text-2"); ctx.textAlign = "left"; ctx.textBaseline = "top"; ctx.fillText(p.name, tx + 6, ty + 3);
          T.hits.push({ x: tx, y: ty, r: 12, html: `<b>${esc(p.name)}</b> error ${cm(p.bias)}` });
        }
      } });
    }
    if (R.layouts) $$("#doc [data-heat]").forEach(h => heatChart(h, R.layouts, h.dataset.heat));
    const rr = R.rangeRun;
    if (rr && $("#rrc")) {
      const ra = rangeAnalysis(rr), groups = [...new Set(ra.pts.map(p => p.inside ? "inside" : p.group))];
      const gcol = g => g === "inside" ? cssv("--text-3") : cssv("--node-" + ((groups.filter(x => x !== "inside").indexOf(g)) % 6 + 1));
      $("#rr").innerHTML = legend(groups.map(g => ({ label: g === "inside" ? "inside the triangle" : "direction " + g, color: gcol(g) })));
      scatterChart($("#rrc"), { h: 270, xmin: 0, xlabel: "distance from the centre of the node triangle (m)", ylabel: "median error (cm)", xfmt: v => v.toFixed(1), yfmt: v => v.toFixed(0),
        hlines: [{ y: 30, label: "30 cm", color: cssv("--serious") }], lines: ra.bounds.map(b => ({ color: gcol(b.group), pts: b.all.map(p => [p.d, 100 * p.med]) })),
        pts: ra.pts.map(p => ({ x: p.d, y: 100 * p.med, color: gcol(p.inside ? "inside" : p.group), html: `<b>${esc(p.name)}</b> ${fmt(p.d, 2)} m · ${cm(p.med)}` })) });
      $("#rrb").innerHTML = `<p class="note">Test: ${esc(rr.label && rr.label !== "default" ? rr.label : rr.id)}. Boundary (median under 30 cm, tracked ≥ 80 %): ${ra.bounds.map(b => `${esc(b.group)} ${b.last ? fmt(b.last.d, 1) + " m" : "fails at the first point"}${b.fail ? "" : " (not reached)"}`).join(" · ")}. Error grows outside the triangle because the bearing lines cross at shallow angles, so a few degrees become tens of centimetres; the source was still detected at every point.</p>`;
    }
  }
  return { render, draw };
})();
function archSvg() {
  const box = (x, y, w, h, t, s) => `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="10" fill="var(--surface)" stroke="var(--border)"/><text x="${x + w / 2}" y="${y + 24}" text-anchor="middle" font-weight="650" fill="var(--text)" font-size="14">${t}</text><text x="${x + w / 2}" y="${y + 44}" text-anchor="middle" fill="var(--text-2)" font-size="12">${s}</text>`;
  const arrow = (x1, y1, x2, y2, t) => `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="var(--accent)" stroke-width="2" marker-end="url(#ah)"/><text x="${(x1 + x2) / 2}" y="${(y1 + y2) / 2 - 7}" text-anchor="middle" fill="var(--text-3)" font-size="11">${t}</text>`;
  return `<svg class="arch" viewBox="0 0 900 150" role="img" aria-label="System diagram"><defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="var(--accent)"/></marker></defs>
    ${box(10, 40, 170, 64, "3 × INMP441 + ESP32", "per node, 12 kHz I2S")}${arrow(180, 72, 245, 72, "USB 1 Mbaud")}
    ${box(245, 40, 190, 64, "Node laptop", "GCC / SRP-PHAT → bearing")}${arrow(435, 72, 505, 72, "Wi-Fi UDP, signed")}
    ${box(505, 40, 190, 64, "Fusion laptop", "triangulate + Kalman")}${arrow(695, 72, 750, 72, "HTTP")}
    ${box(750, 40, 140, 64, "This website", "live · test · report")}</svg>`;
}

// ============================================================ SYSTEM
PAGES.system = { render() {
  const c = CFG, s = c.security;
  app.innerHTML = `<div class="page-head"><div><h1>System</h1><p>Configuration of this session, security status and how to connect.</p></div></div>
    <div class="grid g2">
      <div class="card"><h3>Security</h3><dl class="kv" style="grid-template-columns:auto 1fr"><dt>Node messages</dt><dd style="text-align:left">${s.signed ? `<span class="badge good">signed</span> HMAC-SHA256, key id <code>${esc(s.key_id)}</code>` : `<span class="badge bad">unsigned</span> run <code>locate.py keygen</code>, copy secret.key to every laptop`}</dd>
        <dt>Replay window</dt><dd style="text-align:left">±${s.skew_s} s, each message accepted once</dd><dt>Flood limit</dt><dd style="text-align:left">${s.rate_limit} datagrams/s per IP</dd>
        <dt>Dashboard</dt><dd style="text-align:left">this laptop: open · other devices: token link</dd></dl>
        <p class="note" style="margin-top:8px">Link for other laptops / phones on the same Wi-Fi:<br><code style="word-break:break-all">${esc(s.remote_link)}</code></p></div>
      <div class="card"><h3>Signal processing</h3><div class="tbl-wrap"><table class="t"><tbody>${c.settings.map(r => `<tr><td>${esc(r[0])}</td><td class="wrap">${esc(r[1])}</td></tr>`).join("")}</tbody></table></div></div>
    </div>
    <div class="card section"><h3>Nodes</h3><div class="tbl-wrap"><table class="t"><thead><tr><th>Node</th><th>Mic1 (m)</th><th>Heading</th><th>Array centre (m)</th><th>Calibration</th><th>Calibrated</th></tr></thead><tbody>${c.names.map(n => { const d = c.nodes[n]; return `<tr><td><span class="swatch" style="background:${nodeColor(n)}"></span>${esc(n)}</td><td>(${fmt(d.pos[0], 2)}, ${fmt(d.pos[1], 2)})</td><td>${fmt(d.heading, 0)}°</td><td>(${fmt(d.origin[0], 2)}, ${fmt(d.origin[1], 2)})</td><td>${(d.cal || []).map(v => fmt(v, 2)).join(", ")}</td><td>${esc(d.cal_date || "–")}</td></tr>`; }).join("")}</tbody></table></div>
      <p class="note">Calibration here is this laptop's calib.json; the Nodes page shows the value each node is actually using.</p></div>
    <div class="card section"><h3>Downloads</h3><div class="btns"><a class="btn" href="/api/history.csv${TOKEN ? "?token=" + encodeURIComponent(TOKEN) : ""}">Session log (CSV)</a></div></div>`;
} };

// ============================================================ start
(async function init() {
  try { CFG = await api("/api/config"); }
  catch (e) { app.innerHTML = `<div class="empty">Cannot reach the fusion host: ${esc(e.message)}</div>`; return; }
  document.title = (CFG.title || "Sound source tracker");
  const mp = $("#modePill"); mp.textContent = CFG.mode === "live" ? "live hardware" : CFG.mode; mp.className = "pill " + (CFG.mode === "live" ? "ok" : "warn");
  const sp = $("#secPill"); sp.textContent = CFG.security.signed ? "signed" : "unsigned"; sp.className = "pill " + (CFG.security.signed ? "ok" : "warn");
  sp.title = CFG.security.signing;
  addEventListener("hashchange", route);
  route();
})();
})();
