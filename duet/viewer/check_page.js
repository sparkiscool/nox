// Checks the built page without a browser:
//  1. static: every field the new code reads exists in cfg and the data files (load view, legend range, domes)
//  2. runtime: the page's own inline script runs in node on three.js r128 (the version the page loads) with a small DOM
//     stub and a stub WebGL renderer; it clicks Load, picks parts, hovers, switches drones, and in Bumpers up close opens
//     every V2 bumper (Scout S2, Overseer OS1) whole, cut in half (wall, skins, the solid modifier, the honeycomb's lines on
//     the cut and its walls meshed in the page, the Overseer's plate) and with the hardware ghost. An old gyroid dome file
//     (law "gyroid") is still checked the old way.
// usage: node duet/viewer/check_page.js <site dir> <three.min.js>   (kept in the repo, 4 Dec)
"use strict";
const fs = require("fs"), path = require("path"), vm = require("vm");
const SITE = process.argv[2], THREE_JS = process.argv[3];
const page = fs.readFileSync(path.join(SITE, "index.html"), "utf8");
let fails = 0, oks = 0;
const ok = (c, msg) => { if (c) oks++; else { fails++; console.log("  FAIL " + msg); } };
const num = v => typeof v === "number" && isFinite(v);
const SPACING = 0.45 - 0.2 * (1 - Math.PI / 4);           // domecut.SPACING: the slicer's line spacing for a 0.45 line
const HEX_PARTS = ["whole", "half", "wall", "skin", "solid", "plate", "plate_half", "plate_cut"];
const isHex = dd => dd && dd.law === "hex";

// ---------------------------------------------------------------- 1. static fields
const cfg = JSON.parse(page.match(/<script type="application\/json" id="cfg">([\s\S]*?)<\/script>/)[1]);
for (const d of cfg.drones) {
  const L = d.load, D = d.domes;
  ok(L, d.k + " has load data");
  if (L) {
    ok(num(L.min) && num(L.max) && L.min > 0 && L.min < L.max, d.k + " load range min < max");
    ok(Array.isArray(L.cases) && L.cases.every(c => typeof c === "string" && c.length), d.k + " case names");
    const cOk = c => Number.isInteger(c) && c >= 0 && c < L.cases.length;
    ok(L.m.length > 0 && L.m.every(m => typeof m.n === "string" && num(m.u) && typeof m.k === "string" && cOk(m.c) && num(m.od) && m.e.length === 6 && m.e.every(num)), d.k + " rods: n u k c od e[6]");
    ok(Object.values(L.p).every(p => num(p.u) && typeof p.k === "string" && cOk(p.c) && (p.rp == null || num(p.rp))), d.k + " printed parts: u k c rp");
    ok(Object.values(L.d).every(p => num(p.u) && cOk(p.c) && num(p.s) && num(p.t) && num(p.f)), d.k + " domes: u c s t f");
    ok(L.most.length === 3 && L.least.length === 3 && L.most.concat(L.least).every(x => x.n && num(x.u) && cOk(x.c)), d.k + " most and least");
    ok(L.dw && num(L.dw.u) && cOk(L.dw.c), d.k + " hardest worked dome");
    const all = L.m.map(m => m.u).concat(Object.values(L.p).map(p => p.u), Object.values(L.d).map(p => p.u));
    ok(Math.abs(Math.min(...all) - L.min) < 1e-9 && Math.abs(Math.max(...all) - L.max) < 1e-9, d.k + " legend range equals the data's min and max");
    const mesh = JSON.parse(fs.readFileSync(path.join(SITE, d.v.duet.f.split("?")[0]), "utf8"));
    const names = new Set(mesh.parts.map(p => p.name));
    const lost = Object.keys(L.p).concat(Object.keys(L.d)).filter(n => !names.has(n));
    ok(lost.length === 0, d.k + " every loaded part is a drawn part (" + lost.join(", ") + ")");
    console.log(`  ${d.k}: load ${L.min} to ${L.max}, ${L.m.length} rods, ${Object.keys(L.p).length} printed parts, ${Object.keys(L.d).length} domes, ${L.cases.length} cases`);
  }
  ok(D, d.k + " has bumpers up close data (no domes_none)");
  if (D) {
    ok(D.order.length > 0 && D.order.every(k => D.items[k]), d.k + " every dome has a panel entry");
    ok(D.order.every(k => { const it = D.items[k]; return it.name && it.node && Array.isArray(it.rows) && it.rows.length >= 5 && it.rows.every(r => r.length === 2 && typeof r[0] === "string" && typeof r[1] === "string" && r[1].length) && (it.u == null || num(it.u)); }), d.k + " dome rows: label and text, u");
    ok(typeof D.lede === "string" && D.lede.length && typeof D.tag === "string", d.k + " domes lede and tag");
    ok(typeof D.ans === "string" && /^Not hollow\./.test(D.ans) && /model of what the slicer lays down/.test(D.ans) &&
       (D.law === "hex" ? /TPU 95A, one wall, a honeycomb inside at \d+ %/.test(D.ans) && /solid round the screw/.test(D.ans) && !/gyroid/.test(D.ans)
                        : /gyroid/.test(D.ans) && /\d wall/.test(D.ans) && /top and \d bottom layers/.test(D.ans)), d.k + " the answer line: " + D.ans);
    ok((D.missing || []).length === 0, d.k + " no dome missing");
    const files = {};
    for (const k of D.order) {
      const it = D.items[k];
      ok(typeof it.f === "string" && (it.mx === 1 || it.mx === -1) && num(it.b), d.k + " dome " + k + ": f mx b");
      const fp = path.join(SITE, String(it.f).split("?")[0]);
      if (!fs.existsSync(fp)) { ok(false, d.k + " dome " + k + ": file " + it.f); continue; }
      const dd = files[fp] || (files[fp] = JSON.parse(fs.readFileSync(fp, "utf8")));
      ok(dd.keys.includes(k), d.k + " dome " + k + " is in its file's keys");
      const pr = it.rows.find(r => r[0] === "Prints as");
      ok(pr && pr[1].includes((isHex(dd) ? "honeycomb " : "gyroid ") + Math.round(dd.fill * 100) + " %") && pr[1].includes(dd.walls + " wall"), d.k + " dome " + k + " Prints as row matches its file's fill and walls: " + (pr && pr[1]));
      if (isHex(dd)) {
        ok(dd.g === (k[0] === "T" ? "top" : "foot"), d.k + " " + k + " draws its ring's print file (" + dd.g + ")");
        ok(["Form", "Mass", "Proud", "Held by"].every(l => it.rows.some(r => r[0] === l)) && it.rows.some(r => /^(Stroke used|Stroke)$/.test(r[0])), d.k + " " + k + ": form, mass, proud, held by, stroke rows");
        const held = it.rows.find(r => r[0] === "Held by")[1];
        ok(d.k === "scout" ? /One M3 x 8 .*M3 x 12 x 1 washer .*Ruthex M3 insert/.test(held) : /Two M3 x 12 .*captured plate .*two Ruthex M3 inserts/.test(held), d.k + " " + k + " held by: " + held);
        ok(it.rows.every(r => !/\u2014/.test(r[1])) && it.rows.filter(r => /\d/.test(r[1])).every(r => /[( ,](E|C|F|M)\)/.test(r[1])), d.k + " " + k + ": every row with a number is tagged");
      }
    }
    for (const [fp, dd] of Object.entries(files)) {
      const nm = path.basename(fp), P = dd.parts || {}, sp = dd.sparse || {};
      const meshOk = p => P[p] && P[p].mn.length === 3 && P[p].sp.length === 3 && P[p].p && P[p].i && (P[p].it === 16 || P[p].it === 32) && P[p].nt > 0;
      if (isHex(dd)) {
        const want = ["whole", "half", "wall", "skin", "solid"].concat(dd.plate ? ["plate", "plate_half", "plate_cut"] : []);
        ok(want.every(meshOk) && Object.keys(P).every(p => HEX_PARTS.includes(p)), nm + ": " + want.join(" ") + " meshes");
        ok(dd.plate === (d.k === "overseer"), nm + ": the plate is drawn on the Overseer only");
        ok(sp.law === "hex" && num(sp.lh) && num(sp.w) && num(sp.q) && num(sp.ang) && sp.bb.length === 3 && Array.isArray(sp.L) && sp.L.length === dd.layers && sp.L.some(l => l.length)
           && Array.isArray(sp.Z) && sp.Z.length === sp.L.length && sp.Z.every((z, i) => z.length === sp.L[i].length && z.every(j => j >= 0 && j < sp.zones.length)), nm + ": sparse law hex, lh w q ang bb, loops and zones per layer");
        ok(sp.zones.length >= 1 && sp.zones.every(z => num(z.rho) && Math.abs(z.D - 2 * SPACING / z.rho) < 0.01 && z.o.length === 2) && dd.fill === sp.zones[0].rho && Math.abs(dd.cell - sp.zones[0].D) < 0.01,
           nm + ": each zone's cell D = 2 x line spacing / density (" + sp.zones.map(z => Math.round(z.rho * 100) + " %: " + z.D.toFixed(2) + " mm").join(", ") + ")");
        ok(Array.isArray(dd.hw) && dd.hw.length >= 4 && dd.hw.every(h => h.length === 7 && h.slice(0, 6).every(num) && h[3] > h[2] && /^(steel|brass)$/.test(h[6])) && num(dd.top) && num(dd.r), nm + ": hardware, top, r");
        ok(["wall", "skin", "solid", "infill"].every(k => num(dd.cut_mm2[k]) && dd.cut_mm2[k] > 0) && num(dd.sparse_mm2), nm + ": cut areas wall skin solid infill");
        dd.zones_mm2.forEach((z, j) => { const r = z.infill / z.sparse, w = 2 * sp.w / sp.zones[j].D;
          ok(z.sparse > 1 && Math.abs(r - w) < 0.06, nm + ` zone ${j}: honeycomb lines cover ${(r * 100).toFixed(1)} % of its sparse cut, walls ${(w * 100).toFixed(1)} % of the plane`); });
        continue;
      }
      ok(["whole", "half", "wall", "skin"].every(meshOk), nm + ": whole half wall skin meshes");
      ok(Object.keys(P).every(p => ["whole", "half", "wall", "skin"].includes(p)) && !("rods" in dd) && !("screws" in dd), nm + ": the dome alone (no node, cage or rod meshes)");
      ok(num(sp.lh) && num(sp.w) && num(sp.s) && num(sp.q) && sp.bb.length === 3 && Array.isArray(sp.L) && sp.L.length === dd.layers && sp.L.some(l => l.length), nm + ": sparse lh w s q bb, a loop list per layer");
      ok(num(dd.fill) && dd.fill > 0 && dd.fill < 1 && Number.isInteger(dd.walls) && dd.walls >= 1 && num(dd.cell) && Math.abs(dd.cell - 2 * Math.PI * sp.s) < 0.01, nm + ": fill walls, cell = 2 pi s");
      ok(["wd", "wt", "hd", "hh", "sl", "il", "id"].every(k => num(dd.screw[k]) && dd.screw[k] > 0) && num(dd.zs) && num(dd.top) && num(dd.r), nm + ": screw sizes, seat, top, r");
      ok(dd.cut_mm2 && ["wall", "skin", "infill"].every(k => num(dd.cut_mm2[k]) && dd.cut_mm2[k] > 0) && num(dd.sparse_mm2), nm + ": cut areas");
      const r = dd.cut_mm2.infill / dd.sparse_mm2;
      ok(Math.abs(r - dd.fill) < 0.06, nm + `: infill lines cover ${(r * 100).toFixed(1)} % of the sparse cut at ${dd.fill * 100} %`);
    }
    const kb = Object.keys(files).reduce((a, f) => a + fs.statSync(f).size, 0) / 1024;
    console.log(`  ${d.k}: ${D.order.length} bumpers (${D.order.join(" ")}) in ${Object.keys(files).length} files, ${kb.toFixed(0)} KB`);
  }
}

// nodes up close (4 Dec): every data/node_*.json the page names exists, its packed meshes decode to whole triangles, its rods are
// [x0 y0 z0 x1 y1 z1 r]
for (const src of new Set([...page.matchAll(/data-src="(data\/node_[^"]+)"/g)].map(m => m[1]))) {
  const fp = path.join(SITE, src);
  ok(fs.existsSync(fp), "node view file " + src + " exists");
  if (!fs.existsSync(fp)) continue;
  const N = JSON.parse(fs.readFileSync(fp, "utf8"));
  for (const k of ["drawn", "grown"]) {
    const P = N.parts && N.parts[k];
    ok(P && Buffer.from(P.p, "base64").length === P.nv * 6 && Buffer.from(P.i, "base64").length === P.nt * 3 * P.it / 8
       && P.mn.length === 3 && P.sp.length === 3 && P.sp.every(v => v > 0), src + " " + k + " mesh packs whole (" + (P ? P.nt : 0) + " tris)");
    if (P) {
      const ib = Buffer.from(P.i, "base64"), I = P.it === 16 ? new Uint16Array(ib.buffer, ib.byteOffset, ib.length / 2) : new Uint32Array(ib.buffer, ib.byteOffset, ib.length / 4);
      ok(I.every(v => v < P.nv), src + " " + k + " indices in range");
    }
  }
  ok(Array.isArray(N.rods) && N.rods.length > 0 && N.rods.every(r => r.length === 7 && r.every(num) && r[6] > 0), src + " rods (" + (N.rods || []).length + ")");
  ok(!N.mark || (N.mark.at && N.mark.at.length === 3 && N.mark.at.every(num)), src + " thin-wall mark");
}

// ---------------------------------------------------------------- 2. run the page's script
class El {
  constructor(tag, id) { this.tagName = tag; this.id = id || ""; this.children = []; this.attrs = {}; this.style = {}; this.listeners = {};
    this.hidden = false; this.className = ""; this._t = ""; this.parentNode = null; this.clientWidth = 800; this.clientHeight = 600;
    this.offsetWidth = 120; this.offsetHeight = 20; this.disabled = false; this.open = false; }
  get textContent() { return this._t + this.children.map(c => c.textContent).join(""); }
  set textContent(v) { this._t = String(v); this.children = []; }
  setAttribute(k, v) { this.attrs[k] = String(v); } getAttribute(k) { return k in this.attrs ? this.attrs[k] : null; }
  addEventListener(t, f) { (this.listeners[t] = this.listeners[t] || []).push(f); } removeEventListener() {}
  appendChild(c) { c.parentNode = this; this.children.push(c); return c; }
  insertBefore(c) { c.parentNode = this; this.children.unshift(c); return c; }
  querySelectorAll(sel) { const out = []; const w = n => n.children.forEach(c => { if (c.tagName === sel) out.push(c); w(c); }); w(this); return out; }
  querySelector(sel) { let hit = null; const w = n => n.children.forEach(c => { if (!hit && sel[0] === "." && (" " + c.className + " ").includes(" " + sel.slice(1) + " ")) hit = c; if (!hit) w(c); }); w(this); return hit; }
  closest(sel) { let n = this; while (n) { if (n.tagName === sel) return n; n = n.parentNode; } return null; }
  getBoundingClientRect() { return {left: 0, top: 0, width: 800, height: 600}; }
  getContext() { return {createRadialGradient: () => ({addColorStop() {}}), fillRect() {}, fillStyle: ""}; }
  scrollIntoView() {}
  fire(t, ev) { (this.listeners[t] || []).forEach(f => f(Object.assign({target: this, preventDefault() {}}, ev || {}))); }
}
const byId = {};
const get = id => byId[id] || (byId[id] = new El("div", id));
// the button groups, as the page writes them
for (const m of page.matchAll(/<div class="(?:seg|chips)[^"]*"[^>]*id="([^"]+)">([\s\S]*?)<\/div>/g)) {
  const box = get(m[1]);
  for (const b of m[2].matchAll(/<button([^>]*)>/g)) {
    const el = new El("button"); for (const a of b[1].matchAll(/([\w-]+)="([^"]*)"/g)) el.attrs[a[1]] = a[2];
    if (el.attrs.id) { el.id = el.attrs.id; byId[el.id] = el; } box.appendChild(el);
  }
}
["lbar", "dlbar"].forEach(id => new El("div").appendChild(get(id)));
get("cfg")._t = page.match(/<script type="application\/json" id="cfg">([\s\S]*?)<\/script>/)[1];
for (const m of page.matchAll(/<(\w+)[^>]*\bid="([^"]+)"[^>]*\bhidden\b[^>]*>/g)) get(m[2]).hidden = true;   // hidden as written
// nodes up close: each <figure class="nodev"> as the page writes it (the stage, its still picture and its message)
const nodeViews = [...page.matchAll(/<figure class="nodev" data-src="([^"]+)"/g)].map(m => {
  const fig = new El("figure"); fig.className = "nodev"; fig.attrs["data-src"] = m[1];
  const st = fig.appendChild(new El("div")); st.className = "nodestage";
  st.appendChild(new El("img")).className = "nodeposter"; st.appendChild(new El("p")).className = "nodemsg";
  return fig;
});
// the Conquest side bumper's press view (5 Dec): each <figure class="pressv">
const pressViews = [...page.matchAll(/<figure class="pressv" data-src="([^"]+)"/g)].map(m => {
  const fig = new El("figure"); fig.className = "pressv"; fig.attrs["data-src"] = m[1].replace(/&amp;/g, "&");
  const st = fig.appendChild(new El("div")); st.className = "nodestage pressstage"; st.appendChild(new El("p")).className = "nodemsg";
  return fig;
});
if (nodeViews.length > 1) { const st = nodeViews[1].children[0]; st.clientWidth = 390; st.clientHeight = 700; }   // the second as on a phone
const consoleErrors = [];
const rafQ = [];
let fakeNow = 0;
const sandbox = {
  console: {log() {}, warn() {}, error: (...a) => consoleErrors.push(a.join(" "))},
  document: {getElementById: get, createElement: t => new El(t), addEventListener() {}, querySelectorAll: sel => sel === ".nodev" ? nodeViews : sel === ".pressv" ? pressViews : []},
  location: {hash: ""}, setTimeout, clearTimeout, Promise, Math, JSON, Object, Array, Number, String, Uint8Array, Uint16Array,
  Uint32Array, Int16Array, Float32Array, TextDecoder, atob, parseInt, isFinite, decodeURIComponent, Error, Date,
  performance: {now: () => performance.now() + fakeNow},
  requestAnimationFrame: f => { rafQ.push(f); return rafQ.length; },
  ResizeObserver: class { constructor(f) { this.f = f; } observe() {} },
  IntersectionObserver: class { constructor(f) { this.f = f; } observe() { setTimeout(() => this.f([{isIntersecting: true}]), 0); } disconnect() {} },
  matchMedia: () => ({matches: false}),
  addEventListener() {},
  fetch: u => { const f = path.join(SITE, u.split("?")[0]); if (!fs.existsSync(f)) return Promise.resolve({ok: false, status: 404});
    const t = fs.readFileSync(f, "utf8"); return Promise.resolve({ok: true, status: 200, body: null, text: () => Promise.resolve(t), json: () => Promise.resolve(JSON.parse(t))}); },
  devicePixelRatio: 1,
};
sandbox.window = sandbox; sandbox.self = sandbox; sandbox.globalThis = sandbox;
vm.createContext(sandbox);
vm.runInContext(fs.readFileSync(THREE_JS, "utf8"), sandbox);
const THREE = sandbox.THREE;
let renders = 0;
THREE.WebGLRenderer = function () { this.domElement = new El("canvas"); this.domElement.__r = this; this.setPixelRatio = () => {}; this.setClearColor = () => {}; this.setSize = () => {};
  this.render = (s, c) => { s.updateMatrixWorld(); c.updateMatrixWorld(); renders++; this.last = s; this.cam = c; }; };
THREE.OrbitControls = function (cam) { this.target = new THREE.Vector3(); this.addEventListener = () => {};
  this.update = () => { cam.lookAt(this.target); cam.updateMatrixWorld(); return false; }; };
const script = page.match(/<script>([\s\S]*?)<\/script>/)[1];
const wait = ms => new Promise(r => setTimeout(r, ms));
function frames(n, jump) { for (let i = 0; i < n; i++) { if (jump) fakeNow += jump; const q = rafQ.splice(0); q.forEach(f => f(performance.now() + fakeNow)); } }
const btn = (box, attr, val) => get(box).querySelectorAll("button").find(b => b.attrs[attr] === val);

(async () => {
  try { vm.runInContext(script, sandbox, {filename: "index.html inline script"}); } catch (e) { ok(false, "inline script threw: " + e.stack); }
  for (let i = 0; i < 60 && !/Grid 50 mm/.test(get("hint").textContent + "") || i < 5; i++) { await wait(100); frames(1); }
  await wait(1500); frames(3);
  ok(get("load").hidden === true, "Scout meshes loaded (" + get("ltxt").textContent + ")");
  // parts view: tap the middle
  get("canvas"); const canv = get("stage").children.find(c => c.tagName === "canvas");
  ok(!!canv, "renderer canvas in the stage");
  const tap = (el, x, y) => { el.fire("pointerdown", {clientX: x, clientY: y}); el.fire("pointerup", {clientX: x, clientY: y}); };
  tap(canv, 400, 300);
  ok(get("card").hidden === false && get("cname").textContent.length > 0, "parts view: a tap opens a part card (" + get("cname").textContent + ")");
  // zoom and pan (Spark 6 Dec: they crawled after zooming in): 80 wheel steps in toward the cursor keep a steady step, a double-click puts the view back
  { const st = get("stage"), cam = () => canv.__r.cam; frames(1);
    const home = cam().position.clone(), steps = [];
    for (let i = 0; i < 80; i++) { const p0 = cam().position.clone(); st.fire("wheel", {deltaY: -100, deltaMode: 0, clientX: 430, clientY: 280, stopPropagation() {}}); frames(1); steps.push(cam().position.distanceTo(p0)); }
    const last = steps.slice(-10), lo = Math.min(...last), hi = Math.max(...last);
    ok(lo > 0 && lo / hi > 0.95 && steps.every(x => x > 0), "zoom: 80 wheel steps in, the last ten steady (" + lo.toFixed(2) + " to " + hi.toFixed(2) + " mm a step)");
    canv.fire("dblclick", {}); frames(2);
    ok(cam().position.distanceTo(home) < 1, "zoom: a double-click puts the view back (" + cam().position.distanceTo(home).toFixed(2) + " mm off)"); }
  // Load view
  get("segView").fire("click", {target: btn("segView", "data-m", "load")});
  frames(2);
  ok(get("lgLoad").hidden === false && get("lg-du").hidden === true, "Load view: its legend replaces the version legend");
  { const mx = cfg.drones[0].load.max, mn = cfg.drones[0].load.min, want = (mn < 1 && mx > 1) ? 3 : 2;
    ok(get("rampax").children.length === want, "Scout scale: least and most labels" + (want === 3 ? " and the 1.0 tick" : " (no 1.0 tick)") + ", range " + mn + " to " + mx); }
  ok(/^Most loaded rods: \S+ [\d.]+/.test(get("lgMost").textContent), "most loaded line: " + get("lgMost").textContent);
  ok(/^Least loaded rods:/.test(get("lgLeast").textContent), "least loaded line: " + get("lgLeast").textContent);
  ok(/Hardest worked dome: dome \S+, \d+ %/.test(get("lgDome").textContent), "dome line: " + get("lgDome").textContent);
  ok(byId["v-current"].disabled === true && !byId["v-both"], "Load view: V2 only, no Both button (versions only, Spark 5 Dec)");
  const scene = () => canv.__r;
  // find a pixel that hits a loaded part: scan a grid
  let got = null;
  for (let y = 120; y <= 480 && !got; y += 30) for (let x = 160; x <= 640 && !got; x += 30) {
    tap(canv, x, y);
    if (!get("card").hidden && /, load$/.test(get("cver").textContent)) got = [x, y, get("cname").textContent];
  }
  ok(!!got, "Load view: a tap on a loaded part opens its load card" + (got ? " (" + got[2] + ")" : ""));
  if (got) {
    const rows = get("cdl").children.map(c => c.textContent);
    ok(rows[0] === "Load" && /of its (limit|crush stroke)/.test(rows[1]) && rows.includes("Worst case") && rows.includes("Check"), "load card rows: " + rows.slice(0, 6).join(" | "));
    canv.fire("pointermove", {pointerType: "mouse", clientX: got[0], clientY: got[1], buttons: 0}); frames(1);
    ok(get("tip").hidden === false && /: .*(limit|stroke)/.test(get("tip").textContent), "hover readout: " + get("tip").textContent);
  }
  // a rod: aim the ray at a rod's midpoint through the camera the page uses
  get("segView").fire("click", {target: btn("segView", "data-m", "parts")}); frames(1);
  ok(get("lgLoad").hidden === true && get("lg-du").hidden === false && get("tip").hidden === true, "back to the parts view");
  // Overseer
  get("segDrone").fire("click", {target: byId["d-overseer"]});
  for (let i = 0; i < 40; i++) { await wait(100); frames(1); }
  ok(get("load").hidden === true, "Overseer meshes loaded (" + get("ltxt").textContent + ")");
  get("segView").fire("click", {target: btn("segView", "data-m", "load")}); frames(2);
  const ax = get("rampax").children.map(c => c.textContent + "@" + (c.style.left || "r" + c.style.right));
  ok(ax.length === 3 && ax.some(t => /^1\.0 fails@\d/.test(t)), "Overseer scale has a 1.0 tick: " + ax.join(", "));
  let hits = 0, rods = 0;
  for (let y = 100; y <= 500; y += 25) for (let x = 120; x <= 680; x += 25) {
    tap(canv, x, y);
    if (!get("card").hidden && /, load$/.test(get("cver").textContent)) { hits++; if (/^rod /.test(get("cname").textContent)) rods++; }
  }
  ok(hits > 0 && rods > 0, `Overseer load view: ${hits} taps on loaded parts, ${rods} on rods`);
  get("segView").fire("click", {target: btn("segView", "data-m", "parts")}); frames(1);

  // domes up close: the dome alone, whole, cut in half and with the screw ghost
  for (let i = 0; i < 30; i++) { await wait(100); frames(1); }
  const dcanv = get("dstage").children.find(c => c.tagName === "canvas");
  ok(!!dcanv && !!dcanv.__r && get("dload").hidden === true, "domes viewer started and loaded (" + get("dltxt").textContent + ")");
  const settle = async () => { for (let i = 0; i < 6; i++) { await wait(15); frames(1, 400); } };
  const shown = () => {                                   // the meshes the dome viewer draws now, by part
    const sc = dcanv.__r.last, out = {}, stray = [];
    sc.traverse(o => {
      if (!o.isMesh) return;
      let v = true; for (let n = o; n; n = n.parent) if (!n.visible) { v = false; break; }
      if (!v) return;
      const p = o.userData && o.userData.part; if (!p) { stray.push(o.type); return; }
      (out[p] = out[p] || []).push(o);
    });
    return {out, stray};
  };
  const tris = m => (m.geometry.index ? m.geometry.index.count : m.geometry.attributes.position.count) / 3;
  const area = m => {                                     // a mesh's area, mm2
    const P = m.geometry.attributes.position.array, I = m.geometry.index ? m.geometry.index.array : null, n = I ? I.length : P.length / 3;
    let a = 0;
    for (let f = 0; f < n; f += 3) {
      const ia = (I ? I[f] : f) * 3, ib = (I ? I[f + 1] : f + 1) * 3, ic = (I ? I[f + 2] : f + 2) * 3;
      const ux = P[ib] - P[ia], uy = P[ib + 1] - P[ia + 1], uz = P[ib + 2] - P[ia + 2], vx = P[ic] - P[ia], vy = P[ic + 1] - P[ia + 1], vz = P[ic + 2] - P[ia + 2];
      a += Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx) / 2;
    }
    return a;
  };
  const same = (a, b) => a.length === b.length && a.every(x => b.includes(x));
  const latLog = [];
  for (const drone of ["scout", "overseer"]) {
    get("segDD").fire("click", {target: btn("segDD", "data-d", drone)}); await settle();
    const DC = cfg.drones.find(d => d.k === drone), D = DC.domes;
    if (!D) { ok(false, drone + ": no bumpers in the viewer"); continue; }
    ok(get("dans").textContent === D.ans, drone + ": the answer by the viewer is this drone's line");
    const chips = get("dlist").querySelectorAll("button");
    ok(chips.length === D.order.length && D.order.every(k => /^[TB]\d+$/.test(k)) && chips.every((c, i) => c.attrs["data-k"] === D.order[i]), drone + ": a chip per bumper (" + chips.length + ": " + D.order.join(" ") + ")");
    // the feet always; tops only where the drone has them (Overseer V2: bottom bumpers only, Spark 5 Dec)
    const tops = (DC.domes.files || []).some(f => /top/.test(f.file || f.src || f.k || "")) || D.order.some(k => k[0] === "T");
    ok(D.order.some(k => k[0] === "B") && (drone !== "scout" || D.order.some(k => k[0] === "T")), drone + ": feet listed" + (tops ? ", tops too" : ", no tops"));
    ok(chips.filter(c => c.attrs["aria-pressed"] === "true").length === 1, drone + ": one dome picked on arrival");
    get("segDX").fire("click", {target: btn("segDX", "data-x", "0")}); get("segDS").fire("click", {target: btn("segDS", "data-s", "0")}); await settle();
    const seen = new Set();
    for (const c of chips) {
      const k = c.attrs["data-k"], it = D.items[k];
      get("dlist").fire("click", {target: c}); await settle();
      const dl = get("dinfo").children.find(e => e.tagName === "dl"), h3 = get("dinfo").children.find(e => e.tagName === "h3");
      const rows = dl ? dl.children.map(e => e.textContent) : [];
      ok(c.attrs["aria-pressed"] === "true" && h3 && h3.textContent.startsWith(it.name) && rows.length >= 10 && rows.includes("Prints as"), drone + " dome " + k + ": panel filled");
      const ddk = JSON.parse(fs.readFileSync(path.join(SITE, String(it.f).split("?")[0]), "utf8")), hx = isHex(ddk);
      const wholeKeys = ddk.plate ? ["whole", "plate"] : ["whole"];
      let v = shown();
      ok(same(Object.keys(v.out), wholeKeys) && v.out.whole.length === 1 && v.stray.length === 0, drone + " " + k + " whole: the bumper alone (" + Object.keys(v.out).join(" ") + (v.stray.length ? ", stray " + v.stray.join(" ") : "") + ")");
      const grp = v.out.whole && v.out.whole[0].parent;
      ok(grp && grp.scale.x === it.mx, drone + " dome " + k + ": drawn with mx " + it.mx);
      ok(get("dkey").hidden === true, drone + " dome " + k + " whole: no cut legend");
      get("segDX").fire("click", {target: btn("segDX", "data-x", "1")}); await settle();
      v = shown();
      const cutKeys = (hx ? ["half", "wall", "skin", "solid", "infill", "lattice"] : ["half", "wall", "skin", "infill", "lattice"]).concat(ddk.plate ? ["plate"] : []);
      ok(same(Object.keys(v.out), cutKeys) && v.stray.length === 0, drone + " " + k + " cut: " + cutKeys.join(", ") + " (" + Object.keys(v.out).join(" ") + ")");
      ok(get("dkey").hidden === false && get("dkgt").textContent === (hx ? "Honeycomb infill" : "Gyroid infill") && get("dkpl").hidden === !ddk.plate && get("dkso").hidden === !(ddk.parts || {}).solid,
         drone + " " + k + " cut: legend shown (" + get("dkgt").textContent + (get("dkpl").hidden ? "" : ", plate") + ")");
      const fp = String(it.f).split("?")[0];
      if (!seen.has(fp) && v.out.lattice && v.out.infill) {
        seen.add(fp);
        const dd = JSON.parse(fs.readFileSync(path.join(SITE, fp), "utf8"));
        const lt = tris(v.out.lattice[0]), da = area(v.out.infill[0]), want = dd.cut_mm2.infill, kind = isHex(dd) ? "honeycomb" : "gyroid";
        const lb = new THREE.Box3().setFromObject(v.out.lattice[0]);
        ok(lt > (isHex(dd) ? 300 : 2000), drone + " " + fp + ": " + kind + " meshed (" + lt + " tris)");
        ok(Math.abs(da - want) / want < 0.12, drone + " " + fp + `: ${kind} lines on the cut ${da.toFixed(1)} mm2 against the slicer model's ${want} mm2`);
        ok(lb.min.y > -0.01 && lb.max.y < dd.r + 0.01 && lb.min.z > -0.01 && lb.max.z < dd.top + 0.01 && Math.max(-lb.min.x, lb.max.x) < dd.r + 0.01,
           drone + " " + fp + ": " + kind + " inside the half bumper");
        if (isHex(dd)) {                                    // the walls stand straight: every face is vertical
          const Pz = v.out.lattice[0].geometry.attributes.position.array; let tilted = 0;
          for (let f = 0; f < Pz.length; f += 9) { const ux = Pz[f + 3] - Pz[f], uy = Pz[f + 4] - Pz[f + 1], uz = Pz[f + 5] - Pz[f + 2], wx = Pz[f + 6] - Pz[f], wy = Pz[f + 7] - Pz[f + 1], wz = Pz[f + 8] - Pz[f + 2];
            const nz = ux * wy - uy * wx, nn = Math.hypot(uy * wz - uz * wy, uz * wx - ux * wz, nz) || 1; if (Math.abs(nz / nn) > 0.01) tilted++; }
          ok(tilted === 0, drone + " " + fp + ": honeycomb walls vertical (" + tilted + " tilted faces)");
        }
        latLog.push(`${drone} ${dd.g} ${(dd.sparse.zones || [{rho: dd.fill}]).map(z => Math.round(z.rho * 100) + " %").join(" + ")}: ${kind} ${lt} tris, lines ${da.toFixed(1)} of ${want} mm2`);
      }
      get("segDS").fire("click", {target: btn("segDS", "data-s", "1")}); await settle();
      v = shown();
      const nhw = hx ? ddk.hw.length : 4;
      ok(v.out.screw && v.out.screw.length === nhw && v.out.screw.every(m => m.material.transparent && m.material.opacity < 0.5), drone + " " + k + ": hardware ghost shown (" + (v.out.screw ? v.out.screw.length : 0) + " of " + nhw + " pieces)");
      get("segDS").fire("click", {target: btn("segDS", "data-s", "0")});
      get("segDX").fire("click", {target: btn("segDX", "data-x", "0")}); await settle();
      v = shown();
      ok(same(Object.keys(v.out), wholeKeys), drone + " " + k + ": back to whole, screw off");
    }
    // Reset view: move the camera away, reset, and it flies back to the frame for this dome
    const r = dcanv.__r, cam = r.cam, before = cam.position.clone();
    cam.position.set(500, 500, 500); dirtyKick();
    get("dreset").fire("click"); await settle(); await settle();
    ok(r.cam.position.distanceTo(before) < 1e-3, drone + ": Reset view returns to the dome's frame (" + r.cam.position.toArray().map(x => x.toFixed(1)).join(", ") + ")");
  }
  function dirtyKick() { frames(1); }
  // nodes up close: each view started, loaded its file, drew the drawn and grown node side by side with every rod, hid its still
  for (let i = 0; i < 4; i++) await settle();
  for (const fig of nodeViews) {
    const src = fig.attrs["data-src"], N = JSON.parse(fs.readFileSync(path.join(SITE, src), "utf8"));
    const st = fig.querySelector(".nodestage"), cv = st.children.find(c => c.tagName === "canvas"), r = cv && cv.__r;
    ok(r && r.last, src + ": the 3D view started and rendered");
    if (!r || !r.last) continue;
    const groups = r.last.children.filter(c => c.type === "Group");
    const meshes = g => g.children.filter(c => c.isMesh);
    ok(groups.length === 2 && groups.every(g => meshes(g).length >= 1 + N.rods.length), src + ": drawn and grown each with " + N.rods.length + " rods (" + groups.map(g => meshes(g).length).join(", ") + " meshes)");
    if (groups.length === 2) {
      const bx = groups.map(g => new THREE.Box3().setFromObject(g.children[0]));
      ok(bx[0].max.x < bx[1].min.x || bx[1].max.z < bx[0].min.z, src + ": drawn and grown apart, side by side or one above the other (x " + bx[0].max.x.toFixed(1) + " < " + bx[1].min.x.toFixed(1) + ", z " + bx[1].max.z.toFixed(1) + " < " + bx[0].min.z.toFixed(1) + ")");
      ok(bx.every(b => !b.isEmpty() && b.getSize(new THREE.Vector3()).length() > 10), src + ": both nodes have size");
      const tris = groups.map(g => g.children[0].geometry.attributes.position.count / 3);
      ok(tris[0] === N.parts.drawn.nt && tris[1] === N.parts.grown.nt, src + ": every triangle drawn (" + tris.join(", ") + ")");
      const inView = new THREE.Frustum().setFromProjectionMatrix(new THREE.Matrix4().multiplyMatrices(r.cam.projectionMatrix, r.cam.matrixWorldInverse));
      const corners = b => [0, 1].flatMap(i => [0, 1].flatMap(j => [0, 1].map(k => new THREE.Vector3(i ? b.max.x : b.min.x, j ? b.max.y : b.min.y, k ? b.max.z : b.min.z))));
      ok(bx.every(b => corners(b).every(p => inView.containsPoint(p))), src + ": the camera sees both nodes whole (stage " + st.clientWidth + " x " + st.clientHeight + ")");
    }
    ok(st.querySelector(".nodeposter").hidden && st.querySelector(".nodemsg").hidden, src + ": the still and the loading line hide once the 3D view is up");
  }
  // the press view: it loads, a press on the shell moves the shell so the most-stroked shock reaches its stroke, letting go returns it
  for (const fig of pressViews) {
    const src = fig.attrs["data-src"].split("?")[0], N = JSON.parse(fs.readFileSync(path.join(SITE, src), "utf8"));
    const st = fig.querySelector(".pressstage"), cv = st.children.find(c => c.tagName === "canvas"), r = cv && cv.__r;
    ok(r && r.last, src + ": the press view started and rendered");
    if (!r || !r.last) continue;
    const shell = r.last.children.find(c => c.isMesh && c.matrixAutoUpdate === false);
    ok(shell && shell.geometry.attributes.position.count / 3 === N.shell.nt, src + ": the shell drawn whole");
    if (!shell) continue;
    ok(st.querySelector(".nodemsg").hidden, src + ": the loading line hides");
    const rc = new THREE.Raycaster(); let at = null;
    for (let y = 60; y <= 540 && !at; y += 20) for (let x = 80; x <= 720 && !at; x += 20) {
      rc.setFromCamera(new THREE.Vector2(x / 400 - 1, 1 - y / 300), r.cam); shell.updateMatrixWorld(true);
      if (rc.intersectObject(shell, false).length) at = [x, y];
    }
    ok(!!at, src + ": the shell is on screen to press");
    if (!at) continue;
    const V = a => new THREE.Vector3(a[0], a[1], a[2]);
    const strokes = () => N.shocks.map(q => V(q.a).distanceTo(V(q.b)) - V(q.a).distanceTo(V(q.b).applyMatrix4(shell.matrix)));
    cv.fire("pointerdown", {clientX: at[0], clientY: at[1], pointerId: 1});
    frames(40, 50);
    const used = strokes(), worst = Math.max(...used.map((u, i) => Math.abs(u) / (N.shocks[i].stroke || 15)));
    const moved = new THREE.Vector3().setFromMatrixPosition(shell.matrix).length();
    ok(moved > 0.5 && worst > 0.85 && worst < 1.25, src + ": a held press moves the shell (" + moved.toFixed(1) + " mm) and strokes the shocks, most "
       + Math.round(worst * 100) + " % of stroke (" + used.map(u => u.toFixed(1)).join(", ") + " mm)");
    cv.fire("pointerup", {clientX: at[0], clientY: at[1], pointerId: 1});
    frames(40, 50);
    const back = Math.max(...strokes().map(Math.abs));
    ok(back < 0.05, src + ": letting go returns the shell (" + back.toFixed(3) + " mm left)");
  }
  latLog.forEach(l => console.log("  " + l));
  ok(consoleErrors.length === 0, "no console errors (" + consoleErrors.slice(0, 3).join(" / ") + ")");
  ok(renders > 10, "renders ran (" + renders + ")");
  console.log(`node page check: ${oks} ok, ${fails} failed`);
  process.exit(fails ? 1 : 0);
})().catch(e => { console.log("  FAIL harness: " + e.stack); process.exit(1); });
process.on("unhandledRejection", e => { console.log("  FAIL unhandled rejection: " + (e && e.stack)); process.exitCode = 1; });
