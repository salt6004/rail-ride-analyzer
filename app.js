/* 鉄道乗車アナライザー — 画面・センサー・保存 */
'use strict';
const C = window.Core;
const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];

// ---------- 設定 ----------
const SET_KEY = 'rra_settings_v1';
const settings = Object.assign({ axisMode: 'auto', invLon: false, invLat: false, accUnit: 'kmhs', gauge: 1067 },
  JSON.parse(localStorage.getItem(SET_KEY) || '{}'));
const saveSettings = () => localStorage.setItem(SET_KEY, JSON.stringify(settings));
const accConv = x => settings.accUnit === 'kmhs' ? x * 3.6 : settings.accUnit === 'g' ? x / C.G0 : x;
const accUnit = () => ({ kmhs: 'km/h/s', ms2: 'm/s²', g: 'G' })[settings.accUnit];
const accDig = () => settings.accUnit === 'g' ? 3 : 2;
const fmtAcc = (x, sign = true) => Number.isFinite(x) ? (sign && x > 0 ? '+' : '') + accConv(x).toFixed(accDig()) : '--';
const fmt = (x, d) => Number.isFinite(x) ? x.toFixed(d) : '--';
const fmtDur = s => {
  if (!Number.isFinite(s)) return '--';
  s = Math.max(0, Math.round(s));
  const h = Math.floor(s / 3600), m = Math.floor(s % 3600 / 60), ss = s % 60;
  return (h ? h + ':' + String(m).padStart(2, '0') : m) + ':' + String(ss).padStart(2, '0');
};
const fmtClock = ms => { const d = new Date(ms); return d.getHours() + ':' + String(d.getMinutes()).padStart(2, '0') + ':' + String(d.getSeconds()).padStart(2, '0'); };
const fmtDate = ms => { const d = new Date(ms); return `${d.getFullYear()}/${d.getMonth() + 1}/${d.getDate()} ${d.getHours()}:${String(d.getMinutes()).padStart(2, '0')}`; };
const esc = s => String(s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c]);

// ---------- 保存（IndexedDB） ----------
const DB = {
  db: null,
  open() {
    return new Promise((res, rej) => {
      const r = indexedDB.open('rail-ride-analyzer', 1);
      r.onupgradeneeded = () => { const d = r.result; d.createObjectStore('sessions', { keyPath: 'id' }); d.createObjectStore('meta', { keyPath: 'id' }); };
      r.onsuccess = () => { DB.db = r.result; res(); };
      r.onerror = () => rej(r.error);
    });
  },
  run(stores, mode, fn) {
    return new Promise((res, rej) => {
      const tx = DB.db.transaction(stores, mode);
      let out;
      const rq = fn(tx);
      if (rq) rq.onsuccess = () => { out = rq.result; };
      tx.oncomplete = () => res(out);
      tx.onerror = () => rej(tx.error);
      tx.onabort = () => rej(tx.error);
    });
  },
  meta(s) {
    const g = s.gps || [], m = s.m || [];
    const lastT = Math.max(g.length ? g[g.length - 1][0] : 0, m.length ? m[m.length - 1][0] : 0);
    return { id: s.id, name: s.name || '', start: s.start, dur: lastT / 1000, status: s.status, dist: s.sum ? s.sum.dist : NaN, vmax: s.sum ? s.sum.vmax : NaN, nGps: g.length, nM: m.length };
  },
  put(s) { return DB.run(['sessions', 'meta'], 'readwrite', tx => { tx.objectStore('sessions').put(s); tx.objectStore('meta').put(DB.meta(s)); }); },
  get(id) { return DB.run(['sessions'], 'readonly', tx => tx.objectStore('sessions').get(id)); },
  list() { return DB.run(['meta'], 'readonly', tx => tx.objectStore('meta').getAll()); },
  del(id) { return DB.run(['sessions', 'meta'], 'readwrite', tx => { tx.objectStore('sessions').delete(id); tx.objectStore('meta').delete(id); }); },
};

// ---------- 端末ごとに覚えること ----------
// sgn：加速度の符号（+1 仕様どおり / −1 逆 / 0 まだ不明）。前後とカーブの両方が分かったときに観測して覚える。
// gmap：ジャイロの軸の対応（core.gyroVec の 0〜3、−1 まだ不明）。持ち替えたときの重力の向きの変わり方と照らして覚える。
const DEV_KEY = 'rra_dev_v1';
const devInfo = Object.assign({ sgn: 0, sgnE: 0, gmap: -1, gVotes: [0, 0, 0, 0] }, JSON.parse(localStorage.getItem(DEV_KEY) || '{}'));
const saveDev = () => { try { localStorage.setItem(DEV_KEY, JSON.stringify(devInfo)); } catch (e) { } };
const axOpt = () => Object.assign({}, settings, { sgn: devInfo.sgn, ua: navigator.userAgent, noCurve: R.motionOK && !R.hasLin });

// ---------- 計測 ----------
const R = {
  rec: false, sess: null, watchId: null, wake: null,
  igLP: null, igSlow: null, gRef: null, poseOff: 0, resets: 0, vertLP: null,
  bin: null, lastMT: 0, mHz: 0, mCnt: 0, mCntT: 0, hasLin: false, motionOK: false,
  hBuf: [], gpsBuf: [], crsBuf: [], posHist: [], lastFix: null, lastTs: null, lastPos: null, jumpN: 0, lastGoodT: 0, stopSince: 0, vG: NaN, vEst: false, aG: NaN, omega: NaN,
  dist: 0, vmax: 0, amax: NaN, dmax: NaN, lon: 0, lat: 0, vib: NaN, ax: null, kf: null, burst: null, wHist: [], rotN: 0, sgnT: 0, hLP: null, wNoise: NaN, wNoiseN: 0,
  jerk: NaN, lonPrev: NaN, fPrev: null, srcPrev: '', jHold: 0, yaw: NaN, gy: null, gyroSel: -1, hasGyro: false, wk: null, fx: null, fy: null, binHz: 10, cw2: NaN, aw: NaN, jmax: NaN, vzBlk: null,
  est: new C.AxisEst(0.995), hist: [], histT: 0, ball: [], lastBinT: 0, timer: null, saveTimer: null,
};

function resetLive() {
  Object.assign(R, {
    igLP: null, igSlow: null, gRef: null, poseOff: 0, resets: 0, vertLP: null, bin: null, lastMT: 0, hasLin: false,
    hBuf: [], gpsBuf: [], crsBuf: [], posHist: [], lastFix: null, lastTs: null, lastPos: null, jumpN: 0, lastGoodT: 0, stopSince: 0, vG: NaN, vEst: false, aG: NaN, omega: NaN,
    dist: 0, vmax: 0, amax: NaN, dmax: NaN, lon: 0, lat: 0, vib: NaN, ax: null, kf: null, burst: null, wHist: [], rotN: 0, sgnT: 0, hLP: null, wNoise: NaN, wNoiseN: 0, hist: [], histT: 0, ball: [], lastBinT: 0,
    jerk: NaN, lonPrev: NaN, fPrev: null, srcPrev: '', jHold: 0, yaw: NaN, gy: null, gyroSel: -1, hasGyro: false, wk: null, fx: null, fy: null, binHz: 10, cw2: NaN, aw: NaN, jmax: NaN, vzBlk: null,
  });
  R.est = new C.AxisEst(0.995);
}

const r3 = x => Math.round(x * 1000) / 1000;

// ---------- 速度のカルマンフィルタ（core.smoothSpeed の実時間版） ----------
// 状態 [v, b]。センサーの前後加速度で予測し、GPS 速度で直す。GPS が途切れても前後の向きが決まっていれば予測を続ける
function kfPredict(t, a) {
  const k = R.kf; if (!k) return;
  const dt = (t - k.t) / 1000;
  if (dt < -1) { k.t = t; return; }   // 端末の時計が戻った
  if (!(dt > 0)) return;
  k.t = t;
  if (a != null && Number.isFinite(a) && dt < 0.5) {
    k.v += (a - k.b) * dt;
    const n00 = k.p00 - 2 * dt * k.p01 + dt * dt * k.p11 + C.KF.QA * dt;
    k.p01 -= dt * k.p11; k.p00 = n00;
  } else k.p00 += C.KF.QW * Math.min(dt, 60);
  k.p11 += C.KF.QB * Math.min(dt, 600);
}
function kfUpdate(z, sg, t) {
  const k = R.kf;
  if (!k || !(k.p00 < 100)) { R.kf = { v: z, b: k ? k.b : 0, p00: sg * sg, p01: 0, p11: C.KF.B0 * C.KF.B0, t, rej: 0 }; return; }
  const S = k.p00 + sg * sg, y = z - k.v;
  if (Math.abs(y) > 5 * Math.sqrt(S) && Math.abs(y) > 2 && k.rej < 3) { k.rej++; return; }
  k.rej = 0;
  const K0 = k.p00 / S, K1 = k.p01 / S;
  k.v += K0 * y; k.b += K1 * y;
  const n11 = k.p11 - K1 * k.p01, n01 = k.p01 - K0 * k.p01;
  k.p00 -= K0 * k.p00; k.p01 = n01; k.p11 = n11;
}

function onMotion(e) {
  const ig = e.accelerationIncludingGravity;
  if (!ig || ig.x == null) return;
  R.motionOK = true;
  const now = Date.now();
  const dt = R.lastMT ? Math.min(0.2, Math.max(0.001, (now - R.lastMT) / 1000)) : 0.016;
  R.lastMT = now;
  R.mCnt++;
  if (now - R.mCntT >= 1000) { R.mHz = R.mCnt * 1000 / (now - R.mCntT || 1000); R.mCnt = 0; R.mCntT = now; }
  const G = [ig.x, ig.y, ig.z];
  const a = e.acceleration;
  const lin = (a && a.x != null) ? [a.x, a.y, a.z] : null;
  if (lin) R.hasLin = true;
  // 上下振動（その時点の重力方向の成分から 0.5 秒の平均を引いたもの）
  const gH = R.igLP ? C.unit(R.igLP) : C.unit(G);
  const vert = C.dot(G, gH);
  R.vertLP = C.lp(R.vertLP, vert, dt, 0.5);
  const dv = vert - R.vertLP;
  if (!R.bin) R.bin = { t0: now, n: 0, a: [0, 0, 0], ig: [0, 0, 0], v2: 0, nl: 0, z: [], tz0: now, tz1: now, w: [0, 0, 0], w2: [0, 0, 0], nw: 0, wk2: 0, nk: 0 };
  const b = R.bin;
  b.n++; b.ig = C.add(b.ig, G); b.v2 += dv * dv;
  if (lin) { b.a = C.add(b.a, lin); b.nl++; }
  // 生の上下加速度（乗り心地・周波数分析用）
  b.z.push(Math.max(-32767, Math.min(32767, Math.round(dv * 1000)))); b.tz1 = now;
  // 乗り心地（上下 Wk）。サンプリングの速さが分かってからフィルタを作る
  if (R.mHz > 10 && (!R.wk || Math.abs(R.wk.fs - R.mHz) / R.wk.fs > 0.2)) R.wk = C.isoFilter('k', Math.round(R.mHz));
  if (R.wk) { const y = R.wk(dv); b.wk2 += y * y; b.nk++; }
  // ジャイロ（rotationRate：alpha=z 軸・beta=x 軸・gamma=y 軸まわり °/s）
  const rr = e.rotationRate;
  // 仕様は alpha=z・beta=x・gamma=y 軸まわりだが iOS は違うことがあるので、もう 1 通り（alpha=x・beta=y・gamma=z）も持ち GPS とよく合う方を使う
  if (rr && Number.isFinite(rr.alpha) && Number.isFinite(rr.beta) && Number.isFinite(rr.gamma)) {
    b.w = C.add(b.w, [rr.beta, rr.gamma, rr.alpha]); b.w2 = C.add(b.w2, [rr.alpha, rr.beta, rr.gamma]); b.nw++;
  }
  if (now - b.t0 >= 100) { flushBin(now); R.bin = null; }
}

// 前後の向きを捨てて推定し直す（持ち替えの回転が分からなかったとき）
function resetAxes(t, t0, gNew) {
  const gm = R.igLP ? C.norm(R.igLP) : C.G0;
  R.igLP = C.mul(gNew, gm); R.igSlow = C.mul(gNew, gm);   // 遅れている重力の平均も新しい向きに置き直す（2 回目のリセットを防ぐ）
  R.gRef = gNew; R.est.reset(); R.hLP = null; R.poseOff = 0; R.resets++; R.hBuf = []; R.fx = null;
  if (R.gy) R.gy.forEach(g => { g.bias = 0; g.buf = []; });
  if (R.rec && R.sess) R.sess.rot.push([t0 - R.sess.start, t - R.sess.start, 0]);
  toast('スマホの向きが変わったので前後の向きを推定し直します');
}
// 持ち替えの回転 Q（古い端末座標 → 新しい端末座標）が分かったとき：今までの推定を回して引き継ぐ
function applyRot(Q, t, t0, g1) {
  R.est.rotate(Q);
  R.gRef = C.unit(C.mv(Q, R.gRef));
  const gm = R.igLP ? C.norm(R.igLP) : C.G0;
  R.igLP = C.mul(g1, gm); R.igSlow = C.mul(g1, gm);   // 持ち替え後の静止中の重力
  R.hBuf = R.hBuf.map(o => ({ t: o.t, h: C.mv(Q, o.h), hF: C.mv(Q, o.hF) }));
  if (R.fPrev) R.fPrev = C.mv(Q, R.fPrev);
  if (R.hLP) R.hLP = C.mv(Q, R.hLP);
  if (R.gy) R.gy.forEach(g => { g.bias = 0; g.buf = []; });
  R.poseOff = 0; R.rotN++;
  if (R.rec && R.sess) R.sess.rot.push([t0 - R.sess.start, t - R.sess.start, 1, ...Q.map(x => Math.round(x * 1e5) / 1e5)]);
}
// 速い回転（持ち替え）が終わったとき：4 通りの軸の対応のうち、重力の向きの変わり方と合うものを選ぶ
function endBurst(t) {
  const B = R.burst; R.burst = null;
  const g1 = C.unit(C.norm(B.gq) > 0 ? B.gq : B.gLast || R.igLP);   // 静かな時間が無く打ち切ったときは最後の値
  const th = C.rotAngle(B.Q[0]) / C.D2R;   // どの対応でも回転の大きさは同じ
  if (th < 8) return;   // 小さい動きは気にしない
  const err = B.Q.map(Q => Math.acos(Math.max(-1, Math.min(1, C.dot(C.unit(C.mv(Q, B.g0)), g1)))) / C.D2R);
  let best = 0; for (let k = 1; k < 4; k++) if (err[k] < err[best]) best = k;
  const second = Math.min(...err.filter((_, k) => k !== best));
  const clear = err[best] < 12 && second > Math.max(25, 2 * err[best]);
  if (clear && th >= 20) {
    devInfo.gVotes[best]++;
    const others = devInfo.gVotes.reduce((s, x, k) => s + (k === best ? 0 : x), 0);
    if (devInfo.gVotes[best] >= 2 && devInfo.gVotes[best] > 2 * others) devInfo.gmap = best;
    saveDev();
  }
  let k = devInfo.gmap >= 0 ? devInfo.gmap : clear ? best : -1;
  if (k >= 0 && err[k] > 25) k = -1;   // 覚えた対応と合わない
  if (k >= 0) applyRot(B.Q[k], t, B.t0, g1);
  else if (th >= 20) resetAxes(t, B.t0, g1);
}

function flushBin(now) {
  const b = R.bin;
  const ig = C.mul(b.ig, 1 / b.n);
  const a = b.nl ? C.mul(b.a, 1 / b.nl) : null;
  const vr = Math.sqrt(b.v2 / b.n);
  const t = b.t0 + 50;
  const dt = R.lastBinT ? Math.min(1, (t - R.lastBinT) / 1000) : 0.1;
  R.lastBinT = t;
  // ---- スマホの持ち替え（速い回転）をジャイロでとらえる ----
  // 列車の向きの変わり方は速くても数 °/s なので、15 °/s を超える回転は「スマホが動いた」とみなす
  let wv = null;
  if (b.nw) { const m = C.mul(b.w2, 1 / b.nw); wv = [0, 1, 2, 3].map(k => C.gyroVec(k, m[0], m[1], m[2])); }
  const rate = wv ? C.norm(wv[0]) : 0;
  // 手で持っているときの揺れ（ジャイロの雑音の大きさ）を覚えて、しきい値をそれに合わせる
  if (wv && !R.burst) { R.wNoise = C.lp(R.wNoise, Math.min(rate, 30), dt, 5); R.wNoiseN++; }
  const wN = Number.isFinite(R.wNoise) ? R.wNoise : 0;
  const turned = R.wHist.reduce((s, h) => s + C.norm(h.w[0]) * h.dt, 0) + rate * dt;   // 直近 0.5 秒で回った角度（°）
  if (!R.burst && R.wNoiseN >= 20 && rate > Math.max(15, 4 * wN) && turned > 10) {   // 揺れの大きさを 2 秒覚えてから
    // 直前の少し遅い回転（動き始め）も含める
    const Q = [0, 1, 2, 3].map(() => C.I3());
    for (const h of R.wHist) if (C.norm(h.w[0]) > 3) for (let k = 0; k < 4; k++) Q[k] = C.mm(C.rodrigues(C.mul(h.w[k], -C.D2R * h.dt)), Q[k]);
    R.burst = { t0: t - 50 - (R.wHist.length ? 100 * R.wHist.length : 0), Q, g0: R.igLP ? C.unit(R.igLP) : C.unit(ig), quiet: 0, gq: [0, 0, 0] };
  }
  if (wv) { R.wHist.push({ w: wv, dt }); if (R.wHist.length > 4) R.wHist.shift(); }
  if (R.burst) {
    const B = R.burst;
    if (wv) for (let k = 0; k < 4; k++) B.Q[k] = C.mm(C.rodrigues(C.mul(wv[k], -C.D2R * dt)), B.Q[k]);
    B.gLast = ig;
    if (rate < Math.max(4, 2 * wN)) { B.quiet += dt; B.gq = C.add(B.gq, ig); } else { B.quiet = 0; B.gq = [0, 0, 0]; }
    if (B.quiet >= 0.4 || t - B.t0 > 15000) { endBurst(t); R.wHist = []; R.lonPrev = NaN; R.jerk = NaN; R.jHold = t + 2000; R.fx = null; }
  }
  const moving = !!R.burst;
  if (!moving) { R.igLP = C.lpv(R.igLP, ig, dt, 1.0); R.igSlow = C.lpv(R.igSlow, ig, dt, 3.0); }
  const gH = C.unit(R.igLP), gS = C.unit(R.igSlow);
  if (!R.gRef) R.gRef = gS;
  if (moving) R.poseOff = 0;
  else if (C.dot(gS, R.gRef) < Math.cos(25 * C.D2R)) {
    // ジャイロが無い・とらえ損ねたときの持ち替え（重力の向きが 2 秒以上変わったまま）
    R.poseOff += dt;
    if (R.poseOff > 2) resetAxes(t, t - 2000, gH);
  } else {
    R.poseOff = 0;
    // 基準の重力方向は停車中（車体が水平）だけ少しずつ合わせる。走行中に合わせるとカーブの傾きを覚えてしまう
    if (R.stopSince && t - R.stopSince > 3000 && R.lastGoodT && t - R.lastGoodT < 3000) R.gRef = C.unit(C.lpv(R.gRef, gS, dt, 20));
  }
  const hF = C.projH(ig, R.gRef);
  const hT = a ? C.projH(a, gH) : hF;
  if (!moving) {
    R.hLP = C.lpv(R.hLP, hT, dt, 1.0);
    R.est.addH(R.hLP);   // 揺れを除いた（1 秒程度の）水平加速度で主成分
    R.hBuf.push({ t, h: hT, hF });
  }
  if (R.hBuf.length && R.hBuf[0].t > t) R.hBuf = [];   // 端末の時計が戻った
  while (R.hBuf.length && t - R.hBuf[0].t > 8000) R.hBuf.shift();
  const ax = R.est.solve(gH, R.gRef, axOpt());
  R.ax = ax;
  const lon = C.dot(hT, ax.f), lat = C.dot(hF, ax.l0);
  // 前後の向きが決まり直した（反転など）ときは、なめらかにつながず切り替える（ジャークに偽の山が出ないように）
  if (!moving && R.fPrev && (C.dot(ax.f, R.fPrev) < 0.9 || ax.src !== R.srcPrev)) { R.lon = lon; R.lonPrev = NaN; R.jerk = NaN; R.jHold = t + 2000; R.fx = null; }
  R.fPrev = ax.f; R.srcPrev = ax.src;
  if (!moving) {
    R.lon = C.lp(R.lon, lon, dt, 0.5);
    R.lat = C.lp(R.lat, lat, dt, 0.5);
  }
  R.vib = C.lp(R.vib, vr, dt, 1.0);
  // ジャーク（前後加速度の変わる速さ）
  if (moving) R.jerk = NaN;
  else if (Number.isFinite(R.lonPrev) && ax.signed) R.jerk = C.lp(R.jerk, (R.lon - R.lonPrev) / dt, dt, 0.5); else if (!ax.signed) R.jerk = NaN;
  R.lonPrev = moving ? NaN : R.lon;
  if (R.rec && ax.signed && t > R.jHold && curSpeed() > 1 && Number.isFinite(R.jerk) && !(Math.abs(R.jerk) <= R.jmax)) R.jmax = Math.abs(R.jerk);
  // ジャイロの鉛直軸まわりの回転（2 通りの軸の対応。停車中にゼロ点を合わせる）
  let yawRaw = null;
  if (b.nw) {
    R.hasGyro = true;
    yawRaw = [C.dot(C.mul(b.w, 1 / b.nw), gH), C.dot(C.mul(b.w2, 1 / b.nw), gH)];
    if (!R.gy) R.gy = [0, 1].map(() => ({ bias: 0, y: NaN, buf: [], sxy: 0, sxx: 0, syy: 0, n: 0, sg: 1 }));
    const stopped = R.stopSince && t - R.stopSince > 3000 && R.lastGoodT && t - R.lastGoodT < 3000;
    R.gy.forEach((g, k) => {
      if (stopped && !moving) g.bias = C.lp(g.bias, yawRaw[k], dt, 10);
      g.y = C.lp(g.y, yawRaw[k] - g.bias, dt, 0.5);
      if (!moving) g.buf.push({ t, y: yawRaw[k] - g.bias });
      while (g.buf.length && t - g.buf[0].t > 6000) g.buf.shift();
    });
    R.yaw = R.gyroSel >= 0 && !moving ? R.gy[R.gyroSel].y * R.gy[R.gyroSel].sg : NaN;
  }
  // 乗り心地（ISO 2631-1）：前後・左右は Wd、上下は Wk。3 秒くらいの平均
  R.binHz = C.lp(R.binHz, 1 / Math.max(0.02, dt), dt, 5);
  if (!R.fx || Math.abs(R.fx.fs - R.binHz) / R.fx.fs > 0.15) {
    const f = Math.max(5, Math.round(R.binHz * 10) / 10); R.fx = C.isoFilter('d', f); R.fy = C.isoFilter('d', f);
  }
  if (!moving) {
    const hx = R.fx(lon), hy = R.fy(lat);
    const c2 = hx * hx + hy * hy + (b.nk ? b.wk2 / b.nk : 0);
    if (Number.isFinite(c2)) { R.cw2 = C.lp(R.cw2, c2, dt, 3); R.aw = Math.sqrt(R.cw2); }
  }
  // 速度：前後の向きが決まっていればセンサーの加速度で予測（GPS が途切れたトンネル・地下でも続ける）
  // 「前後を反転する」は表示だけ。速度の積分には反転前の向きを使う
  kfPredict(t, ax.signed && !moving ? (settings.invLon ? -lon : lon) : null);
  const stale = !R.lastGoodT || Date.now() - R.lastGoodT > 4000;
  R.vEst = stale && !!R.kf && ax.signed && !moving && Number.isFinite(R.kf.v);
  if (R.rec) {
    const vNow = curSpeed();
    if (Number.isFinite(vNow)) R.dist += vNow * dt;
    if (ax.signed && !moving) {
      if (!(R.lon <= R.amax)) R.amax = R.lon;
      if (!(-R.lon <= R.dmax)) R.dmax = -R.lon;
    }
    R.sess.m.push([t - R.sess.start, a ? r3(a[0]) : null, a ? r3(a[1]) : null, a ? r3(a[2]) : null, r3(ig[0]), r3(ig[1]), r3(ig[2]), r3(vr),
      yawRaw ? Math.round(yawRaw[0] * 100) / 100 : null, yawRaw ? Math.round(yawRaw[1] * 100) / 100 : null]);
    if (b.z.length) {
      if (!R.vzBlk) R.vzBlk = { b: [], z: [] };
      R.vzBlk.b.push(b.tz0 - R.sess.start, b.tz1 - R.sess.start, b.z.length);
      for (const x of b.z) R.vzBlk.z.push(x);
      if (R.vzBlk.b.length >= 1800) sealVz();
    }
  }
  R.ball.push([R.lon, R.lat]); if (R.ball.length > 50) R.ball.shift();
  if (t - R.histT >= 250) {
    R.histT = t;
    R.hist.push({ t, v: curSpeed(), est: R.vEst, lon: R.lon, lat: R.lat });
    while (R.hist.length && t - R.hist[0].t > 120000) R.hist.shift();
  }
}

// 上下の生の値は約 1 分ごとに型付き配列へまとめる（保存を軽くするため）
function sealVz() {
  if (!R.vzBlk || !R.vzBlk.b.length || !R.sess) return;
  R.sess.vz.push({ b: Int32Array.from(R.vzBlk.b), z: Int16Array.from(R.vzBlk.z) });
  R.vzBlk = null;
}
// JSON に書き出すときは型付き配列を普通の配列にする
const jsonReplacer = (k, v) => ArrayBuffer.isView(v) ? Array.from(v) : v;

function curSpeed() {
  const k = R.kf;
  if (!k || !Number.isFinite(k.v)) return NaN;
  if ((R.lastGoodT && Date.now() - R.lastGoodT <= 4000) || R.vEst) return Math.max(0, k.v);
  return NaN;
}

function onPos(p) {
  const c = p.coords, now = Date.now();
  // 測位の時刻：端末の時計と大きくずれていなければ測位そのものの時刻を使う（通知の遅れで速度変化がぶれない）
  const ts = p.timestamp;
  if (Number.isFinite(ts) && R.lastTs != null && ts <= R.lastTs && ts > R.lastTs - 10000) return;   // 10 秒より大きく戻ったら端末の時計が直されたとみなす   // 同じ測位の繰り返し（キャッシュ）は使わない
  if (Number.isFinite(ts)) R.lastTs = ts;
  let t = Number.isFinite(ts) && Math.abs(ts - now) < 5000 ? ts : now;
  if (R.lastFix && t < R.lastFix.t - 10000) { R.gpsBuf = []; R.crsBuf = []; R.posHist = []; R.lastPos = null; }   // 時計が戻った：古い測位と比べない
  else if (R.lastFix && t <= R.lastFix.t) t = R.lastFix.t + 1;   // 時刻の基準が切り替わっても前後しないように
  const spdOk = c.speed != null && Number.isFinite(c.speed) && c.speed >= 0;
  const hdgOk = c.heading != null && Number.isFinite(c.heading) && c.heading >= 0;
  const fix = { t, lat: c.latitude, lon: c.longitude, acc: c.accuracy, spd: spdOk ? c.speed : null, hdg: hdgOk ? c.heading : null };
  if (R.rec) R.sess.gps.push([t - R.sess.start, Math.round(c.latitude * 1e7) / 1e7, Math.round(c.longitude * 1e7) / 1e7,
    Math.round(c.accuracy * 10) / 10, spdOk ? Math.round(c.speed * 100) / 100 : -1, hdgOk ? Math.round(c.heading * 10) / 10 : -1,
    c.altitude != null ? Math.round(c.altitude * 10) / 10 : null]);
  R.lastFix = fix;
  // 位置の跳び（ビル街・駅構内のマルチパス）：速度に見合わないほど離れた位置は使わない。4 回続いたら新しい位置を信じる
  const gp = R.lastPos;
  let pOk = fix.acc <= 50;
  if (pOk && gp && (t - gp.t) / 1000 < 30 && C.posJump(C.hav(gp.lat, gp.lon, fix.lat, fix.lon), (t - gp.t) / 1000, R.vG, fix.acc, gp.acc)) {
    R.jumpN++; if (R.jumpN < 4) pOk = false;
  }
  if (pOk) {
    R.lastPos = { t, lat: fix.lat, lon: fix.lon, acc: fix.acc }; R.jumpN = 0;
    R.posHist.push(R.lastPos);
    while (R.posHist.length && t - R.posHist[0].t > 8000) R.posHist.shift();
  }
  // 速度：ドップラー速度（正確）を優先。無ければ 2〜6 秒前の位置との距離から
  let v = fix.spd != null && fix.acc <= 80 ? fix.spd : null, sg = v != null ? C.sigDoppler(fix.acc) : NaN;
  if (v == null && pOk && fix.acc < 30) {
    for (let q = R.posHist.length - 2; q >= 0; q--) {
      const o = R.posHist[q], dtp = (t - o.t) / 1000;
      if (dtp > 6) break;
      if (dtp >= 2 && o.acc < 30) { v = C.hav(o.lat, o.lon, fix.lat, fix.lon) / dtp; sg = Math.max(0.5, 1.4 * Math.hypot(fix.acc, o.acc) / dtp / 2); break; }
    }
  }
  if (v != null && R.gpsBuf.length) {
    const last = R.gpsBuf[R.gpsBuf.length - 1];
    if (Math.abs(v - last.v) - 2 * Math.hypot(sg, last.sg) > 4 * Math.max(0.5, (t - last.t) / 1000)) v = null;
  }
  if (v == null) return;
  if (R.rec && (!R.motionOK || now - R.lastBinT > 2000) && R.gpsBuf.length) {   // 動きのセンサーが無い・止まっている間は GPS の点で距離を足す
    const last = R.gpsBuf[R.gpsBuf.length - 1];
    const dt = (t - last.t) / 1000;
    if (dt < 10) R.dist += (v + last.v) / 2 * dt;
  }
  kfPredict(now, null);
  kfUpdate(v, sg, now);
  R.vG = v; R.vEst = false; R.lastGoodT = now;
  if (v < 0.5) { if (!R.stopSince) R.stopSince = now; } else R.stopSince = 0;
  if (R.rec && v > R.vmax) R.vmax = v;
  R.gpsBuf.push({ t, v, sg });
  while (R.gpsBuf.length && t - R.gpsBuf[0].t > 4000) R.gpsBuf.shift();
  // GPS 加速度（速度の誤差で重み付けした回帰）と前後の向きの学習
  if (R.gpsBuf.length >= 3 && t - R.gpsBuf[0].t >= 1500) {
    R.aG = C.wslope(R.gpsBuf.map(o => o.t / 1000), R.gpsBuf.map(o => o.v), R.gpsBuf.map(o => 1 / (o.sg * o.sg)));
  } else R.aG = NaN;
  const hs = R.burst ? [] : R.hBuf.filter(o => o.t >= t - 4000 && o.t <= t + 500);
  const hm = hs.length >= 10 ? C.mul(hs.reduce((s, o) => C.add(s, o.h), [0, 0, 0]), 1 / hs.length) : null;
  const hmF = hs.length >= 10 ? C.mul(hs.reduce((s, o) => C.add(s, o.hF), [0, 0, 0]), 1 / hs.length) : null;
  if (hm && Number.isFinite(R.aG)) R.est.addPair(R.aG, hm);
  // 進行方位の変化 → 曲線（ドップラーの方位を優先。無ければ十分離れた 2 点の方位）
  let crs = null;
  if (v > 3) {
    if (fix.hdg != null) crs = fix.hdg;
    else if (pOk) for (let q = R.posHist.length - 2; q >= 0; q--) {
      const o = R.posHist[q]; if (t - o.t > 6000) break;
      if (C.hav(o.lat, o.lon, fix.lat, fix.lon) > Math.max(10, 1.5 * (o.acc + fix.acc))) { crs = C.bearing(o.lat, o.lon, fix.lat, fix.lon); break; }
    }
  }
  if (crs != null) {
    const lastC = R.crsBuf[R.crsBuf.length - 1];
    const u = lastC && t - lastC.t < 6000 ? lastC.u + C.wrap180(crs - ((lastC.u % 360) + 360) % 360) : crs;
    if (!lastC || t - lastC.t >= 6000) R.crsBuf = [];
    R.crsBuf.push({ t, u });
  }
  while (R.crsBuf.length && t - R.crsBuf[0].t > 6000) R.crsBuf.shift();
  R.omega = R.crsBuf.length >= 3 && t - R.crsBuf[0].t >= 2000 ? C.slope(R.crsBuf.map(o => o.t / 1000), R.crsBuf.map(o => o.u)) : NaN;
  if (hm && Number.isFinite(R.omega) && v > 5) R.est.addLat(v * R.omega * C.D2R, hm, hmF);
  // 加速度の符号（端末ごと）を覚える：前後（GPS の速度変化）とカーブの両方がはっきりしたとき、30 秒に 1 回まで
  if (R.hasLin && R.ax && Math.abs(R.ax.sgnObs) > 0.8 && R.est.W >= 3 && R.est.LW >= 3 && now - R.sgnT > 30000) {
    R.sgnT = now;
    devInfo.sgnE = Math.max(-10, Math.min(10, devInfo.sgnE + Math.sign(R.ax.sgnObs)));
    if (Math.abs(devInfo.sgnE) >= 3) devInfo.sgn = Math.sign(devInfo.sgnE);
    saveDev();
  }
  // ジャイロ：2 通りの軸の対応のうち GPS の方位の変化とよく合う方を使う（右回り＝＋に符号もそろえる）
  if (R.gy && Number.isFinite(R.omega) && v > 5) {
    let best = -1, bestR = 0;
    R.gy.forEach((g, k) => {
      const ys = g.buf.filter(o => o.t >= t - 4000);
      if (ys.length >= 10) { const ym = ys.reduce((a, o) => a + o.y, 0) / ys.length; g.sxy += ym * R.omega; g.sxx += ym * ym; g.syy += R.omega * R.omega; g.n++; }
      const r = g.sxx > 0 && g.syy > 0 ? g.sxy / Math.sqrt(g.sxx * g.syy) : 0, gain = g.sxx > 0 ? Math.abs(g.sxy / g.sxx) : 0;
      g.sg = g.sxy < 0 ? -1 : 1;
      if (g.n >= 10 && g.syy >= 10 && Math.abs(r) > 0.3 && gain > 0.7 && gain < 1.4 && Math.abs(r) > bestR) { best = k; bestR = Math.abs(r); }
    });
    R.gyroSel = best;
  }
}

function onPosErr(e) {
  $('#chipGps').textContent = e.code === 1 ? 'GPS 不許可' : 'GPS エラー';
  $('#chipGps').className = 'chip bad';
  if (e.code === 1) toast('位置情報が許可されていません。ブラウザの設定で許可してください。', 6000);
}

async function requestWake() {
  try { if ('wakeLock' in navigator) { R.wake = await navigator.wakeLock.request('screen'); } } catch (e) { /* 対応していない端末 */ }
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible' && R.rec) requestWake(); });

async function start() {
  // iPhone はボタンを押したときにモーションの許可を求める必要がある
  let motionPerm = 'granted';
  try {
    if (typeof DeviceMotionEvent !== 'undefined' && typeof DeviceMotionEvent.requestPermission === 'function') {
      motionPerm = await DeviceMotionEvent.requestPermission();
    }
  } catch (e) { motionPerm = 'error'; }
  if (motionPerm !== 'granted') toast('動きのセンサーが許可されませんでした。GPS だけで計測します。iPhone で許可し直すには、Safari のこのタブを閉じて開き直すか、設定 → アプリ → Safari → 詳細 → Web サイトデータ でこのサイトを消してください。', 9000);
  if (!('geolocation' in navigator)) { toast('この端末では位置情報が使えません'); }
  if (!window.isSecureContext) toast('https で開いていないためセンサーが使えない場合があります', 6000);
  resetLive();
  const t0 = Date.now();
  R.sess = { id: 'S' + t0, v: 3, name: '', start: t0, status: 'recording', gps: [], m: [], vz: [], rot: [], marks: [], ua: navigator.userAgent, settings: Object.assign({}, settings), dev: { sgn: devInfo.sgn, gmap: devInfo.gmap } };
  R.rec = true;
  window.addEventListener('devicemotion', onMotion);
  if ('geolocation' in navigator) R.watchId = navigator.geolocation.watchPosition(onPos, onPosErr, { enableHighAccuracy: true, maximumAge: 0, timeout: 20000 });
  requestWake();
  R.saveTimer = setInterval(saveNow, 60000);
  if (navigator.storage && navigator.storage.persist) navigator.storage.persist().catch(() => {});
  $('#btnStart').innerHTML = '<svg class="i" width="1em" height="1em" aria-hidden="true"><use href="#i-stop"/></svg>計測停止';
  $('#btnStart').classList.add('stop');
  $('#btnMark').disabled = false;
  $('#chipRec').classList.remove('hide');
}

let saveErrShown = false;
function saveNow() {
  if (!R.rec || !R.sess || !DB.db) return;
  sealVz();
  DB.put(R.sess).catch(e => { if (!saveErrShown) { saveErrShown = true; toast('途中保存に失敗しました：' + (e && e.message || e), 6000); } });
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'hidden') saveNow(); });
window.addEventListener('pagehide', saveNow);

let busy = false;
async function onStartStop() {
  if (busy) return;
  if (R.rec && !confirm('計測を止めて保存しますか？')) return;
  busy = true; $('#btnStart').disabled = true;
  try { await (R.rec ? stop() : start()); }
  catch (e) { toast('エラー：' + (e && e.message || e), 6000); }
  finally { busy = false; $('#btnStart').disabled = false; }
}

async function stop() {
  const s = R.sess;
  R.rec = false;
  window.removeEventListener('devicemotion', onMotion);
  if (R.watchId != null) navigator.geolocation.clearWatch(R.watchId);
  R.watchId = null;
  clearInterval(R.saveTimer);
  try { if (R.wake) await R.wake.release(); } catch (e) { }
  R.wake = null;
  sealVz();
  s.status = 'done';
  s.end = Date.now();
  s.dev = { sgn: devInfo.sgn, gmap: devInfo.gmap };   // 計測中に覚えた値
  $('#btnStart').innerHTML = '<svg class="i" width="1em" height="1em" aria-hidden="true"><use href="#i-play"/></svg>計測開始';
  $('#btnStart').classList.remove('stop');
  $('#btnMark').disabled = true;
  $('#chipRec').classList.add('hide');
  if (s.gps.length < 2 && s.m.length < 20) { toast('データが少ないため保存しませんでした'); if (DB.db) await DB.del(s.id).catch(() => {}); return; }
  const A = C.analyze(s, axOpt());
  s.sum = { dist: A.stats.dist, vmax: A.stats.vmax };
  if (!s.name) s.name = defaultName(s);
  try { if (!DB.db) throw new Error('保存領域なし'); await DB.put(s); } catch (e) {
    toast('保存できませんでした。JSON で書き出します。', 6000);
    await shareOrDownload(fileBase(s) + '.json', new Blob([JSON.stringify(s, jsonReplacer)], { type: 'application/json' }));
    return;
  }
  toast('保存しました');
  await openSession(s.id);
  showTab('graph');
  renderHist();
}

function defaultName(s) { return fmtDate(s.start) + ' の乗車'; }

function addMark() {
  if (!R.rec) return;
  const n = R.sess.marks.length + 1;
  R.sess.marks.push([Date.now() - R.sess.start, 'M' + n]);
  toast('マーク M' + n + ' を付けました');
}

// ---------- 計測画面の表示 ----------
function renderLive() {
  const v = curSpeed();
  $('#spd').textContent = Number.isFinite(v) ? (v * 3.6).toFixed(1) : '--.-';
  $('#spd').classList.toggle('est', R.vEst);
  let note;
  if (!R.rec) note = '「計測開始」を押すと計測します';
  else if (R.vEst) note = 'GPS が届かないため、センサーで推定中（橙色）';
  else if (!R.lastFix) note = 'GPS を探しています…';
  else note = `GPS 精度 ±${Math.round(R.lastFix.acc)} m`;
  $('#spdNote').textContent = note;
  // チップ
  const gc = $('#chipGps');
  if (R.lastFix && Date.now() - R.lastFix.t < 5000) { gc.textContent = `GPS ±${Math.round(R.lastFix.acc)}m`; gc.className = 'chip ' + (R.lastFix.acc <= 20 ? 'ok' : 'warn'); }
  else if (R.rec) { gc.textContent = 'GPS 受信なし'; gc.className = 'chip bad'; }
  else { gc.textContent = 'GPS —'; gc.className = 'chip'; }
  const sc = $('#chipSen');
  if (R.rec && R.motionOK && Date.now() - R.lastMT < 2000) { sc.textContent = `センサー ${Math.round(R.mHz)}Hz`; sc.className = 'chip ok'; }
  else if (R.rec) { sc.textContent = 'センサーなし'; sc.className = 'chip warn'; }
  else { sc.textContent = 'センサー —'; sc.className = 'chip'; }
  if (R.rec) $('#chipRec').textContent = '● ' + fmtDur((Date.now() - R.sess.start) / 1000);
  // 値
  const useSensor = R.motionOK && R.ax;
  const lon = useSensor ? R.lon : R.aG;
  $('#vLon').textContent = (useSensor && !R.ax.signed) ? '±' + Math.abs(accConv(lon)).toFixed(accDig()) : fmtAcc(lon);
  $('#vLonG').textContent = 'GPS: ' + fmtAcc(R.aG) + ' ' + accUnit();
  setBar('#barLon', lon, 1.5);
  $('#vLat').textContent = useSensor ? (R.ax.latSigned ? fmt(Math.abs(R.lat), 2) : '±' + fmt(Math.abs(R.lat), 2)) : '--';
  setBar('#barLat', useSensor && R.ax.latSigned ? R.lat : NaN, 1.0);
  // lat は「右向きが＋」の加速度。体は逆向き（右カーブなら左＝外側）へ押される
  $('#vLatSide').textContent = useSensor && Math.abs(R.lat) > 0.05 ? (R.ax.latSigned ? '体が' + (R.lat > 0 ? '左' : '右') + 'へ押される' : '左右は推定中') : ' ';
  $('#vVib').textContent = fmt(R.vib, 2);
  $('#vVibLv').textContent = vibLevel(R.vib);
  const vv = curSpeed();
  // 曲線半径：ジャイロがあればジャイロ（細かく、トンネルでも出る）、無ければ GPS
  const gyro = R.gyroSel >= 0 && Date.now() - R.lastMT < 2000 && Number.isFinite(R.yaw);
  const w = gyro ? R.yaw : R.omega;
  const Rr = vv > 5 && Math.abs(w) > 0.05 ? vv / (Math.abs(w) * C.D2R) : NaN;
  $('#vRLbl').textContent = gyro ? '曲線半径（ジャイロ）' : R.hasGyro && R.rec ? '曲線半径（GPS・ジャイロ照合中）' : '曲線半径（GPS）';
  $('#vR').textContent = !R.rec || !(vv > 8) ? '--' : Rr < 4000 ? Math.round(Rr) : '直線';
  const turn = w > 0 ? '右' : '左';
  $('#vCant').textContent = vv > 8 && Rr < 4000 ? turn + 'カーブ' + (gyro ? `・${Math.abs(R.yaw).toFixed(1)}°/s` : '') : ' ';
  // ジャーク・乗り心地
  const jOk = useSensor && R.ax.signed && Number.isFinite(R.jerk);
  $('#vJ').textContent = jOk ? (R.jerk > 0 ? '+' : '') + R.jerk.toFixed(2) : '--';
  setBar('#barJ', jOk ? R.jerk : NaN, 1.5);
  $('#vJLv').textContent = jOk ? (Math.abs(R.jerk) < 0.25 ? 'なめらか' : Math.abs(R.jerk) < 0.6 ? 'ふつう' : 'ガクッとくる') : (useSensor ? '前後の向きを推定中' : ' ');
  const awOk = R.rec && R.motionOK && Number.isFinite(R.aw);
  $('#vAw').textContent = awOk ? R.aw.toFixed(2) : '--';
  $('#vAwLv').textContent = awOk ? C.comfortLevel(R.aw) : ' ';
  $$('.uAcc').forEach(e => e.textContent = accUnit());
  // 統計
  const dur = R.rec ? (Date.now() - R.sess.start) / 1000 : NaN;
  $('#liveStats').innerHTML = statHTML([
    ['経過時間', fmtDur(dur), ''], ['距離', fmt(R.dist / 1000, 2), 'km'], ['最高速度', fmt(R.vmax * 3.6, 1), 'km/h'],
    ['最大加速', fmtAcc(R.amax, false), accUnit()], ['最大減速', fmtAcc(R.dmax, false), accUnit()], ['最大ジャーク', fmt(R.jmax, 2), 'm/s³'],
  ]);
  let an = '';
  if (R.rec && R.burst) an = 'スマホが動いています（止まったら向きを引き継ぎます）';
  else if (R.rec && R.ax) {
    const SRC = { gps: 'GPS の速度変化から自動で決定', 'gps+curve': 'GPS の速度変化とカーブから自動で決定', curve: 'カーブの向きから自動で決定', manual: '設定で指定',
      curveAxis: '軸はカーブから分かりました。前後は発車・停車を待っています', pca: '推定中（発車・停車・カーブを待っています）' };
    const dir = R.ax.signed ? C.describeDir(R.ax.fRaw, devInfo.sgn) : '';
    an = '前後の向き：' + (SRC[R.ax.src] || R.ax.src) + (dir ? `（進行方向＝${dir}）` : '') + (R.rotN ? `・持ち替え ${R.rotN} 回をジャイロで引き継ぎ` : '');
    if (!R.hasLin && R.motionOK) an += '／重力を除いた加速度が無い端末のため体感値を表示';
  }
  $('#axisNote').textContent = an;
  drawBall();
  drawLiveCharts();
}

function statHTML(items) {
  return items.map(([k, v, u]) => `<div><div class="k">${k}</div><div class="v">${v}<small>${u}</small></div></div>`).join('');
}
function setBar(sel, x, full) {
  const el = $(sel);
  if (!Number.isFinite(x)) { el.style.width = '0'; return; }
  const w = Math.min(50, Math.abs(x) / full * 50);
  el.style.width = w + '%';
  el.style.left = x >= 0 ? '50%' : (50 - w) + '%';
  el.className = x >= 0 ? 'pos' : 'neg';
}
function vibLevel(x) {
  if (!Number.isFinite(x)) return ' ';
  return x < 0.1 ? 'とても静か' : x < 0.2 ? '静か' : x < 0.35 ? 'ふつう' : x < 0.6 ? 'やや揺れる' : 'よく揺れる';
}

// ---------- 描画 ----------
function setupCanvas(cv) {
  const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

function timeTicks(min, max, n) {
  const span = max - min, steps = [1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600, 7200];
  const step = steps.find(st => span / st <= n) || 7200, out = [];
  for (let v = Math.ceil(min / step) * step; v <= max + 1e-9; v += step) out.push(v);
  return out;
}
function niceTicks(min, max, n) {
  const span = max - min;
  if (!(span > 0)) return [min];
  const s0 = span / n, mag = 10 ** Math.floor(Math.log10(s0)), r = s0 / mag;
  const step = (r < 1.5 ? 1 : r < 3 ? 2 : r < 7 ? 5 : 10) * mag;
  const out = [];
  for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-9; v += step) out.push(Math.abs(v) < step * 1e-9 ? 0 : v);
  return out;
}

// o: {x0,x1, series:[{x,y,color,width,mask?, dash?}], yMin,yMax, includeZero, minSpan, xFmt, yFmt, marks:[{x,label}], cursor}
function drawChart(cv, o) {
  const { ctx, w, h } = setupCanvas(cv);
  const L = 42, Rm = 8, T = 8, B = 18, pw = w - L - Rm, ph = h - T - B;
  if (pw < 20 || ph < 20) return;
  let lo = Infinity, hi = -Infinity;
  for (const s of o.series) for (let i = 0; i < s.x.length; i++) {
    const x = s.x[i]; if (x < o.x0 || x > o.x1) continue;
    const y = s.y[i]; if (!Number.isFinite(y) || (s.mask && !s.mask(i))) continue;
    if (y < lo) lo = y; if (y > hi) hi = y;
  }
  if (!Number.isFinite(lo)) { lo = 0; hi = 1; }
  if (o.includeZero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
  if (o.yMin != null) lo = o.yMin; if (o.yMax != null) hi = o.yMax;
  if (o.yMaxCap != null) hi = Math.min(hi, o.yMaxCap);
  const ms = o.minSpan || 1e-6;
  if (hi - lo < ms) { const c = (hi + lo) / 2; lo = c - ms / 2; hi = c + ms / 2; if (o.includeZero && lo > 0) { hi -= lo; lo = 0; } }
  const pad = (hi - lo) * 0.06;
  if (o.yMin == null && !(o.includeZero && lo === 0)) lo -= pad;
  if (o.yMax == null) hi += pad;
  const X = x => L + (x - o.x0) / (o.x1 - o.x0) * pw;
  const Y = y => T + (1 - (y - lo) / (hi - lo)) * ph;
  ctx.font = '10px system-ui, sans-serif';
  ctx.strokeStyle = css('--grid'); ctx.fillStyle = css('--muted'); ctx.lineWidth = 1;
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (const v of niceTicks(lo, hi, Math.max(2, Math.floor(ph / 32)))) {
    const y = Math.round(Y(v)) + 0.5;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
    ctx.fillText(o.yFmt ? o.yFmt(v) : +v.toPrecision(4), L - 4, y);
  }
  ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  for (const v of (o.timeAxis ? timeTicks : niceTicks)(o.x0, o.x1, Math.max(2, Math.floor(pw / 70)))) {
    const x = Math.round(X(v)) + 0.5;
    ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
    ctx.fillText(o.xFmt ? o.xFmt(v) : v, x, T + ph + 3);
  }
  if (lo < 0 && hi > 0) { ctx.strokeStyle = css('--muted'); ctx.beginPath(); ctx.moveTo(L, Y(0)); ctx.lineTo(L + pw, Y(0)); ctx.stroke(); }
  ctx.save();
  ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
  for (const m of o.marks || []) {
    if (m.x < o.x0 || m.x > o.x1) continue;
    ctx.strokeStyle = css('--c3'); ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(X(m.x), T); ctx.lineTo(X(m.x), T + ph); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = css('--c3'); ctx.textAlign = 'left'; ctx.fillText(m.label, X(m.x) + 2, T + 1);
  }
  for (const s of o.series) {
    ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 1.5; ctx.lineJoin = 'round';
    ctx.beginPath();
    let pen = false, col = -1, mn = 0, mx = 0, last = 0;
    const flush = () => { if (col >= 0) { if (!pen) { ctx.moveTo(col, mn); pen = true; } else ctx.lineTo(col, mn); if (mx !== mn) ctx.lineTo(col, mx); ctx.lineTo(col, last); } };
    for (let i = 0; i < s.x.length; i++) {
      const x = s.x[i];
      if (x < o.x0 || x > o.x1) continue;
      let y = s.y[i];
      if (!Number.isFinite(y) || (s.mask && !s.mask(i))) { flush(); col = -1; pen = false; continue; }
      if (o.yMaxCap != null && y > o.yMaxCap) y = o.yMaxCap;
      const px = Math.round(X(x) * 2) / 2, py = Y(y);
      if (px !== col) { flush(); col = px; mn = mx = last = py; }
      else { if (py < mn) mn = py; if (py > mx) mx = py; last = py; }
    }
    flush();
    ctx.stroke();
  }
  if (o.cursor != null && o.cursor >= o.x0 && o.cursor <= o.x1) {
    ctx.strokeStyle = css('--fg'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(X(o.cursor), T); ctx.lineTo(X(o.cursor), T + ph); ctx.stroke();
  }
  ctx.restore();
  cv._map = { L, pw, x0: o.x0, x1: o.x1 };
}

function drawBall() {
  const cv = $('#gball');
  const { ctx, w, h } = setupCanvas(cv);
  const cx = w / 2, cy = h / 2, r = Math.min(w, h) / 2 - 12, full = 2.0; // ±2 m/s²
  ctx.strokeStyle = css('--grid'); ctx.lineWidth = 1;
  for (const k of [0.25, 0.5, 0.75, 1]) { ctx.beginPath(); ctx.arc(cx, cy, r * k, 0, Math.PI * 2); ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(cx - r, cy); ctx.lineTo(cx + r, cy); ctx.moveTo(cx, cy - r); ctx.lineTo(cx, cy + r); ctx.stroke();
  ctx.fillStyle = css('--muted'); ctx.font = '10px system-ui'; ctx.textAlign = 'center';
  ctx.fillText('加速', cx, cy - r - 2); ctx.textBaseline = 'top'; ctx.fillText('減速', cx, cy + r + 2);
  ctx.textBaseline = 'middle'; ctx.textAlign = 'left'; ctx.fillText('右', cx + r + 2, cy); ctx.textAlign = 'right'; ctx.fillText('左', cx - r - 2, cy);
  const P = ([lo, la]) => [cx + Math.max(-1, Math.min(1, la / full)) * r, cy - Math.max(-1, Math.min(1, lo / full)) * r];
  ctx.strokeStyle = css('--c1'); ctx.globalAlpha = 0.4; ctx.beginPath();
  R.ball.forEach((b, i) => { const [x, y] = P(b); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); }); ctx.stroke(); ctx.globalAlpha = 1;
  if (R.ball.length) { const [x, y] = P(R.ball[R.ball.length - 1]); ctx.fillStyle = css('--c1'); ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI * 2); ctx.fill(); }
  ctx.fillStyle = css('--muted'); ctx.textAlign = 'left'; ctx.textBaseline = 'bottom'; ctx.fillText('外周 2 m/s²', 2, h - 1);
}

function drawLiveCharts() {
  const now = Date.now();
  const H = R.hist;
  const x = H.map(o => (o.t - now) / 1000), v = H.map(o => o.v * 3.6), lon = H.map(o => accConv(o.lon));
  const xf = s => s === 0 ? '今' : Math.round(s) + 's';
  drawChart($('#lcV'), { x0: -120, x1: 0, includeZero: true, minSpan: 20, xFmt: xf, timeAxis: true,
    series: [{ x, y: v, color: css('--c1'), mask: i => !H[i].est }, { x, y: v, color: css('--c4'), mask: i => H[i].est }] });
  drawChart($('#lcA'), { x0: -120, x1: 0, includeZero: true, minSpan: settings.accUnit === 'g' ? 0.1 : settings.accUnit === 'kmhs' ? 3 : 1, xFmt: xf, timeAxis: true,
    yFmt: v => +v.toFixed(2), series: [{ x, y: lon, color: css('--c2') }] });
}

// ---------- グラフ画面 ----------
const V = { sess: null, A: null, xMode: 't', r0: 0, r1: 1, cursor: null };

async function openSession(id) {
  const s = await DB.get(id);
  if (!s) { toast('記録が見つかりません'); return; }
  V.sess = s; V.r0 = 0; V.r1 = 1; V.cursor = null;
  $('#r0').value = 0; $('#r1').value = 1000;
  reanalyze();
}
function setA(A) {
  V.A = A;
  V.cache = { kmh: Array.from(A.v, v => v * 3.6), lat: Array.from(A.lat), latG: Array.from(A.latG), vib: Array.from(A.vib), R: Array.from(A.R),
    Rg: Array.from(A.Rg), jerk: Array.from(A.jerk), comfort: A.comfort ? Array.from(A.comfort) : [],
    t: Array.from(A.t), d: Array.from(A.dist, d => d / 1000), unit: null, specKey: null, spec: null };
}
function accCache() {
  const c = V.cache;
  if (c.unit !== settings.accUnit) { c.unit = settings.accUnit; c.aG = Array.from(V.A.aG, accConv); c.lon = Array.from(V.A.lon, accConv); }
  return c;
}
let rafPending = false;
function renderGraphSoon() { if (rafPending) return; rafPending = true; requestAnimationFrame(() => { rafPending = false; renderGraph(); }); }
function reanalyze() {
  if (!V.sess) return;
  setA(C.analyze(V.sess, axOpt()));
  renderGraph(); renderSections();
}

function xArr() { return V.xMode === 'd' ? V.cache.d : V.cache.t; }
function xRange() {
  const xs = xArr(), n = xs.length;
  if (!n) return [0, 1];
  const a = xs[0], b = xs[n - 1] > a ? xs[n - 1] : a + 1;
  const x0 = a + (b - a) * Math.min(V.r0, V.r1), x1 = a + (b - a) * Math.max(V.r0, V.r1);
  return [x0, x1 > x0 ? x1 : x0 + (b - a) / 1000];
}

function renderGraph() {
  const A = V.A;
  if (!A || !A.n || !V.cache) { $('#gTitle').textContent = '記録がありません（履歴から選んでください）'; return; }
  $('#gTitle').textContent = (V.sess.name || defaultName(V.sess)) + (V.sess.status === 'recording' ? '（計測中）' : '');
  const x = xArr(), [x0, x1] = xRange();
  const xFmt = V.xMode === 'd' ? (v => +v.toFixed(2) + 'km') : (v => fmtDur(v));
  const marks = (A.marks || []).map(([t, l]) => ({ x: V.xMode === 'd' ? A.dist[Math.min(A.n - 1, C.lowerBound(A.t, t / 1000))] / 1000 : t / 1000, label: l }));
  const common = { x0, x1, xFmt, marks, cursor: V.cursor, timeAxis: V.xMode === 't' };
  const c = accCache(), kmh = c.kmh;
  drawChart($('#cV'), Object.assign({}, common, { includeZero: true, minSpan: 20,
    series: [{ x, y: kmh, color: css('--c1'), mask: i => !A.est[i] }, { x, y: kmh, color: css('--c4'), mask: i => !!A.est[i] }] }));
  drawChart($('#cA'), Object.assign({}, common, { includeZero: true, minSpan: settings.accUnit === 'g' ? 0.1 : settings.accUnit === 'kmhs' ? 3 : 1, yFmt: v => +v.toFixed(2),
    series: [{ x, y: c.aG, color: css('--c3'), width: 1 }, { x, y: c.lon, color: css('--c2') }] }));
  drawChart($('#cL'), Object.assign({}, common, { includeZero: true, minSpan: 0.5, yFmt: v => +v.toFixed(2),
    series: [{ x, y: c.latG, color: css('--c3'), width: 1 }, { x, y: c.lat, color: css('--c5') }] }));
  drawChart($('#cZ'), Object.assign({}, common, { includeZero: true, minSpan: 0.2, yFmt: v => +v.toFixed(2), series: [{ x, y: c.vib, color: css('--c6') }] }));
  drawChart($('#cJ'), Object.assign({}, common, { includeZero: true, minSpan: 1, yFmt: v => +v.toFixed(2), series: [{ x, y: c.jerk, color: css('--c2') }] }));
  $('#cCLg').textContent = A.hasVz ? '総合' : '前後・左右のみ（上下の記録なし）';
  drawChart($('#cC'), Object.assign({}, common, { yMin: 0, minSpan: 0.4, yFmt: v => +v.toFixed(2), series: [{ x, y: c.comfort, color: css('--c1') }] }));
  drawChart($('#cR'), Object.assign({}, common, { yMin: 0, yMaxCap: 3000, minSpan: 200,
    series: [{ x, y: c.R, color: css('--c3'), width: 1 }, { x, y: c.Rg, color: css('--c5') }] }));
  drawSpectrum(x0, x1);
  drawMap();
  const S = A.stats;
  const ai = A.axisInfo;
  const unsigned = A.hasM && ai.some(a => !a.signed);
  $('#gStats').innerHTML = statHTML([
    ['所要時間', fmtDur(S.dur), ''], ['走行距離', fmt(S.dist / 1000, 2), 'km'], ['最高速度', fmt(S.vmax * 3.6, 1), 'km/h'],
    ['平均速度（走行中）', fmt(S.vavg * 3.6, 1), 'km/h'], ['最大加速度', fmtAcc(S.amax, false), accUnit()], ['最大減速度', fmtAcc(S.dmax, false), accUnit()],
    ['最大横加速度', fmt(S.latMax, 2), 'm/s²'], ['上下振動 RMS', fmt(S.vibRms, 2), 'm/s²'], ['駅間の数', S.nSec, ''],
    ['最大ジャーク', fmt(S.jerkMax, 2), 'm/s³'], [A.hasVz ? '乗り心地（走行中）' : '乗り心地（前後・左右のみ）', fmt(S.aw, 2), 'm/s² ' + C.comfortLevel(S.aw)], ['最小曲線半径（ジャイロ）', Number.isFinite(S.rgMin) ? Math.round(S.rgMin) : '--', 'm'],
  ]) + `<div class="full sub">${!A.hasM ? 'センサーの記録が無いため、加速度は GPS から計算しています。' : unsigned ? '⚠ 一部の時間は前後の向きが決まっていません（発車・停車・カーブが足りない）。設定で向きを指定するとはっきりします。' : '前後の向きは GPS の速度変化とカーブから自動で決めています' + (ai.length > 1 ? `（持ち替えなどで ${ai.length} 区切り）` : '') + (ai.some(a => a.dir) ? (new Set(ai.map(a => a.dir)).size === 1 ? `。進行方向＝${ai[0].dir}` : '。スマホの向きは区切りごとに異なります') : '') + '。'}</div>`;
  updateReadout();
}

// 表示範囲の揺れの周波数（Welch 法）。範囲が変わったときだけ計算し直す
function drawSpectrum(x0, x1) {
  const A = V.A, c = V.cache;
  const tA = V.xMode === 'd' ? A.t[Math.min(A.n - 1, C.lowerBound(c.d, x0))] : x0;
  const tB = V.xMode === 'd' ? A.t[Math.min(A.n - 1, C.lowerBound(c.d, x1))] : x1;
  const key = tA.toFixed(1) + '-' + tB.toFixed(1);
  if (c.specKey !== key) { c.specKey = key; c.spec = A.hasM ? C.spectrum(A, tA, tB) : null; }
  const sp = c.spec, note = $('#fNote');
  const fMax = sp && sp.z ? Math.min(30, sp.z.f[sp.z.f.length - 1]) : 5;
  const ser = [];
  const asd = o => Array.from(o.psd, p => Math.sqrt(p));
  if (sp && sp.y) ser.push({ x: Array.from(sp.y.f), y: asd(sp.y), color: css('--c5') });
  if (sp && sp.z) ser.push({ x: Array.from(sp.z.f), y: asd(sp.z), color: css('--c6') });
  drawChart($('#cF'), { x0: 0, x1: fMax, yMin: 0, minSpan: 0.01, xFmt: v => v + 'Hz', yFmt: v => +v.toPrecision(2), series: ser });
  if (!A.hasM) note.textContent = 'センサーの記録がありません。';
  else if (!sp || (!sp.z && !sp.y)) note.textContent = '表示範囲が短すぎます（10 秒以上にしてください）。' + (A.hasVz ? '' : ' この記録には上下の生の値がありません（v1.3 より前の記録）。');
  else note.textContent = `いちばん強い揺れ：上下 ${Number.isFinite(sp.peakZ) ? sp.peakZ.toFixed(1) + ' Hz' : '--'}・左右 ${Number.isFinite(sp.peakY) ? sp.peakY.toFixed(1) + ' Hz' : '--'}（縦軸は m/s²/√Hz。左右は約 4 Hz まで）` + (sp.z ? '' : (A.hasVz ? ' 上下はセンサーが遅い（15 Hz 未満）ため出せません。' : ' この記録には上下の生の値がありません（v1.3 より前の記録）。'));
}

function drawMap() {
  const cv = $('#cMap'), A = V.A, P = A.gps;
  const { ctx, w, h } = setupCanvas(cv);
  if (P.n < 2) { ctx.fillStyle = css('--muted'); ctx.fillText('GPS の記録がありません', 10, 20); return; }
  const [x0, x1] = xRange();
  // 表示範囲の GPS 点
  const tOf = V.xMode === 'd' ? (j => A.dist[Math.min(A.n - 1, C.lowerBound(A.t, P.t[j]))] / 1000) : (j => P.t[j]);
  const idx = []; for (let j = 0; j < P.n; j++) { const xx = tOf(j); if (xx >= x0 && xx <= x1 && Number.isFinite(P.lat[j]) && Number.isFinite(P.lon[j])) idx.push(j); }
  if (idx.length < 2) return;
  let la0 = Infinity, la1 = -Infinity, lo0 = Infinity, lo1 = -Infinity;
  for (const j of idx) { la0 = Math.min(la0, P.lat[j]); la1 = Math.max(la1, P.lat[j]); lo0 = Math.min(lo0, P.lon[j]); lo1 = Math.max(lo1, P.lon[j]); }
  const kx = Math.cos((la0 + la1) / 2 * C.D2R);
  const sw = Math.max(1e-6, (lo1 - lo0) * kx), sh = Math.max(1e-6, la1 - la0);
  const sc = Math.min((w - 20) / sw, (h - 20) / sh);
  const ox = (w - sw * sc) / 2, oy = (h - sh * sc) / 2;
  const X = lo => ox + (lo - lo0) * kx * sc, Y = la => h - oy - (la - la0) * sc;
  const vmax = Math.max(1, ...idx.map(j => Number.isFinite(P.v[j]) ? P.v[j] : 0));
  ctx.lineWidth = 3; ctx.lineCap = 'round';
  for (let q = 1; q < idx.length; q++) {
    const a = idx[q - 1], b = idx[q];
    if (P.t[b] - P.t[a] > 30) continue;
    const vv = Number.isFinite(P.v[b]) ? P.v[b] : 0;
    ctx.strokeStyle = `hsl(${225 + 130 * Math.min(1, vv / vmax)},70%,45%)`;
    ctx.beginPath(); ctx.moveTo(X(P.lon[a]), Y(P.lat[a])); ctx.lineTo(X(P.lon[b]), Y(P.lat[b])); ctx.stroke();
  }
  const dot = (j, c) => { ctx.fillStyle = c; ctx.beginPath(); ctx.arc(X(P.lon[j]), Y(P.lat[j]), 5, 0, Math.PI * 2); ctx.fill(); };
  dot(idx[0], css('--pos')); dot(idx[idx.length - 1], css('--neg'));
  if (V.cursor != null) {
    const t = V.xMode === 'd' ? A.t[Math.min(A.n - 1, C.lowerBound(V.cache.d, V.cursor))] : V.cursor;
    const j = Math.min(P.n - 1, C.lowerBound(P.t, t));
    ctx.strokeStyle = css('--fg'); ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(X(P.lon[j]), Y(P.lat[j]), 7, 0, Math.PI * 2); ctx.stroke();
  }
  ctx.fillStyle = css('--muted'); ctx.font = '10px system-ui'; ctx.textAlign = 'left';
  ctx.fillText(`青＝遅い → 赤＝速い（最高 ${(vmax * 3.6).toFixed(0)} km/h）・始点＝緑・終点＝赤`, 6, 12);
  const bar = [100, 200, 500, 1000, 2000, 5000, 10000].find(m => m * sc / 111320 > 50) || 10000;
  ctx.fillRect(w - 10 - bar * sc / 111320, h - 8, bar * sc / 111320, 2);
  ctx.textAlign = 'right'; ctx.fillText(bar >= 1000 ? bar / 1000 + ' km' : bar + ' m', w - 10, h - 12);
}

// マウスを乗せたとき（パソコン）。描き直しは 1 フレームに 1 回
function chartHover(ev) {
  const cv = ev.currentTarget, m = cv._map;
  if (!m || !V.A) return;
  const px = ev.clientX - cv.getBoundingClientRect().left;
  if (px < m.L || px > m.L + m.pw) return;
  V.cursor = m.x0 + (px - m.L) / m.pw * (m.x1 - m.x0);
  renderGraphSoon();
}
function chartTap(ev) {
  const cv = ev.currentTarget, m = cv._map;
  if (!m || !V.A) return;
  const r = cv.getBoundingClientRect();
  const px = (ev.touches ? ev.touches[0].clientX : ev.clientX) - r.left;
  const x = m.x0 + (px - m.L) / m.pw * (m.x1 - m.x0);
  V.cursor = Math.max(m.x0, Math.min(m.x1, x));
  renderGraph();
}

function updateReadout() {
  const A = V.A, el = $('#readout');
  if (!A || V.cursor == null) { el.textContent = 'グラフをタップすると、その時点の値を表示します'; return; }
  const i = Math.min(A.n - 1, V.xMode === 'd' ? C.lowerBound(V.cache.d, V.cursor) : C.lowerBound(A.t, V.cursor));
  el.innerHTML = `<b>${fmtClock(A.start + A.t[i] * 1000)}</b>（${fmtDur(A.t[i])}・${fmt(A.dist[i] / 1000, 2)} km）　速度 <b>${fmt(A.v[i] * 3.6, 1)}</b> km/h${A.est[i] ? '（推定）' : ''}
    ／前後 <b>${A.lonOk[i] ? fmtAcc(A.lon[i]) : '±' + fmt(Math.abs(accConv(A.lon[i])), accDig())}</b> ${accUnit()}（GPS ${fmtAcc(A.aG[i])}）／横（体感）${fmt(A.lat[i], 2)} m/s²（GPS 向心 ${fmt(A.latG[i], 2)}）／上下 ${fmt(A.vib[i], 2)}
    ／ジャーク ${fmt(A.jerk[i], 2)} m/s³${A.comfort ? `／乗り心地 ${fmt(A.comfort[i], 2)} m/s²` : ''}${A.yaw && Number.isFinite(A.yaw[i]) ? `／回転 ${fmt(A.yawSigned ? A.yaw[i] : Math.abs(A.yaw[i]), 2)} °/s` : ''}
    ${Number.isFinite(A.Rg[i]) ? `／曲線半径 約${Math.round(A.Rg[i])} m（ジャイロ）` : Number.isFinite(A.R[i]) ? `／曲線半径 約${Math.round(A.R[i])} m` : ''}${Number.isFinite(A.cant[i]) && A.cant[i] > 0 ? `・推定カント 約${Math.round(A.cant[i])} mm（目安）` : ''}`;
}

// ---------- 区間画面 ----------
function renderSections() {
  const A = V.A, box = $('#secList');
  if (!A) { box.innerHTML = '<p class="sub">記録を選ぶと、停車で区切った駅間ごとの成績を表示します。</p>'; return; }
  const secs = A.sections;
  let html = `<div class="sub">${esc(V.sess.name || '')}：8 秒以上止まったところを停車として区切っています。行をタップするとグラフでその区間を表示します。</div>`;
  if (!secs.length) html += '<p class="sub">走行区間が見つかりませんでした。</p>';
  else {
    html += '<div class="tblwrap"><table class="tbl"><thead><tr><th>#</th><th>発車</th><th>所要</th><th>距離<br>km</th><th>最高<br>km/h</th><th>平均<br>km/h</th><th>起動加速<br>' + accUnit() + '</th><th>最大減速<br>' + accUnit() + '</th><th>最大ジャーク<br>m/s³</th><th>乗り心地<br>m/s²' + (A.hasVz ? '' : '<br>前後・左右のみ') + '</th><th>停車</th></tr></thead><tbody>';
    secs.forEach((s, k) => {
      html += `<tr data-k="${k}"><td>${k + 1}</td><td>${fmtClock(A.start + s.t0 * 1000)}</td><td>${fmtDur(s.dur)}</td><td>${fmt(s.dist / 1000, 2)}</td><td>${fmt(s.vmax * 3.6, 1)}</td><td>${fmt(s.vavg * 3.6, 1)}</td><td>${fmtAcc(s.startAcc, false)}</td><td>${fmtAcc(s.dmax, false)}</td><td>${fmt(s.jerkMax, 2)}</td><td>${fmt(s.aw, 2)}</td><td>${Number.isFinite(s.dwell) ? fmtDur(s.dwell) : ''}</td></tr>`;
    });
    html += '</tbody></table></div><div class="sub">起動加速＝3→30 km/h の平均（速度から）。最大減速＝前後加速度（センサーがあればセンサーの 1 秒平均、無ければ GPS）で最も強い減速。前後の向きが決まっていない時間は除く。乗り心地＝ISO 2631 の補正加速度（前後・左右・上下の合計、走行中の平均）。</div>';
  }
  if ((A.marks || []).length) {
    html += '<h3>マーク</h3><div class="tblwrap"><table class="tbl"><thead><tr><th>名前</th><th>時刻</th><th>距離 km</th><th>速度 km/h</th></tr></thead><tbody>';
    for (const [t, l] of A.marks) {
      const i = Math.min(A.n - 1, C.lowerBound(A.t, t / 1000));
      html += `<tr><td>${esc(l)}</td><td>${fmtClock(A.start + t)}</td><td>${fmt(A.dist[i] / 1000, 2)}</td><td>${fmt(A.v[i] * 3.6, 1)}</td></tr>`;
    }
    html += '</tbody></table></div>';
  }
  box.innerHTML = html;
  $$('tr[data-k]', box).forEach(tr => tr.onclick = () => {
    const s = secs[+tr.dataset.k];
    const t0 = A.t[0], T = A.t[A.n - 1] - t0 || 1;
    V.xMode = 't'; $$('#xMode button').forEach(b => b.classList.toggle('on', b.dataset.x === 't'));
    V.r0 = Math.max(0, (s.t0 - t0 - 10) / T); V.r1 = Math.min(1, (s.t1 - t0 + 10) / T);
    $('#r0').value = Math.round(V.r0 * 1000); $('#r1').value = Math.round(V.r1 * 1000);
    V.cursor = null;
    showTab('graph');
  });
}

// ---------- 履歴 ----------
async function renderHist() {
  const list = (await DB.list()).sort((a, b) => b.start - a.start);
  const box = $('#histList');
  if (!list.length) { box.innerHTML = '<p class="sub">まだ記録がありません。</p>'; return; }
  box.innerHTML = list.map(m => `<div class="card hist" data-id="${m.id}">
    <div class="hname">${esc(m.name || fmtDate(m.start))}${m.status === 'interrupted' ? ' <span class="chip warn">途中で終了</span>' : ''}${R.rec && R.sess && R.sess.id === m.id ? ' <span class="chip rec">計測中</span>' : ''}</div>
    <div class="sub">${fmtDate(m.start)}・${fmtDur(m.dur)}${Number.isFinite(m.dist) ? '・' + (m.dist / 1000).toFixed(2) + ' km' : ''}${Number.isFinite(m.vmax) ? '・最高 ' + (m.vmax * 3.6).toFixed(0) + ' km/h' : ''}</div>
    <div class="hbtn"><button data-a="open" class="primary">開く</button><button data-a="ren">名前</button><button data-a="csv">CSV</button><button data-a="json">JSON</button><button data-a="del" class="danger">削除</button></div></div>`).join('');
  $$('.hist', box).forEach(card => card.onclick = async ev => {
    const a = ev.target.dataset && ev.target.dataset.a; if (!a) return;
    const id = card.dataset.id;
    if (a === 'open') { await openSession(id); showTab('graph'); }
    if (a === 'ren') {
      const s = await DB.get(id); const nm = prompt('名前', s.name || ''); if (nm == null) return;
      s.name = nm.trim();
      const live = R.rec && R.sess && R.sess.id === id;
      if (live) R.sess.name = s.name;
      await DB.put(live ? R.sess : s);
      if (V.sess && V.sess.id === id) V.sess.name = s.name; renderHist();
    }
    if (a === 'csv' || a === 'json') {
      const key = id + a, ready = prepared.get(key);
      if (ready) { prepared.delete(key); ev.target.textContent = a.toUpperCase(); shareOrDownload(ready.name, ready.blob); return; }
      ev.target.textContent = '準備中…';
      const s = await DB.get(id);
      const blob = a === 'csv' ? new Blob([C.toCSV(C.analyze(s, axOpt()))], { type: 'text/csv' }) : new Blob([JSON.stringify(s, jsonReplacer)], { type: 'application/json' });
      const name = fileBase(s) + '.' + a;
      if (navigator.canShare && navigator.canShare({ files: [new File([blob], name, { type: blob.type })] })) {
        // iPhone は「押してすぐ」でないと共有画面が出ないので、準備してからもう一度押してもらう
        prepared.set(key, { name, blob }); ev.target.textContent = a.toUpperCase() + 'を送る'; toast('準備できました。もう一度押すと共有します');
      } else { ev.target.textContent = a.toUpperCase(); shareOrDownload(name, blob); }
    }
    if (a === 'del') {
      if (R.rec && R.sess && R.sess.id === id) { toast('計測中の記録は消せません'); return; }
      if (!confirm('この記録を削除します。元に戻せません。よろしいですか？')) return;
      await DB.del(id); if (V.sess && V.sess.id === id) { V.sess = null; V.A = null; } renderHist();
    }
  });
}
const prepared = new Map();
function fileBase(s) {
  const d = new Date(s.start);
  return `乗車_${d.getFullYear()}${String(d.getMonth() + 1).padStart(2, '0')}${String(d.getDate()).padStart(2, '0')}_${String(d.getHours()).padStart(2, '0')}${String(d.getMinutes()).padStart(2, '0')}`;
}
async function shareOrDownload(name, blob) {
  try {
    const file = new File([blob], name, { type: blob.type });
    if (navigator.canShare && navigator.canShare({ files: [file] })) { await navigator.share({ files: [file], title: name }); return; }
  } catch (e) { if (e && e.name === 'AbortError') return; }
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob); a.download = name; document.body.appendChild(a); a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 2000);
}
// 1 件の記録・「すべて書き出す」のまとめファイルのどちらも読み込める。複数ファイルも可
async function importFiles(files) {
  let ok = 0, ng = 0, skip = 0, live = 0, last = null, why = '';
  for (const file of files) {
    let obj;
    try { obj = JSON.parse(await file.text()); } catch (e) { ng++; continue; }
    const list = obj && obj.type === 'rra-bundle' && Array.isArray(obj.sessions) ? obj.sessions : [obj];
    for (let i = 0; i < list.length; i++) {
      const s = list[i]; list[i] = null;
      const r = await importSession(s, list.length > 1 || files.length > 1);
      if (r === 'ok') { ok++; last = s.id; } else if (r === 'skip') skip++; else if (r === 'live') live++; else { ng++; why = r; }
    }
  }
  if (!ok && !skip && !live) { toast('読み込めませんでした' + (why && why !== 'ng' ? '：' + why : '（JSON の形式が違います）'), 5000); return; }
  toast(`${ok} 件読み込みました` + (skip ? `（同じ記録 ${skip} 件は飛ばしました）` : '') + (live ? `（計測中の記録 ${live} 件は飛ばしました）` : '') + (ng ? `・${ng} 件は読み込めませんでした` : ''), 5000);
  renderHist();
  if (ok === 1 && last) { await openSession(last); showTab('graph'); }
}
async function importSession(s, many) {
  try {
    if (!s || !s.start || !Array.isArray(s.gps)) throw new Error('形式が違います');
    s.id = s.id || 'S' + s.start; s.m = s.m || [];
    s.vz = (s.vz || []).filter(b => b && b.b && b.z).map(b => ({ b: Int32Array.from(b.b), z: Int16Array.from(b.z) }));
    if (R.rec && R.sess && R.sess.id === s.id) return 'live';
    if (await DB.get(s.id) && (many || !confirm('同じ記録がすでにあります。上書きしますか？'))) return 'skip';
    s.marks = s.marks || []; s.status = 'done';
    if (!s.sum) { const A = C.analyze(s, axOpt()); s.sum = { dist: A.stats.dist, vmax: A.stats.vmax }; }
    await DB.put(s); return 'ok';
  } catch (e) { return (e && e.message) || 'ng'; }
}
let allReady = null;
async function exportAll() {
  const btn = $('#btnExportAll');
  if (allReady) { const r = allReady; allReady = null; btn.textContent = 'すべて書き出す'; await shareOrDownload(r.name, r.blob); return; }
  const all = await DB.list(), liveId = R.rec && R.sess ? R.sess.id : null;
  const list = all.filter(m => m.id !== liveId);
  if (!list.length) { toast(liveId ? '計測中の記録しかありません（止めてから書き出してください）' : '書き出す記録がありません'); return; }
  btn.textContent = '準備中…';
  // 1 件ずつ文字列にして Blob の部品にする（全件を一度にメモリに載せない）
  const parts = [`{"type":"rra-bundle","app":"${APP_VERSION}","sessions":[`];
  let n = 0;
  for (const m of list) {
    const s = await DB.get(m.id); if (!s) continue;
    if (n) parts.push(',');
    parts.push(new Blob([JSON.stringify(s, jsonReplacer)])); n++;
  }
  parts.push(']}');
  const blob = new Blob(parts, { type: 'application/json' });
  const d = new Date(), p = x => String(x).padStart(2, '0');
  const name = `乗車記録_全${n}件_${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}.json`;
  const note = liveId ? '（計測中の記録は含みません）' : '';
  if (navigator.canShare && navigator.canShare({ files: [new File([blob], name, { type: blob.type })] })) {
    // iPhone は「押してすぐ」でないと共有画面が出ないので、準備してからもう一度押してもらう
    allReady = { name, blob }; btn.textContent = `${n} 件を送る`; toast('準備できました。もう一度押すと共有します' + note, 5000);
  } else { btn.textContent = 'すべて書き出す'; if (note) toast(note); await shareOrDownload(name, blob); }
}

// パソコン（マウス操作・センサー無し）の判定
const IS_MOBILE = /Android|iPhone|iPad|iPod/i.test(navigator.userAgent) || (/Macintosh/.test(navigator.userAgent) && navigator.maxTouchPoints > 1);
const IS_PC = !IS_MOBILE && matchMedia('(any-hover: hover)').matches;

// ---------- 共通 ----------
let toastTimer;
function toast(msg, ms = 3000) {
  const el = $('#toast'); el.textContent = msg; el.classList.add('show');
  clearTimeout(toastTimer); toastTimer = setTimeout(() => el.classList.remove('show'), ms);
}
function showTab(name) {
  $$('.tab').forEach(t => t.classList.toggle('active', t.id === 'tab-' + name));
  $$('#nav button').forEach(b => b.classList.toggle('on', b.dataset.tab === name));
  window.scrollTo(0, 0);
  if (name === 'graph') { if (R.rec && (!V.sess || V.sess.id === R.sess.id)) { V.sess = R.sess; setA(C.analyze(R.sess, axOpt())); renderSections(); } renderGraph(); }
  if (name === 'sec') renderSections();
  if (name === 'hist') renderHist();
}

function bindSettings() {
  const f = $('#setForm');
  f.axisMode.value = settings.axisMode; f.accUnit.value = settings.accUnit; f.gauge.value = String(settings.gauge);
  f.invLon.checked = settings.invLon; f.invLat.checked = settings.invLat;
  f.onchange = () => {
    settings.axisMode = f.axisMode.value; settings.accUnit = f.accUnit.value; settings.gauge = +f.gauge.value;
    settings.invLon = f.invLon.checked; settings.invLat = f.invLat.checked;
    saveSettings(); if (V.sess) reanalyze();
  };
}

async function init() {
  try { await DB.open(); } catch (e) { toast('保存領域が開けません（プライベートモード？）', 6000); }
  // 前回途中で終わった記録の印を直す
  try {
    for (const m of await DB.list()) if (m.status === 'recording') {
      const s = await DB.get(m.id); s.status = 'interrupted';
      try { const A = C.analyze(s, axOpt()); s.sum = { dist: A.stats.dist, vmax: A.stats.vmax }; } catch (e) { }
      if (!s.name) s.name = defaultName(s);
      await DB.put(s);
    }
  } catch (e) { }
  $('#btnStart').onclick = onStartStop;
  $('#btnMark').onclick = addMark;
  $$('#nav button').forEach(b => b.onclick = () => showTab(b.dataset.tab));
  $$('#xMode button').forEach(b => b.onclick = () => { V.xMode = b.dataset.x; V.cursor = null; $$('#xMode button').forEach(x => x.classList.toggle('on', x === b)); renderGraph(); });
  const onRange = () => { V.r0 = +$('#r0').value / 1000; V.r1 = +$('#r1').value / 1000; V.cursor = null; renderGraphSoon(); };
  $('#r0').oninput = onRange; $('#r1').oninput = onRange;
  $('#rAll').onclick = () => { $('#r0').value = 0; $('#r1').value = 1000; onRange(); };
  $$('canvas.chart').forEach(cv => { if (cv.id !== 'cF') cv.addEventListener('click', chartTap); });
  $('#btnImport').onclick = () => $('#fileImport').click();
  $('#fileImport').onchange = e => { if (e.target.files.length) importFiles([...e.target.files]); e.target.value = ''; };
  $('#btnExportAll').onclick = () => exportAll().catch(e => toast('書き出せませんでした：' + (e && e.message || e), 5000));
  // ドラッグ＆ドロップで読み込み（主にパソコン）
  let dragN = 0;
  const hasFiles = e => e.dataTransfer && [...e.dataTransfer.types].includes('Files');
  window.addEventListener('dragenter', e => { if (!hasFiles(e)) return; e.preventDefault(); dragN++; $('#drop').classList.add('show'); });
  window.addEventListener('dragover', e => { if (hasFiles(e)) e.preventDefault(); });
  window.addEventListener('dragleave', e => { if (!hasFiles(e)) return; if (--dragN <= 0) { dragN = 0; $('#drop').classList.remove('show'); } });
  window.addEventListener('drop', e => {
    if (!hasFiles(e)) return; e.preventDefault(); dragN = 0; $('#drop').classList.remove('show');
    const fs = [...e.dataTransfer.files].filter(f => /\.json$/i.test(f.name) || f.type === 'application/json');
    if (fs.length) importFiles(fs); else toast('JSON ファイルを入れてください（CSV は読み込めません）', 5000);
  });
  // パソコン：案内を出す・マウスを乗せた時点の値を表示・キーで時点を動かす
  if (IS_PC) $('#pcNote').classList.remove('hide');
  const setHdr = () => document.documentElement.style.setProperty('--hdr', $('#top').offsetHeight + 'px'); setHdr(); window.addEventListener('resize', setHdr);
  $('#pcImport').onclick = () => $('#fileImport').click();
  $('#pcHist').onclick = () => showTab('hist');
  $$('canvas.chart').forEach(cv => { if (cv.id !== 'cF') cv.addEventListener('pointermove', e => { if (e.pointerType === 'mouse' && e.buttons === 0) chartHover(e); }); });
  {
    document.addEventListener('keydown', e => {
      if (e.altKey || e.ctrlKey || e.metaKey) return;
      if (!$('#tab-graph').classList.contains('active') || !V.A || /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
      if (e.key === 'Escape') { V.cursor = null; renderGraphSoon(); return; }
      if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
      const m = $('#cV')._map; if (!m) return;
      const span = m.x1 - m.x0, step = span * (e.shiftKey ? 0.05 : 0.005) * (e.key === 'ArrowLeft' ? -1 : 1);
      V.cursor = Math.max(m.x0, Math.min(m.x1, (V.cursor == null ? m.x0 + span / 2 : V.cursor) + step));
      e.preventDefault(); renderGraphSoon();
    });
  }
  bindSettings();
  window.addEventListener('resize', () => { if ($('#tab-graph').classList.contains('active')) renderGraphSoon(); });
  setInterval(() => { if ($('#tab-live').classList.contains('active')) renderLive(); }, 200);
  setInterval(() => { if (R.rec && V.sess && R.sess && V.sess.id === R.sess.id && $('#tab-graph').classList.contains('active')) { setA(C.analyze(R.sess, axOpt())); renderGraph(); } }, 30000);
  window.addEventListener('beforeunload', e => { if (R.rec) { saveNow(); e.preventDefault(); e.returnValue = ''; } });
  renderLive(); renderHist(); renderSections();
  if ('serviceWorker' in navigator && location.protocol !== 'file:') navigator.serviceWorker.register('sw.js').catch(() => {});
  $('#ver').textContent = 'v' + APP_VERSION;
}
const APP_VERSION = '1.5.0';
init();
