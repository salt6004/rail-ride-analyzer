/* 鉄道乗車アナライザー — 計算部分（UI に依存しない。node でもテストできる） */
'use strict';
(function (root) {
  const G0 = 9.80665;
  const D2R = Math.PI / 180;

  // ---------- ベクトル ----------
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
  const norm = a => Math.hypot(a[0], a[1], a[2]);
  const unit = a => { const n = norm(a); return n > 1e-9 ? mul(a, 1 / n) : [0, 0, 0]; };
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const projH = (v, g) => sub(v, mul(g, dot(v, g)));   // g に垂直な成分（g は単位ベクトル）
  // 端末の軸（W3C: x=右, y=上端, z=画面の手前）
  const DEV = { top: [0, 1, 0], bottom: [0, -1, 0], right: [1, 0, 0], left: [-1, 0, 0] };

  // 一次遅れフィルタ
  const lp = (prev, x, dt, tau) => (prev == null || !Number.isFinite(prev)) ? x : prev + (x - prev) * (1 - Math.exp(-dt / tau));
  const lpv = (prev, x, dt, tau) => {
    if (!prev) return x.slice();
    const k = 1 - Math.exp(-dt / tau);
    return [prev[0] + (x[0] - prev[0]) * k, prev[1] + (x[1] - prev[1]) * k, prev[2] + (x[2] - prev[2]) * k];
  };

  // ---------- 地理 ----------
  function hav(lat1, lon1, lat2, lon2) {
    const R = 6371008.8;
    const dLat = (lat2 - lat1) * D2R, dLon = (lon2 - lon1) * D2R;
    const a = Math.sin(dLat / 2) ** 2 + Math.cos(lat1 * D2R) * Math.cos(lat2 * D2R) * Math.sin(dLon / 2) ** 2;
    return 2 * R * Math.asin(Math.min(1, Math.sqrt(a)));
  }
  function bearing(lat1, lon1, lat2, lon2) {
    const y = Math.sin((lon2 - lon1) * D2R) * Math.cos(lat2 * D2R);
    const x = Math.cos(lat1 * D2R) * Math.sin(lat2 * D2R) - Math.sin(lat1 * D2R) * Math.cos(lat2 * D2R) * Math.cos((lon2 - lon1) * D2R);
    return (Math.atan2(y, x) / D2R + 360) % 360;
  }
  const wrap180 = d => ((d % 360) + 540) % 360 - 180;

  // 最小二乗の傾き
  function slope(ts, vs) {
    const n = ts.length;
    if (n < 3) return NaN;
    let mt = 0, mv = 0;
    for (let i = 0; i < n; i++) { mt += ts[i]; mv += vs[i]; }
    mt /= n; mv /= n;
    let num = 0, den = 0;
    for (let i = 0; i < n; i++) { const d = ts[i] - mt; num += d * (vs[i] - mv); den += d * d; }
    return den > 1e-9 ? num / den : NaN;
  }

  // ---------- 前後・左右の向きの推定 ----------
  // 水平加速度ベクトル h（端末座標）と GPS の速度変化 aG の相関から「進行方向」を、
  // GPS の向きの変化（v·ω）との相関から「右方向」を求める。
  class AxisEst {
    constructor(decay) { this.decay = decay == null ? 1 : decay; this.reset(); }
    reset() {
      this.C = [0, 0, 0, 0, 0, 0];      // 共分散（xx,yy,zz,xy,xz,yz）
      this.M = [0, 0, 0]; this.W = 0; this.nP = 0; // 前後
      this.Lv = [0, 0, 0]; this.LvF = [0, 0, 0]; this.LW = 0; // 左右
      this.f = null;
    }
    addH(h) {
      const d = this.decay === 1 ? 1 : Math.pow(this.decay, 0.1), C = this.C;
      C[0] = C[0] * d + h[0] * h[0]; C[1] = C[1] * d + h[1] * h[1]; C[2] = C[2] * d + h[2] * h[2];
      C[3] = C[3] * d + h[0] * h[1]; C[4] = C[4] * d + h[0] * h[2]; C[5] = C[5] * d + h[1] * h[2];
    }
    addPair(aG, h) {
      const d = this.decay;
      this.M = add(mul(this.M, d), mul(h, aG)); this.W = this.W * d + aG * aG; this.nP++;
    }
    addLat(y, h, hF) {
      const d = this.decay;
      this.Lv = add(mul(this.Lv, d), mul(h, y));
      this.LvF = add(mul(this.LvF, d), mul(hF, y));
      this.LW = this.LW * d + y * y;
    }
    pca(g) {
      const C = this.C;
      let v = this.f ? this.f.slice() : unit(projH([1, 0.3, 0.1], g));
      for (let k = 0; k < 30; k++) {
        const w = [C[0] * v[0] + C[3] * v[1] + C[4] * v[2], C[3] * v[0] + C[1] * v[1] + C[5] * v[2], C[4] * v[0] + C[5] * v[1] + C[2] * v[2]];
        const nv = unit(projH(w, g));
        if (norm(nv) < 0.5) break;
        v = nv;
      }
      return v;
    }
    // g: 今の重力方向（単位）、gRef: 端末を置いた姿勢の基準の重力方向（単位）
    solve(g, gRef, opt) {
      opt = opt || {};
      let f, signed = false, src = 'pca';
      const mH = projH(this.M, g);
      if (opt.axisMode && opt.axisMode !== 'auto' && DEV[opt.axisMode]) {
        f = unit(projH(DEV[opt.axisMode], g)); signed = true; src = 'manual';
        if (norm(f) < 0.5) { f = this.pca(g); signed = false; src = 'pca'; }
        // 端末によって加速度の符号が逆のことがあるので、GPS と照合できるときは符号だけ合わせる
        else if (this.W >= 1.0 && this.nP >= 8 && dot(mH, f) < 0) f = mul(f, -1);
      } else if (this.W >= 1.0 && this.nP >= 8 && norm(mH) > 0.3 * this.W) {
        f = unit(mH); signed = true; src = 'gps';
      } else {
        f = this.pca(g);
        if (this.f && dot(f, this.f) < 0) f = mul(f, -1);
      }
      if (norm(f) < 0.5) f = unit(projH([0, 1, 0], g));
      this.f = f;
      let l = unit(cross(f, g));   // 仮の右方向
      const latSigned = this.LW >= 0.5;
      if (latSigned) {
        const lv = projH(projH(this.Lv, g), f);
        if (dot(lv, l) < 0) l = mul(l, -1);
      }
      // 体感（車体の座標）の前後・左右
      let f0 = unit(projH(f, gRef));
      if (norm(f0) < 0.5) f0 = f;
      let l0 = unit(cross(f0, gRef));
      if (latSigned && norm(projH(this.LvF, gRef)) > 1e-6) {
        if (dot(this.LvF, l0) < 0) l0 = mul(l0, -1);
      } else if (dot(l0, l) < 0) l0 = mul(l0, -1);
      if (opt.invLon) { f = mul(f, -1); f0 = mul(f0, -1); }
      if (opt.invLat) { l = mul(l, -1); l0 = mul(l0, -1); }
      return { f, l, f0, l0, signed, latSigned, src };
    }
  }

  // ---------- GPS の前処理 ----------
  // gps 行: [t(ms), lat, lon, acc(m), spd(m/s, -1=なし), hdg(deg, -1=なし), alt]
  function prepGps(G) {
    const t = [], lat = [], lon = [], acc = [], v = [], hd = [];
    for (const r of G || []) {
      const [tm, la, lo, ac, spd, hdg] = r;
      if (!(ac <= 50) || !Number.isFinite(la) || !Number.isFinite(lo)) continue;
      const ts = tm / 1000;
      let vv = spd >= 0 ? spd : null;
      const k = t.length - 1;
      if (vv == null && k >= 0) {
        const dt = ts - t[k];
        if (dt > 0.5 && dt < 6 && ac < 30 && acc[k] < 30) vv = hav(lat[k], lon[k], la, lo) / dt;
      }
      // あり得ない速度変化（>4 m/s²）は外れ値として捨てる
      if (vv != null) {
        for (let j = k; j >= 0 && ts - t[j] < 10; j--) {
          if (Number.isFinite(v[j])) { if (Math.abs(vv - v[j]) / Math.max(0.5, ts - t[j]) > 4) vv = null; break; }
        }
      }
      if (k >= 0 && ts <= t[k]) continue;
      t.push(ts); lat.push(la); lon.push(lo); acc.push(ac); v.push(vv == null ? NaN : vv); hd.push(hdg >= 0 ? hdg : NaN);
    }
    const n = t.length;
    // GPS 加速度（前後 2 秒の回帰）
    const aG = new Array(n).fill(NaN);
    for (let i = 0; i < n; i++) {
      const ts = [], vs = [];
      for (let j = i; j >= 0 && t[i] - t[j] <= 2; j--) if (Number.isFinite(v[j])) { ts.push(t[j]); vs.push(v[j]); }
      for (let j = i + 1; j < n && t[j] - t[i] <= 2; j++) if (Number.isFinite(v[j])) { ts.push(t[j]); vs.push(v[j]); }
      if (ts.length >= 3 && Math.max(...ts) - Math.min(...ts) >= 1.5) aG[i] = slope(ts, vs);
    }
    // 進行方位 → 角速度 ω (deg/s)
    const crs = new Array(n).fill(NaN);
    for (let i = 0; i < n; i++) {
      if (!(v[i] > 3)) continue;
      if (Number.isFinite(hd[i])) { crs[i] = hd[i]; continue; }
      for (let j = i - 1; j >= 0 && t[i] - t[j] <= 5; j--) {
        if (hav(lat[j], lon[j], lat[i], lon[i]) > 8) { crs[i] = bearing(lat[j], lon[j], lat[i], lon[i]); break; }
      }
    }
    const un = new Array(n).fill(NaN);
    let prev = NaN, prevT = -1e9;
    for (let i = 0; i < n; i++) {
      if (!Number.isFinite(crs[i])) continue;
      if (Number.isFinite(prev) && t[i] - prevT < 6) un[i] = prev + wrap180(crs[i] - (((prev % 360) + 360) % 360));
      else un[i] = crs[i] + (Number.isFinite(prev) ? Math.ceil((prev + 720) / 360) * 360 : 0); // 途切れたら別の系列にする（360 の倍数ずらす）
      prev = un[i]; prevT = t[i];
    }
    const om = new Array(n).fill(NaN);
    for (let i = 0; i < n; i++) {
      if (!Number.isFinite(un[i])) continue;
      const ts = [], vs = [];
      for (let j = i; j >= 0 && t[i] - t[j] <= 3; j--) if (Number.isFinite(un[j]) && Math.abs(un[j] - un[i]) < 90) { ts.push(t[j]); vs.push(un[j]); }
      for (let j = i + 1; j < n && t[j] - t[i] <= 3; j++) if (Number.isFinite(un[j]) && Math.abs(un[j] - un[i]) < 90) { ts.push(t[j]); vs.push(un[j]); }
      if (ts.length >= 3 && Math.max(...ts) - Math.min(...ts) >= 2) om[i] = slope(ts, vs);
    }
    return { t, lat, lon, acc, v, aG, om, n };
  }

  // 並んだ時刻 ts から x 以上の最初の添字
  function lowerBound(ts, x) { let lo = 0, hi = ts.length; while (lo < hi) { const m = (lo + hi) >> 1; if (ts[m] < x) lo = m + 1; else hi = m; } return lo; }

  // 中央移動平均（NaN を飛ばす）
  function movAvg(arr, half) {
    const n = arr.length, out = new Float64Array(n).fill(NaN);
    let s = 0, c = 0;
    const ok = x => Number.isFinite(x);
    for (let i = 0; i < Math.min(n, half); i++) if (ok(arr[i])) { s += arr[i]; c++; }
    for (let i = 0; i < n; i++) {
      const a = i + half, r = i - half - 1;
      if (a < n && ok(arr[a])) { s += arr[a]; c++; }
      if (r >= 0 && ok(arr[r])) { s -= arr[r]; c--; }
      out[i] = c > 0 && ok(arr[i]) ? s / c : NaN;
    }
    return out;
  }

  // 補間（gap 秒を超える間は NaN）
  function interpAt(gt, gy, x, gap) {
    const n = gt.length; if (!n) return NaN;
    const k = lowerBound(gt, x);
    if (k < n && gt[k] === x) return gy[k];
    if (k === 0 || k >= n) return NaN;
    const t0 = gt[k - 1], t1 = gt[k];
    if (t1 - t0 > gap || !Number.isFinite(gy[k - 1]) || !Number.isFinite(gy[k])) return NaN;
    return gy[k - 1] + (gy[k] - gy[k - 1]) * (x - t0) / (t1 - t0);
  }

  // ---------- 乗り心地（ISO 2631-1 の周波数補正） ----------
  // アナログの 2 次式 (b2 s² + b1 s + b0)/(a2 s² + a1 s + a0) を双一次変換（w0 で周波数を合わせる）
  function biquad(b, a, w0, fs) {
    const K = w0 / Math.tan(w0 / (2 * fs)), K2 = K * K;
    const B0 = b[0] * K2 + b[1] * K + b[2], B1 = 2 * (b[2] - b[0] * K2), B2 = b[0] * K2 - b[1] * K + b[2];
    const A0 = a[0] * K2 + a[1] * K + a[2], A1 = 2 * (a[2] - a[0] * K2), A2 = a[0] * K2 - a[1] * K + a[2];
    return [B0 / A0, B1 / A0, B2 / A0, A1 / A0, A2 / A0];
  }
  // Wk = 上下、Wd = 前後・左右。スマホのサンプリングでは 100 Hz の上限フィルタは要らない（ナイキストより上）
  const ISO_W = {
    k: { f1: 0.4, f3: 12.5, f4: 12.5, Q4: 0.63, f5: 2.37, Q5: 0.91, f6: 3.35, Q6: 0.91 },
    d: { f1: 0.4, f3: 2.0, f4: 2.0, Q4: 0.63 },
  };
  function isoFilter(type, fs) {
    const p = ISO_W[type], w = f => 2 * Math.PI * f, secs = [];
    const put = (b, a, w0) => { if (w0 < 0.9 * Math.PI * fs) secs.push(biquad(b, a, w0, fs)); };
    const w1 = w(p.f1), w3 = w(p.f3), w4 = w(p.f4);
    put([1, 0, 0], [1, w1 * Math.SQRT2, w1 * w1], w1);
    put([0, w4 * w4 / w3, w4 * w4], [1, w4 / p.Q4, w4 * w4], w4);
    if (p.f5) { const w5 = w(p.f5), w6 = w(p.f6); put([1, w5 / p.Q5, w5 * w5], [1, w6 / p.Q6, w6 * w6], w6); }
    const st = secs.map(() => [0, 0]);
    const reset = () => { for (const q of st) { q[0] = 0; q[1] = 0; } };
    const f = x => {
      if (!Number.isFinite(x)) { reset(); return NaN; }
      for (let i = 0; i < secs.length; i++) {
        const c = secs[i], s = st[i], y = c[0] * x + s[0];
        s[0] = c[1] * x - c[3] * y + s[1]; s[1] = c[2] * x - c[4] * y; x = y;
      }
      if (!Number.isFinite(x)) { reset(); return NaN; }
      return x;
    };
    f.fs = fs;
    return f;
  }
  // ISO 2631-1 の快適さの目安（総合の補正加速度 aw）
  function comfortLevel(aw) {
    if (!Number.isFinite(aw)) return '';
    return aw < 0.315 ? '快適' : aw < 0.63 ? '少し不快' : aw < 1.0 ? 'やや不快' : aw < 1.6 ? '不快' : aw < 2.5 ? 'かなり不快' : '極めて不快';
  }

  // 生の上下加速度を等間隔に並べ直す
  // session.vz: 約 1 分ごとの塊 { b: [t始め(ms), t終わり(ms), 個数, …(0.1 秒ごと)], z: 値×1000 (Int16) }（型付き配列でも普通の配列でもよい）
  function vzChunks(s) {
    const out = [];
    for (const blk of s.vz || []) {
      if (!blk || !blk.b || !blk.z) continue;
      let o = 0;
      for (let q = 0; q + 2 < blk.b.length; q += 3) {
        const k = blk.b[q + 2], vals = new Float64Array(k);
        for (let r = 0; r < k; r++) vals[r] = blk.z[o + r] / 1000;
        o += k;
        out.push({ t0: blk.b[q], t1: blk.b[q + 1], v: vals });
      }
    }
    return out;
  }
  function vzSeries(s) {
    const CH = vzChunks(s);
    const rates = [];
    for (const c of CH) { const k = c.v.length; if (k >= 3 && c.t1 > c.t0) rates.push((k - 1) * 1000 / (c.t1 - c.t0)); }
    if (rates.length < 10) return null;
    rates.sort((a, b) => a - b);
    const med = rates[rates.length >> 1];
    if (!(med >= 15)) return null;   // 遅すぎる端末では周波数分析をしない
    const fs = Math.min(200, Math.round(med));
    const T0 = CH[0].t0 / 1000, T1 = CH[CH.length - 1].t1 / 1000;
    const N = Math.floor((T1 - T0) * fs) + 1;
    if (!(N > 0) || N > 5e7) return null;
    const z = new Float32Array(N).fill(NaN);
    for (const c of CH) {
      const k = c.v.length; if (k < 1) continue;
      const ta = c.t0 / 1000, dtS = k > 1 ? (c.t1 - c.t0) / 1000 / (k - 1) : 0;
      for (let q = 0; q < k; q++) { const j = Math.round((ta + q * dtS - T0) * fs); if (j >= 0 && j < N && Number.isFinite(c.v[q])) z[j] = c.v[q]; }
    }
    // 0.25 秒までの抜けは直線で埋める
    const maxGap = Math.round(fs * 0.25);
    for (let j = 0; j < N; j++) {
      if (Number.isFinite(z[j])) continue;
      let e = j; while (e < N && !Number.isFinite(z[e])) e++;
      if (j > 0 && e < N && e - j <= maxGap) { const a = z[j - 1], b = z[e]; for (let q = j; q < e; q++) z[q] = a + (b - a) * (q - j + 1) / (e - j + 1); }
      j = e;
    }
    return { T0, fs, z };
  }

  // ---------- 周波数分析（Welch 法） ----------
  function fft(re, im) {
    const n = re.length;
    for (let i = 1, j = 0; i < n; i++) {
      let bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit;
      if (i < j) { let t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (let len = 2; len <= n; len <<= 1) {
      const ang = -2 * Math.PI / len, wr = Math.cos(ang), wi = Math.sin(ang);
      for (let i = 0; i < n; i += len) {
        let cr = 1, ci = 0;
        for (let k = 0; k < len / 2; k++) {
          const a = i + k, b = a + len / 2;
          const xr = re[b] * cr - im[b] * ci, xi = re[b] * ci + im[b] * cr;
          re[b] = re[a] - xr; im[b] = im[a] - xi; re[a] += xr; im[a] += xi;
          const t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
        }
      }
    }
  }
  // x: 等間隔の値（NaN の入った区間は使わない）, fs: Hz, seg: 1 区間の長さ（2 の累乗）
  // 返り値: { f: Hz, psd: (m/s²)²/Hz, nSeg }
  function welch(x, fs, seg) {
    const N = seg, half = N >> 1, win = new Float64Array(N);
    let wss = 0;
    for (let i = 0; i < N; i++) { win[i] = 0.5 - 0.5 * Math.cos(2 * Math.PI * i / (N - 1)); wss += win[i] * win[i]; }
    const psd = new Float64Array(half + 1), re = new Float64Array(N), im = new Float64Array(N);
    let nSeg = 0;
    for (let s0 = 0; s0 + N <= x.length; s0 += half) {
      let ok = true, mean = 0;
      for (let i = 0; i < N; i++) { const v = x[s0 + i]; if (!Number.isFinite(v)) { ok = false; break; } mean += v; }
      if (!ok) continue;
      mean /= N;
      for (let i = 0; i < N; i++) { re[i] = (x[s0 + i] - mean) * win[i]; im[i] = 0; }
      fft(re, im);
      for (let k = 0; k <= half; k++) psd[k] += (re[k] * re[k] + im[k] * im[k]) * (k === 0 || k === half ? 1 : 2) / (fs * wss);
      nSeg++;
    }
    if (nSeg) for (let k = 0; k <= half; k++) psd[k] /= nSeg;
    const f = new Float64Array(half + 1); for (let k = 0; k <= half; k++) f[k] = k * fs / N;
    return { f, psd, nSeg };
  }
  const pow2 = x => 2 ** Math.round(Math.log2(Math.max(8, x)));
  // 表示範囲 [tA, tB]（秒）の上下・左右の揺れのスペクトル
  function spectrum(A, tA, tB) {
    const out = { z: null, y: null, peakZ: NaN, peakY: NaN };
    const peak = (sp, fLo, fHi) => { let best = -1, pf = NaN; for (let k = 0; k < sp.f.length; k++) if (sp.f[k] >= fLo && sp.f[k] <= fHi && sp.psd[k] > best) { best = sp.psd[k]; pf = sp.f[k]; } return pf; };
    const Z = A.vzS;
    if (Z) {
      const a = Math.max(0, Math.floor((tA - Z.T0) * Z.fs)), b = Math.min(Z.z.length, Math.ceil((tB - Z.T0) * Z.fs));
      const seg = pow2(Z.fs * 4);
      if (b - a >= seg) { out.z = welch(Z.z.subarray(a, b), Z.fs, seg); if (out.z.nSeg) out.peakZ = peak(out.z, 0.5, Z.fs / 2); else out.z = null; }
    }
    if (A.hasM && A.latRaw) {
      // 左右は 10 Hz の平均値から（5 Hz まで）
      const a = lowerBound(A.t, tA), b = lowerBound(A.t, tB);
      const fsM = A.fsM || 10, seg = pow2(fsM * 6.4);
      if (b - a >= seg) {
        const x = Float64Array.from(A.latRaw.subarray(a, b));
        out.y = welch(x, fsM, seg); if (out.y.nSeg) out.peakY = peak(out.y, 0.3, fsM / 2); else out.y = null;
      }
    }
    return out;
  }

  // ---------- 記録全体の解析 ----------
  // session.m 行: [t(ms), ax,ay,az (重力を除いた加速度・無ければ null), ix,iy,iz (重力込み), vr(上下振動RMS), yaw(ジャイロの鉛直軸まわり °/s、W3C の軸), yaw2(別の軸の対応・iOS 用の候補)]
  // session.vz: 上下加速度の生の値（重力方向の成分から 0.5 秒平均を引いたもの）。形は vzChunks を参照
  function analyze(s, opt) {
    opt = Object.assign({ axisMode: 'auto', invLon: false, invLat: false, gauge: 1067 }, opt || {});
    const P = prepGps(s.gps);
    const M = (s.m || []).filter(r => r && Number.isFinite(r[4]));
    const hasM = M.length >= 20;
    let n, t, lon, lat, vib, lonOk, lonRaw = null, latRaw = null, yaw = null, yawSigned = false, fsM = 1;
    const axisInfo = [];
    if (hasM) {
      n = M.length;
      t = new Float64Array(n);
      const hT = new Array(n), hF = new Array(n), gH = new Array(n);
      let gLP = null, gS = null;
      const seg = new Int32Array(n);
      let ref = null, segId = 0, off = 0;
      for (let i = 0; i < n; i++) {
        const r = M[i];
        t[i] = r[0] / 1000;
        const dt = i ? Math.min(1, Math.max(0.01, t[i] - t[i - 1])) : 0.1;
        const ig = [r[4], r[5], r[6]];
        gLP = lpv(gLP, ig, dt, 1.0); gS = lpv(gS, ig, dt, 3.0);
        gH[i] = unit(gLP);
        const gs = unit(gS);
        if (!ref) ref = gs;
        if (dot(gs, ref) < Math.cos(25 * D2R)) { off += dt; if (off > 2) { segId++; ref = gs; off = 0; } } else off = 0;
        seg[i] = segId;
      }
      // 区間（姿勢）ごとの基準重力方向
      const nSeg = segId + 1, gRefs = [];
      // 停車中（車体が水平）の平均を優先する。走行中を混ぜるとカーブ・加減速の傾きが入る
      const gAll = [], gStop = [], cStop = new Int32Array(nSeg);
      for (let k = 0; k < nSeg; k++) { gAll.push([0, 0, 0]); gStop.push([0, 0, 0]); }
      for (let i = 0; i < n; i++) {
        const r = M[i], ig = [r[4], r[5], r[6]], k = seg[i];
        gAll[k] = add(gAll[k], ig);
        if (interpAt(P.t, P.v, t[i], 3) < 0.5) { gStop[k] = add(gStop[k], ig); cStop[k]++; }
      }
      for (let k = 0; k < nSeg; k++) gRefs.push(unit(cStop[k] >= 30 ? gStop[k] : gAll[k]));
      const hasLin = M.some(r => r[1] != null);
      for (let i = 0; i < n; i++) {
        const r = M[i], gR = gRefs[seg[i]];
        hF[i] = projH([r[4], r[5], r[6]], gR);
        hT[i] = (r[1] != null && hasLin) ? projH([r[1], r[2], r[3]], gH[i]) : hF[i];
      }
      // 窓平均のための累積和
      const cs = [new Float64Array(n + 1), new Float64Array(n + 1), new Float64Array(n + 1)];
      const csF = [new Float64Array(n + 1), new Float64Array(n + 1), new Float64Array(n + 1)];
      for (let i = 0; i < n; i++) for (let c = 0; c < 3; c++) { cs[c][i + 1] = cs[c][i] + hT[i][c]; csF[c][i + 1] = csF[c][i] + hF[i][c]; }
      const winMean = (C, a, b) => { const k = b - a; return k > 0 ? [(C[0][b] - C[0][a]) / k, (C[1][b] - C[1][a]) / k, (C[2][b] - C[2][a]) / k] : null; };
      lon = new Float64Array(n); lat = new Float64Array(n);
      lonOk = new Uint8Array(n);
      let i0 = 0;
      for (let k = 0; k < nSeg; k++) {
        let i1 = i0; while (i1 < n && seg[i1] === k) i1++;
        const est = new AxisEst(1);
        for (let i = i0; i < i1; i++) est.addH(hT[i]);
        const tA = t[i0], tB = t[i1 - 1];
        for (let j = 0; j < P.n; j++) {
          const tg = P.t[j];
          if (tg < tA + 2 || tg > tB - 2) continue;
          const a = lowerBound(t, tg - 2), b = lowerBound(t, tg + 2);
          const hm = winMean(cs, a, b), hmF = winMean(csF, a, b);
          if (!hm) continue;
          if (Number.isFinite(P.aG[j])) est.addPair(P.aG[j], hm);
          if (Number.isFinite(P.om[j]) && P.v[j] > 5) est.addLat(P.v[j] * P.om[j] * D2R, hm, hmF);
        }
        const gMid = gRefs[k];
        const ax = est.solve(gMid, gRefs[k], opt);
        axisInfo.push({ t0: tA, t1: tB, signed: ax.signed, latSigned: ax.latSigned, src: ax.src, pairs: est.nP });
        for (let i = i0; i < i1; i++) {
          lon[i] = (i1 - i0 < 50) ? NaN : dot(hT[i], ax.f);
          lat[i] = (i1 - i0 < 50) ? NaN : dot(hF[i], ax.l0);
          lonOk[i] = ax.signed ? 1 : 0;
        }
        i0 = i1;
      }
      lonRaw = lon; latRaw = lat;
      lon = movAvg(lon, 5); lat = movAvg(lat, 5);
      vib = movAvg(M.map(r => r[7]), 5);
      const dts = []; for (let i = 1; i < n; i++) { const d = t[i] - t[i - 1]; if (d > 0 && d < 1) dts.push(d); }
      dts.sort((a, b) => a - b); fsM = dts.length ? 1 / dts[dts.length >> 1] : 10;
      // ジャイロ（鉛直軸まわりの回転 °/s）。m[8] は W3C どおりの軸、m[9] は別の対応（iOS で違う場合の候補）
      // 姿勢ごとに停車中の平均をゼロ点にし、GPS の方位の変化とよく合う候補だけを使う
      const cy = new Float64Array(n + 1), cn = new Int32Array(n + 1);
      const evalCol = col => {
        const yRaw = new Float64Array(n).fill(NaN), bS = new Float64Array(nSeg), bC = new Int32Array(nSeg);
        let nY = 0;
        for (let i = 0; i < n; i++) {
          const y = M[i][col]; if (y == null || !Number.isFinite(y)) continue;
          yRaw[i] = y; nY++;
          if (interpAt(P.t, P.v, t[i], 3) < 0.5) { bS[seg[i]] += y; bC[seg[i]]++; }
        }
        if (nY <= 50) return null;
        for (let i = 0; i < n; i++) if (Number.isFinite(yRaw[i])) yRaw[i] -= bC[seg[i]] >= 20 ? bS[seg[i]] / bC[seg[i]] : 0;
        for (let i = 0; i < n; i++) { const ok = Number.isFinite(yRaw[i]); cy[i + 1] = cy[i] + (ok ? yRaw[i] : 0); cn[i + 1] = cn[i] + (ok ? 1 : 0); }
        let sxy = 0, sxx = 0, syy = 0, nc = 0;
        for (let j = 0; j < P.n; j++) {
          if (!Number.isFinite(P.om[j]) || !(P.v[j] > 5)) continue;
          const a = lowerBound(t, P.t[j] - 2), b = lowerBound(t, P.t[j] + 2), k = cn[b] - cn[a];
          if (k < 10) continue;
          const ym = (cy[b] - cy[a]) / k;
          sxy += ym * P.om[j]; sxx += ym * ym; syy += P.om[j] * P.om[j]; nc++;
        }
        const r = sxx > 0 && syy > 0 ? sxy / Math.sqrt(sxx * syy) : 0, gain = sxx > 0 ? Math.abs(sxy / sxx) : 0;
        return { yRaw, r, gain, nc, sg: sxy < 0 ? -1 : 1, ok: nc >= 10 && Math.abs(r) > 0.3 && gain > 0.7 && gain < 1.4 };
      };
      const cands = [evalCol(8), evalCol(9)].filter(c => c && c.ok).sort((a, b) => Math.abs(b.r) - Math.abs(a.r));
      if (cands.length) { const c = cands[0]; yawSigned = true; yaw = movAvg(c.yRaw.map(y => y * c.sg), 5); }
    } else {
      n = P.n; t = Float64Array.from(P.t);
      lon = Float64Array.from(P.aG); lat = new Float64Array(n).fill(NaN); vib = new Float64Array(n).fill(NaN);
      lonOk = new Uint8Array(n).fill(1);
      axisInfo.push({ t0: t[0] || 0, t1: t[n - 1] || 0, signed: true, latSigned: false, src: 'gpsonly', pairs: 0 });
    }
    const signedAt = i => { for (const a of axisInfo) if (t[i] >= a.t0 && t[i] <= a.t1) return a.signed; return false; };

    // ---- 速度（GPS を基本に、途切れた間はセンサーの積分で埋める） ----
    const vi = []; for (let j = 0; j < P.n; j++) if (Number.isFinite(P.v[j])) vi.push(j);
    const gvt = vi.map(j => P.t[j]), gvv = vi.map(j => P.v[j]);
    const v = new Float64Array(n).fill(NaN), est = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      if (!gvt.length || t[i] < gvt[0]) continue;
      const k = lowerBound(gvt, t[i]);
      if (k < gvt.length && gvt[k] === t[i]) { v[i] = gvv[k]; continue; }
      if (k >= gvt.length) { if (t[i] - gvt[k - 1] <= 2) v[i] = gvv[k - 1]; else est[i] = 1; continue; }
      if (gvt[k] - gvt[k - 1] <= 3) v[i] = gvv[k - 1] + (gvv[k] - gvv[k - 1]) * (t[i] - gvt[k - 1]) / (gvt[k] - gvt[k - 1]);
      else est[i] = 1;
    }
    // 推定区間を埋める
    for (let i = 0; i < n; i++) {
      if (!est[i]) continue;
      let j = i; while (j < n && est[j]) j++;
      const kA = lowerBound(gvt, t[i]) - 1, kB = lowerBound(gvt, t[j - 1]);
      const vA = kA >= 0 ? gvv[kA] : NaN, tA = kA >= 0 ? gvt[kA] : t[i];
      const hasB = kB < gvt.length, vB = hasB ? gvv[kB] : NaN, tB = hasB ? gvt[kB] : t[j - 1];
      const useInt = hasM && signedAt(i);
      if (useInt && Number.isFinite(vA)) {
        const integ = new Float64Array(j - i);
        let acc = vA, tp = tA;
        for (let q = i; q < j; q++) { const a = Number.isFinite(lon[q]) ? lon[q] : 0; acc += a * (t[q] - tp); tp = t[q]; integ[q - i] = acc; }
        let corr = 0;
        if (hasB) { const end = acc + (Number.isFinite(lon[j - 1]) ? lon[j - 1] : 0) * (tB - t[j - 1]); corr = vB - end; }
        for (let q = i; q < j; q++) {
          const w = hasB ? (t[q] - tA) / Math.max(0.1, tB - tA) : 0;
          v[q] = Math.max(0, integ[q - i] + corr * w);
        }
      } else if (Number.isFinite(vA) && hasB) {
        for (let q = i; q < j; q++) v[q] = vA + (vB - vA) * (t[q] - tA) / Math.max(0.1, tB - tA);
      } else for (let q = i; q < j; q++) est[q] = 0;
      i = j - 1;
    }
    // 距離
    const dist = new Float64Array(n);
    for (let i = 1; i < n; i++) {
      const a = v[i - 1], b = v[i], dt = t[i] - t[i - 1];
      dist[i] = dist[i - 1] + (Number.isFinite(a) && Number.isFinite(b) && dt < 10 ? (a + b) / 2 * dt : 0);
    }
    // GPS 由来の値
    const aG = new Float64Array(n), latG = new Float64Array(n), R = new Float64Array(n), Rg = new Float64Array(n).fill(NaN), cant = new Float64Array(n);
    const yawT = P.t.slice(), yawV = P.t.map((_, j) => Number.isFinite(P.om[j]) && P.v[j] > 0 ? P.v[j] * P.om[j] * D2R : NaN);
    for (let i = 0; i < n; i++) {
      aG[i] = interpAt(P.t, P.aG, t[i], 3);
      const om = interpAt(P.t, P.om, t[i], 3);
      latG[i] = interpAt(yawT, yawV, t[i], 3);
      const vv = v[i];
      R[i] = (vv > 8 && Math.abs(om) > 0.05) ? Math.min(99999, vv / (Math.abs(om) * D2R)) : NaN;
      if (!(R[i] < 4000)) R[i] = NaN;
      // ジャイロの曲線半径（GPS より細かく、トンネルの中でも出る）
      const yw = yaw ? yaw[i] : NaN;
      if (vv > 8 && Math.abs(yw) > 0.05) { Rg[i] = vv / (Math.abs(yw) * D2R); if (!(Rg[i] < 4000)) Rg[i] = NaN; }
      // 推定カント：ジャイロの向きが決まっていればジャイロ、無ければ GPS の向心加速度を使う
      const useG = yawSigned && Number.isFinite(yw);
      const cen = useG ? vv * yw * D2R : latG[i], RR = useG ? Rg[i] : R[i];
      cant[i] = (Number.isFinite(RR) && RR < 2500 && vv > 8 && Number.isFinite(lat[i]) && Number.isFinite(cen))
        ? Math.sign(cen) * opt.gauge * (cen - lat[i]) / G0 : NaN;
    }
    // ジャーク（前後加速度の変わる速さ m/s³）。約 0.5 秒の差分
    const jerk = new Float64Array(n).fill(NaN);
    const kJ = Math.max(1, Math.round(0.25 * fsM));
    for (let i = kJ; i < n - kJ; i++) {
      if (!lonOk[i - kJ] || !lonOk[i + kJ]) continue;
      const a = lon[i - kJ], b = lon[i + kJ], dt = t[i + kJ] - t[i - kJ];
      if (Number.isFinite(a) && Number.isFinite(b) && dt > 0 && dt < 3 * kJ / fsM) jerk[i] = (b - a) / dt;
    }
    const jerkS = movAvg(jerk, kJ);
    // 乗り心地：ISO 2631-1 の補正加速度。前後・左右は Wd（10 Hz の値から）、上下は Wk（生の値から）
    let cw2 = null, comfort = null, vzS = null;
    if (hasM) {
      vzS = vzSeries(s);
      const wx = new Float64Array(n).fill(NaN), wy = new Float64Array(n).fill(NaN), wz = new Float64Array(n).fill(NaN);
      let fx = isoFilter('d', fsM), fy = isoFilter('d', fsM);
      for (let i = 0; i < n; i++) {
        if (i && t[i] - t[i - 1] > 0.5) { fx = isoFilter('d', fsM); fy = isoFilter('d', fsM); }
        const a = lonRaw[i], b = latRaw[i];
        if (Number.isFinite(a)) { const y = fx(a); wx[i] = y * y; } else fx = isoFilter('d', fsM);
        if (Number.isFinite(b)) { const y = fy(b); wy[i] = y * y; } else fy = isoFilter('d', fsM);
      }
      if (vzS) {
        const sum = new Float64Array(n), cnt = new Int32Array(n);
        let f = isoFilter('k', vzS.fs), i = 0;
        for (let j = 0; j < vzS.z.length; j++) {
          const x = vzS.z[j];
          if (!Number.isFinite(x)) { f = isoFilter('k', vzS.fs); continue; }
          const y = f(x), ts = vzS.T0 + j / vzS.fs;
          while (i < n - 1 && Math.abs(t[i + 1] - ts) <= Math.abs(t[i] - ts)) i++;
          if (Math.abs(t[i] - ts) < 0.2) { sum[i] += y * y; cnt[i]++; }
        }
        for (let q = 0; q < n; q++) wz[q] = cnt[q] ? sum[q] / cnt[q] : NaN;
      }
      cw2 = new Float64Array(n).fill(NaN);
      for (let i = 0; i < n; i++) {
        const z = vzS ? wz[i] : 0;
        if (Number.isFinite(wx[i]) && Number.isFinite(wy[i]) && Number.isFinite(z)) cw2[i] = wx[i] + wy[i] + z;
      }
      comfort = movAvg(cw2, Math.round(1.5 * fsM)).map(Math.sqrt);
    }
    const A = { n, t, v, est, dist, lon, lonOk, lat, vib, aG, latG, R, Rg, cant, jerk: jerkS, yaw, yawSigned, cw2, comfort, vzS, hasVz: !!vzS,
      lonRaw, latRaw, fsM, axisInfo, gps: P, hasM, start: s.start, marks: s.marks || [] };
    A.sections = findSections(A);
    A.stats = calcStats(A);
    return A;
  }

  // ---------- 停車・区間 ----------
  function findSections(A) {
    const { n, t, v, dist, lon, lonOk, jerk, cw2 } = A;
    const stops = [];
    let s0 = -1;
    for (let i = 0; i <= n; i++) {
      const stopped = i < n && Number.isFinite(v[i]) && v[i] < 1.0;
      if (stopped && s0 < 0) s0 = i;
      if (!stopped && s0 >= 0) {
        if (t[i - 1] - t[s0] >= 8) stops.push({ i0: s0, i1: i - 1 });
        s0 = -1;
      }
    }
    const bounds = [];
    let prevEnd = 0;
    for (const st of stops) { bounds.push([prevEnd, st.i0, st]); prevEnd = st.i1; }
    bounds.push([prevEnd, n - 1, null]);
    const secs = [];
    for (const [a, b, stopAfter] of bounds) {
      if (b - a < 2) continue;
      let vmax = 0, amax = -Infinity, dmin = Infinity, jmax = NaN, cs = 0, cc = 0;
      for (let i = a; i <= b; i++) {
        if (v[i] > vmax) vmax = v[i];
        if (v[i] > 1 && Number.isFinite(jerk[i]) && !(Math.abs(jerk[i]) <= jmax)) jmax = Math.abs(jerk[i]);
        if (cw2 && Number.isFinite(cw2[i]) && v[i] > 1) { cs += cw2[i]; cc++; }
        if (lonOk[i] && Number.isFinite(lon[i])) { if (lon[i] > amax) amax = lon[i]; if (lon[i] < dmin) dmin = lon[i]; }
      }
      if (vmax < 10 / 3.6) continue;
      // 起動加速度（3→30 km/h の平均）
      let iS = -1, iE = -1;
      for (let i = a; i <= b; i++) { if (iS < 0 && v[i] >= 3 / 3.6) iS = i; if (iS >= 0 && v[i] >= 30 / 3.6) { iE = i; break; } }
      const startAcc = (iS >= 0 && iE > iS && t[iE] - t[iS] > 1) ? (v[iE] - v[iS]) / (t[iE] - t[iS]) : NaN;
      const d = dist[b] - dist[a], dur = t[b] - t[a];
      secs.push({
        i0: a, i1: b, t0: t[a], t1: t[b], dur, dist: d, vmax, vavg: dur > 0 ? d / dur : NaN,
        amax: Number.isFinite(amax) ? amax : NaN, dmax: Number.isFinite(dmin) ? -dmin : NaN, startAcc,
        dwell: stopAfter ? t[stopAfter.i1] - t[stopAfter.i0] : NaN,
        jerkMax: jmax, aw: cc >= 10 ? Math.sqrt(cs / cc) : NaN,
      });
    }
    return secs;
  }

  function calcStats(A) {
    const { n, t, v, dist, lon, lonOk, lat, vib, jerk, cw2, Rg } = A;
    let vmax = 0, amax = NaN, dmax = NaN, latMax = NaN, moving = 0, vs = 0, vc = 0, jerkMax = NaN, cs = 0, cc = 0;
    // 最小曲線半径：Rg が続く区間（1 つのカーブ、3 秒以上）ごとの中央値のうち最小（一瞬の値や手で回したときを除く）
    let rgMin = NaN, run = [], runT0 = NaN, lastT = NaN;
    const endRun = () => {
      if (run.length >= 5 && lastT - runT0 >= 3) { run.sort((x, y) => x - y); const md = run[run.length >> 1]; if (!(md >= rgMin)) rgMin = md; }
      run = [];
    };
    for (let i = 0; i < n; i++) {
      if (v[i] > vmax) vmax = v[i];
      if (lonOk[i] && Number.isFinite(lon[i])) { if (!(lon[i] <= amax)) amax = lon[i]; if (!(-lon[i] <= dmax)) dmax = -lon[i]; }
      if (Number.isFinite(lat[i]) && !(Math.abs(lat[i]) <= latMax)) latMax = Math.abs(lat[i]);
      if (v[i] > 1 && Number.isFinite(jerk[i]) && !(Math.abs(jerk[i]) <= jerkMax)) jerkMax = Math.abs(jerk[i]);
      if (Number.isFinite(Rg[i])) { if (!run.length || t[i] - lastT > 1.5) { endRun(); runT0 = t[i]; } run.push(Rg[i]); lastT = t[i]; }
      else if (run.length && t[i] - lastT > 1.5) endRun();
      if (i && v[i] > 1 && t[i] - t[i - 1] < 10) {
        moving += t[i] - t[i - 1];
        if (cw2 && Number.isFinite(cw2[i])) { cs += cw2[i]; cc++; }
        if (Number.isFinite(vib[i])) { vs += vib[i] * vib[i]; vc++; }
      }
    }
    endRun();
    return {
      dur: n ? t[n - 1] - t[0] : 0, dist: n ? dist[n - 1] : 0, vmax, moving,
      vavg: moving > 0 ? dist[n - 1] / moving : NaN, amax, dmax, latMax,
      vibRms: vc ? Math.sqrt(vs / vc) : NaN, nSec: A.sections.length,
      jerkMax, aw: cc >= 10 ? Math.sqrt(cs / cc) : NaN, rgMin,
    };
  }

  // ---------- CSV ----------
  function toCSV(A) {
    const f = (x, d) => Number.isFinite(x) ? x.toFixed(d) : '';
    const lines = ['経過時間_s,時刻,速度_kmh,速度の出どころ,距離_m,前後加速度_kmh_s,前後加速度_m_s2,GPS加速度_kmh_s,横加速度_体感_右正_m_s2,向心加速度_GPS_右正_m_s2,上下振動RMS_m_s2,曲線半径_m,推定カント_mm,ジャーク_m_s3,旋回角速度_ジャイロ_右正_deg_s,曲線半径_ジャイロ_m,乗り心地aw_m_s2'];
    for (let i = 0; i < A.n; i++) {
      const tm = new Date(A.start + A.t[i] * 1000);
      const hh = String(tm.getHours()).padStart(2, '0') + ':' + String(tm.getMinutes()).padStart(2, '0') + ':' + String(tm.getSeconds()).padStart(2, '0') + '.' + String(tm.getMilliseconds()).padStart(3, '0');
      lines.push([f(A.t[i], 2), hh, f(A.v[i] * 3.6, 2), Number.isFinite(A.v[i]) ? (A.est[i] ? 'センサー推定' : 'GPS') : '', f(A.dist[i], 1),
        f(A.lonOk[i] ? A.lon[i] * 3.6 : NaN, 3), f(A.lonOk[i] ? A.lon[i] : NaN, 3), f(A.aG[i] * 3.6, 3), f(A.lat[i], 3), f(A.latG[i], 3), f(A.vib[i], 3), f(A.R[i], 0), f(A.cant[i], 0),
        f(A.jerk[i], 3), f(A.yaw ? A.yaw[i] : NaN, 3), f(A.Rg[i], 0), f(A.comfort ? A.comfort[i] : NaN, 3)].join(','));
    }
    return '﻿' + lines.join('\r\n');
  }

  const api = { G0, D2R, dot, add, sub, mul, norm, unit, cross, projH, lp, lpv, hav, bearing, wrap180, slope, AxisEst, prepGps, analyze, findSections, calcStats, toCSV, lowerBound, movAvg, DEV,
    isoFilter, comfortLevel, vzSeries, welch, spectrum, interpAt };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.Core = api;
})(typeof self !== 'undefined' ? self : this);
