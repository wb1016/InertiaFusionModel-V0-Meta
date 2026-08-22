/* Minimal canvas time-series chart — no external dependencies.

   class TSChart(container, {
       series: [{id, label, color}],   // 1..3 series
       windowS: 15,                    // rolling window (s) for live data
       yMin: null, yMax: null,         // optional fixed range, else autoscale
       yLabel: null,                   // e.g. "°/s"
   })

   chart.append(t, [v1, v2, v3])       // live data (t = seconds, monotonic)
   chart.setStatic({t:[], series:[[..],[..],[..]]})  // preview profile
   chart.clear()
*/
"use strict";

class TSChart {
  constructor(container, opts) {
    this.container = container;
    this.opts = Object.assign({ windowS: 15, yMin: null, yMax: null, yLabel: "" }, opts);
    this.series = opts.series.map(s => ({ ...s, pts: [] }));
    this._static = null;
    this._dirty = true;
    this._raf = null;

    this.canvas = document.createElement("canvas");
    this.canvas.style.width = "100%";
    this.canvas.style.height = "100%";
    container.appendChild(this.canvas);
    this.ctx = this.canvas.getContext("2d");

    this._ro = new ResizeObserver(() => this._resize());
    this._ro.observe(container);
    this._resize();
    this._render();
  }

  _resize() {
    const dpr = window.devicePixelRatio || 1;
    const w = this.container.clientWidth || 300;
    const h = this.container.clientHeight || 150;
    this.canvas.width = Math.round(w * dpr);
    this.canvas.height = Math.round(h * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this._w = w;
    this._h = h;
    this._dirty = true;
    this._render();
  }

  clear() {
    for (const s of this.series) s.pts.length = 0;
    this._static = null;
    this._dirty = true;
    this._render();
  }

  setStatic(data) {
    this._static = data;
    for (const s of this.series) s.pts.length = 0;
    this._dirty = true;
    this._render();
  }

  append(t, values) {
    for (let i = 0; i < this.series.length && i < values.length; i++) {
      if (values[i] == null || !isFinite(values[i])) continue;
      const pts = this.series[i].pts;
      pts.push([t, values[i]]);
      if (pts.length > 80000) pts.splice(0, pts.length - 80000);
    }
    this._dirty = true;
    this._schedule();
  }

  _schedule() {
    if (this._raf === null) {
      this._raf = requestAnimationFrame(() => {
        this._raf = null;
        this._render();
      });
    }
  }

  _render() {
    // A drawing exception must never kill the rAF loop permanently.
    try {
      this._renderInner();
    } catch (e) {
      if (!this._warned) {
        this._warned = true;
        console.error("TSChart render error:", e);
      }
    }
  }

  _lastT() {
    for (const s of this.series) {
      const pts = s.pts;
      if (pts.length) return pts[pts.length - 1][0];
    }
    if (this._static && this._static.t.length) {
      return this._static.t[this._static.t.length - 1];
    }
    return 0;
  }

  _getData(i) {
    // Returns {t, v, startIdx} — live points or static preview.
    if (this.series[i].pts.length || this._static === null) {
      return { t: null, v: null, n: 0 };
    }
    const st = this._static;
    return { t: st.t, v: st.series[i], n: st.t.length };
  }

  _renderInner() {
    const ctx = this.ctx;
    const W = this._w, H = this._h;
    if (W < 10 || H < 10) return;
    ctx.clearRect(0, 0, W, H);
    const padL = 46, padR = 8, padT = 22, padB = 18;
    const pw = W - padL - padR, ph = H - padT - padB;

    // --- time window (live and preview both capped at windowS unless
    //     fullWindow is set, in which case the whole job is shown) ---
    const isLive = this.series.some(s => s.pts.length > 0);
    const tEnd = this._lastT();
    let tStart;
    if (this.opts.fullWindow) {
      // Whole job: from the earliest data point (or 0) to the latest.
      let t0 = 0;
      if (this._static && this._static.t.length) t0 = this._static.t[0];
      for (const s of this.series) {
        if (s.pts.length) { t0 = Math.min(t0, s.pts[0][0]); break; }
      }
      tStart = t0;
    } else if (isLive) tStart = Math.max(tEnd - this.opts.windowS, 0);
    else if (this._static && this._static.t.length > 1)
      tStart = Math.max(tEnd - this.opts.windowS, this._static.t[0]);
    else { this._drawEmpty(ctx, padL, padT, pw, ph); return; }
    if (tEnd <= tStart) { this._drawEmpty(ctx, padL, padT, pw, ph); return; }
    const tSpan = tEnd - tStart;

    // --- y range ---
    let yMin = this.opts.yMin, yMax = this.opts.yMax;
    if (yMin === null || yMax === null) {
      yMin = Infinity; yMax = -Infinity;
      for (let i = 0; i < this.series.length; i++) {
        const livePts = this.series[i].pts;
        let lo = Infinity, hi = -Infinity;
        if (livePts.length) {
          const a = this._lowerBound(livePts, tStart);
          for (let k = a; k < livePts.length; k++) {
            const v = livePts[k][1];
            if (v == null || !isFinite(v)) continue;
            if (v < lo) lo = v; if (v > hi) hi = v;
          }
        } else if (this._static) {
          const st = this._static;
          const a = this._lowerBoundT(st.t, tStart);
          for (let k = a; k < st.t.length; k++) {
            const v = st.series[i][k];
            if (v == null || !isFinite(v)) continue;
            if (v < lo) lo = v; if (v > hi) hi = v;
          }
        }
        if (lo < yMin) yMin = lo;
        if (hi > yMax) yMax = hi;
      }
      if (!isFinite(yMin) || !isFinite(yMax)) { yMin = -1; yMax = 1; }
      const pad = (yMax - yMin) * 0.08 || Math.abs(yMax) * 0.08 || 1;
      yMin -= pad; yMax += pad;
    }
    const ySpan = yMax - yMin || 1;

    const tx = t => padL + ((t - tStart) / tSpan) * pw;
    const ty = v => padT + ph - ((v - yMin) / ySpan) * ph;

    // --- grid + labels ---
    ctx.font = "10px sans-serif";
    ctx.textBaseline = "middle";
    const gridN = 5;
    for (let g = 0; g <= gridN; g++) {
      const yv = yMin + (ySpan * g) / gridN;
      const yp = ty(yv);
      ctx.strokeStyle = "rgba(128,128,128,0.15)";
      ctx.beginPath(); ctx.moveTo(padL, yp); ctx.lineTo(W - padR, yp); ctx.stroke();
      ctx.fillStyle = "#888";
      ctx.textAlign = "right";
      ctx.fillText(yv.toFixed(1), padL - 4, yp);
    }
    const xN = 6;
    for (let g = 0; g <= xN; g++) {
      const t = tEnd - (tSpan * g) / xN;
      const xp = tx(t);
      ctx.fillStyle = "#888";
      ctx.textAlign = "center";
      ctx.textBaseline = "top";
      ctx.fillText(t.toFixed(1) + "s", xp, H - padB + 3);
      ctx.textBaseline = "middle";
    }

    // --- legend ---
    ctx.textAlign = "left";
    ctx.fillStyle = "#ccc";
    ctx.fillText(this.opts.title || "", padL, 10);
    let lx = padL;
    for (const s of this.series) {
      ctx.fillStyle = s.color;
      ctx.fillText("— " + s.label, lx, 21);
      lx += ctx.measureText("— " + s.label).width + 14;
    }

    // --- series (clipped to the plot rect so lines can never overwrite
    //     the y-axis labels) ---
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();
    for (let i = 0; i < this.series.length; i++) {
      const livePts = this.series[i].pts;
      ctx.strokeStyle = this.series[i].color;
      ctx.lineWidth = 1.2;
      if (livePts.length) {
        this._drawLive(ctx, livePts, tx, ty, tStart);
      } else if (this._static) {
        this._drawStatic(ctx, this._static.t, this._static.series[i],
                         tx, ty, tStart);
      }
    }
    ctx.restore();
  }

  _drawLive(ctx, pts, tx, ty, tStart) {
    let a = this._lowerBound(pts, tStart);
    if (a > 0) a--;  // include the segment crossing the left window edge
    const n = pts.length - a;
    if (n <= 0) return;
    const pw = this._w - 46 - 8;
    ctx.beginPath();
    if (n > pw * 2) {
      // Dense data: min/max envelope, ~2 vertical spans per pixel column.
      const step = Math.max(1, Math.ceil(n / (pw * 2)));
      for (let k = a; k < pts.length; k += step) {
        let lo = pts[k][1], hi = lo;
        const end = Math.min(k + step, pts.length);
        for (let j = k + 1; j < end; j++) {
          const v = pts[j][1];
          if (v < lo) lo = v;
          if (v > hi) hi = v;
        }
        const x = tx(pts[k][0]);
        ctx.moveTo(x, ty(lo));
        ctx.lineTo(x, ty(hi));
      }
    } else {
      let started = false;
      for (let k = a; k < pts.length; k++) {
        const x = tx(pts[k][0]), y = ty(pts[k][1]);
        if (started) ctx.lineTo(x, y);
        else { ctx.moveTo(x, y); started = true; }
      }
    }
    ctx.stroke();
  }

  _drawStatic(ctx, tArr, vals, tx, ty, tStart) {
    let a = this._lowerBoundT(tArr, tStart);
    if (a > 0) a--;
    if (a >= tArr.length) return;
    ctx.beginPath();
    let started = false;
    for (let k = a; k < tArr.length; k++) {
      const x = tx(tArr[k]), y = ty(vals[k]);
      if (started) ctx.lineTo(x, y);
      else { ctx.moveTo(x, y); started = true; }
    }
    ctx.stroke();
  }

  _drawEmpty(ctx, padL, padT, pw, ph) {
    ctx.font = "11px sans-serif";
    ctx.fillStyle = "#555";
    ctx.textAlign = "center";
    ctx.fillText("no data", padL + pw / 2, padT + ph / 2);
  }

  _lowerBound(pts, t) {
    let lo = 0, hi = pts.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (pts[mid][0] < t) lo = mid + 1; else hi = mid;
    }
    return lo;
  }

  _lowerBoundT(tArr, t) {
    let lo = 0, hi = tArr.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (tArr[mid] < t) lo = mid + 1; else hi = mid;
    }
    return lo;
  }
}

window.TSChart = TSChart;
