// Headless regression test for TSChart rendering.
// Asserts: (1) lines are still drawn after the live window starts sliding,
// (2) drawn points are limited to the visible window (no far-off-screen
// points that would overdraw the y-axis labels), (3) the clip region is
// applied before series drawing.
// Run:  node tests/chart_repro.js
"use strict";

const calls = [];

function makeCtx() {
  return new Proxy({
    measureText: s => ({ width: s.length * 6 }),
  }, {
    get(target, prop) {
      if (prop in target) return target[prop];
      return (...args) => {
        if (prop === "moveTo" || prop === "lineTo" || prop === "beginPath" ||
            prop === "stroke" || prop === "fillText" || prop === "clearRect" ||
            prop === "rect" || prop === "clip" || prop === "save" ||
            prop === "restore") {
          calls.push({ op: prop, args });
        }
      };
    },
  });
}

global.document = {
  createElement: () => ({
    style: {},
    width: 0, height: 0,
    getContext: () => makeCtx(),
  }),
};
global.window = { devicePixelRatio: 1 };
global.ResizeObserver = class { observe() {} };
global.requestAnimationFrame = cb => { setTimeout(cb, 16); return 1; };

require("../web/charts.js");
const TSChart = global.window.TSChart;

const PAD_L = 46, PAD_R = 8;

function assert(cond, msg) {
  if (!cond) {
    console.error("FAIL: " + msg);
    process.exit(1);
  }
}

async function main() {
  const container = { clientWidth: 500, clientHeight: 150, appendChild() {} };
  const chart = new TSChart(container, {
    series: [
      { id: "A", label: "A", color: "#f00" },
      { id: "B", label: "B", color: "#0f0" },
    ],
    windowS: 15,
  });

  // Feed 40 s at 50 Hz (like the IMU stream).
  for (let i = 0; i <= 40 * 50; i++) {
    const t = i / 50;
    const v = 10 * Math.sin(2 * Math.PI * 0.5 * t);
    calls.length = 0;
    chart.append(t, [v, v + 0.5]);
    await new Promise(r => setTimeout(r, 16));

    if (t >= 28 && t <= 28.2 && Math.abs(t * 50 - Math.round(t * 50)) < 0.01) {
      const moves = calls.filter(c => c.op === "moveTo");
      // (1) Lines must still be drawn after the window slides past 15 s.
      assert(moves.length > 0, `no line points drawn at t=${t.toFixed(2)}s`);
      // (2) No drawn x far outside the plot area (only the single bridge
      //     point may sit slightly left of padL; nothing may be way off).
      const xs = moves.map(m => m.args[0]);
      const minX = Math.min(...xs);
      assert(minX > PAD_L - 60, `drawn x too far left: ${minX.toFixed(1)} at t=${t.toFixed(2)}s`);
      // (3) The clip region must be set before the SERIES strokes
      //     (grid strokes before the clip are expected).
      const ops = calls.map(c => c.op);
      const clipIdx = ops.indexOf("clip");
      const lastStrokeIdx = ops.lastIndexOf("stroke");
      assert(clipIdx !== -1, "clip op missing");
      assert(lastStrokeIdx > clipIdx, "no series stroke after clip");
    }
  }

  // Envelope path: dense data through a narrow chart.
  calls.length = 0;
  for (let i = 0; i < 20000; i++) chart.append(i / 1000, [Math.sin(i / 100), 0]);
  await new Promise(r => setTimeout(r, 20));
  assert(calls.filter(c => c.op === "moveTo").length > 0, "envelope path draws nothing");

  console.log("CHART REGRESSION OK — window-limited, clipped, lines present");
}

main();
