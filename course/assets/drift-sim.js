// twin_vo course: drift simulator (module 0).
//
// A car drives a fixed route in 1 m steps. The "VO" sees every step with a small constant
// heading error and a scale error, and chains the steps: T_w_k = T_w_k-1 * T_k-1,k.
//
// Markup: <div class="sim" data-sim="drift"></div>

(function () {
  // The route: straight legs (metres) and the turn after each (degrees, left positive)
  const ROUTE = [[180, 90], [120, -90], [220, -90], [160, 90], [140, 90], [200, 0]];

  function trueSteps() {
    const steps = [];  // [length, turn] per 1 m step, turns spread over 10 steps
    ROUTE.forEach(function (leg) {
      for (let i = 0; i < leg[0]; i++) steps.push([1, 0]);
      for (let i = 0; i < 10; i++) steps.push([1, leg[1] / 10]);
    });
    return steps;
  }

  function integrate(steps, yawErrDeg, scaleErr) {
    let x = 0, y = 0, h = Math.PI / 2;  // start heading "up" the page
    const path = [[x, y]];
    steps.forEach(function (s) {
      h += (s[1] + yawErrDeg) * Math.PI / 180;
      x += Math.cos(h) * s[0] * (1 + scaleErr);
      y += Math.sin(h) * s[0] * (1 + scaleErr);
      path.push([x, y]);
    });
    return path;
  }

  function control(container, label, min, max, step, value, format) {
    const controls = container.querySelector(".controls");
    const name = document.createElement("label");
    name.textContent = label;
    const input = document.createElement("input");
    Object.assign(input, { type: "range", min: min, max: max, step: step, value: value });
    const out = document.createElement("output");
    controls.append(name, input, out);
    const show = function () { out.textContent = format(parseFloat(input.value)); };
    input.addEventListener("input", show);
    show();
    return input;
  }

  function init(el) {
    el.innerHTML = '<p class="title">Drift simulator: a small error at every frame</p>' +
      '<canvas width="900" height="460"></canvas><div class="controls"></div><p class="readout"></p>';
    const canvas = el.querySelector("canvas");
    const ctx = canvas.getContext("2d");
    const yaw = control(el, "heading error per frame", 0, 0.1, 0.002, 0.02,
      function (v) { return v.toFixed(3) + " deg"; });
    const scale = control(el, "scale error", -5, 5, 0.1, 0,
      function (v) { return (v > 0 ? "+" : "") + v.toFixed(1) + " %"; });
    const readout = el.querySelector(".readout");
    const steps = trueSteps();
    const truth = integrate(steps, 0, 0);

    function draw() {
      const est = integrate(steps, parseFloat(yaw.value), parseFloat(scale.value) / 100);
      const all = truth.concat(est);
      const xs = all.map(function (p) { return p[0]; }), ys = all.map(function (p) { return p[1]; });
      const minX = Math.min.apply(null, xs), maxX = Math.max.apply(null, xs);
      const minY = Math.min.apply(null, ys), maxY = Math.max.apply(null, ys);
      const pad = 30;
      const s = Math.min((canvas.width - 2 * pad) / Math.max(1, maxX - minX),
                         (canvas.height - 2 * pad) / Math.max(1, maxY - minY));
      const px = function (p) {
        return [pad + (p[0] - minX) * s + (canvas.width - 2 * pad - (maxX - minX) * s) / 2,
                canvas.height - pad - (p[1] - minY) * s];
      };
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      [[truth, "#2f7d32", "ground truth"], [est, "#a23b2a", "VO estimate"]].forEach(function (t, i) {
        ctx.strokeStyle = t[1]; ctx.lineWidth = 3; ctx.beginPath();
        t[0].forEach(function (p, j) { const q = px(p); j ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]); });
        ctx.stroke();
        const end = px(t[0][t[0].length - 1]);
        ctx.fillStyle = t[1]; ctx.beginPath(); ctx.arc(end[0], end[1], 6, 0, 2 * Math.PI); ctx.fill();
        ctx.font = "15px system-ui, sans-serif"; ctx.fillText(t[2], 14, 24 + 20 * i);
      });
      const a = truth[truth.length - 1], b = est[est.length - 1];
      const err = Math.hypot(a[0] - b[0], a[1] - b[1]);
      readout.innerHTML = "After <b>" + steps.length + " m</b> (" + steps.length +
        " frames): end-point error <b>" + err.toFixed(1) + " m</b>, i.e. <b>" +
        (100 * err / steps.length).toFixed(2) + " %</b> of the distance driven.";
    }
    yaw.addEventListener("input", draw);
    scale.addEventListener("input", draw);
    draw();
  }

  document.addEventListener("DOMContentLoaded", function () {
    document.querySelectorAll('.sim[data-sim="drift"]').forEach(init);
  });
})();
