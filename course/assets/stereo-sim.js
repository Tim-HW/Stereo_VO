// twin_vo course: stereo depth simulator (module 1).
//
// Plots Z = fx * b / d and shows how a +-0.5 px disparity error becomes a depth interval.
// Defaults are KITTI's: fx = 718.856 px, b = 0.537 m.
//
// Markup: <div class="sim" data-sim="stereo"></div>

(function () {
  const FX = 718.856;
  const PIXEL_ERROR = 0.5;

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
    el.innerHTML = '<p class="title">Stereo depth: what half a pixel costs</p>' +
      '<canvas width="900" height="420"></canvas><div class="controls"></div><p class="readout"></p>';
    const canvas = el.querySelector("canvas");
    const ctx = canvas.getContext("2d");
    const depth = control(el, "point depth Z", 2, 100, 0.5, 20, function (v) { return v.toFixed(1) + " m"; });
    const base = control(el, "baseline b", 0.1, 1.2, 0.01, 0.537, function (v) { return v.toFixed(2) + " m"; });
    const readout = el.querySelector(".readout");

    // Plot area: disparity (x, px) vs depth (y, m)
    const L = 70, R = canvas.width - 20, T = 20, B = canvas.height - 50;
    const D_MAX = 80, Z_MAX = 110;
    const X = function (d) { return L + (d / D_MAX) * (R - L); };
    const Y = function (z) { return B - (Math.min(z, Z_MAX) / Z_MAX) * (B - T); };

    function draw() {
      const z = parseFloat(depth.value), b = parseFloat(base.value), fb = FX * b;
      const d = fb / z;
      const zNear = fb / (d + PIXEL_ERROR), zFar = d > PIXEL_ERROR ? fb / (d - PIXEL_ERROR) : Infinity;

      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.font = "13px system-ui, sans-serif";
      ctx.strokeStyle = "#d9d6cf"; ctx.fillStyle = "#5f6368"; ctx.lineWidth = 1;
      for (let dd = 0; dd <= D_MAX; dd += 10) {
        ctx.beginPath(); ctx.moveTo(X(dd), T); ctx.lineTo(X(dd), B); ctx.stroke();
        ctx.fillText(dd + "", X(dd) - 6, B + 18);
      }
      for (let zz = 0; zz <= 100; zz += 20) {
        ctx.beginPath(); ctx.moveTo(L, Y(zz)); ctx.lineTo(R, Y(zz)); ctx.stroke();
        ctx.fillText(zz + " m", L - 48, Y(zz) + 4);
      }
      ctx.fillText("disparity d (px)", (L + R) / 2 - 50, B + 40);

      // The depth band produced by +-0.5 px
      ctx.fillStyle = "rgba(162, 59, 42, 0.15)";
      ctx.fillRect(L, Y(zFar), R - L, Y(zNear) - Y(zFar));
      ctx.fillStyle = "rgba(29, 78, 216, 0.15)";
      ctx.fillRect(X(Math.max(0, d - PIXEL_ERROR)), T, X(d + PIXEL_ERROR) - X(Math.max(0, d - PIXEL_ERROR)), B - T);

      // Z = fx b / d
      ctx.strokeStyle = "#1f1f1f"; ctx.lineWidth = 2.5; ctx.beginPath();
      for (let dd = fb / Z_MAX; dd <= D_MAX; dd += 0.1) {
        const p = [X(dd), Y(fb / dd)];
        dd === fb / Z_MAX ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]);
      }
      ctx.stroke();
      ctx.fillStyle = "#a23b2a"; ctx.beginPath(); ctx.arc(X(d), Y(z), 6, 0, 2 * Math.PI); ctx.fill();
      ctx.fillStyle = "#1f1f1f"; ctx.fillText("Z = fx·b / d", X(Math.min(d, 60)) + 12, Y(z) - 10);

      const span = isFinite(zFar) ? (zFar - zNear).toFixed(2) + " m" : "unbounded";
      readout.innerHTML = "Disparity <b>" + d.toFixed(2) + " px</b>. With ±0.5 px of matching error " +
        "(blue band) the depth lies between <b>" + zNear.toFixed(2) + " m</b> and <b>" +
        (isFinite(zFar) ? zFar.toFixed(2) + " m" : "∞") + "</b> (red band): an interval of <b>" +
        span + "</b>.";
    }
    depth.addEventListener("input", draw);
    base.addEventListener("input", draw);
    draw();
  }

  document.addEventListener("DOMContentLoaded", function () {
    document.querySelectorAll('.sim[data-sim="stereo"]').forEach(init);
  });
})();
