// twin_vo course: block-matching cost simulator (module 4).
//
// One image row of a rectified pair: right(x) = left(x + d_true) + noise. For a pixel of the
// left row, the SSD of a (2h+1)-pixel window is computed for every disparity, then the
// parabola fit and the uniqueness ratio test of lab 4 are applied.
// Markup: <div class="sim" data-sim="ssd"></div>   (needs sim-kit.js first)

(function () {
  const D_MAX = 48, LEN = 200, X0 = 120, RATIO = 0.8;

  SimKit.register("ssd", { title: "Block matching along one row", width: 900, height: 400 }, function (kit) {
    const C = kit.colors;
    const texture = kit.choice("texture of the row", ["rich texture", "repeating (a fence)", "almost flat (a wall)"]);
    const truth = kit.slider("true disparity", 4, 40, 0.1, 17.3, function (v) { return v.toFixed(1) + " px"; });
    const half = kit.slider("window half-size h", 1, 10, 1, 4, function (v) { return (2 * v + 1) + " px"; });
    const noise = kit.slider("sensor noise", 0, 20, 0.5, 3, function (v) { return "σ " + v.toFixed(1); });

    function scene(x) {
      const t = texture();
      if (t === 1) return 128 + 70 * Math.sin(2 * Math.PI * x / 9);
      if (t === 2) return 128 + 4 * Math.sin(x / 7);
      return 128 + 45 * Math.sin(x / 3.1) + 35 * Math.sin(x / 1.7 + 1) + 25 * Math.sin(x / 0.9 + 2) + 20 * Math.sin(x / 5.3);
    }

    return function draw() {
      const rand = SimKit.rng(11);
      const d0 = truth(), h = half(), s = noise();
      const left = [], right = [];
      for (let x = 0; x < LEN; ++x) {
        left.push(scene(x) + s * rand.gauss());
        right.push(scene(x + d0) + s * rand.gauss());
      }
      const costs = [];
      for (let d = 0; d <= D_MAX; ++d) {
        let c = 0;
        for (let k = -h; k <= h; ++k) { const e = left[X0 + k] - right[X0 + k - d]; c += e * e; }
        costs.push(c);
      }
      let best = 0;
      costs.forEach(function (c, d) { if (c < costs[best]) best = d; });
      let sub = best;
      if (best > 0 && best < D_MAX) {
        const a = costs[best - 1], b = costs[best], c = costs[best + 1], den = a - 2 * b + c;
        if (den > 0) sub = best + 0.5 * (a - c) / den;
      }
      let second = Infinity;
      costs.forEach(function (c, d) { if (Math.abs(d - best) > 1) second = Math.min(second, c); });
      const unique = costs[best] < RATIO * second;

      kit.clear();
      // Top: the two rows as intensity strips and curves
      const ctx = kit.ctx, sx = 20, sw = 860, X = function (x) { return sx + x / LEN * sw; };
      const strip = function (row, y0, label) {
        for (let x = 0; x < LEN; ++x) {
          const v = Math.max(0, Math.min(255, Math.round(row[x])));
          ctx.fillStyle = "rgb(" + v + "," + v + "," + v + ")";
          ctx.fillRect(X(x), y0, sw / LEN + 0.5, 22);
        }
        kit.text(label, sx, y0 - 5, C.muted, "left", 12);
      };
      strip(left, 22, "left row");
      strip(right, 76, "right row: the same scene, shifted left by the disparity");
      ctx.strokeStyle = C.stereo; ctx.lineWidth = 2;
      ctx.strokeRect(X(X0 - h - 0.5), 20, X(X0 + h + 0.5) - X(X0 - h - 0.5), 26);
      ctx.strokeStyle = C.estimate;
      ctx.strokeRect(X(X0 - sub - h - 0.5), 74, X(X0 + h + 0.5) - X(X0 - h - 0.5), 26);
      ctx.strokeStyle = C.truth; ctx.setLineDash([4, 3]);
      ctx.strokeRect(X(X0 - d0 - h - 0.5), 72, X(X0 + h + 0.5) - X(X0 - h - 0.5), 30);
      ctx.setLineDash([]);

      // Bottom: the cost curve
      const box = { l: 80, r: 880, t: 135, b: 360 };
      const top = Math.max.apply(null, costs) * 1.05 || 1;
      const A = kit.axes(box, 0, D_MAX, 0, top);
      kit.grid(box, A, [0, 8, 16, 24, 32, 40, 48], [0, top / 2, top], null, function (v) { return v ? (v / 1e3).toFixed(0) + "k" : "0"; });
      kit.text("disparity d (px)", (box.l + box.r) / 2, box.b + 34, C.muted, "center", 12);
      kit.text("SSD cost", box.l - 6, box.t - 8, C.muted, "right", 12);
      if (isFinite(second)) {
        kit.line([[box.l, A.Y(second)], [box.r, A.Y(second)]], C.amber, 1.5, [5, 4]);
        kit.line([[box.l, A.Y(RATIO * second)], [box.r, A.Y(RATIO * second)]], C.amber, 1.5);
        kit.text("second best", box.r - 4, A.Y(second) - 5, C.amber, "right", 12);
        kit.text("0.8 × second best", box.r - 4, A.Y(RATIO * second) + 14, C.amber, "right", 12);
      }
      kit.line(costs.map(function (c, d) { return [A.X(d), A.Y(c)]; }), C.ink, 2);
      costs.forEach(function (c, d) { kit.dot(A.X(d), A.Y(c), 2.5, C.ink); });
      kit.line([[A.X(d0), box.t], [A.X(d0), box.b]], C.truth, 1.5, [4, 3]);
      kit.dot(A.X(sub), A.Y(costs[best]), 6, C.estimate);

      kit.readout("Best integer disparity <b>" + best + "</b>, sub-pixel <b>" + sub.toFixed(2) + " px</b> (truth " +
        d0.toFixed(1) + ", error " + Math.abs(sub - d0).toFixed(2) + " px). " +
        (unique ? "<b style=\"color:" + C.truth + "\">Unique:</b> the minimum is well below every other valley."
                : "<b style=\"color:" + C.estimate + "\">Rejected as not unique:</b> another valley is almost as deep, so the match could be wrong."));
    };
  });
})();
