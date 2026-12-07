// twin_vo course: RANSAC simulator (module 5).
//
// Line fitting, the example of Fischler & Bolles (1981): points on a line plus gross errors.
// Least squares is dragged by the outliers; RANSAC samples 2 points at a time, counts the
// points within a threshold, and keeps the best. The readout compares the iterations used with
// k = log(1 - z) / log(1 - w^n).
// Markup: <div class="sim" data-sim="ransac"></div>   (needs sim-kit.js first)

(function () {
  const COUNT = 60, CONFIDENCE = 0.99;

  SimKit.register("ransac", { title: "RANSAC against least squares", width: 900, height: 380 }, function (kit) {
    const C = kit.colors;
    const inlierRatio = kit.slider("inlier ratio w", 0.2, 0.95, 0.05, 0.6, function (v) { return Math.round(v * 100) + " %"; });
    const threshold = kit.slider("inlier threshold", 0.05, 1.5, 0.05, 0.3, function (v) { return v.toFixed(2); });
    let seed = 1, samples = [], points = [], lastKey = "";

    function makePoints() {
      const rand = SimKit.rng(seed);
      const w = inlierRatio();
      points = [];
      for (let i = 0; i < COUNT; ++i) {
        const x = rand() * 10;
        if (i < Math.round(w * COUNT)) points.push({ x: x, y: 0.45 * x + 1.2 + 0.12 * rand.gauss(), inlier: true });
        else points.push({ x: x, y: rand() * 8, inlier: false });
      }
      samples = [];
    }
    function trial(rand) {
      const i = Math.floor(rand() * COUNT);
      let j = Math.floor(rand() * (COUNT - 1)); if (j >= i) ++j;
      const a = points[i], b = points[j];
      if (Math.abs(b.x - a.x) < 1e-6) return null;
      const m = (b.y - a.y) / (b.x - a.x), c = a.y - m * a.x;
      return { i: i, j: j, m: m, c: c, support: support(m, c) };
    }
    function support(m, c) {
      const t = threshold() * Math.sqrt(1 + m * m);
      return points.filter(function (p) { return Math.abs(p.y - (m * p.x + c)) <= t; }).length;
    }
    const sampler = SimKit.rng(99);
    kit.button("draw one sample", function () { const t = trial(sampler); if (t) samples.push(t); });
    kit.button("draw until k is reached", function () {
      let guard = 0;
      while (guard++ < 5000) {
        const best = samples.reduce(function (b, s) { return s.support > (b ? b.support : -1) ? s : b; }, null);
        const w = best ? Math.max(best.support / COUNT, 1e-3) : 1e-3;
        const k = Math.log(1 - CONFIDENCE) / Math.log(1 - w * w);
        if (samples.length >= Math.ceil(k)) break;
        const t = trial(sampler); if (t) samples.push(t);
      }
    });
    kit.button("new data", function () { seed += 1; makePoints(); });

    return function draw() {
      const key = inlierRatio() + "/" + seed;
      if (key !== lastKey) { makePoints(); lastKey = key; }
      samples.forEach(function (s) { s.support = support(s.m, s.c); });  // the threshold may have changed
      kit.clear();
      const box = { l: 40, r: 640, t: 15, b: 360 };
      const A = kit.axes(box, 0, 10, 0, 8);
      kit.grid(box, A, [0, 2, 4, 6, 8, 10], [0, 2, 4, 6, 8]);

      // Least squares on everything
      let sx = 0, sy = 0, sxx = 0, sxy = 0;
      points.forEach(function (p) { sx += p.x; sy += p.y; sxx += p.x * p.x; sxy += p.x * p.y; });
      const lm = (COUNT * sxy - sx * sy) / (COUNT * sxx - sx * sx), lc = (sy - lm * sx) / COUNT;
      kit.line([[A.X(0), A.Y(lc)], [A.X(10), A.Y(lm * 10 + lc)]], C.amber, 2, [6, 4]);

      const best = samples.reduce(function (b, s) { return s.support > (b ? b.support : -1) ? s : b; }, null);
      const last = samples[samples.length - 1];
      if (last && last !== best) kit.line([[A.X(0), A.Y(last.c)], [A.X(10), A.Y(last.m * 10 + last.c)]], "#9aa0a6", 1.5);
      if (best) {
        const t = threshold() * Math.sqrt(1 + best.m * best.m);
        const ctx = kit.ctx;
        ctx.fillStyle = "rgba(47,125,50,0.10)";
        ctx.beginPath();
        ctx.moveTo(A.X(0), A.Y(best.c + t)); ctx.lineTo(A.X(10), A.Y(best.m * 10 + best.c + t));
        ctx.lineTo(A.X(10), A.Y(best.m * 10 + best.c - t)); ctx.lineTo(A.X(0), A.Y(best.c - t)); ctx.fill();
        kit.line([[A.X(0), A.Y(best.c)], [A.X(10), A.Y(best.m * 10 + best.c)]], C.truth, 2.5);
      }
      points.forEach(function (p) { kit.dot(A.X(p.x), A.Y(p.y), 4, p.inlier ? C.ink : C.estimate); });
      if (last) { [last.i, last.j].forEach(function (i) { kit.dot(A.X(points[i].x), A.Y(points[i].y), 8, C.stereo, true); }); }

      // Legend and numbers
      const lx = 665;
      kit.line([[lx, 30], [lx + 30, 30]], C.amber, 2, [6, 4]); kit.text("least squares, all points", lx + 38, 34, C.ink);
      kit.line([[lx, 54], [lx + 30, 54]], C.truth, 2.5); kit.text("best RANSAC sample", lx + 38, 58, C.ink);
      kit.dot(lx + 15, 78, 4, C.ink); kit.text("true points", lx + 38, 82, C.ink);
      kit.dot(lx + 15, 100, 4, C.estimate); kit.text("gross errors", lx + 38, 104, C.ink);
      kit.dot(lx + 15, 124, 8, C.stereo, true); kit.text("last sample", lx + 38, 128, C.ink);

      const w = inlierRatio();
      const k2 = Math.ceil(Math.log(1 - CONFIDENCE) / Math.log(1 - Math.pow(w, 2)));
      const k4 = Math.ceil(Math.log(1 - CONFIDENCE) / Math.log(1 - Math.pow(w, 4)));
      kit.text("samples drawn: " + samples.length, lx, 175, C.ink, "left", 15);
      kit.text("best support: " + (best ? best.support : 0) + " of " + COUNT, lx, 199, C.ink, "left", 15);
      kit.text("k for 99 %, w = " + Math.round(w * 100) + " %:", lx, 240, C.muted, "left", 13);
      kit.text("line (n = 2): " + k2, lx, 262, C.ink, "left", 14);
      kit.text("P3P + check (n = 4): " + k4, lx, 284, C.ink, "left", 14);
      kit.readout("Each sample is two random points and the line through them. With w = " + Math.round(w * 100) +
        " % of good points, a sample is all-good with probability w² = " + (w * w).toFixed(2) +
        ". Lower w and watch k explode, and the least-squares line tilt.");
    };
  });
})();
