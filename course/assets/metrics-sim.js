// twin_vo course: trajectory-metrics simulator (module 6).
//
// A 300 m drive (1 m per frame) and an estimate with one kind of error. ATE, RPE and a KITTI
// style drift over 100 m segments are recomputed live, in 2D (x, y, heading), with the same
// definitions as lab 6.
// Markup: <div class="sim" data-sim="metrics"></div>   (needs sim-kit.js first)

(function () {
  const FRAMES = 300;
  const compose = function (a, b) {
    const c = Math.cos(a.t), s = Math.sin(a.t);
    return { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, t: a.t + b.t };
  };
  const inverse = function (a) {
    const c = Math.cos(a.t), s = Math.sin(a.t);
    return { x: -c * a.x - s * a.y, y: s * a.x - c * a.y, t: -a.t };
  };
  const between = function (a, b) { return compose(inverse(a), b); };
  const norm = function (p) { return Math.hypot(p.x, p.y); };

  SimKit.register("metrics", { title: "Three numbers for one trajectory", width: 900, height: 380 }, function (kit) {
    const C = kit.colors;
    const kind = kit.choice("error in the estimate", ["small heading error every frame", "scale error every frame",
                                                      "one bad frame at 150 m", "noise on every frame"]);
    const size = kit.slider("error size", 0, 1, 0.01, 0.4, function (v) { return Math.round(v * 100) + " %"; });

    // Ground truth: gentle curves
    const motions = [];
    for (let i = 0; i < FRAMES; ++i) motions.push({ x: 1, y: 0, t: 0.012 * Math.sin(i / 35) });
    const gt = [{ x: 0, y: 0, t: 0 }];
    motions.forEach(function (m) { gt.push(compose(gt[gt.length - 1], m)); });

    return function draw() {
      const k = kind(), e = size();
      const rand = SimKit.rng(5);
      const est = [{ x: 0, y: 0, t: 0 }];
      motions.forEach(function (m, i) {
        let s = { x: m.x, y: m.y, t: m.t };
        if (k === 0) s.t += e * 0.002;                       // up to 0.11 deg per frame
        if (k === 1) s.x *= 1 + e * 0.05;                    // up to 5 % scale
        if (k === 2 && i === 150) s = { x: m.x, y: m.y + e * 6, t: m.t + e * 0.05 };  // one bad motion
        if (k === 3) { s.x += e * 0.08 * rand.gauss(); s.y += e * 0.08 * rand.gauss(); s.t += e * 0.003 * rand.gauss(); }
        est.push(compose(est[est.length - 1], s));
      });

      let ate = 0;
      for (let i = 0; i <= FRAMES; ++i) ate += Math.pow(gt[i].x - est[i].x, 2) + Math.pow(gt[i].y - est[i].y, 2);
      ate = Math.sqrt(ate / (FRAMES + 1));
      const rpe = function (d) {
        let s = 0, n = 0;
        for (let i = 0; i + d <= FRAMES; ++i) {
          const E = between(between(gt[i], gt[i + d]), between(est[i], est[i + d]));
          s += E.x * E.x + E.y * E.y; ++n;
        }
        return Math.sqrt(s / n);
      };
      let drift = 0, segs = 0;
      for (let i = 0; i + 100 <= FRAMES; i += 10) {
        const E = between(between(gt[i], gt[i + 100]), between(est[i], est[i + 100]));
        drift += norm(E) / 100; ++segs;
      }
      drift = 100 * drift / segs;

      kit.clear();
      const box = { l: 20, r: 560, t: 20, b: 360 };
      let minx = 0, maxx = 0, miny = 0, maxy = 0;
      gt.concat(est).forEach(function (p) { minx = Math.min(minx, p.x); maxx = Math.max(maxx, p.x); miny = Math.min(miny, p.y); maxy = Math.max(maxy, p.y); });
      const span = Math.max(maxx - minx, (maxy - miny) * (box.r - box.l) / (box.b - box.t)) * 1.05;
      const cx = (minx + maxx) / 2, cy = (miny + maxy) / 2;
      const sc = (box.r - box.l) / span;
      const P = function (p) { return [(box.l + box.r) / 2 + (p.x - cx) * sc, (box.t + box.b) / 2 - (p.y - cy) * sc]; };
      kit.line(gt.map(P), C.truth, 3);
      kit.line(est.map(P), C.estimate, 2);
      kit.dot(P(gt[0])[0], P(gt[0])[1], 5, C.ink);
      kit.text("start", P(gt[0])[0], P(gt[0])[1] + 20, C.muted, "center");
      kit.text("ground truth", box.l, box.t + 10, C.truth, "left", 13);
      kit.text("estimate", box.l + 100, box.t + 10, C.estimate, "left", 13);

      const rows = [["ATE (RMSE of positions)", ate.toFixed(2) + " m"],
                    ["RPE over 1 frame", (100 * rpe(1)).toFixed(2) + " cm"],
                    ["RPE over 50 frames", rpe(50).toFixed(2) + " m"],
                    ["drift over 100 m segments", drift.toFixed(2) + " %"]];
      rows.forEach(function (r, i) {
        kit.text(r[0], 600, 70 + i * 50, C.muted, "left", 14);
        kit.text(r[1], 880, 70 + i * 50, C.ink, "right", 20);
      });
      const hints = [
        "A tiny heading error bends the whole path: the ATE grows fast, the 1-frame RPE barely moves.",
        "A scale error shows up the same in every metric: each is proportional to distance.",
        "One bad frame: every later position is off, so the ATE is large, yet only one 1-frame RPE term is wrong.",
        "Random noise: the 1-frame RPE sees it directly; over a long path it adds up like a random walk, more slowly than a bias.",
      ];
      kit.readout(hints[k]);
    };
  });
})();
