// twin_vo course: a 1D factor graph you can solve by hand (module 7).
//
// A robot drives 4 m down a corridor and back: poses X0..X8, true positions 0 1 2 3 4 3 2 1 0.
// Its odometry is noisy (0.15 m per step). Factors: a prior on X0, one odometry factor per
// step, an optional loop closure "X8 is where X0 was", and an optional wrong closure
// "X6 is where X0 was". Weighted least squares (Huber via reweighting) gives the estimate;
// the inverse of the information matrix gives the 1-sigma bars.
// Markup: <div class="sim" data-sim="graph"></div>   (needs sim-kit.js first)

(function () {
  const TRUTH = [0, 1, 2, 3, 4, 3, 2, 1, 0], N = TRUTH.length, HUBER_K = 1.345;

  function solve(H, g) {  // H x = g by Gauss-Jordan; returns { x, inv }
    const n = g.length, A = H.map(function (row, i) {
      const e = new Array(n).fill(0); e[i] = 1; return row.slice().concat([g[i]], e);
    });
    for (let c = 0; c < n; ++c) {
      let p = c;
      for (let r = c + 1; r < n; ++r) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
      const tmp = A[c]; A[c] = A[p]; A[p] = tmp;
      const d = A[c][c];
      for (let k = 0; k < A[c].length; ++k) A[c][k] /= d;
      for (let r = 0; r < n; ++r) if (r !== c) {
        const f = A[r][c];
        for (let k = 0; k < A[r].length; ++k) A[r][k] -= f * A[c][k];
      }
    }
    return { x: A.map(function (r) { return r[n]; }), inv: A.map(function (r) { return r.slice(n + 1); }) };
  }

  SimKit.register("graph", { title: "A factor graph in one dimension", width: 900, height: 420 }, function (kit) {
    const C = kit.colors;
    const odoSigma = kit.slider("odometry σ", 0.02, 0.5, 0.01, 0.15, function (v) { return v.toFixed(2) + " m"; });
    const loop = kit.choice("loop closure X8 → X0", ["off", "on"]);
    const loopSigma = kit.slider("loop closure σ", 0.02, 1, 0.01, 0.05, function (v) { return v.toFixed(2) + " m"; });
    const outlier = kit.choice("wrong closure X6 → X0", ["off", "on"]);
    const kernel = kit.choice("noise model of closures", ["Gaussian", "Huber"]);

    const rand = SimKit.rng(12);
    const odo = [];
    for (let i = 0; i + 1 < N; ++i) odo.push(TRUTH[i + 1] - TRUTH[i] + 0.15 * rand.gauss());

    return function draw() {
      // Factors: { i, j (or -1 for a prior), z, sigma, robust }; residual r = (x_j - x_i) - z
      const F = [{ i: -1, j: 0, z: 0, sigma: 0.01 }];
      odo.forEach(function (z, i) { F.push({ i: i, j: i + 1, z: z, sigma: odoSigma(), kind: "odo" }); });
      if (loop()) F.push({ i: 0, j: 8, z: 0, sigma: loopSigma(), robust: kernel() === 1, kind: "loop" });
      if (outlier()) F.push({ i: 0, j: 6, z: 0, sigma: loopSigma(), robust: kernel() === 1, kind: "bad" });

      const chain = [0]; odo.forEach(function (z) { chain.push(chain[chain.length - 1] + z); });
      let x = chain.slice(), inv = null;
      for (let it = 0; it < 30; ++it) {
        const H = []; for (let r = 0; r < N; ++r) H.push(new Array(N).fill(0));
        const g = new Array(N).fill(0);
        F.forEach(function (f) {
          const xi = f.i < 0 ? 0 : x[f.i];
          const r = (x[f.j] - xi - f.z) / f.sigma;
          let w = 1 / (f.sigma * f.sigma);
          if (f.robust && Math.abs(r) > HUBER_K) w *= HUBER_K / Math.abs(r);
          f.weight = w * f.sigma * f.sigma;   // 1 = full weight
          // Linear factor: J = [-1 at i, +1 at j]; H += w J^T J, g += w J^T z
          H[f.j][f.j] += w; g[f.j] += w * f.z;
          if (f.i >= 0) { H[f.i][f.i] += w; H[f.i][f.j] -= w; H[f.j][f.i] -= w; g[f.i] -= w * f.z; }
        });
        const s = solve(H, g); x = s.x; inv = s.inv;
      }

      kit.clear();
      const ctx = kit.ctx;
      // Top: the graph
      const nx = function (i) { return 110 + i * 80; }, ny = 70;
      ctx.lineWidth = 1.5;
      const arc = function (i, j, color, dash, label) {
        const x0 = nx(i), x1 = nx(j), mid = (x0 + x1) / 2, rise = 14 + (j - i) * 5;
        ctx.strokeStyle = color; ctx.setLineDash(dash || []);
        ctx.beginPath(); ctx.moveTo(x0, ny - 14); ctx.quadraticCurveTo(mid, ny - 14 - 2 * rise, x1, ny - 14); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = color; ctx.fillRect(mid - 6, ny - 14 - rise - 6, 12, 12);
        kit.text(label, mid + 10, ny - 14 - rise - 6, color, "left", 12);
      };
      kit.line([[nx(0) - 50, ny], [nx(0), ny]], C.ink, 1.5);
      ctx.fillStyle = C.ink; ctx.fillRect(nx(0) - 56, ny - 6, 12, 12);
      kit.text("prior", nx(0) - 50, ny + 26, C.muted, "center", 11);
      for (let i = 0; i + 1 < N; ++i) {
        kit.line([[nx(i), ny], [nx(i + 1), ny]], C.ink, 1.5);
        ctx.fillStyle = C.ink; ctx.fillRect((nx(i) + nx(i + 1)) / 2 - 5, ny - 5, 10, 10);
      }
      F.forEach(function (f) {
        if (f.kind === "loop") arc(0, 8, C.truth, null, "loop closure" + (f.robust ? ", weight " + f.weight.toFixed(2) : ""));
        if (f.kind === "bad") arc(0, 6, C.estimate, [5, 4], "wrong closure" + (f.robust ? ", weight " + f.weight.toFixed(2) : ""));
      });
      for (let i = 0; i < N; ++i) {
        kit.dot(nx(i), ny, 14, "#fff"); kit.dot(nx(i), ny, 14, C.stereo, true);
        kit.text("X" + i, nx(i), ny + 5, C.stereo, "center", 13);
      }
      kit.text("circles: unknown poses · squares: factors (measurements)", 20, ny + 46, C.muted, "left", 12);

      // Bottom: position of each pose
      const box = { l: 110 - 40, r: nx(8) + 40, t: 150, b: 395 };
      const A = kit.axes(box, -0.5, 8.5, -1.2, 5.2);
      kit.grid(box, A, [0, 1, 2, 3, 4, 5, 6, 7, 8], [-1, 0, 1, 2, 3, 4, 5], function (i) { return "X" + i; }, function (v) { return v + " m"; });
      kit.line(TRUTH.map(function (v, i) { return [A.X(i), A.Y(v)]; }), C.truth, 3);
      kit.line(chain.map(function (v, i) { return [A.X(i), A.Y(v)]; }), C.amber, 2, [6, 4]);
      kit.line(x.map(function (v, i) { return [A.X(i), A.Y(v)]; }), C.estimate, 2);
      x.forEach(function (v, i) {
        const s = Math.sqrt(Math.max(0, inv[i][i]));
        kit.line([[A.X(i), A.Y(v - s)], [A.X(i), A.Y(v + s)]], C.estimate, 6);
        kit.dot(A.X(i), A.Y(v), 4, C.estimate);
      });
      [[C.truth, "truth", null], [C.amber, "odometry, chained", [6, 4]], [C.estimate, "optimised ± 1σ", null]]
        .forEach(function (item, i) {
          const y = box.t + 14 + i * 18;
          kit.line([[box.l + 12, y - 4], [box.l + 40, y - 4]], item[0], 2.5, item[2]);
          kit.text(item[1], box.l + 48, y, C.ink, "left", 12);
        });

      let rms = 0; x.forEach(function (v, i) { rms += (v - TRUTH[i]) * (v - TRUTH[i]); });
      rms = Math.sqrt(rms / N);
      kit.readout("Position error (RMS): <b>" + rms.toFixed(2) + " m</b> after optimisation; σ of X8: <b>" +
        Math.sqrt(inv[8][8]).toFixed(2) + " m</b>. Turn the loop closure on, then the wrong closure, then switch to Huber.");
    };
  });
})();
