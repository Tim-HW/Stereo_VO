// twin_vo course: sliding-window bundle adjustment, drawn (module 8).
//
// A car drives along a street of landmarks. Poses inside the window (the last N frames) and the
// landmarks they see are optimised together; older poses are marginalised: removed, leaving
// their information behind as a prior on what is still in the window.
// Markup: <div class="sim" data-sim="window"></div>   (needs sim-kit.js first)

(function () {
  const FRAMES = 60, RANGE = 5;  // a landmark is seen from frames within RANGE of it

  SimKit.register("window", { title: "Sliding-window bundle adjustment", width: 900, height: 330 }, function (kit) {
    const C = kit.colors;
    const now = kit.slider("current frame k", 0, FRAMES - 1, 1, 24, function (v) { return "frame " + v; });
    const size = kit.slider("window size N", 2, 20, 1, 10, function (v) { return v + " frames"; });

    const rand = SimKit.rng(21);
    const marks = [];
    for (let i = 0; i < 150; ++i) {
      const side = rand() < 0.5 ? -1 : 1;
      marks.push({ x: rand() * (FRAMES + 2) - 1, y: side * (25 + rand() * 75) });
    }

    return function draw() {
      const k = now(), n = size(), first = Math.max(0, k - n + 1);
      const X = function (f) { return 30 + f * 14; }, Y0 = 165;
      const sees = function (f, m) { return Math.abs(m.x - f) <= RANGE; };
      const inWindow = function (f) { return f >= first && f <= k; };

      kit.clear();
      const ctx = kit.ctx;
      ctx.fillStyle = "rgba(29,78,216,0.07)";
      ctx.fillRect(X(first) - 8, 20, X(k) - X(first) + 16, 290);
      kit.text("window: frames " + first + "–" + k, X(first) - 6, 34, C.stereo, "left", 12);

      let activeMarks = 0, factors = 0, batchMarks = 0, batchFactors = 0;
      marks.forEach(function (m) {
        const seenAll = [], seenWin = [];
        for (let f = 0; f <= k; ++f) if (sees(f, m)) { seenAll.push(f); if (inWindow(f)) seenWin.push(f); }
        if (seenAll.length >= 2) { batchMarks++; batchFactors += seenAll.length; }
        const active = seenWin.length >= 2;
        const my = Y0 - m.y;
        if (active) {
          activeMarks++; factors += seenWin.length;
          seenWin.forEach(function (f) { kit.line([[X(f), Y0], [X(m.x), my]], "rgba(29,78,216,0.22)", 1); });
        }
        kit.dot(X(m.x), my, active ? 4 : 2.5, active ? C.stereo : seenAll.length ? "#9aa0a6" : C.rule);
      });
      for (let f = 0; f < FRAMES; ++f) {
        if (f > k) { kit.dot(X(f), Y0, 3, C.rule); continue; }
        if (inWindow(f)) { kit.dot(X(f), Y0, 6, C.estimate); continue; }
        kit.dot(X(f), Y0, 4.5, "#9aa0a6");
      }
      if (first > 0) {
        ctx.fillStyle = C.ink; ctx.fillRect(X(first) - 22, Y0 - 5, 10, 10);
        kit.line([[X(first) - 12, Y0], [X(first) - 6, Y0]], C.ink, 1.5);
        kit.text("prior from marginalised frames", X(first) - 24, Y0 + 26, C.ink, "right", 11);
      }
      [[C.estimate, "poses in the window"], ["#9aa0a6", "marginalised poses"], [C.stereo, "landmarks being optimised"]]
        .forEach(function (item, i) {
          kit.dot(36 + i * 200, 318, 5, item[0]);
          kit.text(item[1], 46 + i * 200, 322, C.muted, "left", 12);
        });

      kit.readout("This step optimises <b>" + (k - first + 1) + "</b> poses, <b>" + activeMarks + "</b> landmarks and <b>" +
        factors + "</b> stereo factors. A full bundle adjustment of everything so far would hold <b>" + (k + 1) +
        "</b> poses, <b>" + batchMarks + "</b> landmarks and <b>" + batchFactors + "</b> factors, and keep growing. " +
        "twin_vo uses N = 10 and at most 150 stereo factors per frame.");
    };
  });
})();
