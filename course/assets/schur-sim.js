// twin_vo course: the structure of bundle adjustment's normal equations (module 10).
//
// A window of poses sees a street of landmarks; each landmark is seen from a few consecutive
// frames. The sim draws which blocks of H are non-zero, then the reduced camera system S
// after eliminating the landmarks, and H again once the oldest pose is marginalised.
// Markup: <div class="sim" data-sim="schur"></div>   (needs sim-kit.js first)

(function () {
  SimKit.register("schur", { title: "Normal equations of a bundle-adjustment window", width: 900, height: 380 }, function (kit) {
    const C = kit.colors;
    const view = kit.choice("show", ["H: poses and landmarks", "S: landmarks eliminated", "H: pose 0 marginalised"]);
    const poses = kit.slider("window size", 3, 10, 1, 6, function (v) { return v + " poses"; });
    const track = kit.slider("track length", 2, 6, 1, 3, function (v) { return "seen from " + v + " frames"; });
    const PER_FRAME = 4;  // new landmarks per frame, kept small so the blocks stay visible

    return function draw() {
      const P = poses(), T = Math.min(track(), P), v = view();
      // Landmark l is seen from frames first .. first + T - 1, clipped to the window
      const marks = [];
      for (let f = -(T - 1); f < P; ++f)
        for (let k = 0; k < PER_FRAME; ++k) {
          const seen = [];
          for (let j = Math.max(0, f); j < Math.min(P, f + T); ++j) seen.push(j);
          if (seen.length >= 2) marks.push(seen);
        }
      const L = marks.length;
      // Which pose blocks are coupled: in H directly (consecutive frames, via the motion), in S
      // also through every landmark two poses share
      const coupledH = function (i, j) { return Math.abs(i - j) <= 1; };
      const coupledS = function (i, j) { return coupledH(i, j) || marks.some(function (s) { return s.includes(i) && s.includes(j); }); };

      kit.clear();
      const ctx = kit.ctx, top = 30, size = 320, left = 40;
      const cell = function (x, y, w, h, color) { ctx.fillStyle = color; ctx.fillRect(x, y, w, h); };
      const frame = function (x, y, w) { ctx.strokeStyle = C.rule; ctx.lineWidth = 1; ctx.strokeRect(x, y, w, w); };
      let caption, nonzero = 0, total = 0;

      if (v !== 1) {
        // The full H, without pose 0 once it is marginalised. Marginalising a variable couples
        // everything it was coupled to: those new blocks are the fill-in (purple outline).
        const gone = v === 2 ? 1 : 0;
        const ids = [];
        for (let k = gone; k < P + L; ++k) ids.push(k);
        const N = ids.reduce(function (a, k) { return a + (k < P ? 6 : 3); }, 0), u = size / N;
        const pos = {};
        let acc = 0;
        ids.forEach(function (k) { pos[k] = acc; acc += (k < P ? 6 : 3) * u; });
        const span = function (k) { return (k < P ? 6 : 3) * u; };
        const touches0 = function (k) { return k < P ? coupledH(k, 0) && k !== 0 : marks[k - P].includes(0); };
        frame(left, top, size);
        ids.forEach(function (i) {
          ids.forEach(function (j) {
            let color = null;
            if (i < P && j < P) color = coupledH(i, j) ? C.estimate : null;
            else if (i >= P && j >= P) color = i === j ? C.stereo : null;
            else { const p = Math.min(i, j), l = Math.max(i, j) - P; color = marks[l].includes(p) ? C.purple : null; }
            if (!color && gone && touches0(i) && touches0(j)) color = C.amber;
            const a = span(i) * span(j) / (u * u);
            total += a;
            if (color) { cell(left + pos[j], top + pos[i], span(j), span(i), color); nonzero += a; }
          });
        });
        caption = v === 0
          ? "H is " + N + " × " + N + ": " + Math.round(100 * nonzero / total) + " % of it non-zero. Landmarks (blue) only " +
            "touch themselves: H<sub>ll</sub> is block diagonal, which is what makes them cheap to eliminate."
          : "Pose 0 is gone, and everything it touched is now coupled (amber): its landmarks with each other and with " +
            "pose 1. That block is the prior a sliding window carries, fixed at the linearisation of the moment. " +
            "Longer tracks make it bigger.";
      } else {
        const u = size / (6 * P);
        frame(left, top, size);
        for (let i = 0; i < P; ++i)
          for (let j = 0; j < P; ++j) {
            const color = coupledH(i, j) ? C.estimate : coupledS(i, j) ? C.amber : null;
            total += 36;
            if (color) { cell(left + 6 * j * u, top + 6 * i * u, 6 * u, 6 * u, color); nonzero += 36; }
          }
        caption = "S is " + 6 * P + " × " + 6 * P + ", whatever the number of landmarks. Amber: fill-in, poses that were " +
          "not coupled in H but share a landmark. Solving S costs about (6P)³/3 = " +
          Math.round(Math.pow(6 * P, 3) / 3).toLocaleString("en") + " operations, instead of about " +
          Math.round(Math.pow(6 * P + 3 * L, 3) / 3).toLocaleString("en") + " for the whole H.";
      }

      const lx = 400;
      const items = [[C.estimate, "pose–pose (motion, prior)"]];
      if (v !== 1) items.push([C.purple, "pose–landmark (stereo factors)"], [C.stereo, "landmark–landmark (3 × 3 blocks)"]);
      if (v !== 0) items.push([C.amber, "fill-in"]);
      items.forEach(function (item, k) {
        cell(lx, top + 8 + 26 * k, 14, 14, item[0]);
        kit.text(item[1], lx + 22, top + 20 + 26 * k, C.ink, "left", 13);
      });
      kit.text(P + " poses, " + L + " landmarks", lx, top + 130, C.muted, "left", 13);
      kit.readout(caption);
    };
  });
})();
