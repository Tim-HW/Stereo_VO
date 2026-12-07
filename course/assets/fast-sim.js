// twin_vo course: FAST segment-test simulator (module 2).
//
// A 7 x 7 patch around a candidate pixel p, with the 16 pixels of the radius-3 circle
// marked brighter / darker / similar than I(p) +- t. p is a corner when 9 contiguous circle
// pixels (wrapping around) are all brighter or all darker.
// Markup: <div class="sim" data-sim="fast"></div>   (needs sim-kit.js first)

(function () {
  const CIRCLE = [[0, -3], [1, -3], [2, -2], [3, -1], [3, 0], [3, 1], [2, 2], [1, 3],
                  [0, 3], [-1, 3], [-2, 2], [-3, 1], [-3, 0], [-3, -1], [-2, -2], [-1, -3]];
  const N = 9, BRIGHT = 190, DARK = 70;

  SimKit.register("fast", { title: "The FAST segment test, pixel by pixel", width: 900, height: 360 }, function (kit) {
    const C = kit.colors;
    const pattern = kit.choice("scene", ["wedge (corner, edge or flat)", "thin line", "small dot"]);
    const wedge = kit.slider("wedge angle", 30, 360, 5, 90, function (v) { return v + "°"; });
    const turn = kit.slider("orientation", 0, 360, 5, 20, function (v) { return v + "°"; });
    const thresh = kit.slider("threshold t", 5, 120, 1, 20, function (v) { return v + " grey levels"; });
    const noise = kit.slider("image noise", 0, 40, 1, 4, function (v) { return "σ " + v; });

    // Brightness of the scene around p = (0, 0), averaged over 4 x 4 sub-pixels.
    function sample(x, y) {
      const a = turn() * Math.PI / 180, half = wedge() * Math.PI / 360;
      let sum = 0;
      for (let i = 0; i < 4; ++i) for (let j = 0; j < 4; ++j) {
        const sx = x - 0.375 + i * 0.25, sy = y - 0.375 + j * 0.25;
        let inside;
        if (pattern() === 0) {
          const ox = -0.7 * Math.cos(a), oy = -0.7 * Math.sin(a);  // wedge tip just behind p
          let d = Math.atan2(sy - oy, sx - ox) - a;
          d = Math.atan2(Math.sin(d), Math.cos(d));
          inside = Math.abs(d) <= half;
        } else if (pattern() === 1) {
          inside = Math.abs(-Math.sin(a) * sx + Math.cos(a) * sy) < 0.7;
        } else {
          inside = sx * sx + sy * sy < 1.6;
        }
        sum += inside ? BRIGHT : DARK;
      }
      return sum / 16;
    }

    return function draw() {
      const rand = SimKit.rng(7);
      const I = [];
      for (let y = -3; y <= 3; ++y) {
        I.push([]);
        for (let x = -3; x <= 3; ++x) {
          const v = sample(x, y) + noise() * rand.gauss();
          I[y + 3].push(Math.max(0, Math.min(255, Math.round(v))));
        }
      }
      const p = I[3][3], t = thresh();
      const state = CIRCLE.map(function (o) {
        const v = I[o[1] + 3][o[0] + 3];
        return v > p + t ? 1 : v < p - t ? -1 : 0;
      });
      // Longest run of the same non-zero state, wrapping around the circle
      let best = { len: 0, start: 0, kind: 0 };
      [1, -1].forEach(function (kind) {
        for (let s = 0; s < 16; ++s) {
          if (state[s] !== kind || state[(s + 15) % 16] === kind && state.some(function (v) { return v !== kind; })) continue;
          let len = 0;
          while (len < 16 && state[(s + len) % 16] === kind) ++len;
          if (len > best.len) best = { len: len, start: s, kind: kind };
        }
      });
      const corner = best.len >= N;

      kit.clear();
      const ctx = kit.ctx, cell = 44, gx = 20, gy = 22;
      for (let y = 0; y < 7; ++y) for (let x = 0; x < 7; ++x) {
        const v = I[y][x];
        ctx.fillStyle = "rgb(" + v + "," + v + "," + v + ")";
        ctx.fillRect(gx + x * cell, gy + y * cell, cell, cell);
      }
      const colorOf = function (s) { return s === 1 ? C.amber : s === -1 ? C.stereo : "#9aa0a6"; };
      CIRCLE.forEach(function (o, i) {
        const x = gx + (o[0] + 3) * cell, y = gy + (o[1] + 3) * cell;
        ctx.strokeStyle = colorOf(state[i]); ctx.lineWidth = 4;
        ctx.strokeRect(x + 2, y + 2, cell - 4, cell - 4);
        const v = I[o[1] + 3][o[0] + 3];
        kit.text(String(i), x + cell / 2, y + cell / 2 + 5, v > 128 ? C.ink : "#fff", "center", 13);
      });
      ctx.strokeStyle = C.estimate; ctx.lineWidth = 3;
      ctx.strokeRect(gx + 3 * cell + 2, gy + 3 * cell + 2, cell - 4, cell - 4);
      kit.text("p", gx + 3.5 * cell, gy + 3.5 * cell + 5, p > 128 ? C.ink : "#fff", "center", 15);

      // The circle unrolled
      const ux = 360, uy = 70, bw = 32;
      kit.text("the 16 circle pixels, unrolled (15 is next to 0)", ux, uy - 30, C.muted, "left", 13);
      for (let i = 0; i < 16; ++i) {
        const o = CIRCLE[i], v = I[o[1] + 3][o[0] + 3];
        ctx.fillStyle = "rgb(" + v + "," + v + "," + v + ")";
        ctx.fillRect(ux + i * bw, uy, bw - 3, bw - 3);
        ctx.strokeStyle = colorOf(state[i]); ctx.lineWidth = 3;
        ctx.strokeRect(ux + i * bw + 1.5, uy + 1.5, bw - 6, bw - 6);
        kit.text(String(i), ux + i * bw + bw / 2 - 1.5, uy + bw + 14, C.muted, "center", 11);
      }
      if (best.len > 0) {
        ctx.fillStyle = best.kind === 1 ? C.amber : C.stereo;
        for (let k = 0; k < best.len; ++k) {
          const i = (best.start + k) % 16;
          ctx.fillRect(ux + i * bw, uy + bw + 22, bw - 3, 6);
        }
      }
      // Intensity bands
      const by = 190, bx0 = ux, bx1 = ux + 16 * bw - 3;
      const X = function (v) { return bx0 + v / 255 * (bx1 - bx0); };
      ctx.fillStyle = "rgba(29,78,216,0.12)"; ctx.fillRect(X(0), by, X(Math.max(0, p - t)) - X(0), 24);
      ctx.fillStyle = "rgba(201,138,0,0.15)"; ctx.fillRect(X(Math.min(255, p + t)), by, X(255) - X(Math.min(255, p + t)), 24);
      ctx.fillStyle = "rgba(154,160,166,0.2)"; ctx.fillRect(X(Math.max(0, p - t)), by, X(Math.min(255, p + t)) - X(Math.max(0, p - t)), 24);
      kit.line([[X(p), by - 4], [X(p), by + 28]], C.estimate, 2);
      kit.text("darker", X(0) + 4, by + 16, C.stereo, "left", 12);
      kit.text("brighter", X(255) - 4, by + 16, C.amber, "right", 12);
      kit.text("I(p) = " + p, X(p), by - 8, C.estimate, "center", 12);
      kit.text("0", X(0), by + 42, C.muted, "center", 11);
      kit.text("255", X(255), by + 42, C.muted, "center", 11);

      const kind = best.kind === 1 ? "brighter" : "darker";
      kit.text(corner ? "CORNER" : "not a corner", ux, 300, corner ? C.truth : C.estimate, "left", 22);
      kit.text("longest arc: " + best.len + (best.len ? " " + kind : "") + " pixels; FAST-9 needs " + N,
               ux + 150, 298, C.ink, "left", 14);
      kit.readout("A pixel counts as <b style=\"color:" + C.amber + "\">brighter</b> above " + (p + t) +
        ", <b style=\"color:" + C.stereo + "\">darker</b> below " + (p - t) + ", similar in between. " +
        "Try a wedge of 90° (a corner), then 180° (an edge), then 360° (flat). " +
        "Why does a dot pass the test?");
    };
  });
})();
