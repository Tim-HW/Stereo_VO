// twin_vo course: Lucas-Kanade simulator (module 3).
//
// A window over a synthetic image I; the next image J is I moved by a true shift. The
// structure tensor G of the window is drawn as an ellipse, and Lucas-Kanade iterations
// G * delta = -b are run from zero. Shows the aperture problem (edge: one eigenvalue ~ 0) and
// why large shifts need a pyramid.
// Markup: <div class="sim" data-sim="lk"></div>   (needs sim-kit.js first)

(function () {
  const sig = function (u) { return 1 / (1 + Math.exp(-u)); };

  SimKit.register("lk", { title: "Lucas-Kanade on one window", width: 900, height: 380 }, function (kit) {
    const C = kit.colors;
    const pattern = kit.choice("under the window", ["corner", "straight edge", "flat wall", "texture"]);
    const turn = kit.slider("orientation", 0, 180, 5, 30, function (v) { return v + "°"; });
    const half = kit.slider("window size", 2, 10, 1, 5, function (v) { return (2 * v + 1) + " × " + (2 * v + 1) + " px"; });
    const dx = kit.slider("true shift x", -8, 8, 0.1, 1.6, function (v) { return v.toFixed(1) + " px"; });
    const dy = kit.slider("true shift y", -8, 8, 0.1, -0.9, function (v) { return v.toFixed(1) + " px"; });

    // Intensity of the scene (0..1) at (x, y), with soft (blurred) edges
    function I(x, y) {
      const a = turn() * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
      const u = c * x + s * y, v = -s * x + c * y;
      switch (pattern()) {
        case 0: return 0.15 + 0.7 * sig(u / 1.2) * sig(v / 1.2);
        case 1: return 0.15 + 0.7 * sig(u / 1.2);
        case 2: return 0.5;
        default: return 0.5 + 0.18 * Math.sin(0.9 * u + 0.4) * Math.cos(0.7 * v) + 0.12 * Math.sin(0.45 * v - 0.9 * u);
      }
    }

    return function draw() {
      const h = half(), tx = dx(), ty = dy();
      const J = function (x, y) { return I(x - tx, y - ty); };  // J(x + d) = I(x) when d = true shift
      // Structure tensor (normalised by the number of pixels), from central differences
      let gxx = 0, gxy = 0, gyy = 0, n = 0;
      const grads = [];
      for (let y = -h; y <= h; ++y) for (let x = -h; x <= h; ++x) {
        const ix = (I(x + 1, y) - I(x - 1, y)) / 2, iy = (I(x, y + 1) - I(x, y - 1)) / 2;
        gxx += ix * ix; gxy += ix * iy; gyy += iy * iy; ++n;
        grads.push([x, y, ix, iy]);
      }
      gxx /= n; gxy /= n; gyy /= n;
      const tr = gxx + gyy, det = gxx * gyy - gxy * gxy;
      const disc = Math.sqrt(Math.max(0, tr * tr / 4 - det));
      const l1 = tr / 2 + disc, l2 = tr / 2 - disc;
      const MIN_EIG = 1e-4;
      const trackable = l2 >= MIN_EIG;

      // Iterations from d = 0
      const path = [[0, 0]];
      let d = [0, 0];
      if (trackable) {
        for (let it = 0; it < 20; ++it) {
          let bx = 0, by = 0;
          grads.forEach(function (g) {
            const It = J(g[0] + d[0], g[1] + d[1]) - I(g[0], g[1]);
            bx += g[2] * It; by += g[3] * It;
          });
          bx /= n; by /= n;
          const ddx = -(gyy * bx - gxy * by) / det, ddy = -(-gxy * bx + gxx * by) / det;
          d = [d[0] + ddx, d[1] + ddy];
          path.push(d.slice());
          if (Math.hypot(ddx, ddy) < 0.01) break;
        }
      }
      const err = Math.hypot(d[0] - tx, d[1] - ty);

      kit.clear();
      const ctx = kit.ctx;
      // Left: image I around the window (31 x 31 px, 9 screen px each)
      const R = 15, cell = 10, ox = 20 + R * cell, oy = 25 + R * cell;
      for (let y = -R; y <= R; ++y) for (let x = -R; x <= R; ++x) {
        const v = Math.round(255 * I(x, y));
        ctx.fillStyle = "rgb(" + v + "," + v + "," + v + ")";
        ctx.fillRect(ox + x * cell - cell / 2, oy + y * cell - cell / 2, cell, cell);
      }
      ctx.strokeStyle = C.stereo; ctx.lineWidth = 2;
      ctx.strokeRect(ox - (h + 0.5) * cell, oy - (h + 0.5) * cell, (2 * h + 1) * cell, (2 * h + 1) * cell);
      kit.text("image I and the window", 20, 16, C.muted, "left", 12);
      // shift arrows: truth (green), estimate (red)
      const arrow = function (x, y, color) {
        kit.line([[ox, oy], [ox + x * cell, oy + y * cell]], color, 3);
        kit.dot(ox + x * cell, oy + y * cell, 4, color);
      };
      arrow(tx, ty, C.truth);
      if (trackable) arrow(d[0], d[1], C.estimate);

      // Right top: structure tensor ellipse
      const ex = 520, ey = 120, scale = 520;
      kit.text("structure tensor G: axes ∝ √λ", ex - 110, 16, C.muted, "left", 12);
      const ang = 0.5 * Math.atan2(2 * gxy, gxx - gyy);
      ctx.save(); ctx.translate(ex, ey); ctx.rotate(ang);
      ctx.strokeStyle = C.stereo; ctx.lineWidth = 2; ctx.fillStyle = "rgba(29,78,216,0.1)";
      ctx.beginPath(); ctx.ellipse(0, 0, Math.max(1, Math.sqrt(l1) * scale), Math.max(1, Math.sqrt(Math.max(l2, 0)) * scale), 0, 0, 2 * Math.PI);
      ctx.fill(); ctx.stroke(); ctx.restore();
      kit.text("λ1 = " + (l1 * 1e3).toFixed(2) + "e-3", ex + 120, 90, C.ink, "left", 13);
      kit.text("λ2 = " + (l2 * 1e3).toFixed(2) + "e-3", ex + 120, 112, trackable ? C.ink : C.estimate, "left", 13);
      kit.text("threshold " + (MIN_EIG * 1e3).toFixed(2) + "e-3", ex + 120, 134, C.muted, "left", 12);

      // Right bottom: iterations in shift space
      const box = { l: 420, r: 880, t: 240, b: 365 };
      kit.text("iterations: estimate (red) vs true shift (green), in px", box.l, box.t - 8, C.muted, "left", 12);
      const A = kit.axes(box, -9, 9, -3.5, 3.5);
      kit.grid(box, A, [-8, -4, 0, 4, 8], []);
      if (trackable) {
        kit.line(path.map(function (q) { return [A.X(q[0]), A.Y(-q[1] * 0.4)]; }), C.estimate, 2);
        path.forEach(function (q) { kit.dot(A.X(q[0]), A.Y(-q[1] * 0.4), 3, C.estimate); });
      }
      kit.dot(A.X(tx), A.Y(-ty * 0.4), 6, C.truth, true);

      let msg;
      if (!trackable) {
        msg = "<b style=\"color:" + C.estimate + "\">Refused:</b> the smaller eigenvalue is below the threshold. " +
          (pattern() === 1 ? "Along an edge, any shift parallel to it looks the same: that is the aperture problem."
                           : "A flat window has no gradient at all, so nothing can be measured.");
      } else {
        msg = "Converged in <b>" + (path.length - 1) + "</b> iterations to (" + d[0].toFixed(2) + ", " + d[1].toFixed(2) +
          ") px: error <b>" + err.toFixed(2) + " px</b>. ";
        msg += err < 0.1 ? "Now push the shift beyond the window's half-size." :
          "Linearisation only holds for small shifts: a coarse pyramid level (half the size, half the shift) would fix this.";
      }
      kit.readout(msg);
    };
  });
})();
