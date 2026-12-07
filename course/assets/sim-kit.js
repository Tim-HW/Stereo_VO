// twin_vo course: shared helpers for the interactive simulators (modules 2-8).
//
// A simulator registers itself with SimKit.register("name", init); every
// <div class="sim" data-sim="name"></div> on the page is then built by init(kit), where kit has:
//   kit.canvas, kit.ctx          a canvas (logical size w x h, sharp on high-DPI screens)
//   kit.slider(label, min, max, step, value, format)   -> () => current value
//   kit.choice(label, [names])                         -> () => selected index
//   kit.button(label, onClick)
//   kit.readout(html)            the text under the controls
//   kit.onChange(fn)             fn runs after any control changes (and once at start)
// plus drawing helpers: kit.axes(), kit.text(), kit.line(), kit.dot().

(function () {
  const COLORS = {
    ink: "#1f1f1f", muted: "#5f6368", rule: "#d9d6cf", tint: "#f4f1e8",
    estimate: "#a23b2a", truth: "#2f7d32", stereo: "#1d4ed8", amber: "#c98a00", purple: "#7b2cbf",
  };
  const registry = {};

  function build(el, init, opts) {
    const w = opts.width || 900, h = opts.height || 380;
    el.innerHTML = '<p class="title"></p><canvas></canvas><div class="controls"></div><p class="readout"></p>';
    el.querySelector(".title").textContent = opts.title || "";
    const canvas = el.querySelector("canvas");
    const scale = window.devicePixelRatio || 1;
    canvas.width = w * scale; canvas.height = h * scale;
    canvas.style.aspectRatio = w + " / " + h;
    const ctx = canvas.getContext("2d");
    ctx.scale(scale, scale);
    const controls = el.querySelector(".controls");
    const readoutEl = el.querySelector(".readout");
    const listeners = [];
    const changed = function () { listeners.forEach(function (fn) { fn(); }); };

    const kit = {
      el: el, canvas: canvas, ctx: ctx, w: w, h: h, colors: COLORS,
      slider: function (label, min, max, step, value, format) {
        const name = document.createElement("label"); name.textContent = label;
        const input = document.createElement("input");
        Object.assign(input, { type: "range", min: min, max: max, step: step, value: value });
        input.setAttribute("aria-label", label);
        const out = document.createElement("output");
        controls.append(name, input, out);
        const get = function () { return parseFloat(input.value); };
        const show = function () { out.textContent = format ? format(get()) : String(get()); };
        input.addEventListener("input", function () { show(); changed(); });
        show();
        return get;
      },
      choice: function (label, names) {
        const name = document.createElement("label"); name.textContent = label;
        const select = document.createElement("select");
        select.setAttribute("aria-label", label);
        names.forEach(function (n, i) { const o = document.createElement("option"); o.value = i; o.textContent = n; select.append(o); });
        select.addEventListener("change", changed);
        controls.append(name, select, document.createElement("span"));
        return function () { return parseInt(select.value, 10); };
      },
      button: function (label, onClick) {
        const b = document.createElement("button"); b.type = "button"; b.textContent = label;
        b.className = "sim-button";
        b.addEventListener("click", function () { onClick(); changed(); });
        controls.append(document.createElement("span"), b, document.createElement("span"));
        return b;
      },
      readout: function (html) { readoutEl.innerHTML = html; },
      onChange: function (fn) { listeners.push(fn); },
      clear: function () { ctx.clearRect(0, 0, w, h); },
      text: function (s, x, y, color, align, size) {
        ctx.font = (size || 13) + "px system-ui, sans-serif";
        ctx.fillStyle = color || COLORS.muted; ctx.textAlign = align || "left";
        ctx.fillText(s, x, y); ctx.textAlign = "left";
      },
      line: function (pts, color, width, dash) {
        if (pts.length < 2) return;
        ctx.strokeStyle = color; ctx.lineWidth = width || 2; ctx.setLineDash(dash || []);
        ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]);
        for (let i = 1; i < pts.length; ++i) ctx.lineTo(pts[i][0], pts[i][1]);
        ctx.stroke(); ctx.setLineDash([]);
      },
      dot: function (x, y, r, color, stroke) {
        ctx.beginPath(); ctx.arc(x, y, r, 0, 2 * Math.PI);
        if (stroke) { ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.stroke(); }
        else { ctx.fillStyle = color; ctx.fill(); }
      },
      // Linear map from data box [x0,x1]x[y0,y1] to a pixel box {l,r,t,b}; y grows upwards.
      axes: function (box, x0, x1, y0, y1) {
        return {
          X: function (x) { return box.l + (x - x0) / (x1 - x0) * (box.r - box.l); },
          Y: function (y) { return box.b - (y - y0) / (y1 - y0) * (box.b - box.t); },
        };
      },
      grid: function (box, A, xs, ys, fmtX, fmtY) {
        ctx.strokeStyle = COLORS.rule; ctx.lineWidth = 1;
        xs.forEach(function (x) {
          ctx.beginPath(); ctx.moveTo(A.X(x), box.t); ctx.lineTo(A.X(x), box.b); ctx.stroke();
          kit.text(fmtX ? fmtX(x) : String(x), A.X(x), box.b + 16, COLORS.muted, "center", 12);
        });
        ys.forEach(function (y) {
          ctx.beginPath(); ctx.moveTo(box.l, A.Y(y)); ctx.lineTo(box.r, A.Y(y)); ctx.stroke();
          kit.text(fmtY ? fmtY(y) : String(y), box.l - 6, A.Y(y) + 4, COLORS.muted, "right", 12);
        });
      },
    };
    const draw = init(kit);
    if (typeof draw === "function") listeners.push(draw);
    changed();
  }

  // Seeded random numbers, so a simulator looks the same on every visit.
  function rng(seed) {
    let s = seed >>> 0;
    const next = function () { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    next.gauss = function () { const u = Math.max(next(), 1e-12), v = next(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
    return next;
  }

  window.SimKit = {
    colors: COLORS,
    rng: rng,
    register: function (name, opts, init) { registry[name] = { opts: opts, init: init }; },
  };

  document.addEventListener("DOMContentLoaded", function () {
    document.querySelectorAll(".sim[data-sim]").forEach(function (el) {
      const entry = registry[el.dataset.sim];
      if (entry) build(el, entry.init, entry.opts);
    });
  });
})();
