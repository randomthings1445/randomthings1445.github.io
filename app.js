(() => {
  const canvas = document.getElementById("stage");
  const ctx = canvas.getContext("2d", { alpha: false });
  const simTitle = document.getElementById("sim-title");
  const simHint = document.getElementById("sim-hint");
  const simControls = document.getElementById("sim-controls");
  const simStats = document.getElementById("sim-stats");
  const fpsBadge = document.getElementById("fps-badge");
  const btnPause = document.getElementById("btn-pause");
  const btnReset = document.getElementById("btn-reset");
  const panel = document.getElementById("controls-panel");
  const togglePanel = document.getElementById("toggle-panel");
  const tabButtons = [...document.querySelectorAll(".tab")];

  let W = window.innerWidth;
  let H = window.innerHeight;
  let DPR = Math.min(window.devicePixelRatio || 1, 2);

  const pointer = {
    x: W / 2,
    y: H / 2,
    down: false,
    active: false,
    startX: 0,
    startY: 0,
    button: 0,
  };

  let paused = false;
  let activeKey = "boids";
  let activeSim = null;

  function resize() {
    W = window.innerWidth;
    H = window.innerHeight;
    DPR = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.floor(W * DPR);
    canvas.height = Math.floor(H * DPR);
    ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
    if (activeSim && activeSim.onResize) activeSim.onResize();
  }

  // ---------- UI Helpers ----------
  function makeSlider(label, min, max, step, value, onChange, fmt = (v) => v) {
    const row = document.createElement("div");
    row.className = "control-row";
    const head = document.createElement("div");
    head.className = "control-label";
    const nameEl = document.createElement("span");
    nameEl.textContent = label;
    const valEl = document.createElement("strong");
    valEl.textContent = fmt(value);
    head.append(nameEl, valEl);

    const input = document.createElement("input");
    input.type = "range";
    input.min = min;
    input.max = max;
    input.step = step;
    input.value = value;
    input.addEventListener("input", () => {
      const v = parseFloat(input.value);
      valEl.textContent = fmt(v);
      onChange(v);
    });

    row.append(head, input);
    simControls.appendChild(row);
    return input;
  }

  function makePills(label, options, initial, onSelect) {
    const row = document.createElement("div");
    row.className = "control-row";
    const head = document.createElement("div");
    head.className = "control-label";
    head.innerHTML = `<span>${label}</span>`;
    const group = document.createElement("div");
    group.className = "pill-group";
    const btns = [];
    options.forEach((opt) => {
      const b = document.createElement("button");
      b.className = "pill" + (opt.id === initial ? " active" : "");
      b.textContent = opt.label;
      b.addEventListener("click", () => {
        btns.forEach((x) => x.classList.remove("active"));
        b.classList.add("active");
        onSelect(opt.id);
      });
      btns.push(b);
      group.appendChild(b);
    });
    row.append(head, group);
    simControls.appendChild(row);
  }

  function setStats(pairs) {
    simStats.innerHTML = pairs
      .map(([k, v]) => `<span>${k}: <b>${v}</b></span>`)
      .join("");
  }

  // =========================================================
  // 1. BOIDS SWARM (Spatial-Hashed Flocking + Trails)
  // =========================================================
  function createBoidsSim() {
    const cfg = {
      count: 340,
      cohesion: 1.0,
      alignment: 1.15,
      separation: 1.45,
      trail: 0.14,
      maxSpeed: 4.2,
      perception: 68,
    };
    let boids = [];

    function spawn() {
      boids = [];
      for (let i = 0; i < cfg.count; i++) {
        const a = Math.random() * Math.PI * 2;
        const sp = 1.6 + Math.random() * 2.2;
        boids.push({
          x: Math.random() * W,
          y: Math.random() * H,
          vx: Math.cos(a) * sp,
          vy: Math.sin(a) * sp,
          hue: 185 + Math.random() * 115,
        });
      }
      ctx.fillStyle = "#06080f";
      ctx.fillRect(0, 0, W, H);
    }

    function buildUI() {
      simTitle.textContent = "Boids Swarm";
      simHint.textContent = "Move cursor to attract · Hold click to repel";
      makeSlider("Swarm Size", 80, 700, 20, cfg.count, (v) => {
        cfg.count = v;
        spawn();
      });
      makeSlider("Cohesion", 0, 2.5, 0.05, cfg.cohesion, (v) => (cfg.cohesion = v), (v) => v.toFixed(2));
      makeSlider("Alignment", 0, 2.5, 0.05, cfg.alignment, (v) => (cfg.alignment = v), (v) => v.toFixed(2));
      makeSlider("Separation", 0, 3.0, 0.05, cfg.separation, (v) => (cfg.separation = v), (v) => v.toFixed(2));
      makeSlider("Trail Fade", 0.04, 0.45, 0.01, cfg.trail, (v) => (cfg.trail = v), (v) => v.toFixed(2));
    }

    function step() {
      const cell = cfg.perception;
      const cols = Math.max(1, Math.ceil(W / cell));
      const grid = new Map();

      for (let i = 0; i < boids.length; i++) {
        const b = boids[i];
        const cx = Math.floor(b.x / cell);
        const cy = Math.floor(b.y / cell);
        const key = cx + cy * cols;
        let bucket = grid.get(key);
        if (!bucket) {
          bucket = [];
          grid.set(key, bucket);
        }
        bucket.push(i);
      }

      const r2 = cfg.perception * cfg.perception;
      const sepR2 = 28 * 28;
      let avgSpeed = 0;

      for (let i = 0; i < boids.length; i++) {
        const b = boids[i];
        const cx = Math.floor(b.x / cell);
        const cy = Math.floor(b.y / cell);

        let ax = 0, ay = 0;
        let cohX = 0, cohY = 0;
        let aliX = 0, aliY = 0;
        let sepX = 0, sepY = 0;
        let neighbors = 0;

        for (let oy = -1; oy <= 1; oy++) {
          for (let ox = -1; ox <= 1; ox++) {
            const bucket = grid.get(cx + ox + (cy + oy) * cols);
            if (!bucket) continue;
            for (let k = 0; k < bucket.length; k++) {
              const j = bucket[k];
              if (j === i) continue;
              const o = boids[j];
              const dx = o.x - b.x;
              const dy = o.y - b.y;
              const d2 = dx * dx + dy * dy;
              if (d2 > 0 && d2 < r2) {
                neighbors++;
                cohX += o.x;
                cohY += o.y;
                aliX += o.vx;
                aliY += o.vy;
                if (d2 < sepR2) {
                  const inv = 1 / d2;
                  sepX -= dx * inv;
                  sepY -= dy * inv;
                }
              }
            }
          }
        }

        if (neighbors > 0) {
          cohX = cohX / neighbors - b.x;
          cohY = cohY / neighbors - b.y;
          aliX = aliX / neighbors - b.vx;
          aliY = aliY / neighbors - b.vy;

          ax += cohX * 0.0022 * cfg.cohesion;
          ay += cohY * 0.0022 * cfg.cohesion;
          ax += aliX * 0.055 * cfg.alignment;
          ay += aliY * 0.055 * cfg.alignment;
          ax += sepX * 1.15 * cfg.separation;
          ay += sepY * 1.15 * cfg.separation;
        }

        if (pointer.active) {
          const dx = pointer.x - b.x;
          const dy = pointer.y - b.y;
          const d2 = dx * dx + dy * dy;
          const rad = pointer.down ? 220 : 170;
          if (d2 < rad * rad && d2 > 4) {
            const d = Math.sqrt(d2);
            const strength = (1 - d / rad) * (pointer.down ? -0.55 : 0.2);
            ax += (dx / d) * strength;
            ay += (dy / d) * strength;
          }
        }

        // Gentle edge steering
        const margin = 56;
        if (b.x < margin) ax += 0.25;
        else if (b.x > W - margin) ax -= 0.25;
        if (b.y < margin) ay += 0.25;
        else if (b.y > H - margin) ay -= 0.25;

        b.vx += ax;
        b.vy += ay;

        const sp = Math.hypot(b.vx, b.vy) || 0.001;
        const minSp = 1.6;
        if (sp > cfg.maxSpeed) {
          b.vx = (b.vx / sp) * cfg.maxSpeed;
          b.vy = (b.vy / sp) * cfg.maxSpeed;
        } else if (sp < minSp) {
          b.vx = (b.vx / sp) * minSp;
          b.vy = (b.vy / sp) * minSp;
        }
        avgSpeed += sp;

        b.x += b.vx;
        b.y += b.vy;

        if (b.x < -10) b.x = W + 10;
        if (b.x > W + 10) b.x = -10;
        if (b.y < -10) b.y = H + 10;
        if (b.y > H + 10) b.y = -10;
      }

      setStats([
        ["Boids", boids.length],
        ["Avg Speed", (avgSpeed / boids.length).toFixed(2)],
      ]);
    }

    function draw() {
      ctx.fillStyle = `rgba(6, 8, 15, ${cfg.trail})`;
      ctx.fillRect(0, 0, W, H);

      if (pointer.active) {
        ctx.beginPath();
        ctx.arc(pointer.x, pointer.y, pointer.down ? 44 : 26, 0, Math.PI * 2);
        ctx.strokeStyle = pointer.down
          ? "rgba(244, 63, 94, 0.45)"
          : "rgba(56, 189, 248, 0.35)";
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }

      for (let i = 0; i < boids.length; i++) {
        const b = boids[i];
        const angle = Math.atan2(b.vy, b.vx);
        const speedNorm = Math.min(1, Math.hypot(b.vx, b.vy) / cfg.maxSpeed);
        const hue = 190 + speedNorm * 115;

        ctx.save();
        ctx.translate(b.x, b.y);
        ctx.rotate(angle);
        ctx.beginPath();
        ctx.moveTo(8, 0);
        ctx.lineTo(-5, 3.6);
        ctx.lineTo(-3, 0);
        ctx.lineTo(-5, -3.6);
        ctx.closePath();
        ctx.fillStyle = `hsl(${hue}, 92%, ${56 + speedNorm * 14}%)`;
        ctx.fill();
        ctx.restore();
      }
    }

    return {
      init() {
        buildUI();
        spawn();
      },
      reset: spawn,
      step,
      draw,
      onResize() {
        ctx.fillStyle = "#06080f";
        ctx.fillRect(0, 0, W, H);
      },
    };
  }

  // =========================================================
  // 2. N-BODY GRAVITY SANDBOX
  // =========================================================
  function createGravitySim() {
    const cfg = {
      preset: "solar",
      G: 0.42,
      launchMass: 18,
      trails: 0.08,
    };
    let bodies = [];
    let dragging = false;

    function addBody(x, y, vx, vy, mass, color) {
      bodies.push({
        x,
        y,
        vx,
        vy,
        mass,
        r: Math.max(2.2, Math.pow(mass, 1 / 3) * 2.1),
        color: color || `hsl(${190 + Math.random() * 140}, 90%, 66%)`,
      });
    }

    function loadPreset(name) {
      cfg.preset = name;
      bodies = [];
      ctx.fillStyle = "#06080f";
      ctx.fillRect(0, 0, W, H);
      const cx = W / 2;
      const cy = H / 2;

      if (name === "solar") {
        const starMass = 2400;
        addBody(cx, cy, 0, 0, starMass, "#fbbf24");
        const rings = [85, 130, 178, 232, 295, 360];
        const colors = ["#38bdf8", "#a78bfa", "#34d399", "#fb7185", "#f472b6", "#60a5fa"];
        rings.forEach((dist, idx) => {
          const ang = Math.random() * Math.PI * 2;
          const v = Math.sqrt((cfg.G * starMass) / dist);
          addBody(
            cx + Math.cos(ang) * dist,
            cy + Math.sin(ang) * dist,
            -Math.sin(ang) * v,
            Math.cos(ang) * v,
            8 + idx * 5,
            colors[idx % colors.length]
          );
        });
        for (let i = 0; i < 40; i++) {
          const dist = 110 + Math.random() * 270;
          const ang = Math.random() * Math.PI * 2;
          const v = Math.sqrt((cfg.G * starMass) / dist) * (0.94 + Math.random() * 0.12);
          addBody(
            cx + Math.cos(ang) * dist,
            cy + Math.sin(ang) * dist,
            -Math.sin(ang) * v,
            Math.cos(ang) * v,
            2 + Math.random() * 4,
            "rgba(148, 163, 184, 0.85)"
          );
        }
      } else if (name === "binary") {
        const m = 1500;
        const sep = 115;
        const v = Math.sqrt((cfg.G * m) / (4 * sep));
        addBody(cx - sep, cy, 0, -v, m, "#fbbf24");
        addBody(cx + sep, cy, 0, v, m, "#38bdf8");
        for (let i = 0; i < 65; i++) {
          const dist = 210 + Math.random() * 190;
          const ang = Math.random() * Math.PI * 2;
          const ov = Math.sqrt((cfg.G * 2 * m) / dist);
          addBody(
            cx + Math.cos(ang) * dist,
            cy + Math.sin(ang) * dist,
            -Math.sin(ang) * ov,
            Math.cos(ang) * ov,
            4 + Math.random() * 8
          );
        }
      } else {
        // Galaxy collision
        const makeCluster = (ox, oy, vx0, vy0, hueBase) => {
          const core = 1700;
          addBody(ox, oy, vx0, vy0, core, `hsl(${hueBase}, 95%, 68%)`);
          for (let i = 0; i < 60; i++) {
            const dist = 36 + Math.random() * 155;
            const ang = Math.random() * Math.PI * 2;
            const v = Math.sqrt((cfg.G * core) / dist);
            addBody(
              ox + Math.cos(ang) * dist,
              oy + Math.sin(ang) * dist,
              vx0 - Math.sin(ang) * v,
              vy0 + Math.cos(ang) * v,
              3 + Math.random() * 6,
              `hsl(${hueBase + Math.random() * 35}, 88%, 68%)`
            );
          }
        };
        makeCluster(cx - 210, cy - 60, 0.75, 0.25, 195);
        makeCluster(cx + 210, cy + 60, -0.75, -0.25, 310);
      }
    }

    function buildUI() {
      simTitle.textContent = "N-Body Gravity";
      simHint.textContent = "Click & drag anywhere to slingshot a new body";
      makePills(
        "Preset",
        [
          { id: "solar", label: "Solar System" },
          { id: "binary", label: "Binary Stars" },
          { id: "galaxy", label: "Galaxy Merger" },
        ],
        cfg.preset,
        (id) => loadPreset(id)
      );
      makeSlider("Gravity (G)", 0.1, 1.2, 0.02, cfg.G, (v) => (cfg.G = v), (v) => v.toFixed(2));
      makeSlider("Launch Mass", 4, 400, 4, cfg.launchMass, (v) => (cfg.launchMass = v));
      makeSlider("Trail Fade", 0.02, 0.35, 0.01, cfg.trails, (v) => (cfg.trails = v), (v) => v.toFixed(2));
    }

    function step() {
      const softening = 36;
      const n = bodies.length;
      for (let i = 0; i < n; i++) {
        const a = bodies[i];
        for (let j = i + 1; j < n; j++) {
          const b = bodies[j];
          const dx = b.x - a.x;
          const dy = b.y - a.y;
          const d2 = dx * dx + dy * dy + softening;
          const d = Math.sqrt(d2);
          const f = cfg.G / (d2 * d);
          a.vx += dx * f * b.mass;
          a.vy += dy * f * b.mass;
          b.vx -= dx * f * a.mass;
          b.vy -= dy * f * a.mass;
        }
      }

      // Merge collisions (momentum conserving)
      const alive = new Array(bodies.length).fill(true);
      for (let i = 0; i < bodies.length; i++) {
        if (!alive[i]) continue;
        const a = bodies[i];
        a.x += a.vx;
        a.y += a.vy;
        for (let j = i + 1; j < bodies.length; j++) {
          if (!alive[j]) continue;
          const b = bodies[j];
          const dist = Math.hypot(b.x - a.x, b.y - a.y);
          if (dist < (a.r + b.r) * 0.72) {
            const total = a.mass + b.mass;
            if (a.mass >= b.mass) {
              a.vx = (a.vx * a.mass + b.vx * b.mass) / total;
              a.vy = (a.vy * a.mass + b.vy * b.mass) / total;
              a.mass = total;
              a.r = Math.max(2.2, Math.pow(a.mass, 1 / 3) * 2.1);
              alive[j] = false;
            } else {
              b.vx = (a.vx * a.mass + b.vx * b.mass) / total;
              b.vy = (a.vy * a.mass + b.vy * b.mass) / total;
              b.mass = total;
              b.r = Math.max(2.2, Math.pow(b.mass, 1 / 3) * 2.1);
              alive[i] = false;
              break;
            }
          }
        }
      }

      bodies = bodies.filter((_, idx) => alive[idx]);
      const totalMass = bodies.reduce((s, b) => s + b.mass, 0);
      setStats([
        ["Bodies", bodies.length],
        ["Total Mass", Math.round(totalMass)],
      ]);
    }

    function draw() {
      ctx.fillStyle = `rgba(6, 8, 15, ${cfg.trails})`;
      ctx.fillRect(0, 0, W, H);

      for (let i = 0; i < bodies.length; i++) {
        const b = bodies[i];
        if (b.mass > 400) {
          const grad = ctx.createRadialGradient(b.x, b.y, b.r * 0.2, b.x, b.y, b.r * 3.4);
          grad.addColorStop(0, b.color);
          grad.addColorStop(0.4, "rgba(251, 191, 36, 0.22)");
          grad.addColorStop(1, "rgba(6, 8, 15, 0)");
          ctx.fillStyle = grad;
          ctx.beginPath();
          ctx.arc(b.x, b.y, b.r * 3.4, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.beginPath();
        ctx.arc(b.x, b.y, b.r, 0, Math.PI * 2);
        ctx.fillStyle = b.color;
        ctx.fill();
      }

      if (dragging) {
        ctx.beginPath();
        ctx.moveTo(pointer.startX, pointer.startY);
        ctx.lineTo(pointer.x, pointer.y);
        ctx.strokeStyle = "rgba(56, 189, 248, 0.85)";
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 5]);
        ctx.stroke();
        ctx.setLineDash([]);

        ctx.beginPath();
        ctx.arc(pointer.startX, pointer.startY, Math.max(3, Math.pow(cfg.launchMass, 1 / 3) * 2.1), 0, Math.PI * 2);
        ctx.strokeStyle = "#fff";
        ctx.stroke();
      }
    }

    return {
      init() {
        buildUI();
        loadPreset(cfg.preset);
      },
      reset() {
        loadPreset(cfg.preset);
      },
      step,
      draw,
      onPointerDown() {
        dragging = true;
      },
      onPointerUp() {
        if (!dragging) return;
        dragging = false;
        const vx = (pointer.startX - pointer.x) * 0.045;
        const vy = (pointer.startY - pointer.y) * 0.045;
        addBody(pointer.startX, pointer.startY, vx, vy, cfg.launchMass);
      },
      onResize() {
        ctx.fillStyle = "#06080f";
        ctx.fillRect(0, 0, W, H);
      },
    };
  }

  // =========================================================
  // 3. GRAY-SCOTT REACTION-DIFFUSION PDE
  // =========================================================
  function createReactionDiffusionSim() {
    const presets = {
      coral: { f: 0.0545, k: 0.062, label: "Coral" },
      mitosis: { f: 0.0367, k: 0.0649, label: "Mitosis" },
      fingerprint: { f: 0.037, k: 0.06, label: "Fingerprint" },
      waves: { f: 0.014, k: 0.054, label: "Waves" },
      solitons: { f: 0.03, k: 0.062, label: "Solitons" },
    };

    const cfg = {
      preset: "coral",
      f: presets.coral.f,
      k: presets.coral.k,
      stepsPerFrame: 10,
      brush: 7,
    };

    const GW = 220;
    let GH = Math.max(120, Math.round((GW * H) / Math.max(1, W)));
    let a, b, nextA, nextB;
    let offCanvas, offCtx, imgData;
    let iterations = 0;

    function allocate() {
      GH = Math.max(120, Math.min(220, Math.round((GW * H) / Math.max(1, W))));
      const size = GW * GH;
      a = new Float32Array(size).fill(1);
      b = new Float32Array(size).fill(0);
      nextA = new Float32Array(size);
      nextB = new Float32Array(size);

      offCanvas = document.createElement("canvas");
      offCanvas.width = GW;
      offCanvas.height = GH;
      offCtx = offCanvas.getContext("2d");
      imgData = offCtx.createImageData(GW, GH);
      iterations = 0;

      // Seed center + organic clusters
      seedCircle(GW / 2, GH / 2, 11);
      for (let i = 0; i < 10; i++) {
        seedCircle(
          GW * (0.2 + Math.random() * 0.6),
          GH * (0.2 + Math.random() * 0.6),
          4 + Math.random() * 4
        );
      }
    }

    function seedCircle(cx, cy, rad) {
      const r2 = rad * rad;
      const x0 = Math.max(1, Math.floor(cx - rad));
      const x1 = Math.min(GW - 2, Math.ceil(cx + rad));
      const y0 = Math.max(1, Math.floor(cy - rad));
      const y1 = Math.min(GH - 2, Math.ceil(cy + rad));
      for (let y = y0; y <= y1; y++) {
        for (let x = x0; x <= x1; x++) {
          const dx = x - cx;
          const dy = y - cy;
          if (dx * dx + dy * dy <= r2) {
            const idx = y * GW + x;
            b[idx] = 1;
            a[idx] = 0.5;
          }
        }
      }
    }

    function buildUI() {
      simTitle.textContent = "Reaction-Diffusion";
      simHint.textContent = "Click & drag to paint chemical B into the field";
      makePills(
        "Chemical Preset",
        Object.entries(presets).map(([id, p]) => ({ id, label: p.label })),
        cfg.preset,
        (id) => {
          cfg.preset = id;
          cfg.f = presets[id].f;
          cfg.k = presets[id].k;
          allocate();
        }
      );
      makeSlider("Speed (steps/f)", 2, 22, 1, cfg.stepsPerFrame, (v) => (cfg.stepsPerFrame = v));
      makeSlider("Brush Radius", 2, 18, 1, cfg.brush, (v) => (cfg.brush = v));
    }

    function step() {
      if (pointer.down) {
        const gx = (pointer.x / W) * GW;
        const gy = (pointer.y / H) * GH;
        seedCircle(gx, gy, cfg.brush);
      }

      const dA = 1.0;
      const dB = 0.5;
      const f = cfg.f;
      const k = cfg.k;

      for (let s = 0; s < cfg.stepsPerFrame; s++) {
        for (let y = 1; y < GH - 1; y++) {
          const row = y * GW;
          for (let x = 1; x < GW - 1; x++) {
            const i = row + x;
            const av = a[i];
            const bv = b[i];

            const lapA =
              a[i - 1] * 0.2 +
              a[i + 1] * 0.2 +
              a[i - GW] * 0.2 +
              a[i + GW] * 0.2 +
              a[i - GW - 1] * 0.05 +
              a[i - GW + 1] * 0.05 +
              a[i + GW - 1] * 0.05 +
              a[i + GW + 1] * 0.05 -
              av;

            const lapB =
              b[i - 1] * 0.2 +
              b[i + 1] * 0.2 +
              b[i - GW] * 0.2 +
              b[i + GW] * 0.2 +
              b[i - GW - 1] * 0.05 +
              b[i - GW + 1] * 0.05 +
              b[i + GW - 1] * 0.05 +
              b[i + GW + 1] * 0.05 -
              bv;

            const abb = av * bv * bv;
            let na = av + (dA * lapA - abb + f * (1 - av));
            let nb = bv + (dB * lapB + abb - (k + f) * bv);
            nextA[i] = na < 0 ? 0 : na > 1 ? 1 : na;
            nextB[i] = nb < 0 ? 0 : nb > 1 ? 1 : nb;
          }
        }
        [a, nextA] = [nextA, a];
        [b, nextB] = [nextB, b];
        iterations++;
      }

      setStats([
        ["Grid", `${GW}×${GH}`],
        ["Steps", iterations],
        ["f/k", `${cfg.f}/${cfg.k}`],
      ]);
    }

    function draw() {
      const data = imgData.data;
      const len = GW * GH;
      for (let i = 0; i < len; i++) {
        const v = b[i];
        const t = Math.min(1, v * 2.4);
        const p = i * 4;
        // Deep midnight -> electric cyan -> violet -> bright pearl
        data[p] = Math.floor(6 + t * t * 185);
        data[p + 1] = Math.floor(8 + Math.sin(t * Math.PI * 0.85) * 215);
        data[p + 2] = Math.floor(15 + Math.pow(t, 0.65) * 240);
        data[p + 3] = 255;
      }
      offCtx.putImageData(imgData, 0, 0);
      ctx.imageSmoothingEnabled = true;
      ctx.drawImage(offCanvas, 0, 0, W, H);
    }

    return {
      init() {
        buildUI();
        allocate();
      },
      reset: allocate,
      step,
      draw,
      onResize: allocate,
    };
  }

  // =========================================================
  // 4. PROCEDURAL MAZE & PATHFINDING (A*, Dijkstra, BFS)
  // =========================================================
  function createMazeSim() {
    const cfg = {
      algo: "astar",
      speed: 8,
    };

    let cols = 41;
    let rows = 25;
    let cellSize = 24;
    let offsetX = 0;
    let offsetY = 0;

    // 0 = open, 1 = wall
    let grid = [];
    let start = { x: 1, y: 1 };
    let goal = { x: 39, y: 23 };

    let frontier = [];
    let visited = new Set();
    let cameFrom = new Map();
    let gScore = new Map();
    let path = [];
    let finished = false;
    let paintWallMode = 1;

    const keyOf = (x, y) => `${x},${y}`;

    function computeGridDims() {
      const padTop = 78;
      const padSide = 24;
      const availW = Math.max(240, W - padSide * 2);
      const availH = Math.max(200, H - padTop - 24);
      cellSize = Math.max(14, Math.min(26, Math.floor(availW / 45)));
      cols = Math.floor(availW / cellSize);
      rows = Math.floor(availH / cellSize);
      if (cols % 2 === 0) cols--;
      if (rows % 2 === 0) rows--;
      cols = Math.max(15, cols);
      rows = Math.max(11, rows);
      offsetX = Math.floor((W - cols * cellSize) / 2);
      offsetY = Math.floor(padTop + (availH - rows * cellSize) / 2);
    }

    function generateMaze() {
      computeGridDims();
      grid = Array.from({ length: rows }, () => new Uint8Array(cols).fill(1));

      // Recursive backtracker
      const stack = [[1, 1]];
      grid[1][1] = 0;
      const dirs = [
        [2, 0],
        [-2, 0],
        [0, 2],
        [0, -2],
      ];

      while (stack.length) {
        const [cx, cy] = stack[stack.length - 1];
        const shuffled = dirs.slice().sort(() => Math.random() - 0.5);
        let carved = false;
        for (const [dx, dy] of shuffled) {
          const nx = cx + dx;
          const ny = cy + dy;
          if (nx > 0 && ny > 0 && nx < cols - 1 && ny < rows - 1 && grid[ny][nx] === 1) {
            grid[cy + dy / 2][cx + dx / 2] = 0;
            grid[ny][nx] = 0;
            stack.push([nx, ny]);
            carved = true;
            break;
          }
        }
        if (!carved) stack.pop();
      }

      // Braid ~12% of walls so A* / Dijkstra / BFS have interesting alternate routes
      for (let y = 1; y < rows - 1; y++) {
        for (let x = 1; x < cols - 1; x++) {
          if (grid[y][x] === 1 && Math.random() < 0.12) {
            grid[y][x] = 0;
          }
        }
      }

      start = { x: 1, y: 1 };
      goal = { x: cols - 2, y: rows - 2 };
      grid[start.y][start.x] = 0;
      grid[goal.y][goal.x] = 0;
      resetSolver();
    }

    function resetSolver() {
      frontier = [{ x: start.x, y: start.y, prio: 0 }];
      visited = new Set([keyOf(start.x, start.y)]);
      cameFrom = new Map();
      gScore = new Map([[keyOf(start.x, start.y), 0]]);
      path = [];
      finished = false;
    }

    function heuristic(x, y) {
      return Math.abs(x - goal.x) + Math.abs(y - goal.y);
    }

    function step() {
      if (finished) return;

      for (let s = 0; s < cfg.speed; s++) {
        if (!frontier.length) {
          finished = true;
          break;
        }

        let current;
        if (cfg.algo === "bfs") {
          current = frontier.shift();
        } else {
          let bestIdx = 0;
          for (let i = 1; i < frontier.length; i++) {
            if (frontier[i].prio < frontier[bestIdx].prio) bestIdx = i;
          }
          current = frontier.splice(bestIdx, 1)[0];
        }

        const cKey = keyOf(current.x, current.y);
        if (current.x === goal.x && current.y === goal.y) {
          finished = true;
          path = [];
          let k = cKey;
          while (k) {
            const [px, py] = k.split(",").map(Number);
            path.push({ x: px, y: py });
            k = cameFrom.get(k);
          }
          break;
        }

        const curG = gScore.get(cKey) ?? 0;
        const nbs = [
          [1, 0],
          [-1, 0],
          [0, 1],
          [0, -1],
        ];
        for (const [dx, dy] of nbs) {
          const nx = current.x + dx;
          const ny = current.y + dy;
          if (nx < 0 || ny < 0 || nx >= cols || ny >= rows || grid[ny][nx] === 1) continue;
          const nKey = keyOf(nx, ny);
          const tentG = curG + 1;

          if (!visited.has(nKey) || tentG < (gScore.get(nKey) ?? Infinity)) {
            visited.add(nKey);
            cameFrom.set(nKey, cKey);
            gScore.set(nKey, tentG);
            const prio = cfg.algo === "astar" ? tentG + heuristic(nx, ny) * 1.15 : tentG;
            frontier.push({ x: nx, y: ny, prio });
          }
        }
      }

      setStats([
        ["Visited", visited.size],
        ["Path", path.length ? `${path.length} cells` : finished ? "No path" : "Searching…"],
      ]);
    }

    function draw() {
      ctx.fillStyle = "#06080f";
      ctx.fillRect(0, 0, W, H);

      for (let y = 0; y < rows; y++) {
        for (let x = 0; x < cols; x++) {
          const px = offsetX + x * cellSize;
          const py = offsetY + y * cellSize;
          if (grid[y][x] === 1) {
            ctx.fillStyle = "#161e31";
            ctx.fillRect(px + 1, py + 1, cellSize - 2, cellSize - 2);
          } else if (visited.has(keyOf(x, y))) {
            ctx.fillStyle = "rgba(56, 189, 248, 0.24)";
            ctx.fillRect(px + 1, py + 1, cellSize - 2, cellSize - 2);
          }
        }
      }

      // Frontier glow
      ctx.fillStyle = "rgba(168, 85, 247, 0.72)";
      for (const f of frontier) {
        ctx.fillRect(offsetX + f.x * cellSize + 2, offsetY + f.y * cellSize + 2, cellSize - 4, cellSize - 4);
      }

      // Final shortest path
      if (path.length > 1) {
        ctx.beginPath();
        for (let i = 0; i < path.length; i++) {
          const cx = offsetX + (path[i].x + 0.5) * cellSize;
          const cy = offsetY + (path[i].y + 0.5) * cellSize;
          if (i === 0) ctx.moveTo(cx, cy);
          else ctx.lineTo(cx, cy);
        }
        ctx.strokeStyle = "#34d399";
        ctx.lineWidth = Math.max(3, cellSize * 0.34);
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        ctx.stroke();
      }

      // Start & Goal markers
      ctx.fillStyle = "#38bdf8";
      ctx.fillRect(offsetX + start.x * cellSize + 2, offsetY + start.y * cellSize + 2, cellSize - 4, cellSize - 4);
      ctx.fillStyle = "#f43f5e";
      ctx.fillRect(offsetX + goal.x * cellSize + 2, offsetY + goal.y * cellSize + 2, cellSize - 4, cellSize - 4);
    }

    function paintAtPointer() {
      const gx = Math.floor((pointer.x - offsetX) / cellSize);
      const gy = Math.floor((pointer.y - offsetY) / cellSize);
      if (gx <= 0 || gy <= 0 || gx >= cols - 1 || gy >= rows - 1) return;
      if ((gx === start.x && gy === start.y) || (gx === goal.x && gy === goal.y)) return;
      grid[gy][gx] = paintWallMode;
      resetSolver();
    }

    function buildUI() {
      simTitle.textContent = "Maze Pathfinding";
      simHint.textContent = "Click & drag to draw/erase walls · Re-solves live";
      makePills(
        "Algorithm",
        [
          { id: "astar", label: "A* Search" },
          { id: "dijkstra", label: "Dijkstra" },
          { id: "bfs", label: "BFS" },
        ],
        cfg.algo,
        (id) => {
          cfg.algo = id;
          resetSolver();
        }
      );
      makeSlider("Solve Speed", 1, 30, 1, cfg.speed, (v) => (cfg.speed = v));
    }

    return {
      init() {
        buildUI();
        generateMaze();
      },
      reset: generateMaze,
      step,
      draw,
      onPointerDown() {
        const gx = Math.floor((pointer.x - offsetX) / cellSize);
        const gy = Math.floor((pointer.y - offsetY) / cellSize);
        if (gx > 0 && gy > 0 && gx < cols - 1 && gy < rows - 1) {
          paintWallMode = grid[gy][gx] === 1 ? 0 : 1;
          paintAtPointer();
        }
      },
      onPointerMove() {
        if (pointer.down) paintAtPointer();
      },
      onResize: generateMaze,
    };
  }

  // ---------- App Shell & Loop ----------
  const factories = {
    boids: createBoidsSim,
    gravity: createGravitySim,
    rd: createReactionDiffusionSim,
    maze: createMazeSim,
  };

  function switchSim(key) {
    activeKey = key;
    tabButtons.forEach((btn) => {
      const isMatch = btn.dataset.sim === key;
      btn.classList.toggle("active", isMatch);
      btn.setAttribute("aria-selected", String(isMatch));
    });
    simControls.innerHTML = "";
    simStats.innerHTML = "";
    paused = false;
    btnPause.innerHTML = 'Pause <kbd>Space</kbd>';
    activeSim = factories[key]();
    activeSim.init();
  }

  tabButtons.forEach((btn) => btn.addEventListener("click", () => switchSim(btn.dataset.sim)));

  btnPause.addEventListener("click", () => {
    paused = !paused;
    btnPause.innerHTML = paused ? 'Resume <kbd>Space</kbd>' : 'Pause <kbd>Space</kbd>';
  });

  btnReset.addEventListener("click", () => {
    if (activeSim) activeSim.reset();
  });

  togglePanel.addEventListener("click", () => {
    const collapsed = panel.classList.toggle("collapsed");
    togglePanel.textContent = collapsed ? "+" : "−";
  });

  // Pointer events on canvas
  canvas.addEventListener("pointerdown", (e) => {
    pointer.down = true;
    pointer.active = true;
    pointer.x = e.clientX;
    pointer.y = e.clientY;
    pointer.startX = e.clientX;
    pointer.startY = e.clientY;
    pointer.button = e.button;
    canvas.setPointerCapture(e.pointerId);
    if (activeSim && activeSim.onPointerDown) activeSim.onPointerDown(e);
  });

  canvas.addEventListener("pointermove", (e) => {
    pointer.active = true;
    pointer.x = e.clientX;
    pointer.y = e.clientY;
    if (activeSim && activeSim.onPointerMove) activeSim.onPointerMove(e);
  });

  canvas.addEventListener("pointerup", (e) => {
    pointer.down = false;
    pointer.x = e.clientX;
    pointer.y = e.clientY;
    if (activeSim && activeSim.onPointerUp) activeSim.onPointerUp(e);
  });

  canvas.addEventListener("pointerleave", () => {
    if (!pointer.down) pointer.active = false;
  });

  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT") return;
    if (e.code === "Space") {
      e.preventDefault();
      btnPause.click();
    } else if (e.key === "r" || e.key === "R") {
      btnReset.click();
    } else if (e.key === "1") switchSim("boids");
    else if (e.key === "2") switchSim("gravity");
    else if (e.key === "3") switchSim("rd");
    else if (e.key === "4") switchSim("maze");
  });

  window.addEventListener("resize", resize);

  // Main loop with FPS meter
  let frames = 0;
  let lastFpsTime = performance.now();
  function loop(now) {
    frames++;
    if (now - lastFpsTime >= 500) {
      const fps = Math.round((frames * 1000) / (now - lastFpsTime));
      fpsBadge.textContent = `${fps} FPS`;
      frames = 0;
      lastFpsTime = now;
    }

    if (activeSim) {
      if (!paused) activeSim.step();
      activeSim.draw();
    }
    requestAnimationFrame(loop);
  }

  resize();
  switchSim("boids");
  requestAnimationFrame(loop);
})();
