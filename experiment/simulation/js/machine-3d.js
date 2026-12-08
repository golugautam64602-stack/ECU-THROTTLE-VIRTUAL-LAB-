/**
 * Dependency-Free Interactive 3D CAD/HIL Machine Renderer
 * Renders the ECU Electronic Throttle Control (ETC) HIL Testbench in 3D
 * with mouse orbit/zoom, cutaway throttle bore, meshing gears, animated
 * butterfly valve, pedal, airflow particles, and signal harness pulses.
 */
class HilMachine3DRenderer {
  constructor(canvas, getStateFn) {
    this.canvas = canvas;
    this.getState = getStateFn;

    // Camera spherical coordinates
    this.yaw = -0.58;
    this.pitch = 0.46;
    this.zoom = 1.0;
    this.autoRotate = false;
    this.cutaway = true;
    this.exploded = false;
    this.showLabels = true;
    this.explodeFactor = 0;

    // Interaction state
    this.dragging = false;
    this.lastX = 0;
    this.lastY = 0;
    this.animTime = 0;

    this._bindEvents();
  }

  resetCamera() {
    this.yaw = -0.58;
    this.pitch = 0.46;
    this.zoom = 1.0;
  }

  _bindEvents() {
    const c = this.canvas;
    c.addEventListener("mousedown", (e) => {
      this.dragging = true;
      this.lastX = e.clientX;
      this.lastY = e.clientY;
    });
    window.addEventListener("mousemove", (e) => {
      if (!this.dragging) return;
      const dx = e.clientX - this.lastX;
      const dy = e.clientY - this.lastY;
      this.lastX = e.clientX;
      this.lastY = e.clientY;
      this.yaw += dx * 0.008;
      this.pitch = Math.max(0.08, Math.min(1.42, this.pitch + dy * 0.008));
    });
    window.addEventListener("mouseup", () => {
      this.dragging = false;
    });

    c.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        const delta = e.deltaY > 0 ? -0.08 : 0.08;
        this.zoom = Math.max(0.6, Math.min(1.85, this.zoom + delta));
      },
      { passive: false }
    );

    // Touch support
    c.addEventListener("touchstart", (e) => {
      if (e.touches.length === 1) {
        this.dragging = true;
        this.lastX = e.touches[0].clientX;
        this.lastY = e.touches[0].clientY;
      }
    });
    window.addEventListener("touchmove", (e) => {
      if (!this.dragging || e.touches.length !== 1) return;
      const dx = e.touches[0].clientX - this.lastX;
      const dy = e.touches[0].clientY - this.lastY;
      this.lastX = e.touches[0].clientX;
      this.lastY = e.touches[0].clientY;
      this.yaw += dx * 0.009;
      this.pitch = Math.max(0.08, Math.min(1.42, this.pitch + dy * 0.009));
    });
    window.addEventListener("touchend", () => {
      this.dragging = false;
    });
  }

  // --- Vector & Matrix Math Helpers ---
  _rotX(p, a) {
    const c = Math.cos(a),
      s = Math.sin(a);
    return [p[0], p[1] * c - p[2] * s, p[1] * s + p[2] * c];
  }
  _rotY(p, a) {
    const c = Math.cos(a),
      s = Math.sin(a);
    return [p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c];
  }
  _rotZ(p, a) {
    const c = Math.cos(a),
      s = Math.sin(a);
    return [p[0] * c - p[1] * s, p[0] * s + p[1] * c, p[2]];
  }
  _add(a, b) {
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  }
  _sub(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  }
  _cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
  }
  _norm(v) {
    const l = Math.hypot(v[0], v[1], v[2]) || 1;
    return [v[0] / l, v[1] / l, v[2] / l];
  }
  _dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  _shadeColor(hex, intensity) {
    const num = parseInt(hex.slice(1), 16);
    const r = Math.min(255, Math.max(0, Math.round(((num >> 16) & 255) * intensity)));
    const g = Math.min(255, Math.max(0, Math.round(((num >> 8) & 255) * intensity)));
    const b = Math.min(255, Math.max(0, Math.round((num & 255) * intensity)));
    return `rgb(${r},${g},${b})`;
  }

  // Push a box mesh into faces list
  _addBox(faces, cx, cy, cz, sx, sy, sz, color, transformFn = null, doubleSided = false) {
    const hx = sx / 2,
      hy = sy / 2,
      hz = sz / 2;
    let pts = [
      [-hx, -hy, -hz],
      [hx, -hy, -hz],
      [hx, hy, -hz],
      [-hx, hy, -hz],
      [-hx, -hy, hz],
      [hx, -hy, hz],
      [hx, hy, hz],
      [-hx, hy, hz],
    ].map((p) => {
      let q = [p[0] + cx, p[1] + cy, p[2] + cz];
      return transformFn ? transformFn(q) : q;
    });

    const quads = [
      [0, 1, 2, 3], // back
      [5, 4, 7, 6], // front
      [4, 0, 3, 7], // left
      [1, 5, 6, 2], // right
      [3, 2, 6, 7], // top
      [4, 5, 1, 0], // bottom
    ];
    for (const q of quads) {
      faces.push({
        pts: [pts[q[0]], pts[q[1]], pts[q[2]], pts[q[3]]],
        color,
        doubleSided,
      });
    }
  }

  // Push a cylinder aligned along Z (or custom axis via transformFn)
  _addCylinder(
    faces,
    cx,
    cy,
    cz,
    radius,
    length,
    segs,
    color,
    { openEnds = false, arcMax = Math.PI * 2, arcStart = 0, transformFn = null, doubleSided = false } = {}
  ) {
    const hz = length / 2;
    const ring0 = [];
    const ring1 = [];
    for (let i = 0; i <= segs; i++) {
      const a = arcStart + (i / segs) * arcMax;
      const px = cx + radius * Math.cos(a);
      const py = cy + radius * Math.sin(a);
      let p0 = [px, py, cz - hz];
      let p1 = [px, py, cz + hz];
      if (transformFn) {
        p0 = transformFn(p0);
        p1 = transformFn(p1);
      }
      ring0.push(p0);
      ring1.push(p1);
    }

    for (let i = 0; i < segs; i++) {
      faces.push({
        pts: [ring0[i], ring0[i + 1], ring1[i + 1], ring1[i]],
        color,
        doubleSided,
      });
    }

    if (!openEnds && arcMax >= Math.PI * 1.99) {
      let c0 = [cx, cy, cz - hz];
      let c1 = [cx, cy, cz + hz];
      if (transformFn) {
        c0 = transformFn(c0);
        c1 = transformFn(c1);
      }
      for (let i = 0; i < segs; i++) {
        faces.push({ pts: [c0, ring0[i + 1], ring0[i]], color, doubleSided });
        faces.push({ pts: [c1, ring1[i], ring1[i + 1]], color, doubleSided });
      }
    }
  }

  // Push a 3D spur gear along Z
  _addGear(faces, cx, cy, cz, rRoot, rTip, thickness, teeth, angleOffset, color) {
    const hz = thickness / 2;
    const steps = teeth * 4;
    const front = [];
    const back = [];

    for (let i = 0; i <= steps; i++) {
      const idx = i % steps;
      const toothPhase = idx % 4;
      const r = toothPhase === 1 || toothPhase === 2 ? rTip : rRoot;
      const a = angleOffset + (i / steps) * Math.PI * 2;
      const x = cx + r * Math.cos(a);
      const y = cy + r * Math.sin(a);
      front.push([x, y, cz + hz]);
      back.push([x, y, cz - hz]);
    }

    const cf = [cx, cy, cz + hz];
    const cb = [cx, cy, cz - hz];
    for (let i = 0; i < steps; i++) {
      faces.push({ pts: [back[i], back[i + 1], front[i + 1], front[i]], color, doubleSided: true });
      faces.push({ pts: [cf, front[i], front[i + 1]], color, doubleSided: false });
      faces.push({ pts: [cb, back[i + 1], back[i]], color, doubleSided: false });
    }
  }

  render(dtSeconds) {
    const c = this.canvas;
    const ctx = c.getContext("2d");
    const dpr = window.devicePixelRatio || 1;
    const rect = c.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return;

    if (c.width !== Math.round(rect.width * dpr) || c.height !== Math.round(rect.height * dpr)) {
      c.width = Math.round(rect.width * dpr);
      c.height = Math.round(rect.height * dpr);
    }

    this.animTime += dtSeconds;
    if (this.autoRotate && !this.dragging) {
      this.yaw += dtSeconds * 0.35;
    }

    // Smoothly interpolate explode offset
    const targetExplode = this.exploded ? 1.0 : 0.0;
    this.explodeFactor += (targetExplode - this.explodeFactor) * Math.min(1, dtSeconds * 8);

    const state = this.getState();
    const w = rect.width;
    const h = rect.height;

    ctx.save();
    ctx.scale(dpr, dpr);

    // Rich dark studio CAD gradient background
    const bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, "#0b1322");
    bg.addColorStop(1, "#162238");
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    // Camera transform helper
    const camDist = 11.2 / this.zoom;
    const fov = Math.min(w, h) * 1.15;
    const cyOff = h * 0.54;
    const cxOff = w * 0.5;

    const toCam = (p) => {
      let q = this._rotY(p, this.yaw);
      q = this._rotX(q, this.pitch);
      return [q[0], q[1], q[2] - camDist];
    };

    const project = (camPt) => {
      const z = -camPt[2];
      const scale = fov / Math.max(0.5, z);
      return [cxOff + camPt[0] * scale, cyOff - camPt[1] * scale, z, scale];
    };

    const faces = [];
    const exp = this.explodeFactor;

    // 1. HIL TESTBENCH BASEPLATE (y = -1.35)
    this._addBox(faces, 0, -1.38, 0, 8.8, 0.22, 4.6, "#2c3e50");
    // T-slot accent rails on top of bench
    for (const tz of [-1.5, -0.5, 0.5, 1.5]) {
      this._addBox(faces, 0, -1.26, tz, 8.5, 0.03, 0.08, "#4b627a");
    }
    // 4 rubber leveling feet
    for (const fx of [-4.0, 4.0]) {
      for (const fz of [-1.95, 1.95]) {
        this._addBox(faces, fx, -1.56, fz, 0.45, 0.16, 0.45, "#111827");
      }
    }

    // 2. ECU MODULE (Left Rear: x = -2.45, z = -0.85)
    const ecuY = -0.82 + exp * 0.35;
    this._addBox(faces, -2.45, ecuY, -0.85, 2.2, 0.85, 1.65, "#334155");
    // Brushed aluminum mounting flange
    this._addBox(faces, -2.45, ecuY - 0.38, -0.85, 2.45, 0.1, 1.85, "#94a3b8");
    // Cooling fins on ECU top
    for (let fi = -2; fi <= 2; fi++) {
      this._addBox(faces, -2.45 + fi * 0.38, ecuY + 0.5, -0.85, 0.12, 0.16, 1.5, "#64748b");
    }
    // Connector header facing Throttle Body
    this._addBox(faces, -1.25, ecuY - 0.05, -0.85, 0.26, 0.42, 0.9, "#1e293b");
    // ECU Live Status LED on front face
    const ledColor =
      state.ecuState === "NORMAL"
        ? "#22c55e"
        : state.ecuState === "DEGRADED"
        ? "#f59e0b"
        : "#ef4444";
    this._addBox(faces, -2.95, ecuY + 0.1, -0.01, 0.22, 0.14, 0.06, ledColor);
    this._addBox(faces, -2.55, ecuY + 0.1, -0.01, 0.22, 0.14, 0.06, "#38bdf8");

    // 3. ACCELERATOR PEDAL ASSEMBLY (Left Front: x = -2.65, z = +1.2)
    this._addBox(faces, -2.65, -1.16, 1.2, 1.15, 0.2, 0.85, "#475569");
    // Pedal Pivot Housing
    this._addCylinder(
      faces,
      -2.65,
      -0.98,
      1.2,
      0.14,
      0.7,
      10,
      "#64748b",
      { transformFn: (p) => this._rotY(p, 0) }
    );
    // Rotating Pedal Arm & Pad (tilts by pedalPct)
    const pedalRad = ((state.pedalPct / 100) * 30 * Math.PI) / 180;
    const pedalPivot = [-2.65, -0.98, 1.2];
    const pedalXform = (p) => {
      // p is defined relative to pivot
      let q = this._rotZ(p, -pedalRad);
      return this._add(q, pedalPivot);
    };
    this._addBox(faces, 0, 0.55, 0, 0.14, 1.1, 0.16, "#94a3b8", pedalXform);
    this._addBox(faces, -0.08, 1.05, 0, 0.16, 0.48, 0.42, "#f37021", pedalXform);

    // 4. ELECTRONIC THROTTLE BODY (ETB) MACHINE (Center-Right: x = +1.45, z = 0)
    const etbX = 1.35;
    const etbY = 0.05;
    // Pedestal Mounting Bracket
    this._addBox(faces, etbX + 0.4, -0.98, 0, 2.5, 0.55, 1.35, "#475569");
    this._addBox(faces, etbX, -0.62, 0, 1.4, 0.55, 1.15, "#64748b");

    // Main Throttle Bore Cylinder (along Z axis)
    // Cutaway mode leaves top-front quadrant open so butterfly valve is visible
    const boreArcStart = this.cutaway ? Math.PI * 0.55 : 0;
    const boreArcMax = this.cutaway ? Math.PI * 1.42 : Math.PI * 2;
    this._addCylinder(faces, etbX, etbY, 0, 0.92, 1.85, 20, "#94a3b8", {
      openEnds: true,
      arcStart: boreArcStart,
      arcMax: boreArcMax,
      doubleSided: true,
    });
    // Outer flanged intake ring (back & front flange hints)
    this._addCylinder(faces, etbX, etbY, -0.92, 1.08, 0.14, 20, "#64748b", {
      openEnds: true,
      arcStart: boreArcStart,
      arcMax: boreArcMax,
      doubleSided: true,
    });
    this._addCylinder(faces, etbX, etbY, 0.92, 1.08, 0.14, 20, "#64748b", {
      openEnds: true,
      arcStart: boreArcStart,
      arcMax: boreArcMax,
      doubleSided: true,
    });

    // Throttle Shaft (along X axis across the bore, extending into gear & TPS sides)
    const thetaRad = (state.thetaDeg * Math.PI) / 180;
    const shaftLen = 2.4 + exp * 0.6;
    const shaftXform = (p) => {
      // Rotate Z-cylinder into X-axis cylinder
      let q = this._rotY(p, Math.PI / 2);
      return [q[0] + etbX, q[1] + etbY, q[2]];
    };
    this._addCylinder(faces, 0, 0, 0, 0.08, shaftLen, 10, "#cbd5e1", {
      transformFn: shaftXform,
    });

    // Rotating Brass Butterfly Valve Plate inside the bore!
    // At theta = 0 deg -> vertical plate blocking Z-bore (normal along Z).
    // At theta = 90 deg -> horizontal plate allowing full airflow along Z.
    const valveXform = (p) => {
      let q = this._rotX(p, thetaRad);
      return [q[0] + etbX, q[1] + etbY, q[2]];
    };
    this._addCylinder(faces, 0, 0, 0, 0.84, 0.07, 16, "#eab308", {
      transformFn: valveXform,
      doubleSided: true,
    });

    // 5. DC SERVO MOTOR HOUSING (Beside Bore: x = etbX + 1.55, y = etbY - 0.15)
    const motX = etbX + 1.55 + exp * 0.45;
    const motY = etbY - 0.15;
    this._addCylinder(faces, motX, motY, -0.05, 0.56, 1.65, 16, "#3b82f6");
    // Copper commutator rear end-bell
    this._addCylinder(faces, motX, motY, -0.95, 0.52, 0.24, 16, "#d97706");
    // Motor pinion shaft extending forward to gear train
    this._addCylinder(faces, motX, motY, 0.95, 0.08, 0.45, 10, "#e2e8f0");

    // 6. MESHING 3D SPUR GEAR TRAIN (Front Z = 1.15 + explode offset)
    const gearZ = 1.15 + exp * 0.75;
    // Gear 1: Throttle Sector Gear (aligned on throttle shaft axis or offset Z-gear driven via bevel/spur)
    // Wait: throttle bore is along Z, motor is along Z, so let's mount both gears on Z-parallel shafts
    // OR show the throttle actuator external spur gear train coupling motor shaft (Z) -> intermediate gear -> worm/sector!
    // Placing the bore along X (air flows left-to-right!) makes the throttle shaft naturally along Z,
    // wait — right now our bore is along Z and shaft is along X, OR we can orient the ETB cleanly:
    // Let's mount the 2 meshing spur gears on the RIGHT end of the motor & side-shaft at z = gearZ so they visually mesh right in front!
    const g1X = etbX + 0.92;
    const g1Y = etbY - 0.06;
    const g2X = motX;
    const g2Y = motY;
    // Gear 1 (Throttle drive gear, 16 teeth, turns with thetaRad)
    this._addGear(faces, g1X, g1Y, gearZ, 0.44, 0.56, 0.18, 14, thetaRad, "#cbd5e1");
    // Gear 2 (Motor pinion gear, 10 teeth, meshes inversely)
    this._addGear(
      faces,
      g2X,
      g2Y,
      gearZ,
      0.24,
      0.34,
      0.18,
      10,
      -thetaRad * 1.4 + Math.PI / 10,
      "#f59e0b"
    );

    // 7. DUAL TPS SENSOR CAP (Left side of throttle shaft: x = etbX - 1.12)
    const tpsX = etbX - 1.12 - exp * 0.45;
    const tpsColor =
      state.faultMode === "tps1_open" ? "#ef4444" : "#1e293b";
    this._addBox(faces, tpsX, etbY, 0, 0.34, 0.72, 0.72, tpsColor);
    this._addBox(faces, tpsX - 0.18, etbY, 0, 0.08, 0.38, 0.38, ledColor);

    // 8. RETURN SPRING COIL RINGS (around shaft between bore & TPS)
    for (let si = 0; si < 4; si++) {
      const sx = etbX - 0.92 + si * 0.07;
      this._addBox(
        faces,
        0,
        0,
        0,
        0.04,
        0.38,
        0.38,
        "#94a3b8",
        (p) => {
          let q = this._rotX(p, thetaRad * (si + 1) * 0.25);
          return [q[0] + sx, q[1] + etbY, q[2]];
        }
      );
    }

    // --- TRANSFORM & DEPTH-SORT ALL FACES ---
    const lightDir = this._norm([0.45, 0.78, 0.42]);
    const renderList = [];

    for (const f of faces) {
      const camPts = f.pts.map(toCam);
      // Compute face normal in camera space for lighting & culling
      const v1 = this._sub(camPts[1], camPts[0]);
      const v2 = this._sub(camPts[2], camPts[0]);
      const n = this._norm(this._cross(v1, v2));

      // Backface culling for closed solids
      if (!f.doubleSided && this._dot(n, camPts[0]) >= 0) {
        // Flip test: since camera is at origin looking down -Z, camPts[0] points roughly (0,0,-z)
        // Front faces have n pointing toward camera (+Z), so dot(n, camPts[0]) < 0
        continue;
      }

      const viewNormal = n[2] < 0 && f.doubleSided ? [-n[0], -n[1], -n[2]] : n;
      const diff = Math.max(0, this._dot(viewNormal, lightDir));
      const ambient = 0.34;
      const intensity = ambient + 0.72 * diff;

      const proj = camPts.map(project);
      const avgZ = camPts.reduce((acc, p) => acc + p[2], 0) / camPts.length;

      renderList.push({
        proj,
        avgZ,
        fill: this._shadeColor(f.color, intensity),
      });
    }

    // Painter's sort: farthest (most negative camZ) drawn first
    renderList.sort((a, b) => a.avgZ - b.avgZ);

    for (const poly of renderList) {
      ctx.beginPath();
      ctx.moveTo(poly.proj[0][0], poly.proj[0][1]);
      for (let i = 1; i < poly.proj.length; i++) {
        ctx.lineTo(poly.proj[i][0], poly.proj[i][1]);
      }
      ctx.closePath();
      ctx.fillStyle = poly.fill;
      ctx.fill();
      ctx.strokeStyle = "rgba(15, 23, 42, 0.25)";
      ctx.lineWidth = 0.65;
      ctx.stroke();
    }

    // --- 9. 3D ANIMATED WIRING HARNESS & AIRFLOW PARTICLES ---
    const drawCurve3D = (p0, p1, p2, color, pulseColor, pulseSpeed) => {
      const steps = 20;
      const pts2d = [];
      for (let i = 0; i <= steps; i++) {
        const t = i / steps;
        const it = 1 - t;
        const p3d = [
          it * it * p0[0] + 2 * it * t * p1[0] + t * t * p2[0],
          it * it * p0[1] + 2 * it * t * p1[1] + t * t * p2[1],
          it * it * p0[2] + 2 * it * t * p1[2] + t * t * p2[2],
        ];
        pts2d.push(project(toCam(p3d)));
      }
      ctx.beginPath();
      ctx.moveTo(pts2d[0][0], pts2d[0][1]);
      for (let i = 1; i < pts2d.length; i++) ctx.lineTo(pts2d[i][0], pts2d[i][1]);
      ctx.strokeStyle = color;
      ctx.lineWidth = 3;
      ctx.stroke();

      // Animated signal packet dot
      if (pulseSpeed > 0) {
        const u = (this.animTime * pulseSpeed) % 1;
        const iu = 1 - u;
        const m3d = [
          iu * iu * p0[0] + 2 * iu * u * p1[0] + u * u * p2[0],
          iu * iu * p0[1] + 2 * iu * u * p1[1] + u * u * p2[1],
          iu * iu * p0[2] + 2 * iu * u * p1[2] + u * u * p2[2],
        ];
        const m2d = project(toCam(m3d));
        ctx.beginPath();
        ctx.arc(m2d[0], m2d[1], 4.2, 0, Math.PI * 2);
        ctx.fillStyle = pulseColor;
        ctx.fill();
      }
    };

    // APPS Cable: Pedal -> ECU
    drawCurve3D(
      [-2.4, -0.95, 1.0],
      [-2.2, -1.2, 0.2],
      [-2.1, -0.85, -0.05],
      "#0284c7",
      state.faultMode === "apps_mismatch" ? "#ef4444" : "#38bdf8",
      1.1
    );

    // PWM Power Cable: ECU -> DC Motor
    const pwmMag = Math.abs(state.pwmDuty);
    drawCurve3D(
      [-1.15, ecuY - 0.05, -0.75],
      [0.6, -1.2, -0.85],
      [motX, motY - 0.2, -0.9],
      "#ea580c",
      state.pwmDuty >= 0 ? "#4ade80" : "#fb923c",
      pwmMag > 0.02 ? 0.6 + pwmMag * 1.8 : 0
    );

    // TPS Feedback Cable: TPS Cap -> ECU
    drawCurve3D(
      [tpsX, etbY - 0.2, -0.1],
      [-0.3, -1.15, -0.45],
      [-1.15, ecuY - 0.1, -0.95],
      "#0d9488",
      state.faultMode === "tps1_open" ? "#ef4444" : "#2dd4bf",
      1.3
    );

    // Animated Airflow Particles through the Throttle Bore (scales with opening)
    const openFrac = Math.sin(thetaRad);
    if (openFrac > 0.06) {
      const nParticles = 10;
      for (let i = 0; i < nParticles; i++) {
        const phase = (this.animTime * (0.4 + openFrac * 1.4) + i / nParticles) % 1;
        const pz = -1.35 + phase * 2.7;
        const px = etbX + Math.sin(i * 2.1) * 0.42;
        const py = etbY + Math.cos(i * 1.7) * 0.35 * openFrac;
        const pt = project(toCam([px, py, pz]));
        ctx.beginPath();
        ctx.arc(pt[0], pt[1], 2.5 + openFrac * 1.5, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(56, 189, 248, ${0.35 + openFrac * 0.55})`;
        ctx.fill();
      }
    }

    // --- 10. 3D PROJECTED CALLOUT LABELS ---
    if (this.showLabels) {
      const labels = [
        { pos: [-2.45, ecuY + 0.85, -0.85], text: `ECU (${state.ecuState})` },
        { pos: [-2.75, 0.35, 1.2], text: `Pedal (${state.pedalPct.toFixed(0)}%)` },
        { pos: [etbX, etbY + 1.15, 0], text: `Throttle Valve (${state.thetaDeg.toFixed(1)}°)` },
        { pos: [motX, motY + 0.8, -0.05], text: `DC Servo (${state.ia.toFixed(2)}A)` },
        { pos: [tpsX, etbY + 0.55, 0], text: "Dual TPS" },
      ];

      ctx.font = "600 11px Segoe UI, sans-serif";
      for (const lb of labels) {
        const p2 = project(toCam(lb.pos));
        const tw = ctx.measureText(lb.text).width + 12;
        ctx.fillStyle = "rgba(15, 23, 42, 0.82)";
        ctx.strokeStyle = "rgba(148, 163, 184, 0.45)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        if (typeof ctx.roundRect === "function") {
          ctx.roundRect(p2[0] - tw / 2, p2[1] - 11, tw, 20, 4);
        } else {
          ctx.rect(p2[0] - tw / 2, p2[1] - 11, tw, 20);
        }
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = "#f8fafc";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(lb.text, p2[0], p2[1] - 1);
      }
    }

    // Corner HUD hint
    ctx.fillStyle = "rgba(148, 163, 184, 0.8)";
    ctx.font = "11px Segoe UI, sans-serif";
    ctx.textAlign = "left";
    ctx.textBaseline = "alphabetic";
    ctx.fillText("Drag to Orbit 3D Machine  •  Scroll to Zoom", 12, h - 10);

    ctx.restore();
  }
}

window.HilMachine3DRenderer = HilMachine3DRenderer;
