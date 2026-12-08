/**
 * Interactive Simulation UI Controller for ECU Throttle HIL Virtual Lab
 */
(function () {
  const model = new window.EcuThrottleHilModel();
  let running = true;
  let lastFrameTs = null;
  const maxHistory = 450; // ~7.5 seconds at 60 fps
  const history = [];
  const recordedObservations = [];

  function initSimulation() {
    const canvas = document.getElementById("hil-scope");
    if (!canvas) return;

    const canvas3d = document.getElementById("machine-3d-canvas");
    const machine3d =
      canvas3d && window.HilMachine3DRenderer
        ? new window.HilMachine3DRenderer(canvas3d, () => ({
            pedalPct: model.pedalPct,
            thetaDeg: model.thetaDeg,
            pwmDuty: model.pwmDuty,
            ia: model.ia,
            ecuState: model.ecuState,
            faultMode: model.faultMode,
          }))
        : null;

    if (machine3d) {
      const btnCut = document.getElementById("m3d-cutaway");
      const btnExp = document.getElementById("m3d-explode");
      const btnOrb = document.getElementById("m3d-orbit");
      const btnLbl = document.getElementById("m3d-labels");
      const btnRst = document.getElementById("m3d-reset");

      btnCut.addEventListener("click", () => {
        machine3d.cutaway = !machine3d.cutaway;
        btnCut.classList.toggle("active", machine3d.cutaway);
      });
      btnExp.addEventListener("click", () => {
        machine3d.exploded = !machine3d.exploded;
        btnExp.classList.toggle("active", machine3d.exploded);
      });
      btnOrb.addEventListener("click", () => {
        machine3d.autoRotate = !machine3d.autoRotate;
        btnOrb.classList.toggle("active", machine3d.autoRotate);
      });
      btnLbl.addEventListener("click", () => {
        machine3d.showLabels = !machine3d.showLabels;
        btnLbl.classList.toggle("active", machine3d.showLabels);
      });
      btnRst.addEventListener("click", () => {
        machine3d.resetCamera();
      });
    }

    const els = {
      profile: document.getElementById("sim-profile"),
      pedal: document.getElementById("ctrl-pedal"),
      kp: document.getElementById("ctrl-kp"),
      ki: document.getElementById("ctrl-ki"),
      kd: document.getElementById("ctrl-kd"),
      antiWindup: document.getElementById("ctrl-antiwindup"),
      vbat: document.getElementById("ctrl-vbat"),
      spring: document.getElementById("ctrl-spring"),
      disturbance: document.getElementById("ctrl-disturbance"),
      fault: document.getElementById("sim-fault"),

      valPedal: document.getElementById("val-pedal"),
      valKp: document.getElementById("val-kp"),
      valKi: document.getElementById("val-ki"),
      valKd: document.getElementById("val-kd"),
      valVbat: document.getElementById("val-vbat"),
      valSpring: document.getElementById("val-spring"),
      valDisturbance: document.getElementById("val-disturbance"),

      btnRunPause: document.getElementById("btn-run-pause"),
      btnReset: document.getElementById("btn-reset"),
      btnStep: document.getElementById("btn-trigger-step"),
      btnRecord: document.getElementById("btn-record-obs"),
      btnExport: document.getElementById("btn-export-csv"),

      statusPill: document.getElementById("ecu-status-pill"),
      dtcText: document.getElementById("tele-dtc"),
      teleTarget: document.getElementById("tele-target"),
      teleActual: document.getElementById("tele-actual"),
      teleError: document.getElementById("tele-error"),
      telePwm: document.getElementById("tele-pwm"),
      teleCurrent: document.getElementById("tele-current"),
      teleApps: document.getElementById("tele-apps"),
      teleTps: document.getElementById("tele-tps"),
      teleMetrics: document.getElementById("tele-metrics"),

      svgValve: document.getElementById("svg-throttle-plate"),
      svgPedal: document.getElementById("svg-pedal-arm"),
      svgPwmBar: document.getElementById("svg-pwm-fill"),
      svgValveText: document.getElementById("svg-valve-angle"),
      svgPedalText: document.getElementById("svg-pedal-pct"),
      obsBody: document.getElementById("obs-table-body"),
    };

    function syncLabels() {
      els.valPedal.textContent = `${Number(els.pedal.value).toFixed(0)}%`;
      els.valKp.textContent = Number(els.kp.value).toFixed(2);
      els.valKi.textContent = Number(els.ki.value).toFixed(2);
      els.valKd.textContent = Number(els.kd.value).toFixed(3);
      els.valVbat.textContent = `${Number(els.vbat.value).toFixed(1)} V`;
      els.valSpring.textContent = `${Number(els.spring.value).toFixed(1)}x`;
      els.valDisturbance.textContent = `${Number(els.disturbance.value).toFixed(2)} N·m`;
    }

    [els.pedal, els.kp, els.ki, els.kd, els.vbat, els.spring, els.disturbance].forEach((input) => {
      input.addEventListener("input", syncLabels);
    });

    els.profile.addEventListener("change", () => {
      els.pedal.disabled = els.profile.value !== "manual";
    });

    els.fault.addEventListener("change", () => {
      model.faultMode = els.fault.value;
    });

    els.btnRunPause.addEventListener("click", () => {
      running = !running;
      els.btnRunPause.textContent = running ? "Pause" : "Resume";
      if (running) lastFrameTs = null;
    });

    els.btnReset.addEventListener("click", () => {
      model.reset();
      model.faultMode = els.fault.value;
      history.length = 0;
      lastFrameTs = null;
    });

    els.btnStep.addEventListener("click", () => {
      els.profile.value = "manual";
      els.pedal.disabled = false;
      // Jump from current or 15% up to 80% (or back to 15% if already high)
      const nextPedal = Number(els.pedal.value) >= 65 ? 15 : 80;
      els.pedal.value = nextPedal;
      syncLabels();
      model.pedalPct = nextPedal;
      model.startStepMeasurement((nextPedal / 100) * 90);
      if (!running) {
        running = true;
        els.btnRunPause.textContent = "Pause";
      }
    });

    els.btnRecord.addEventListener("click", () => {
      const m = model.lastMetrics;
      const row = {
        idx: recordedObservations.length + 1,
        kp: Number(els.kp.value).toFixed(2),
        ki: Number(els.ki.value).toFixed(2),
        kd: Number(els.kd.value).toFixed(3),
        vBat: (model.faultMode === "bat_sag" ? 9.2 : Number(els.vbat.value)).toFixed(1),
        fault: els.fault.options[els.fault.selectedIndex].text,
        tr: m.riseTime !== null ? m.riseTime.toFixed(3) : "--",
        mp: m.overshootPct !== null ? m.overshootPct.toFixed(1) : "--",
        ts: m.settlingTime !== null ? m.settlingTime.toFixed(3) : "--",
        ess: m.steadyErrorDeg.toFixed(2),
      };
      recordedObservations.push(row);
      renderObservations(els.obsBody);
    });

    els.btnExport.addEventListener("click", () => {
      if (history.length === 0) return;
      const header = "time_s,pedal_pct,target_deg,actual_deg,pwm_pct,current_A,v_tps1,v_tps2,ecu_state\n";
      const rows = history
        .map(
          (p) =>
            `${p.t.toFixed(3)},${p.pedal.toFixed(1)},${p.target.toFixed(2)},${p.actual.toFixed(
              2
            )},${(p.pwm * 100).toFixed(1)},${p.ia.toFixed(3)},${p.tps1.toFixed(3)},${p.tps2.toFixed(
              3
            )},${p.state}`
        )
        .join("\n");
      const blob = new Blob([header + rows], { type: "text/csv;charset=utf-8;" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = "ecu_throttle_hil_trace.csv";
      a.click();
      URL.revokeObjectURL(url);
    });

    syncLabels();

    function computeAutoPedal(t) {
      const mode = els.profile.value;
      if (mode === "manual") return Number(els.pedal.value);
      if (mode === "step_cycle") {
        const phase = t % 5.0;
        return phase < 2.5 ? 75 : 15;
      }
      if (mode === "ramp") {
        const phase = t % 6.0;
        return phase < 3.0 ? (phase / 3.0) * 85 : ((6.0 - phase) / 3.0) * 85;
      }
      if (mode === "sine") {
        return 45 + 35 * Math.sin(2 * Math.PI * 0.35 * t);
      }
      if (mode === "drive_cycle") {
        const phase = t % 10.0;
        if (phase < 2.0) return 15;
        if (phase < 4.2) return 60;
        if (phase < 6.0) return 85;
        if (phase < 7.8) return 35;
        return 10;
      }
      return 15;
    }

    function updateVisuals() {
      // Update SVG animations
      const angle = model.thetaDeg;
      // Map 0 deg (closed) -> vertical plate (0 deg CSS), 90 deg (open) -> horizontal (-90 deg)
      if (els.svgValve) {
        els.svgValve.setAttribute("transform", `rotate(${-angle} 180 95)`);
        els.svgValveText.textContent = `${angle.toFixed(1)}°`;
      }
      if (els.svgPedal) {
        const pedalRot = (model.pedalPct / 100) * 28;
        els.svgPedal.setAttribute("transform", `rotate(${pedalRot} 52 128)`);
        els.svgPedalText.textContent = `${model.pedalPct.toFixed(0)}%`;
      }
      if (els.svgPwmBar) {
        const dutyPct = Math.abs(model.pwmDuty) * 100;
        els.svgPwmBar.setAttribute("width", ((dutyPct / 100) * 76).toFixed(1));
        els.svgPwmBar.setAttribute("fill", model.pwmDuty >= 0 ? "#2ca02c" : "#f37021");
      }

      // Update Status & Telemetry
      els.statusPill.textContent = `ECU: ${model.ecuState}`;
      els.statusPill.className =
        "ecu-status-pill " +
        (model.ecuState === "NORMAL"
          ? "status-normal"
          : model.ecuState === "DEGRADED"
          ? "status-degraded"
          : "status-fault");

      els.dtcText.textContent = model.dtcCode;
      els.teleTarget.textContent = `${model.targetDeg.toFixed(1)}°`;
      els.teleActual.textContent = `${model.thetaDeg.toFixed(1)}°`;
      els.teleError.textContent = `${(model.targetDeg - model.thetaDeg).toFixed(2)}°`;
      els.telePwm.textContent = `${(model.pwmDuty * 100).toFixed(1)}%`;
      els.teleCurrent.textContent = `${model.ia.toFixed(2)} A`;
      els.teleApps.textContent = `${model.vApps1.toFixed(2)}V / ${model.vApps2.toFixed(2)}V`;
      els.teleTps.textContent = `${model.vTps1.toFixed(2)}V / ${model.vTps2.toFixed(2)}V`;

      const m = model.lastMetrics;
      const trStr = m.riseTime !== null ? `${m.riseTime.toFixed(3)}s` : "--";
      const mpStr = m.overshootPct !== null ? `${m.overshootPct.toFixed(1)}%` : "--";
      const tsStr = m.settlingTime !== null ? `${m.settlingTime.toFixed(3)}s` : "--";
      els.teleMetrics.textContent = `tr: ${trStr} | Mp: ${mpStr} | ts: ${tsStr}`;
    }

    function drawScope() {
      const ctx = canvas.getContext("2d");
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      if (rect.width === 0) return;

      if (canvas.width !== Math.round(rect.width * dpr) || canvas.height !== Math.round(rect.height * dpr)) {
        canvas.width = Math.round(rect.width * dpr);
        canvas.height = Math.round(rect.height * dpr);
      }

      const w = canvas.width;
      const h = canvas.height;
      ctx.save();
      ctx.scale(dpr, dpr);
      const cw = rect.width;
      const ch = rect.height;

      // Background
      ctx.fillStyle = "#0f172a";
      ctx.fillRect(0, 0, cw, ch);

      const padL = 48;
      const padR = 14;
      const padT = 18;
      const padMid = 18;
      const padB = 22;
      const topH = (ch - padT - padMid - padB) * 0.56;
      const botY = padT + topH + padMid;
      const botH = ch - botY - padB;
      const plotW = cw - padL - padR;

      // Grid helper
      ctx.strokeStyle = "rgba(148, 163, 184, 0.16)";
      ctx.lineWidth = 1;
      for (let i = 0; i <= 4; i++) {
        const y1 = padT + (topH * i) / 4;
        ctx.beginPath();
        ctx.moveTo(padL, y1);
        ctx.lineTo(padL + plotW, y1);
        ctx.stroke();

        const y2 = botY + (botH * i) / 4;
        ctx.beginPath();
        ctx.moveTo(padL, y2);
        ctx.lineTo(padL + plotW, y2);
        ctx.stroke();
      }

      for (let j = 0; j <= 6; j++) {
        const x = padL + (plotW * j) / 6;
        ctx.beginPath();
        ctx.moveTo(x, padT);
        ctx.lineTo(x, padT + topH);
        ctx.moveTo(x, botY);
        ctx.lineTo(x, botY + botH);
        ctx.stroke();
      }

      // Axis labels
      ctx.fillStyle = "#94a3b8";
      ctx.font = "11px Segoe UI, sans-serif";
      ctx.fillText("90°", 8, padT + 8);
      ctx.fillText("45°", 8, padT + topH / 2 + 4);
      ctx.fillText("0°", 12, padT + topH + 3);

      ctx.fillText("+100%", 6, botY + 8);
      ctx.fillText("0%", 14, botY + botH / 2 + 4);
      ctx.fillText("-100%", 6, botY + botH + 3);

      // Legends
      ctx.fillStyle = "#f59e0b";
      ctx.fillText("— Target θ_ref (°)", padL + 6, 12);
      ctx.fillStyle = "#38bdf8";
      ctx.fillText("— Actual θ_act (°)", padL + 122, 12);

      ctx.fillStyle = "#4ade80";
      ctx.fillText("— PWM Duty (%)", padL + 6, botY - 5);
      ctx.fillStyle = "#e879f9";
      ctx.fillText("— Current Ia (×15 A)", padL + 118, botY - 5);

      if (history.length > 1) {
        const mapX = (idx) => padL + (idx / (maxHistory - 1)) * plotW;

        // Top trace: Target angle
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 1.8;
        ctx.setLineDash([5, 4]);
        ctx.beginPath();
        history.forEach((pt, idx) => {
          const x = mapX(idx);
          const y = padT + topH - (pt.target / 95) * topH;
          if (idx === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();
        ctx.setLineDash([]);

        // Top trace: Actual angle
        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        history.forEach((pt, idx) => {
          const x = mapX(idx);
          const y = padT + topH - (pt.actual / 95) * topH;
          if (idx === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();

        // Bottom trace: PWM Duty (-1..1)
        ctx.strokeStyle = "#4ade80";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        history.forEach((pt, idx) => {
          const x = mapX(idx);
          const y = botY + botH / 2 - pt.pwm * (botH / 2);
          if (idx === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();

        // Bottom trace: Armature Current (scaled to ±6.5 A full scale)
        ctx.strokeStyle = "#e879f9";
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        history.forEach((pt, idx) => {
          const x = mapX(idx);
          const normI = Math.max(-1, Math.min(1, pt.ia / 6.5));
          const y = botY + botH / 2 - normI * (botH / 2);
          if (idx === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();
      }

      ctx.restore();
    }

    let lastRenderTs = null;
    function loop(ts) {
      if (lastRenderTs === null) lastRenderTs = ts;
      const renderDt = Math.min(0.05, Math.max(0.001, (ts - lastRenderTs) / 1000));
      lastRenderTs = ts;

      if (running) {
        if (lastFrameTs === null) lastFrameTs = ts;
        const dt = Math.min(0.035, Math.max(0.005, (ts - lastFrameTs) / 1000));
        lastFrameTs = ts;

        const pedalCmd = computeAutoPedal(model.time);
        model.pedalPct = pedalCmd;
        if (els.profile.value !== "manual") {
          els.pedal.value = pedalCmd;
          els.valPedal.textContent = `${pedalCmd.toFixed(0)}%`;
        }

        model.vBat = Number(els.vbat.value);
        model.springMult = Number(els.spring.value);
        model.loadDisturbance = Number(els.disturbance.value);
        model.faultMode = els.fault.value;

        model.step(dt, {
          kp: Number(els.kp.value),
          ki: Number(els.ki.value),
          kd: Number(els.kd.value),
          antiWindup: els.antiWindup.checked,
        });

        history.push({
          t: model.time,
          pedal: model.pedalPct,
          target: model.targetDeg,
          actual: model.thetaDeg,
          pwm: model.pwmDuty,
          ia: model.ia,
          tps1: model.vTps1,
          tps2: model.vTps2,
          state: model.ecuState,
        });
        if (history.length > maxHistory) history.shift();

        updateVisuals();
      }

      if (machine3d) machine3d.render(renderDt);
      drawScope();
      requestAnimationFrame(loop);
    }

    requestAnimationFrame(loop);
  }

  function renderObservations(tbody) {
    if (!tbody) return;
    tbody.innerHTML = recordedObservations
      .map(
        (r) => `
      <tr>
        <td>${r.idx}</td>
        <td>${r.kp} / ${r.ki} / ${r.kd}</td>
        <td>${r.vBat} V</td>
        <td>${r.fault}</td>
        <td>${r.tr} s</td>
        <td>${r.mp} %</td>
        <td>${r.ts} s</td>
        <td>${r.ess}°</td>
      </tr>`
      )
      .join("");
  }

  window.addEventListener("DOMContentLoaded", initSimulation);
})();

