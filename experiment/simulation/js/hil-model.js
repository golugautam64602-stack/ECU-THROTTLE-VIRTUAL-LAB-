/**
 * Real-Time Hardware-in-the-Loop (HIL) Plant & ECU Throttle Controller Model
 * Simulates a dual-sensor Electronic Throttle Control (ETC) system at 1 kHz.
 */
class EcuThrottleHilModel {
  constructor() {
    // Plant constants (referred to throttle shaft)
    this.Ra = 2.2;          // Armature resistance (Ohm)
    this.La = 0.0022;       // Armature inductance (H)
    this.Kt = 0.145;        // Effective motor torque constant (N*m/A)
    this.Kb = 0.145;        // Effective back-EMF constant (V/(rad/s))
    this.Jeq = 0.0016;      // Equivalent shaft inertia (kg*m^2)
    this.Beq = 0.014;       // Viscous damping (N*m/(rad/s))
    this.limpAngleDeg = 7.5;// Mechanical limp-home rest angle (deg)
    this.ksBase = 0.18;     // Base return spring stiffness (N*m/rad)
    this.tPreload = 0.06;   // Return spring preload (N*m)

    this.reset();
  }

  reset() {
    this.time = 0;
    this.thetaDeg = this.limpAngleDeg; // Start at mechanical rest
    this.omegaRad = 0;                 // rad/s
    this.ia = 0;                       // Motor armature current (A)
    this.pwmDuty = 0;                  // [-1, 1]
    this.integral = 0;
    this.prevThetaError = 0;
    this.prevMeasRad = (this.thetaDeg * Math.PI) / 180;
    this.dFilt = 0;

    // Input & telemetry state
    this.pedalPct = 15;
    this.targetDeg = 13.5;
    this.vBat = 13.5;
    this.springMult = 1.0;
    this.loadDisturbance = 0.0; // N*m extra friction/icing load
    this.faultMode = "none";    // none | tps1_open | apps_mismatch | bat_sag

    // ECU Diagnostics
    this.ecuState = "NORMAL";
    this.dtcCode = "NONE";
    this.vApps1 = 0;
    this.vApps2 = 0;
    this.vTps1 = 0;
    this.vTps2 = 0;

    // Step metrics tracker
    this.stepTracker = null;
    this.lastMetrics = {
      riseTime: null,
      overshootPct: null,
      settlingTime: null,
      steadyErrorDeg: 0,
    };
  }

  startStepMeasurement(targetDeg) {
    this.stepTracker = {
      startTime: this.time,
      initialDeg: this.thetaDeg,
      targetDeg,
      t10: null,
      t90: null,
      peakDeg: this.thetaDeg,
      lastOutsideBandTime: this.time,
      completed: false,
    };
  }

  /**
   * Computes dual-channel sensor voltages and runs ECU plausibility checks.
   */
  updateDiagnostics() {
    const p = Math.max(0, Math.min(100, this.pedalPct));
    const th = Math.max(0, Math.min(90, this.thetaDeg));

    // Nominal dual-channel inverse-slope voltages (sum = 5.0 V)
    let apps1 = 0.5 + 0.04 * p;
    let apps2 = 4.5 - 0.04 * p;
    let tps1 = 0.5 + (4.0 / 90.0) * th;
    let tps2 = 4.5 - (4.0 / 90.0) * th;

    // Apply HIL fault injection
    if (this.faultMode === "tps1_open") {
      tps1 = 0.05; // Open-circuit / short-to-ground fault
    } else if (this.faultMode === "apps_mismatch") {
      apps1 = Math.min(4.95, apps1 + 1.25); // Plausibility drift
    }

    const effVbat = this.faultMode === "bat_sag" ? 9.2 : this.vBat;

    this.vApps1 = apps1;
    this.vApps2 = apps2;
    this.vTps1 = tps1;
    this.vTps2 = tps2;

    const appsSumErr = Math.abs(apps1 + apps2 - 5.0);
    const tpsSumErr = Math.abs(tps1 + tps2 - 5.0);

    if (tpsSumErr > 0.4 || tps1 < 0.25 || tps1 > 4.75) {
      this.ecuState = "LIMP-HOME";
      this.dtcCode = "P0122 (TPS1 Low/Implausible)";
      return { effectiveVbat: effVbat, limpActive: true, clampedTargetDeg: this.limpAngleDeg };
    }

    if (appsSumErr > 0.35) {
      this.ecuState = "DEGRADED";
      this.dtcCode = "P2138 (APPS1/2 Correlation)";
      return { effectiveVbat: effVbat, limpActive: false, clampedTargetDeg: 10.0 };
    }

    if (effVbat < 10.2) {
      this.ecuState = "DEGRADED";
      this.dtcCode = "P0562 (System Voltage Low)";
      return { effectiveVbat: effVbat, limpActive: false, clampedTargetDeg: null };
    }

    this.ecuState = "NORMAL";
    this.dtcCode = "NONE";
    return { effectiveVbat: effVbat, limpActive: false, clampedTargetDeg: null };
  }

  /**
   * Advances simulation by dtSeconds using 1 ms sub-stepping.
   */
  step(dtSeconds, params) {
    const subStep = 0.001; // 1 kHz HIL plant step
    const nSteps = Math.max(1, Math.round(dtSeconds / subStep));
    const h = dtSeconds / nSteps;

    const { kp, ki, kd, antiWindup } = params;

    for (let i = 0; i < nSteps; i++) {
      this.time += h;
      const diag = this.updateDiagnostics();

      const rawTargetDeg = (Math.max(0, Math.min(100, this.pedalPct)) / 100.0) * 90.0;
      this.targetDeg = diag.clampedTargetDeg !== null ? diag.clampedTargetDeg : rawTargetDeg;

      if (diag.limpActive) {
        // ECU safety relay disables H-bridge in severe TPS fault
        this.pwmDuty = 0;
        this.integral = 0;
      } else {
        const refRad = (this.targetDeg * Math.PI) / 180.0;
        const measRad = (this.thetaDeg * Math.PI) / 180.0;
        const err = refRad - measRad;

        // Derivative on measurement with 1st-order filter (tau = 0.008 s)
        const dMeas = (measRad - this.prevMeasRad) / h;
        this.prevMeasRad = measRad;
        const alpha = h / (0.008 + h);
        this.dFilt = this.dFilt + alpha * (dMeas - this.dFilt);

        const pTerm = kp * err;
        const dTerm = -kd * this.dFilt;

        // Candidate control output
        const uUnsat = pTerm + ki * this.integral + dTerm;
        const uSat = Math.max(-1.0, Math.min(1.0, uUnsat));

        // Anti-windup conditional integration
        const isSaturatedHigh = uUnsat > 1.0 && err > 0;
        const isSaturatedLow = uUnsat < -1.0 && err < 0;
        if (!antiWindup || (!isSaturatedHigh && !isSaturatedLow)) {
          this.integral += err * h;
          // Bound integral to avoid extreme windup when antiWindup is off
          this.integral = Math.max(-5.0, Math.min(5.0, this.integral));
        }

        this.pwmDuty = uSat;
      }

      // --- Plant Dynamics (Motor + Spring + Friction) ---
      const vApplied = this.pwmDuty * diag.effectiveVbat;
      const dia = (vApplied - this.Ra * this.ia - this.Kb * this.omegaRad) / this.La;
      this.ia += dia * h;

      const thetaRad = (this.thetaDeg * Math.PI) / 180.0;
      const limpRad = (this.limpAngleDeg * Math.PI) / 180.0;
      const deltaRad = thetaRad - limpRad;

      const tSpring =
        this.ksBase * this.springMult * deltaRad +
        this.tPreload * Math.tanh(25.0 * deltaRad);

      const tFriction = (0.035 + this.loadDisturbance) * Math.tanh(18.0 * this.omegaRad);
      const tMotor = this.Kt * this.ia;

      const dOmega = (tMotor - this.Beq * this.omegaRad - tSpring - tFriction) / this.Jeq;
      this.omegaRad += dOmega * h;

      let nextThetaDeg = this.thetaDeg + ((this.omegaRad * 180.0) / Math.PI) * h;

      // Mechanical end-stops [0 deg, 90 deg]
      if (nextThetaDeg <= 0) {
        nextThetaDeg = 0;
        if (this.omegaRad < 0) this.omegaRad = 0;
      } else if (nextThetaDeg >= 90) {
        nextThetaDeg = 90;
        if (this.omegaRad > 0) this.omegaRad = 0;
      }
      this.thetaDeg = nextThetaDeg;

      this.updateStepMetrics();
    }
  }

  updateStepMetrics() {
    this.lastMetrics.steadyErrorDeg = Math.abs(this.targetDeg - this.thetaDeg);

    const st = this.stepTracker;
    if (!st || st.completed) return;

    const span = st.targetDeg - st.initialDeg;
    if (Math.abs(span) < 1.0) return;

    const progress = (this.thetaDeg - st.initialDeg) / span;
    const elapsed = this.time - st.startTime;

    if (st.t10 === null && progress >= 0.1) st.t10 = elapsed;
    if (st.t90 === null && progress >= 0.9) st.t90 = elapsed;

    if (span > 0 && this.thetaDeg > st.peakDeg) {
      st.peakDeg = this.thetaDeg;
    } else if (span < 0 && this.thetaDeg < st.peakDeg) {
      st.peakDeg = this.thetaDeg;
    }

    const band = Math.max(0.5, 0.02 * Math.abs(span));
    if (Math.abs(this.thetaDeg - st.targetDeg) > band) {
      st.lastOutsideBandTime = this.time;
    }

    if (st.t10 !== null && st.t90 !== null) {
      this.lastMetrics.riseTime = Math.max(0, st.t90 - st.t10);
    }

    const overshootVal =
      span > 0 ? st.peakDeg - st.targetDeg : st.targetDeg - st.peakDeg;
    this.lastMetrics.overshootPct = Math.max(0, (overshootVal / Math.abs(span)) * 100.0);
    this.lastMetrics.settlingTime = Math.max(0, st.lastOutsideBandTime - st.startTime);

    if (elapsed > 3.5) {
      st.completed = true;
    }
  }
}

window.EcuThrottleHilModel = EcuThrottleHilModel;
