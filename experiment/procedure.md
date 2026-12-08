### Procedure
Experimental Procedure

   1. Open the Simulation tab. Verify that the ECU status pill reads ECU: NORMAL and Fault Injection is set to None (Normal).
  2.  Baseline Step Response: Set Pedal Profile to Manual, keep default PID gains (Kp = 3.20, Ki = 4.20, Kd = 0.120, Anti-Windup checked), and click Trigger Step (15% ↔ 80%). Observe the oscilloscope trace and record tr, Mp, ts, and ess by clicking Record Observation.
  3.  Effect of Integral Action & Anti-Windup: Set Ki = 0.00 and trigger a step to observe steady-state offset caused by the return spring. Restore Ki = 3.50, uncheck Anti-Windup, and trigger a step to observe integral windup overshoot.
  4.  Damping & Stability Study: Increase Kp to 5.50 with Kd = 0.020 to induce underdamped oscillations, then increase Kd toward 0.160 to restore critical damping. Record each trial in the observation table.
 5.   Environmental & Mechanical Stress: Increase Load/Icing Friction to 0.15 N·m or select Battery Voltage Sag (9.2 V) from the Fault Injection menu. Observe H-bridge PWM saturation and DTC P0562.
  6.  Sensor Plausibility & Limp-Home Validation: Inject TPS1 Open/Short (P0122) and observe the ECU immediately cut PWM to 0% while the throttle butterfly snaps to the 7.5° mechanical limp-home position. Test APPS1/2 Mismatch (P2138) similarly.
  7.  Click Export CSV to download the time-series trace for offline plotting or lab submission, then complete the Posttest.

