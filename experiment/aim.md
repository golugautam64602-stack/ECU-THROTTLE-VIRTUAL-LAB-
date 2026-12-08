### Aim of the experiment
 To emulate, tune, and validate the closed-loop throttle position control and fault-diagnostic responses of an automotive Electronic Control Unit (ECU) using a real-time Hardware-in-the-Loop (HIL) Electronic Throttle Control (ETC) plant simulator.


##Learning Objectives

  •  Understand the closed-loop architecture linking the Accelerator Pedal Position Sensor (APPS), ECU PID controller, H-bridge PWM power stage, and DC servo throttle body.
  •  Analyze transient and steady-state step response metrics—rise time (tr), percent overshoot (Mp), settling time (ts), and steady-state error (ess)—under varying PID gains and anti-windup settings.
•Observe how nonlinear return-spring preload, viscous/Coulomb friction, and battery voltage sag affect H-bridge saturation and tracking performance.
•validate ECU functional safety diagnostics (dual-sensor plausibility checks, Diagnostic Trouble Codes, and mechanical limp-home fallback) via real-time HIL fault injection.


