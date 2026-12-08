1. Hardware-in-the-Loop (HIL) Architecture for ETC

Modern drive-by-wire vehicles replace the mechanical Bowden cable between the accelerator pedal and intake throttle valve with an Electronic Throttle Control (ETC) system. Testing the ECU directly on a live engine for extreme faults (sensor open-circuits, icing loads, battery sag) is unsafe and costly. In HIL emulation, the real ECU interacts in real time (typically at 1 kHz) with a mathematical plant simulator that generates dual-channel analog voltages (APPS1/2, TPS1/2) and reads the ECU's H-bridge PWM output.

2. Mathematical Plant Model

The throttle actuator is modeled as an armature-controlled permanent-magnet DC motor coupled through a reduction gear to the throttle butterfly shaft:
(1) Motor Electrical Dynamics,    La (dia / dt) + Ra ia + Kb ωm = Vbat · uPWM,    uPWM ∈ [-1, +1]
(2) Shaft Mechanical Dynamics,    Jeq (dωm / dt) + Beq ωm + Tspring(θ) + Tfric(ωm) = Kt ia
(3) Nonlinear Return Spring & Limp-Home Offset,   Tspring(θ) = ks(θ − θ0) + Tpreload tanh(25(θ − θ0)),    θ0 = 7.5°



3. Redundant Sensors & Functional Safety Diagnostics

To satisfy automotive safety requirements (ISO 26262 ASIL-C/D), both the accelerator pedal (APPS1/2) and throttle plate (TPS1/2) output inverse-slope ratiometric voltages across 0.5 V–4.5 V:
Signal Channel     	Nominal Transfer Equation 	                      Plausibility Criterion                	Fault Action & DTC
TPS1 / TPS2 	       VTPS1 = 0.5 + (4.0/90)θ,VTPS2 = 4.5 − (4.0/90)θ 	|VTPS1 + VTPS2 − 5.0| ≤ 0.40 V   	P0122: Disable H-bridge (PWM=0), spring returns to 7.5°
APPS1 / APPS2     	VAPPS1 = 0.5 + 0.04p,VAPPS2 = 4.5 − 0.04p 	      |VAPPS1 + VAPPS2 − 5.0| ≤ 0.35 V 	P2138: Degraded mode, clamp target to safe 10° idle
Battery Bus       	Vbat nominal 12.0–14.2 V 	                          Vbat ≥ 10.2 V                  	P0562: Low-voltage warning, reduced peak torque
