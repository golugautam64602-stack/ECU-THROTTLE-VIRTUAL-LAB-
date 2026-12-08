/**
 * Navigation, Quiz Engine (Pretest / Posttest), and Feedback Logic
 */
(function () {
  const pretestData = [
    {
      q: "1. What is the primary purpose of Hardware-in-the-Loop (HIL) testing for an automotive ECU?",
      options: [
        "To replace the ECU software with a manual potentiometer",
        "To test a real ECU against a real-time mathematical plant model emulating sensors and actuators",
        "To increase engine displacement mechanically",
        "To eliminate the need for wiring harnesses in production vehicles",
      ],
      answer: 1,
      explanation:
        "HIL connects the real ECU (or controller under test) to a real-time simulator that emulates the physical throttle motor, springs, and dual TPS/APPS sensor signals safely.",
    },
    {
      q: "2. Why do Electronic Throttle Control (ETC) systems use two redundant sensors (TPS1 & TPS2) with inverse voltage slopes?",
      options: [
        "To double the maximum throttle opening angle beyond 90°",
        "To reduce H-bridge switching frequency",
        "To enable plausibility checks (V_TPS1 + V_TPS2 ≈ 5 V) for ISO 26262 functional safety",
        "To power the DC servo motor directly",
      ],
      answer: 2,
      explanation:
        "Inverse-slope dual sensors ensure any single open-circuit, short, or drift fault violates the constant-sum check (≈ 5.0 V), allowing the ECU to detect faults immediately.",
    },
    {
      q: "3. What happens mechanically if the ECU disables the H-bridge motor driver during a severe TPS fault?",
      options: [
        "The throttle plate snaps wide open to 90°",
        "The throttle plate stays frozen at its last position",
        "The dual return springs pull the throttle plate to the limp-home rest angle (~7.5°)",
        "The battery voltage drops to 0 V",
      ],
      answer: 2,
      explanation:
        "A fail-safe return spring mechanically returns the throttle butterfly to a slightly open limp-home position (~7.5°) so the vehicle can safely crawl off the road.",
    },
    {
      q: "4. Which power electronics topology drives a bidirectional DC throttle servo motor from a single 12 V automotive battery?",
      options: [
        "Half-wave rectifier",
        "Full H-bridge controlled via PWM duty cycle and direction",
        "Three-phase diode bridge",
        "Linear voltage follower",
      ],
      answer: 1,
      explanation:
        "An H-bridge allows bidirectional current flow (+Vbat to -Vbat across the motor) using PWM so the ECU can both open the throttle against the spring and actively brake/close it.",
    },
    {
      q: "5. In a PID throttle controller, what does 'integral windup' cause during large step commands?",
      options: [
        "Zero steady-state error without overshoot",
        "Large overshoot and sluggish recovery after PWM saturation ends",
        "Immediate activation of DTC P0122",
        "Elimination of return spring preload",
      ],
      answer: 1,
      explanation:
        "When the H-bridge saturates at ±100% PWM, continuing to integrate error builds excess integrator charge, causing severe overshoot once the target is reached.",
    },
  ];

  const posttestData = [
    {
      q: "1. When increasing Kp excessively without increasing Kd in the HIL simulator, what response behavior is observed?",
      options: [
        "Higher percent overshoot (Mp) and oscillatory ringing around the target angle",
        "Zero overshoot and slower rise time",
        "Complete loss of steady-state tracking",
        "Automatic transition to Limp-Home mode",
      ],
      answer: 0,
      explanation:
        "High proportional gain speeds up rise time but reduces phase margin, causing underdamped oscillations and high overshoot unless sufficient derivative damping (Kd) is added.",
    },
    {
      q: "2. During the 'Battery Voltage Sag (9.2 V)' HIL fault test, why does the step rise time increase?",
      options: [
        "The return spring stiffness doubles automatically",
        "Lower bus voltage caps the maximum armature current and motor torque during 100% PWM saturation",
        "TPS1 and TPS2 voltages become equal",
        "Derivative gain Kd becomes negative",
      ],
      answer: 1,
      explanation:
        "Even at 100% duty cycle, applied voltage is limited to V_bat = 9.2 V instead of 13.5 V, reducing peak motor acceleration torque.",
    },
    {
      q: "3. If Ki is set to 0.00 in the ECU controller, why does a persistent steady-state error remain against the return spring?",
      options: [
        "Proportional control alone requires a non-zero error (u = Kp·e) to sustain the holding torque against the spring",
        "The H-bridge cannot output positive PWM without Ki",
        "TPS2 disables integral action",
        "Viscous damping Beq pulls the valve open",
      ],
      answer: 0,
      explanation:
        "Holding the throttle open against return-spring torque requires steady motor current; with Ki = 0, only a non-zero angle error can generate that steady PWM command.",
    },
    {
      q: "4. When 'TPS1 Open/Short' fault is injected in the simulator, which Diagnostic Trouble Code (DTC) and behavior occur?",
      options: [
        "P0562 and the valve opens to 90°",
        "P0122, H-bridge PWM drops to 0%, and the valve settles at ~7.5° Limp-Home angle",
        "P2138 and integral gain doubles",
        "No DTC is logged because TPS2 compensates silently",
      ],
      answer: 1,
      explanation:
        "V_TPS1 drops to 0.05 V, failing the plausibility check; the ECU sets P0122, disables the H-bridge, and lets the spring return the blade to ~7.5°.",
    },
    {
      q: "5. Why is derivative action computed on measured angle (-Kd · dθ/dt) rather than error (Kd · de/dt) in an ECU throttle loop?",
      options: [
        "To eliminate 'derivative kick' (instantaneous PWM spike) during sudden pedal step commands",
        "Because microcontrollers cannot subtract target from measurement",
        "To increase steady-state error",
        "To double battery voltage",
      ],
      answer: 0,
      explanation:
        "A sudden step in target angle creates an infinite theoretical slope in de/dt; differentiating measurement θ instead avoids harsh mechanical/electrical spikes.",
    },
  ];

  function renderQuiz(containerId, questions, prefix) {
    const container = document.getElementById(containerId);
    if (!container) return;

    container.innerHTML =
      questions
        .map(
          (item, qIdx) => `
      <div class="quiz-question" id="${prefix}-q-${qIdx}">
        <p>${item.q}</p>
        ${item.options
          .map(
            (opt, oIdx) => `
          <label class="quiz-option">
            <input type="radio" name="${prefix}-q${qIdx}" value="${oIdx}" />
            <span>${opt}</span>
          </label>`
          )
          .join("")}
        <div class="quiz-feedback" id="${prefix}-fb-${qIdx}"></div>
      </div>`
        )
        .join("") +
      `<div class="btn-row">
         <button type="button" class="vl-btn vl-btn-primary" id="${prefix}-submit">Submit Answers</button>
         <button type="button" class="vl-btn" id="${prefix}-reset">Reset Quiz</button>
       </div>
       <div class="quiz-score-banner" id="${prefix}-score"></div>`;

    document.getElementById(`${prefix}-submit`).addEventListener("click", () => {
      let score = 0;
      questions.forEach((item, qIdx) => {
        const selected = container.querySelector(`input[name="${prefix}-q${qIdx}"]:checked`);
        const fb = document.getElementById(`${prefix}-fb-${qIdx}`);
        if (!selected) {
          fb.className = "quiz-feedback incorrect";
          fb.textContent = "Please select an option.";
          return;
        }
        const val = Number(selected.value);
        if (val === item.answer) {
          score++;
          fb.className = "quiz-feedback correct";
          fb.textContent = `Correct! ${item.explanation}`;
        } else {
          fb.className = "quiz-feedback incorrect";
          fb.textContent = `Incorrect. ${item.explanation}`;
        }
      });

      const banner = document.getElementById(`${prefix}-score`);
      banner.style.display = "block";
      banner.textContent = `Score: ${score} / ${questions.length} (${Math.round(
        (score / questions.length) * 100
      )}%)`;
    });

    document.getElementById(`${prefix}-reset`).addEventListener("click", () => {
      container.querySelectorAll('input[type="radio"]').forEach((r) => (r.checked = false));
      questions.forEach((_, qIdx) => {
        const fb = document.getElementById(`${prefix}-fb-${qIdx}`);
        fb.className = "quiz-feedback";
        fb.textContent = "";
      });
      const banner = document.getElementById(`${prefix}-score`);
      banner.style.display = "none";
      banner.textContent = "";
    });
  }

  function initNavigation() {
    const navButtons = document.querySelectorAll(".vl-nav-item");
    const sections = document.querySelectorAll(".vl-section");
    const sidebar = document.getElementById("vl-sidebar");
    const menuBtn = document.getElementById("vl-menu-btn");

    navButtons.forEach((btn) => {
      btn.addEventListener("click", () => {
        const target = btn.dataset.section;
        navButtons.forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");

        sections.forEach((sec) => {
          sec.classList.toggle("active", sec.id === `sec-${target}`);
        });
      });
    });

    if (menuBtn && sidebar) {
      menuBtn.addEventListener("click", () => {
        sidebar.classList.toggle("collapsed");
      });
    }

    // Feedback form
    const fbForm = document.getElementById("vl-feedback-form");
    const fbStatus = document.getElementById("fb-status");
    if (fbForm) {
      fbForm.addEventListener("submit", (e) => {
        e.preventDefault();
        fbStatus.style.display = "block";
        fbStatus.textContent =
          "Thank you! Your Virtual Lab feedback has been recorded locally for this session.";
        fbForm.reset();
      });
    }
  }

  window.addEventListener("DOMContentLoaded", () => {
    initNavigation();
    renderQuiz("pretest-container", pretestData, "pre");
    renderQuiz("posttest-container", posttestData, "post");
  });
})();
