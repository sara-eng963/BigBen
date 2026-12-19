# References

- **Senior project (followed and cited, Project Description section 10):** MCT411 Fall 2025, Team 14, "Furuta Pendulum - Hybrid Control System", Ain Shams University (repository `Furuta-Pendulum`). BigBen follows its architecture: energy-based swing-up, hand-over to a state-feedback controller at |theta1| <= 15 deg and |dtheta1| <= 7 rad/s, Stateflow supervisor with a Recovery state, ESP32 + H-bridge + two encoders. Link: https://github.com/<senior-team-organisation>/furuta-pendulum (fill in the exact URL before submission).
- K. J. Astrom and K. Furuta, "Swinging up a pendulum by energy control", Automatica 36(2), 2000.
- B. Yao, "Modeling of Rotary Inverted Pendulum", 2022 (cited by the senior project).
- MathWorks documentation used: Stateflow (charts and the Stateflow API), Simscape Multibody, `lqr`, `place`, `serialport`, Embedded Coder / MATLAB Support Package for Arduino Hardware (ESP32), `hgtransform` / `stlread` for the 3-D twin.
- MathWorks File Exchange, "Furuta pendulum": https://www.mathworks.com/matlabcentral/fileexchange/23490-furuta-pendulum
- Course documents: Project Description F26, Grading Rubric (MCT411 / MCT413s / MCT414, Fall 2026).
