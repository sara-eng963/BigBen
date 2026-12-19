BigBen: new motor coupled experiments, 19 December 2026

Six estimation runs: +/-3, +/-5, +/-10 V.
Two suggested independent validation runs: +/-7 V (do not tune on them).
All experiments have 701 samples, nominal 200 Hz, 0.1 s initial rest, 0.4 s commanded voltage, and 3 s coast.
CSV units: s, commanded V, rad, rad/s, rad, rad/s.
Arm position increments are consistent with 1500 counts/rev; pendulum 2400 counts/rev.
Confirm the new arm calibration physically; the data alone verifies the logger conversion, not actual CPR.
Pendulum position and velocity signs are reversed once relative to raw logs to match the previous BigBen mathematical model (hanging zero). Do not reverse them again.
No smoothing, resampling, or time shifting: raw sample times and arm measurements are preserved.
Raw terminal logs are included. All report zero invalid transitions and complete status.
Old motor parameters and old motor experiments should not be used as if measured from the new motor.
