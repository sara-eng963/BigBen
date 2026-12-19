BigBen coupled experiments (12 V supply, 200 Hz, 0.4 s powered interval).
Import CSVs from estimation/ and validation/ only. These use the mathematical model coordinate convention: both pendulum angle and velocity signs reversed from raw encoder measurements. Hanging position remains zero; model internally uses pi. Arm sign, time and voltage unchanged, no filtering.
raw/ preserves both original encoder signs. The -5 V travel limit was reached during coast; its full powered interval is present. The cutoff cannot stop inertial coasting. The pendulum may still be moving at the recording end; do not assume it is stationary.
Use +/-3 V and +/-5 V for estimation, +/-4 V for independent validation.
+3 V: 701 samples, complete
-3 V: 701 samples, complete
+5 V: 701 samples, complete
-5 V: 701 samples, travel_limit
+4 V: 701 samples, complete
-4 V: 701 samples, complete
