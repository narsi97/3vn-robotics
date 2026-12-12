# The same move: mock and gz

- mock: 2026-12-11 21:37:07, 632 samples, controller result 0 Goal successfully reached!
- gz: 2026-12-11 21:36:01, 626 samples, controller result 0 Goal successfully reached!
- compared from 0 to 12.0 s of the move

Tracking error is measured minus commanded, within one recording. Lag is the time shift that best lines the measurement up with the command. Apart is how far the two measured motions were from each other.

| joint | mock RMS | mock worst | mock lag | gz RMS | gz worst | gz lag | apart RMS | apart worst |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| shoulder_pan | 0.03° | 0.12° | 0 ms | 1.68° | 2.39° | 178 ms | 1.70° | 2.50° |
| shoulder_lift | 0.01° | 0.03° | 0 ms | 0.38° | 0.54° | 180 ms | 0.38° | 0.56° |
| elbow_flex | 0.01° | 0.04° | 0 ms | 0.47° | 0.67° | 180 ms | 0.48° | 0.71° |
| wrist_flex | 0.02° | 0.09° | 0 ms | 1.31° | 1.86° | 178 ms | 1.32° | 1.94° |
| wrist_roll | 0.02° | 0.09° | 0 ms | 1.14° | 1.62° | 180 ms | 1.15° | 1.69° |

The two arms were never more than 2.5° apart on any joint.
