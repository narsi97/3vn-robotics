# The same move: mock and fake-arm

- mock: 2026-12-11 21:37:07, 632 samples, controller result 0 Goal successfully reached!
- fake-arm: 2026-12-11 21:38:20, 628 samples, controller result 0 Goal successfully reached!
- compared from 0 to 12.1 s of the move

Tracking error is measured minus commanded, within one recording. Lag is the time shift that best lines the measurement up with the command. Apart is how far the two measured motions were from each other.

| joint | mock RMS | mock worst | mock lag | fake-arm RMS | fake-arm worst | fake-arm lag | apart RMS | apart worst |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| shoulder_pan | 0.03° | 0.12° | 0 ms | 0.42° | 0.81° | 44 ms | 0.43° | 0.79° |
| shoulder_lift | 0.01° | 0.03° | 0 ms | 1.06° | 1.24° | 44 ms | 1.06° | 1.25° |
| elbow_flex | 0.01° | 0.04° | 0 ms | 0.89° | 1.19° | 44 ms | 0.89° | 1.19° |
| wrist_flex | 0.02° | 0.09° | 0 ms | 0.32° | 0.59° | 44 ms | 0.34° | 0.60° |
| wrist_roll | 0.02° | 0.09° | 0 ms | 0.27° | 0.56° | 42 ms | 0.29° | 0.52° |

The two arms were never more than 1.2° apart on any joint.
