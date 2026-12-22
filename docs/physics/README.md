# RC Cessna · Numerical regression

RC Cessna demo controller, flat runway at 489.4 m MSL, zero wind, 60 s. The candidate integrates at 500 Hz and exchanges controls at 250 Hz. The flight trace is compared at 10 Hz from brake release through climb and orbit. Thresholds below are regression budgets for the software.

The frozen 1000 Hz reference comes from [`f172f00`](https://github.com/Xovium-Tech/xovium-sim/commit/f172f00be70c257d5bec8b3c192928e0f9afe659). The comparison measures discretization and model changes. No aircraft measurements were used.

## Bench conditions

- Lift and drag use the unstalled polar at 16 m/s, 1.2 kg/m³, 0.45 m² and −10° to +12° in 1° steps. Thrust is the full-minus-idle axial force from 0 to 45 m/s in 1 m/s steps.
- Servo and motor responses use a 0.733 step for 1 s. The references integrate a rate limit of 8 or 4 per second followed by exponential settling with time constants of 40 or 80 ms.
- Gear support uses the sum of three wheel compressions at 1750 N/m against the static weight of 1.67000006 kg at 9.80665 m/s² from 1 to 2 s. The aircraft is disarmed.

## Residuals

Errors are simulated minus reference values. Each reference sample has equal weight. Bias is the signed mean. Peak is the largest absolute error. RMSE is the square root of the mean squared error.

![Residuals with independent units and scales](residuals.svg)

| Channel | Unit | Samples | RMSE | Bias | Peak | RMSE / peak limits | Result |
|:--|:--|--:|--:|--:|--:|--:|:--|
| n | m | 601 | 1.7158e-05 | -8.0311e-06 | 3.5003e-05 | 0.0001 / 0.0005 | PASS |
| e | m | 601 | 1.5278e-05 | -1.6017e-06 | 2.8811e-05 | 0.0001 / 0.0005 | PASS |
| agl_m | m | 601 | 1.9949e-06 | 1.1428e-06 | 6.8967e-06 | 0.0001 / 0.0005 | PASS |
| tas_mps | m/s | 601 | 1.0457e-06 | -3.1667e-09 | 7.1671e-06 | 3e-05 / 0.0002 | PASS |
| vn | m/s | 601 | 2.5312e-06 | -2.9157e-07 | 7.905e-06 | 3e-05 / 0.0002 | PASS |
| ve | m/s | 601 | 2.2405e-06 | 3.0396e-07 | 3.7069e-06 | 3e-05 / 0.0002 | PASS |
| vd | m/s | 601 | 2.9752e-06 | -2.0115e-08 | 4.9151e-05 | 3e-05 / 0.0002 | PASS |
| p | rad/s | 601 | 1.0321e-07 | -1.8577e-10 | 1.4499e-06 | 3e-05 / 0.0002 | PASS |
| q | rad/s | 601 | 3.7584e-06 | 9.598e-09 | 7.3426e-05 | 3e-05 / 0.0002 | PASS |
| r | rad/s | 601 | 1.7577e-08 | 3.8945e-09 | 1.5123e-07 | 3e-05 / 0.0002 | PASS |
| lift | N | 23 | 1.4598e-14 | -3.3844e-15 | 4.2633e-14 | 1e-10 / 1e-09 | PASS |
| drag | N | 23 | 1.6694e-15 | -7.9164e-16 | 5.3291e-15 | 1e-10 / 1e-09 | PASS |
| thrust | N | 46 | 2.2741e-16 | -2.1722e-17 | 8.8818e-16 | 1e-10 / 1e-09 | PASS |
| servo | 1 | 250 | 2.0824e-06 | 5.8925e-07 | 1.4019e-05 | 5e-06 / 3e-05 | PASS |
| motor | 1 | 250 | 3.1669e-07 | 1.2669e-07 | 1.5447e-06 | 1e-06 / 5e-06 | PASS |
| gear | N | 251 | 0.00016253 | 7.8654e-07 | 0.00052255 | 0.0005 / 0.001 | PASS |

[Full precision results](metrics.json)
