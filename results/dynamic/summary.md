| Senaryo | Beklenen | Planlayıcı | Beklenen sonuç (%) | Yeniden planlanan koşu (%) | Yeniden planlama (ms, medyan) | İlk planlama (ms, medyan) | Konum hatası (m) | Yönelim hatası (°) | Min. mesafe (m) | Çarpışma | Beklenmeyen sonuçlar |
|---|---|---|---|---|---|---|---|---|---|---|---|
| parallel_goal_shift | park | Hybrid A\* (kaba→ince) | 95 | 100 | 151 | 163 | 0.025 | 1.14 | 0.10 | 0 | goal_not_reached x1 |
| parallel_goal_shift | park | RRT\* | 75 | 80 | 2846 | 1259 | 0.016 | 0.54 | 0.10 | 0 | initial_plan_failed:max_iterations x4; replan_failed:max_iterations x1 |
| parallel_goal_shift | park | Hybrid A\* | 95 | 100 | 124 | 135 | 0.025 | 1.14 | 0.10 | 0 | goal_not_reached x1 |
| perpendicular_obstacle | park | Hybrid A\* (kaba→ince) | 100 | 95 | 324 | 311 | 0.012 | 0.07 | 0.17 | 0 | – |
| perpendicular_obstacle | park | RRT\* | 100 | 100 | 3508 | 3717 | 0.011 | 0.77 | 0.13 | 0 | – |
| perpendicular_obstacle | park | Hybrid A\* | 100 | 70 | 2322 | 1782 | 0.012 | 0.12 | 0.17 | 0 | – |
| parallel_blocked_slot | dur | Hybrid A\* (kaba→ince) | 100 | 100 | 0 | 64 | – | – | 0.28 | 0 | – |
| parallel_blocked_slot | dur | RRT\* | 100 | 100 | 0 | 2831 | – | – | 0.28 | 0 | – |
| parallel_blocked_slot | dur | Hybrid A\* | 100 | 100 | 0 | 123 | – | – | 0.28 | 0 | – |
