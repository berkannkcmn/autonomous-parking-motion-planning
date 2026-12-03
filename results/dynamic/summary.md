| Senaryo | Beklenen | Planlayıcı | Beklenen sonuç (%) | Yeniden planlanan koşu (%) | Yeniden planlama (ms, medyan) | İlk planlama (ms, medyan) | Konum hatası (m) | Yönelim hatası (°) | Min. mesafe (m) | Çarpışma | Beklenmeyen sonuçlar |
|---|---|---|---|---|---|---|---|---|---|---|---|
| parallel_goal_shift | park | Hybrid A\* (kaba→ince) | 95 | 100 | 277 | 323 | 0.025 | 1.14 | 0.10 | 0 | goal_not_reached x1 |
| parallel_goal_shift | park | RRT\* | 75 | 80 | 4386 | 1717 | 0.014 | 0.54 | 0.12 | 0 | initial_plan_failed:max_iterations x4; replan_failed:max_iterations x1 |
| parallel_goal_shift | park | Hybrid A\* | 95 | 100 | 232 | 270 | 0.025 | 1.14 | 0.10 | 0 | goal_not_reached x1 |
| perpendicular_obstacle | park | Hybrid A\* (kaba→ince) | 100 | 95 | 436 | 399 | 0.012 | 0.07 | 0.17 | 0 | – |
| perpendicular_obstacle | park | RRT\* | 100 | 90 | 6800 | 7002 | 0.014 | 0.56 | 0.10 | 0 | – |
| perpendicular_obstacle | park | Hybrid A\* | 100 | 70 | 4652 | 3339 | 0.012 | 0.12 | 0.17 | 0 | – |
| parallel_blocked_slot | dur | Hybrid A\* (kaba→ince) | 100 | 100 | 0 | 80 | – | – | 0.28 | 0 | – |
| parallel_blocked_slot | dur | RRT\* | 100 | 100 | 0 | 5709 | – | – | 0.28 | 0 | – |
| parallel_blocked_slot | dur | Hybrid A\* | 100 | 100 | 0 | 246 | – | – | 0.28 | 0 | – |
