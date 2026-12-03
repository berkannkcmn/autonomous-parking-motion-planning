| Senaryo | Beklenen | Planlayıcı | Beklenen sonuç (%) | Yeniden planlanan koşu (%) | Yeniden planlama (ms, medyan) | İlk planlama (ms, medyan) | Konum hatası (m) | Yönelim hatası (°) | Min. mesafe (m) | Çarpışma | Beklenmeyen sonuçlar |
|---|---|---|---|---|---|---|---|---|---|---|---|
| parallel_goal_shift | park | Hybrid A\* (kaba→ince) | 100 | 100 | 139 | 151 | 0.024 | 1.11 | 0.10 | 0 | – |
| parallel_goal_shift | park | RRT\* | 75 | 80 | 2094 | 764 | 0.014 | 0.47 | 0.10 | 0 | initial_plan_failed:max_iterations x4; replan_failed:max_iterations x1 |
| parallel_goal_shift | park | Hybrid A\* | 100 | 100 | 116 | 127 | 0.024 | 1.10 | 0.10 | 0 | – |
| perpendicular_obstacle | park | Hybrid A\* (kaba→ince) | 100 | 95 | 303 | 290 | 0.012 | 0.07 | 0.17 | 0 | – |
| perpendicular_obstacle | park | RRT\* | 100 | 100 | 3250 | 3363 | 0.011 | 0.77 | 0.13 | 0 | – |
| perpendicular_obstacle | park | Hybrid A\* | 100 | 70 | 2185 | 1658 | 0.012 | 0.12 | 0.17 | 0 | – |
| parallel_blocked_slot | dur | Hybrid A\* (kaba→ince) | 100 | 100 | 0 | 60 | – | – | 0.28 | 0 | – |
| parallel_blocked_slot | dur | RRT\* | 100 | 100 | 0 | 2646 | – | – | 0.28 | 0 | – |
| parallel_blocked_slot | dur | Hybrid A\* | 100 | 100 | 0 | 120 | – | – | 0.28 | 0 | – |
