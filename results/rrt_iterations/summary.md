### Boşluk oranı (yalnız planlama, 0.1 m pay)

| İterasyon sınırı | Boşluk oranı | Yol bulundu (%) | Planlama süresi (ms, medyan, başarılı) | Başarısızlık nedenleri |
|---|---|---|---|---|
| 3000 | 1.275 | 60 | 1974 | max_iterations x4 |
| 3000 | 1.300 | 70 | 1980 | max_iterations x3 |
| 3000 | 1.325 | 60 | 3647 | max_iterations x4 |
| 3000 | 1.350 | 70 | 3996 | max_iterations x3 |
| 3000 | 1.375 | 90 | 3873 | max_iterations x1 |
| 10000 | 1.275 | 70 | 4550 | max_iterations x3 |
| 10000 | 1.300 | 70 | 10004 | max_iterations x3 |
| 10000 | 1.325 | 80 | 10005 | max_iterations x2 |
| 10000 | 1.350 | 100 | 8777 | – |
| 10000 | 1.375 | 100 | 10005 | – |

### parallel_goal_shift (kapalı döngü, yeniden planlama)

| İterasyon sınırı | Park etti (%) | İlk planlama (ms, medyan) | Yeniden planlama (ms, medyan) | Beklenmeyen sonuçlar |
|---|---|---|---|---|
| 3000 | 75 | 1877 | 4692 | initial_plan_failed:max_iterations x4; replan_failed:max_iterations x1 |
| 10000 | 80 | 7712 | 10016 | initial_plan_failed:max_iterations x2; replan_failed:max_iterations x1; goal_not_reached x1 |
