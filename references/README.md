# Araştırma Kaynakları ve Referanslar

Projede kullanılan temel kaynaklar. PDF'leri buraya koymadan önce telif durumunu kontrol edin; mümkünse yalnızca bağlantı verin.

| # | Kaynak | Konu | Projede nerede kullanılıyor |
|---|---|---|---|
| 1 | Dolgov, D., Thrun, S., Montemerlo, M., & Diebel, J. (2010). *Path planning for autonomous vehicles in unknown semi-structured environments.* IJRR, 29(5), 485–501. | Hybrid A\*, smoothing | `src/planners/hybrid_astar.py`, `src/optimization/smoothing.py` |
| 2 | Reeds, J. A., & Shepp, L. A. (1990). *Optimal paths for a car that goes both forwards and backwards.* Pacific J. Math., 145(2), 367–393. | Reeds–Shepp eğrileri | `src/planners/reeds_shepp.py` |
| 3 | Karaman, S., & Frazzoli, E. (2011). *Sampling-based algorithms for optimal motion planning.* IJRR, 30(7), 846–894. | RRT\* | `src/planners/rrt_star.py` |
| 4 | Paden, B., Čáp, M., Yong, S. Z., Yershov, D., & Frazzoli, E. (2016). *A survey of motion planning and control techniques for self-driving urban vehicles.* IEEE T-IV, 1(1), 33–55. | Genel bakış | README bölüm 03–04 |
| 5 | Zhang, X., Liniger, A., & Borrelli, F. (2021). *Optimization-based collision avoidance.* IEEE TCST, 29(3), 972–983 (arXiv:1711.03449); Zhang, Liniger, Sakai & Borrelli (2018), *Autonomous parking using optimization-based collision avoidance*, IEEE CDC. | OBCA | Alternatif yöntem tartışması |
| 6 | LaValle, S. M. (2006). *Planning Algorithms.* Cambridge University Press. http://lavalle.pl/planning/ | C-space, nonholonomik planlama, RRT | Teorik arka plan |
| 7 | Snider, J. M. (2009). *Automatic steering methods for autonomous automobile path tracking.* CMU-RI-TR-09-08. | Pure Pursuit, Stanley | `src/control/pure_pursuit.py` |
| 8 | Sakai, A. et al. *PythonRobotics.* https://github.com/AtsushiSakai/PythonRobotics (MIT), arXiv:1808.10703. | Referans implementasyon | Uyarlanan dosyalar (başlık notlarıyla) |

## Okuma notları

TODO: Her üye okuduğu kaynak için 3–5 maddelik not ekler (ana fikir, projeye etkisi, sınırlamalar).
