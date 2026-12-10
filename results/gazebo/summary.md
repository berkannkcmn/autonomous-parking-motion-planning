| Senaryo | Planlayıcı | Ortam | Başarı (%) | Konum hatası (m) | Yönelim hatası (°) | Vites değişimi | Min. mesafe (m) | Planlama (ms) | Sürüş (s) | Başarısızlıklar |
|---|---|---|---|---|---|---|---|---|---|---|
| parallel_easy | Hybrid A\* (kaba→ince) | 2D (kinematik) | 100 | 0.007 | 0.20 | 1.2 | 0.20 | 38 | 21.2 |  |
| parallel_easy | Hybrid A\* (kaba→ince) | Gazebo, Seviye 1 | 100 | 0.006 | 0.15 | 1.2 | 0.20 | 75 | 21.1 |  |
| parallel_easy | Hybrid A\* (kaba→ince) | Gazebo, LiDAR | 100 | 0.007 | 0.14 | 1.2 | 0.20 | 203 | 21.5 |  |
| parallel_easy | RRT\* | 2D (kinematik) | 100 | 0.012 | 0.30 | 1.4 | 0.19 | 2538 | 21.3 |  |
| parallel_easy | RRT\* | Gazebo, Seviye 1 | 100 | 0.009 | 0.05 | 1.4 | 0.19 | 2950 | 23.7 |  |
| parallel_easy | RRT\* | Gazebo, LiDAR | 100 | 0.007 | 0.02 | 1.6 | 0.19 | 5797 | 30.0 |  |
| parallel_medium | Hybrid A\* (kaba→ince) | 2D (kinematik) | 100 | 0.008 | 0.35 | 1.6 | 0.19 | 171 | 21.8 |  |
| parallel_medium | Hybrid A\* (kaba→ince) | Gazebo, Seviye 1 | 100 | 0.014 | 0.27 | 1.6 | 0.18 | 203 | 21.8 |  |
| parallel_medium | Hybrid A\* (kaba→ince) | Gazebo, LiDAR | 100 | 0.011 | 0.23 | 1.8 | 0.18 | 153 | 22.9 |  |
| parallel_medium | RRT\* | 2D (kinematik) | 100 | 0.013 | 0.28 | 1.8 | 0.19 | 1281 | 22.3 |  |
| parallel_medium | RRT\* | Gazebo, Seviye 1 | 100 | 0.009 | 0.03 | 1.8 | 0.19 | 1530 | 24.0 |  |
| parallel_medium | RRT\* | Gazebo, LiDAR | 100 | 0.011 | 0.05 | 2.0 | 0.18 | 5173 | 29.0 |  |
| parallel_hard | Hybrid A\* (kaba→ince) | 2D (kinematik) | 100 | 0.006 | 0.19 | 3.6 | 0.13 | 148 | 25.9 |  |
| parallel_hard | Hybrid A\* (kaba→ince) | Gazebo, Seviye 1 | 100 | 0.017 | 0.07 | 3.6 | 0.13 | 209 | 25.7 |  |
| parallel_hard | Hybrid A\* (kaba→ince) | Gazebo, LiDAR | 100 | 0.015 | 0.31 | 5.8 | 0.14 | 1235 | 35.5 |  |
| parallel_hard | RRT\* | 2D (kinematik) | 60 | 0.009 | 0.45 | 4.7 | 0.14 | 457 | 27.8 | no_path:max_iterations x2 |
| parallel_hard | RRT\* | Gazebo, Seviye 1 | 60 | 0.010 | 0.14 | 4.7 | 0.14 | 2319 | 29.1 | no_path x2 |
| parallel_hard | RRT\* | Gazebo, LiDAR | 20 | 0.003 | 0.24 | 6.0 | 0.16 | 26210 | 38.3 | no_path x4 |
| perpendicular_easy | Hybrid A\* (kaba→ince) | 2D (kinematik) | 100 | 0.001 | 0.04 | 1.0 | 0.25 | 212 | 34.7 |  |
| perpendicular_easy | Hybrid A\* (kaba→ince) | Gazebo, Seviye 1 | 100 | 0.007 | 0.03 | 1.0 | 0.25 | 437 | 34.8 |  |
| perpendicular_easy | Hybrid A\* (kaba→ince) | Gazebo, LiDAR | 100 | 0.008 | 0.04 | 1.0 | 0.23 | 860 | 35.3 |  |
| perpendicular_easy | RRT\* | 2D (kinematik) | 100 | 0.014 | 0.44 | 1.0 | 0.22 | 3095 | 40.2 |  |
| perpendicular_easy | RRT\* | Gazebo, Seviye 1 | 100 | 0.009 | 0.32 | 1.0 | 0.24 | 3747 | 43.6 |  |
| perpendicular_easy | RRT\* | Gazebo, LiDAR | 100 | 0.007 | 0.31 | 1.0 | 0.14 | 17889 | 60.8 |  |
| perpendicular_medium | Hybrid A\* (kaba→ince) | 2D (kinematik) | 100 | 0.002 | 0.05 | 1.0 | 0.25 | 224 | 33.4 |  |
| perpendicular_medium | Hybrid A\* (kaba→ince) | Gazebo, Seviye 1 | 100 | 0.008 | 0.04 | 1.0 | 0.23 | 429 | 33.5 |  |
| perpendicular_medium | Hybrid A\* (kaba→ince) | Gazebo, LiDAR | 100 | 0.006 | 0.03 | 1.0 | 0.17 | 711 | 34.1 |  |
| perpendicular_medium | RRT\* | 2D (kinematik) | 100 | 0.011 | 0.45 | 1.2 | 0.21 | 2593 | 42.0 |  |
| perpendicular_medium | RRT\* | Gazebo, Seviye 1 | 100 | 0.010 | 0.44 | 1.2 | 0.22 | 3341 | 45.2 |  |
| perpendicular_medium | RRT\* | Gazebo, LiDAR | 100 | 0.012 | 0.37 | 1.4 | 0.20 | 11033 | 51.6 |  |
| perpendicular_hard | Hybrid A\* (kaba→ince) | 2D (kinematik) | 100 | 0.018 | 0.03 | 1.0 | 0.18 | 191 | 32.6 |  |
| perpendicular_hard | Hybrid A\* (kaba→ince) | Gazebo, Seviye 1 | 100 | 0.007 | 0.01 | 1.0 | 0.18 | 388 | 32.8 |  |
| perpendicular_hard | Hybrid A\* (kaba→ince) | Gazebo, LiDAR | 100 | 0.012 | 0.03 | 1.0 | 0.17 | 818 | 34.2 |  |
| perpendicular_hard | RRT\* | 2D (kinematik) | 100 | 0.015 | 0.40 | 2.0 | 0.17 | 2077 | 43.4 |  |
| perpendicular_hard | RRT\* | Gazebo, Seviye 1 | 100 | 0.013 | 0.35 | 2.0 | 0.16 | 2512 | 45.7 |  |
| perpendicular_hard | RRT\* | Gazebo, LiDAR | 100 | 0.014 | 0.30 | 1.8 | 0.19 | 5304 | 45.0 |  |
