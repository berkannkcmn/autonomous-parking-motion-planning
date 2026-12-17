# CLAUDE.md — Proje rehberi (ekip ve AI asistanları için)

## Proje özeti

**Autonomous Parking with Nonholonomic Motion Planning** (Konu No: 12, Autonomous Driving & Optimal Control). 4 kişilik üniversite ekibi projesi. Teslim: **~18 Aralık 2026**.

Otonom bir araç, park etmiş araçlar ve dar alanlar arasında kendisine ayrılan park boşluğuna çarpışmasız yerleşmelidir. Araç nonholonomiktir: yana kayamaz, minimum dönüş yarıçapı vardır ve ileri–geri manevra gerekebilir. Beklenen çıktılar:

- 2B sanal park alanında başlangıçtan hedef park pozuna çarpışmasız ulaşmanın animasyonu
- Planlanan yolun kinematik bisiklet modeli üzerinde kontrolcüyle gerçekten sürülmesi
- Hybrid A\* (Reeds–Shepp analitik genişlemeli) ve RRT\* (Reeds–Shepp steering) karşılaştırması
- Park geometrisi ve hedef değişiminin etkisi; basit dinamik durum (yeni engel / hedef kayması → yeniden planlama)
- Başarısızlık durumlarının bilimsel analizi
- 3B Gazebo ortamında aynı planlama ve kontrol koduyla, yalnızca aracın LiDAR verisini kullanarak park (sonradan eklendi; sunumun ana kısmı)
- Metrikler: başarı oranı, son konum hatası (m), yönelim hatası (°), vites değişim sayısı, yol uzunluğu, min. engel mesafesi, planlama süresi (ms), RMS takip hatası

## Teknik kararlar (değiştirilmez)

- Python 3.11+ (`requires-python >= 3.11`; 3.11 veya 3.12), saf Python 2B simülatör (Matplotlib animasyon). `src/`, `simulation/` ve `tests/` ROS'a veya Gazebo'ya **bağımlı olmaz**.
- 3B simülasyon: ROS 2 Jazzy + Gazebo Harmonic, yalnızca `ros2/parking_gz/` içinde (PR #22 ile `main`'de). 2B çekirdeği kütüphane olarak kullanır. CARLA kullanılmaz.
- Kütüphaneler: numpy, scipy, matplotlib, shapely, pyyaml, pandas, tqdm, pytest, pillow. Yeni bağımlılık için ekip onayı gerekir.
- Araç: kinematik bisiklet modeli, **arka aks referanslı**. L = 2.7 m, uzunluk 4.5 m, genişlik 1.8 m, arka çıkıntı 0.9 m, maks. direksiyon 35° (R_min ≈ 3.86 m). Tüm parametreler yalnızca `src/vehicle/params.py` içindedir (`DEFAULT_PARAMS`). Sayıları koda gömmeyin.
- Kontrolcü: Pure Pursuit. Path ileri/geri segmentlere bölünür; vites değişiminde araç durur, sonra yön değiştirir. `PurePursuitController(PurePursuitConfig(...)).step(state, ref, dt)`, `reset()`, `is_finished(state, ref)`; varsayılan 0.5 m bakış, manevrada 0.5 m/s, düz kısımlarda 1.5 m/s'ye kadar (`cruise_speed`). **Sürüş sırasında çarpışma** `env.is_collision(state, margin=0.0)` ile (gerçek ayak izi) kontrol edilir; büyütülmüş ayak izi yalnızca planlama içindir.
- Referans implementasyon: PythonRobotics (AtsushiSakai, MIT). Uyarlanan her dosyanın başına kaynak dosya, lisans ve değişiklikler yazılır (stub'larda şablon var). Ayrıca README bölüm 06'daki tabloya eklenir.
- Windows + Linux karışık ekip: dosya yolları için **her zaman `pathlib`** kullanılır; mutlak/kişisel yol yazılmaz (`src/common/utils.py` içindeki `REPO_ROOT`, `SCENARIO_DIR`, `RESULTS_DIR` kullanılır).
- Rastgelelik içeren her şey `seed` parametresi alır (`src/common/utils.set_seed`).
- Güvenlik: Hybrid A\* mesafe cezası **ve** senaryolarda `safety_margin: 0.1` (ayak izi büyütme) birlikte kullanılır (ekip kararı 2026-12-02). `parallel_hard` boşluk oranı 1.3'tür. Deneylerde ana planlayıcı `hybrid_astar_c2f`; planlama süresi `hybrid_astar` için de raporlanır.
- Birimler SI'dır (m, s, rad). **YAML senaryolarında yaw derece** cinsindendir ve yüklenirken radyana çevrilir.

## Ortak arayüz (`src/common/types.py`)

```python
State = tuple[float, float, float]          # (x [m], y [m], yaw [rad])  arka aks
PathPoint = tuple[float, float, float, int] # (x, y, yaw, direction)  +1 ileri, -1 geri
Path = list[PathPoint]

class Planner(Protocol):
    def plan(self, start: State, goal: State, env: "ParkingEnv") -> Path | None: ...

class ParkingEnv:                            # src/environment/parking_env.py
    def is_collision(self, state: State) -> bool: ...   # shapely footprint + workspace bounds
    def min_clearance(self, state: State) -> float: ...

class Controller(Protocol):
    def step(self, state: State, ref: Path, dt: float) -> tuple[float, float]: ...  # (v, steer)
```

`ParkingEnv` ek olarak şunları sunar: `from_scenario(name)`, `footprint(state)`, `is_path_collision_free(path)`, `add_obstacle(polygon)`, `set_goal(state)`, `start`, `goal`, `spot`, `bounds`, `params`.

Planlayıcıların döndürdüğü Path **sık örneklenmiş** (≈0.1 m) olmalı ve başarısızlıkta `None` dönmelidir (istisna fırlatılmaz).

## Klasör yapısı

```
src/common/        types.py (ortak arayüz), utils.py (seed, yollar, wrap_angle)
src/vehicle/       params.py, bicycle_model.py (step), footprint.py      [çalışıyor]
src/environment/   parking_env.py                                          [çalışıyor]
src/visualization/ animator.py (draw_env, animate_path)                    [çalışıyor]
src/planners/      reeds_shepp.py, hybrid_astar.py, coarse_to_fine.py, replanning.py, rrt_star.py [çalışıyor]
src/optimization/  smoothing.py (smooth_path: Reeds–Shepp kısayolları)      [çalışıyor]
src/control/       pure_pursuit.py                                         [çalışıyor]
src/metrics/       metrics.py (RunMetrics, path_length, gear_changes, min_clearance_along, final_errors, rms_tracking_error) [çalışıyor]
simulation/        run_demo.py, scenarios/*.yaml (parallel/perpendicular × easy/medium/hard)
tests/             pytest testleri (pyproject.toml repo kökünü pythonpath'e ekler)
ros2/parking_gz/   ROS 2 + Gazebo paketi: dünya üretimi, LiDAR haritası, sürüş düğümü, trafik, video [çalışıyor]
results/ docs/ assets/ references/ cv/
```

Kod repo kökünden çalıştırılır: `pytest`, `python simulation/run_demo.py --scenario parallel_easy [--planner hybrid_astar|rrt_star]`.

3B (Ubuntu 24.04 veya WSL2): `ros2 launch parking_gz park.launch.py scenario:=random_parallel obstacles:=lidar`. Paketin testleri ayrıdır: `cd ros2/parking_gz && python3 -m pytest test -q`. Ayrıntılar `ros2/parking_gz/README.md`, sonuçlar `docs/gazebo_dogrulama.md`.

## Kurallar

- Kod tanımlayıcıları ve docstring'ler **İngilizce**; README ve `docs/` **Türkçe**.
- `main`'e doğrudan commit yok. Her iş `feature/<konu>` branch'inde yapılır ve PR ile birleşir.
- Ortak arayüz (`src/common/types.py`) ekip onayı olmadan değiştirilmez.
- Her anlamlı adımdan sonra README bölüm 09'daki ilerleme günlüğüne satır eklenmesi önerilir (Tarih | Yapılan çalışma | Mevcut durum / Sorun | Sonraki adım).
- Zaman metrikleri (planlama süresi vb.) **tek bir bilgisayarda** ölçülür.
- Yeni özellik eklerken ilgili pytest testini de ekleyin. PR'dan önce `pytest` geçmelidir.
- Büyük video dosyaları commit edilmez (`.gitignore`). GIF'ler küçük tutulur.

## Görev dağılımı

| Kişi | Üye | Sorumluluk | İlgili dosyalar |
|---|---|---|---|
| **A** | Berkan Kocaman | Reeds–Shepp + Hybrid A\* + dinamik yeniden planlama | `src/planners/reeds_shepp.py`, `src/planners/hybrid_astar.py`, yeniden planlama döngüsü |
| **B** | Muhammed Celil Ayhan | RRT\* + smoothing + sonuç grafikleri ve karşılaştırma analizi | `src/planners/rrt_star.py`, `src/optimization/smoothing.py`, `results/` grafikleri |
| **C** | Umut Çalışkan | Simülasyon/ortam/araç modeli + Pure Pursuit + `run_experiments.py` | `src/environment/`, `src/vehicle/`, `src/control/pure_pursuit.py`, `simulation/run_experiments.py` |
| **D** | Hasan Emre Kartal | Metrikler + başarısızlık analizi + README/demo videosu; C'nin yükünü hafifletir | `src/metrics/`, `simulation/failure_analysis.py`, `docs/`, `README.md`, `assets/` |

RRT\* Reeds–Shepp'e bağımlıdır. Reeds–Shepp API'si (`src/planners/reeds_shepp.py`, tamamlandı):

- `reeds_shepp_length(start, goal, max_curvature) -> float`: en kısa RS uzunluğu (m), örnekleme yapmaz, hızlıdır (heuristic / RRT\* maliyeti).
- `reeds_shepp_path(start, goal, max_curvature, step_size=0.1) -> Path | None`: en kısa yol, örneklenmiş (RRT\* steer).
- `all_reeds_shepp_paths(...) -> list[RSPath]`: tüm adaylar, kısadan uzuna sıralı. `sample_rs_path(rs, start, max_curvature, step_size)` ile `Path`'e çevrilir.
- `first_collision_free_path(start, goal, env, max_curvature)`: çarpışmasız ilk aday (analitik genişleme).

Hybrid A\* (`src/planners/hybrid_astar.py`, tamamlandı): `HybridAStarPlanner(config=HybridAStarConfig(...)).plan(start, goal, env)`. Çağrıdan sonra `planner.last_stats` (`PlanStats`: success, expansions, time_ms, cost, failure_reason) okunabilir; RRT\* de aynı alanları sunmalı ki metrikler ortak toplansın. `reverse_path(path)` bir yolu ters çevirir (yönleri de çevirir). Varsayılan olarak yumuşak bir engel mesafesi cezası açıktır (`clearance_cost=20`, `clearance_safe_dist=0.3`); `clearance_cost=0` ile kapatılır. Planlama, aracın en büyük eğriliğinin %95'iyle yapılır (`curvature_scale=0.95`); kontrolcüye düzeltme payı kalır.

RRT\* (`src/planners/rrt_star.py`, tamamlandı): `RRTStarPlanner(RRTStarConfig(...), seed=s).plan(start, goal, env)`, `last_stats` Hybrid A\* ile aynı `PlanStats` (`expansions` = iterasyon). Varsayılan: hedeften büyüyen ağaç, 3000 iterasyon / 10 s, `curvature_scale=0.9` (takip edilebilirlik için). Rastgele olduğundan metrikler seed başına toplanır.

Kaba → ince (`src/planners/coarse_to_fine.py`, tamamlandı): `CoarseToFinePlanner(CoarseToFineConfig(fine=HybridAStarConfig(...)))`, `PLANNERS["hybrid_astar_c2f"]`. Önce 0.5 m primitive (≤ 3 s), başarısızsa veya kaba yolun en küçük mesafesi < 0.15 m ise ince arama. `last_stats` iki aşamayı toplar, `last_stage` hangi aşamanın sonucu verdiğini söyler.

Dinamik yeniden planlama (`src/planners/replanning.py`, tamamlandı): `ReplanningExecutor(planner, controller=None, config=ExecutorConfig()).run(env, events)` → `ExecutionResult`. Senaryolar `simulation/scenarios/dynamic/*.yaml` (`events:` bölümü), yükleme `load_dynamic_scenario("dynamic/<ad>")`. Olay zamanı **sürüş zamanıdır** (planlama beklemesi hariç). Kontrolcü verilirse her yeni referansta `controller.reset()` çağrılır (varsa) ve her adımda `controller.step(state, ref, dt)` kullanılır. `env`, olaylar tarafından değiştirilir; her koşu için senaryoyu yeniden yükleyin.

Deneyler: `python simulation/run_experiments.py [--seeds N] [--planners ...] [--scenarios ...] [--no-smooth] [--summarize-only]` → `results/experiments/` (`runs.csv`, `summary.csv/md`, `meta.json`). Rastgele başlangıç: `scenario_builder.random_start(env, rng)`. Başarı: plan + gerçek ayak iziyle çarpışmasız takip + son poz 0.1 m / 3°.

Başarısızlık analizi: `python simulation/failure_analysis.py {gap-sweep|aisle-sweep|obstacle-map|ablation|resolution|plot|all} [--planner rrt_star] [--margin 0.1]`. Çıktılar `results/failure_analysis/`, yorum `docs/basarisizlik_analizi.md`. Parametrik senaryolar: `src/environment/scenario_builder.py` (`parallel_scenario(gap_ratio)`, `perpendicular_scenario(stall_ratio, aisle_width)`). Süre karşılaştırmalarında tek ölçüm değil medyan kullanın (`--repeats`).

`ParkingEnv` ek metotları: `point_clearance(xs, ys)` (vektörel nokta–engel mesafesi). `is_collision` içinde kesin sonucu değiştirmeyen hızlı bir ön kontrol var (mesafe ızgarası + 4 daire); `add_obstacle` ızgarayı geçersiz kılar.
- `max_curvature` her zaman `params.max_curvature`'dan alınır. RS fonksiyonları engelleri **kontrol etmez**.

## Takvim

- **1. hafta (30 Kas – 6 Ara):** altyapı + planlayıcıların çalışması; **6 Ara birleştirme**.
- **2. hafta (7 – 13 Ara):** kontrolcü + deneyler (2 park tipi × 3 zorluk × 2 planlayıcı × 20 rastgele başlangıç).
- **3. hafta (14 – 18 Ara):** başarısızlık analizi + README + demo.
