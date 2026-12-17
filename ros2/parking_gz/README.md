# parking_gz — Gazebo Harmonic / ROS 2 Jazzy ön yüzü

![Paralel park, yalnızca LiDAR haritasıyla (4× hızlı)](media/paralel_park_lidar.gif)

*Üstte Gazebo sahnesi, altta aracın gözünden LiDAR haritası (gri bilinmiyor, beyaz boş, siyah engel; yeşil plan,
sarı hedef). Sonuçlar: [`docs/gazebo_dogrulama.md`](../../docs/gazebo_dogrulama.md).*

`autonomous-parking-motion-planning` reposundaki planlayıcıları ve Pure Pursuit kontrolcüsünü
Gazebo'da fizik motoruyla sürülen bir Ackermann araç üzerinde çalıştırır. Repodaki 2D kod
kütüphane olarak kullanılır (repo yolu: `$PARKING_REPO`, yoksa bu paketin içinde durduğu repo, yoksa
`~/autonomous-parking-motion-planning`). Bu çalışma sırasında 2D kodda iki varsayılan değişti: Hybrid A\*
eğrilik payı (`curvature_scale` 0.95) ve Pure Pursuit'in düz kısımlardaki hızı (`cruise_speed` 1.5 m/s).

> **Durum:** PR #22 ile `main`'e birleştirildi (Aralık 2026). Son sürüm, yalnızca LiDAR ile 36 rastgele
> ortamın 35'inde çarpışmasız park etti. Repodaki `pytest` bu klasörü toplamaz (`testpaths = tests`);
> bu paketin testleri `ros2/parking_gz/test/`.

## Kurulum (Ubuntu 24.04 veya Windows'ta WSL2)

```bash
# WSL (Windows PowerShell):  wsl --install -d Ubuntu-24.04   → sonra Ubuntu terminalinde:
git clone https://github.com/berkannkcmn/autonomous-parking-motion-planning.git
cd autonomous-parking-motion-planning
sudo bash ros2/parking_gz/setup_ubuntu.sh      # ROS 2 Jazzy + Gazebo + paket + Fuel modelleri (~4 GB, 10–20 dk)
# yeni bir terminal (araç yalnızca kendi LiDAR haritasını kullanır):
ros2 launch parking_gz park.launch.py scenario:=random obstacles:=lidar
```

`setup_ubuntu.sh`: ROS 2 Jazzy ve Gazebo Harmonic'i kurar, WSL'de OpenGL'i ekran kartına yönlendirir
(`/etc/profile.d/wsl-gpu.sh`), paketi `~/ros2_ws/src`'ye bağlayıp derler ve
`build_vehicles --download` ile Fuel modellerini indirip araç kütüphanesini kurar (`assets/vehicles/`,
git'e girmez). Testler: `cd ros2/parking_gz && python3 -m pytest test -q`.

## LiDAR ve biriken harita

Ego aracın tavanında 32 kanallı, 360° LiDAR var (`common.LidarSpec`: 1.9 m yükseklik, dikey −30°…+10°,
720 yatay örnek, 30 m, 10 Hz, σ = 2 cm gürültü; −30° sayesinde 1 m yandaki 1.5 m'lik aracın gövdesi de
görülür). `lidar_mapper` düğümü (`lidar:=true`, varsayılan) her taramayı:
- aracın kendi gövdesine çarpan noktalardan ayıklar, odometri + montaj konumuyla haritaya taşır,
- yüksekliğe göre ayırır: zemin (< 0.25 m), araç bandı (0.25–2 m, engel), yüksek (> 2 m: ağaç tepesi, bina),
- **2D doluluk haritası** (log-odds, 0.1 m): araç bandındaki noktalar "dolu". Boş alan **sanal 2D
  taramadan** gelir: her yatay yön için yalnızca o yöndeki en yakın araç-yüksekliği noktasına kadar
  (en fazla görülen en uzak zemin noktasına kadar) "boş"; engelin arkasında/altında görülen zemin boşluk
  kanıtı sayılmaz; aracın ~2.9 m yakınındaki halka (en alçak ışın bile 0.25 m'nin üstünde) o anki
  konumdan temizlenmez. Araç bandında ≥ 2 kez nokta görülen hücre bir daha boşaltılmaz (2.5D kuralı),
- **3D harita**: bütün noktalar 0.15 m voksellerde birikir.

RViz: canlı tarama, biriken 3D harita (yüksekliğe göre renkli), doluluk haritası. Her 5 s'de ve kapanışta
`~/parking_gz_results/maps/<senaryo>_<zaman>/` altına `map.png` (doluluk + 3D üstten görünüş; gerçek
engeller kırmızı, bütün çarpışan şeyler turuncu, **engel üstünde yanlışlıkla boş** hücreler pembe),
`grid.npz`, `map3d.ply` (MeshLab / CloudCompare) ve `metrics.json` yazılır. Değerlendirmede gerçek engel =
dünya dosyasındaki bütün çarpışma şekilleri (araçlar, duvar, çit, bordür, direk); yalnızca değerlendirmede
kullanılır.

**Neden sanal tarama:** ilk sürüm her ışını kendi yüksekliğine göre "boş" sayıyordu. LiDAR, yerden
yüksekliği 30–50 cm olan SUV/pickup'ların altından zemini görüyor; o ışınlar araç gövdesinin altındaki
hücreleri boşaltıyordu (2D harita "altı boş, üstü dolu"yu temsil edemez). Aynı sürüşte yan yana
koşturulan üç haritalayıcı (engel üstünde yanlış boş hücre sayısı):

| sahne | ışın yüksekliği (ilk) | + 2.5D kuralı | sanal tarama (varsayılan) | kapsama ilk → son |
|---|---|---|---|---|
| parallel_hard | 172 | 135 | **19** | %90 → %89 |
| perpendicular_hard | 363 | 298 | **45** | %97 → %95 |
| rastgele açılı (503) | 490 | 411 | **59** | %72 → %69 |
| rastgele dik (505, 18 araç) | 4503 | 3778 | **111** | %66 → %56 |

Kesinlik her yerde 1.0, araçların hepsi algılandı. Işın yükseklik eşiği (0.3 / 0.45 / 0.6 m) neredeyse
etkisizdi (%1–5). Kapsamanın düşmesi bilinçli: emin olunmayan yer "bilinmiyor" kalır. Performans:
RTF 1.0; 1280×720 kamera 103–107 fps (LiDAR'sız 110–118); tarama başına ~10 ms.

### LiDAR haritasıyla planlama (Seviye 2, `obstacles:=lidar`)

```bash
ros2 launch parking_gz park.launch.py scenario:=parallel_hard obstacles:=lidar            # bilinmeyen = boş
ros2 launch parking_gz park.launch.py scenario:=parallel_hard obstacles:=lidar unknown_policy:=obstacle
```

Planlayıcı yalnızca aracın gördüğünü bilir: `lidar_obstacles.py` doluluk haritasını (0.2 s'de bir) çokgenlere
çevirir; dolu hücreler engel, bilinmeyen hücreler `unknown_policy`'ye göre boş (iyimser, varsayılan) ya da
engel (temkinli; aracın 3 m çevresi hariç). Harita değişip kalan yol kapanırsa araç durur ve yeniden planlar.
**Acil durdurma katmanı:** her kontrol adımında canlı taramadaki araç-yüksekliği noktaları planlanan yolun
önümüzdeki 1.2 m'si ile karşılaştırılır; nokta varsa araç hemen durur, harita güncellenince yeniden planlar
(haritanın birkaç yüz ms gecikmesinden bağımsız). Çarpışma ve sonuç **her zaman gerçek dünyaya** göre
değerlendirilir (WorldObstacles), aracın haritasına göre değil.

İlk sonuçlar (iyimser politika): `parallel_hard`, `perpendicular_hard`, rastgele açılı (503) ve 18 araçlı rastgele
dik (505) 4/4 başarılı, yanlış acil durdurma yok; kusursuz bilgiyle (Seviye 1) aynı ya da çok yakın planlar.
Sürüş sırasında yola kutu bırakma: ilk sürümde (harita 1 Hz, acil durdurma yok) **çarptı** — bilgi zinciri
~1.5–2 s gecikiyordu; harita 5 Hz + acil durdurma ile 2 acil durdurma + yeniden planlama, çarpışmasız park.
Temkinli politika 4/4 başarısız ("hedef dolu"): hedef park yerinin bir kısmı başlangıçtan görünmüyor ve araç
yerinde beklerken yeni bir şey göremiyor; bunun için ayrı bir keşif davranışı gerekir.
**Tampon LiDAR'ları (ara sürüm; yerlerini aşağıdaki 4 köşe LiDAR'ı aldı):** tavan LiDAR'ı aracın ortasında (raf üstünde) dururken alt ışınları zemine ~2.9 m'de
değiyor; tamponların hemen önü/arkası kör kalıyor. Ön ve arka tampona birer alçak sensör eklendi (0.55 m,
200°, 8 kanal, 10 m); haritalayıcı üçünü kendi konum/yön/kör halkasıyla birleştirir, acil durdurma üçünün
canlı taramasını kullanır. Aynı çalışmada üç hata düzeltildi: ilk plan olgunlaşmamış haritayla yapılıyordu
(artık 1.5 s harita birikir), aracın kendi ayak izine düşen hücreler "başlangıç çarpışmada" hatası
veriyordu, gevşetilmiş payla bulunan yol her harita güncellemesinde "kapandı" sayılıp döngüye giriyordu.
Rastgele sahnelerde araçlar dış hatlarıyla çarpıştıktan sonra Seviye 1 ve Seviye 2 engel mesafesi aynı:

| sahne | Seviye 1 | Seviye 2 (LiDAR) | önce (kutu çarpışma) |
|---|---|---|---|
| parallel_hard | 0.17 m | 0.17 m | 0.17 / 0.11 m |
| rastgele açılı (503) | 0.16 m | 0.16 m | 0.20 / 0.10 m |
| rastgele dik (505) | 0.26 m | 0.26 m | — / 0.24 m |

Performans 3 LiDAR ile: RTF 1.0, kamera 106 fps.

**Gerçekçi LiDAR (`lidar_model:=realistic`, varsayılan):** Gazebo'nun LiDAR'ı her ışını kusursuz döndürür;
gerçek sensörler koyu, sığ açılı ve uzak yüzeylerde dönüş kaybeder. `sensor_model.py` noktaları haritalamadan
önce LiDAR denklemine göre düşürür: en uzak algılama mesafesi `r10 · √(ρ·cosθ / 0.1)`; ρ = yüzeyin yansıtıcılığı
(noktanın intensity alanı = görselin `<laser_retro>` değeri: siyah boya 0.05 … beyaz 0.7, asfalt 0.1, çim 0.3,
diğerleri 0.3), θ = geliş açısı (düzenli buluttaki komşulardan), `r10` = %10 yansıtıcı hedefte menzil (tavan
45 m, köşe 15 m); ayrıca %1 rastgele kayıp. Gürültü 2 cm. Tampon sensörleri yerine 4 köşe LiDAR'ı (120° yatay,
−45…+15° dikey, 16 kanal, 15 m; kör halka ~0.3 m). `lidar_model:=ideal` kaybı kapatır.

| sahne | ideal | gerçekçi (dönüşlerin tutulan oranı) |
|---|---|---|
| parallel_hard | başarılı, 0.10 m, araçlar 4/4 | başarılı, 0.15 m, 4/4 (%94) |
| perpendicular_hard | başarılı, 0.17 m, 4/4 | başarılı, 0.17 m, 4/4 (%95) |
| rastgele açılı 503 | başarılı, 0.30 m, 11/11 | başarılı, 0.41 m, 11/11 (%96), harita doldukça 2 yeniden plan |
| rastgele dik 505 | başarılı, 0.25 m, 18/18 | başarılı, 0.27 m, 17/18 (%97): uzak köşedeki siyah hatchback (12 m, yandan) haritaya girmedi |
| kutu testi | başarılı, 2 acil durdurma | başarılı, 2 acil durdurma |

Kesinlik her yerde ≥ 0.999. Performans (tavan + 4 köşe): RTF 1.0, 1280×720 kamera 119 fps.

**Yerel zemine göre yükseklik (`ground_seg.py`):** ilk haritalayıcı 0.25 m altını zemin sayıyordu; 20 cm'lik
bir bordür hiç görünmüyordu (yola konan 20 cm'lik bloklarla denemede LiDAR ile 5/5 çarpışma). Artık her tarama
sütununda zemin halka halka takip edilir (ray ground filter): son zemin noktasına göre `0.08 m + tan(3°)·yatay
adım`'dan yüksek basamak engeldir; odometri 3B (yalpalama dahil). Rastgele gürültünün yolu anlık kapatmaması için
0.25 m altındaki engel noktaları aynı hücrede 2 taramada görülünce sayılır. Aynı denemede 20 cm'lik bloklar 6/6
çarpışmasız aşıldı; alçak engel ancak yaklaşınca seçildiğinden 2–7 yeniden plan gerekti. (O denemenin engel
yerleşimi -- çoğu park yerinin ağzında -- gerçekçi olmadığından test aracı kaldırıldı.)

**Planlayıcı eğrilik payı (repo değişikliği):** Gazebo'da durup yeniden planlanan bir yolda araç, vites
değişiminden sonraki tam kilit geri yayda plandan 0.29 m saptı ve park etmiş araca sürttü; aynı plan repo'nun
2D simülatöründe de aynı şekilde sapıyor. Neden: Hybrid A* yolları aracın en dar dönüşüyle (eğrilik sınırının
%100'ü) çiziyordu; 2–5°'lik bir açı hatasını düzeltecek direksiyon payı kalmıyordu (RRT* aynı nedenle 0.9
kullanıyor). `HybridAStarConfig.curvature_scale` eklendi, varsayılan 0.95. 2D, 6 senaryo × 10 rastgele başlangıç:
1.0 → 60/60, en büyük sapma 9.3 cm; 0.95 → 60/60, 5.2 cm, yollar %1–5 uzun, vites sayısı aynı; Gazebo'daki
durum çarpışmadan park ediyor. Gazebo regresyonu (6 sahne Seviye 1, 4 sahne LiDAR, 2 kutu testi) 12/12.

**İz kaydı:** her koşunun sonunda sürülen pozlar, bütün planlar (başlangıç pozu ve pay ile) ve değerlendirme
dünyası `~/parking_gz_results/runs/<senaryo>_<kaynak>_<zaman>.json` dosyasına yazılır (başarısızlık analizi).

Not: Haritayı 0.2 m'ye kabalaştırmak her aracı kenar başına ≤ 0.2 m büyütüp `parallel_hard`'ın 1.3 × boy
boşluğunu kapatıyordu; planlama haritanın kendi 0.1 m çözünürlüğünde yapılır.

## Çalıştırma

```bash
wsl -d Ubuntu-24.04            # Windows Terminal'den
ros2 launch parking_gz park.launch.py                                   # parallel_hard, hybrid_astar_c2f
ros2 launch parking_gz park.launch.py scenario:=perpendicular_hard
ros2 launch parking_gz park.launch.py scenario:=parallel_medium planner:=rrt_star seed:=3
ros2 launch parking_gz park.launch.py gui:=false rviz:=false            # görüntüsüz, sonuç logda
```

Başlıca argümanlar (hepsi: `ros2 launch parking_gz park.launch.py --show-args`):

| Argüman | Varsayılan | Değerler |
|---|---|---|
| `scenario` | `parallel_hard` | ekibin senaryosu, `.yaml` yolu ya da `random`, `random_parallel`, `random_perpendicular`, `random_angled` |
| `obstacles` | `gazebo` | `gazebo` (tam bilgi), `lidar` (yalnızca aracın gördüğü), `yaml` (senaryo dosyası) |
| `planner` | `hybrid_astar_c2f` | `hybrid_astar`, `hybrid_astar_c2f`, `rrt_star`, `reeds_shepp` |
| `layout_seed` | `-1` | rastgele ortamın seed'i (−1: her açılışta yeni) |
| `seed` | `0` | planlayıcının seed'i |
| `goal_mode` | `yaml` | `auto` (önden ve geri girişten ucuz olan), `fixed` |
| `lidar_model` | `realistic` | `realistic`, `ideal` |
| `smooth`, `gui`, `rviz` | `true` | `true` / `false` |

Koşu sonunda log'da tek satırlık sonuç yazılır:
`RESULT SUCCESS | pos err … | yaw err … | collision … | min clearance … | RMS tracking … | gear changes …`
Başarı ölçütü `run_experiments.py` ile aynıdır: gerçek ayak iziyle çarpışma yok, son poz 0.1 m / 3°.

## Video kaydı

```bash
# 1) koşu sırasında: sabit kayıt kamerası + harita anlık görüntüleri (0.2 s'de bir)
R=~/parking_gz_work/rec/paralel; mkdir -p $R/frames $R/snaps
PARKING_MAPPER_SNAPSHOTS=$R/snaps ros2 launch parking_gz park.launch.py scenario:=<yaml> obstacles:=lidar record:=$R/frames &
ros2 run parking_gz record_video --grab $R/frames      # kareleri simülasyon zamanıyla kaydeder
cp <logdaki "trace:" dosyası> $R/trace.json
# 2) sonra: tek koşunun videosu / birkaç koşudan başlık ve sonuç kartlı sunum videosu / README GIF'i
ros2 run parking_gz record_video $R paralel.mp4 --title "Paralel park"
ros2 run parking_gz record_video --compile sunum.mp4 --clip arama_kare.mp4 \
    --part $R "Paralel park" --part <...> "Dik park" --end-clip basarisizlik_kare.mp4 \
    --results results/gazebo/runs.csv
ros2 run parking_gz make_gif paralel.mp4 media/paralel_park_lidar.gif
# Hybrid A* aramasının animasyonu (2D senaryo; sunum videosu için --size 1280x1282)
ros2 run parking_gz search_animation perpendicular_medium arama.mp4
# üç koşunun manevra özeti (araç ana hatları her 1 m'de; rapordaki docs/figures/gazebo_manevra.png)
ros2 run parking_gz maneuver_figure docs/figures/gazebo_manevra.png --run $R "Paralel park" \
    --run <...> "Dik park" --run <...> "Açılı park"
```

Aynı 2D hücrede (senaryo + seed, `run_experiments`'in rastgele başlangıcı) Hybrid A\* ile RRT\*'ın
ağaçlarını yan yana büyüten, sonra bulunan yolları ve sayıları gösteren klip:

```bash
ros2 run parking_gz planner_comparison perpendicular_medium 0 karsilastirma.mp4
ros2 run parking_gz planner_comparison parallel_hard 0 basarisizlik.mp4 \
    --title "Başarısızlık örneği: dar paralel park" --caption "...|..."   # '|' satır böler
```

`parallel_hard`, seed 0 deneylerdeki RRT\* başarısızlığının aynısıdır: ağaç park yerinden büyür, dışarı
çıkan bağlantıların çoğu çarptığı için 3000 denemede yalnızca birkaç dal eklenir.

`--clip` ile verilen video açılış kartından hemen sonra, `--end-clip` ile verilen sonuç kartından hemen
önce eklenir (klipler kendi hızlarında oynar). Varsayılan olarak her şey gerçek hızdadır; isteğe bağlı
`--fast 5`, koşuların sakin kısımlarını 5 kat hızlı oynatır ve ekranda "×5 hızlı" yazar; olayların (acil durma, yol kapandı, devam, hedef kaydırma) ve
vites değişimlerinin 1 s öncesinden 2.5 s sonrasına kadar ve parkın son 2 saniyesi gerçek hızdadır. `search_animation` planlayıcıyı
değiştirmez: bir `plan` çağrısı boyunca düğümleri kaydeder. 2D paralel senaryolar 30–70 adımda
çözüldüğü için ağaç küçük kalır; animasyon için dik park senaryoları daha uygun.

Video: üstte 3B sahne, manevra aşaması (yaklaşma, geri manevra, park tamamlandı…); altta aracın haritası,
canlı LiDAR noktaları, plan, sürülen iz, vites ve hız. Aşamalar araç pozlarından ve izdeki olaylardan
(yol kapandı, acil durma) çıkarılır. Büyük videolar repoya konmaz.

## Hareketli ortam (`scenarios/dyn_*.yaml`, yalnızca `obstacles:=lidar`)

Aniden beliren kutu yok; ortam gerçekte olduğu gibi değişir:

| Senaryo | Olay | Aracın davranışı |
|---|---|---|
| `dyn_yaya` | yaya koridoru aracın önünden geçip iki araç arasından çıkar | acil durur, yol verir, yol 2 s açık kalınca **aynı planla** devam eder |
| `dyn_cikan_arac` | park yerinin arkasındaki araç tam yaklaşırken çıkıp şeride girer ve uzaklaşır | durur, yeniden planlar, çıkan araç hedefin üstündeyken bekler |
| `dyn_hedef_duzeltme` | park yerinin arkasındaki araç çizgiyi 1.1 m aşmış; verilen hedef ona 16 cm | LiDAR ile boşluğu ölçer, hedefi boşluğun ortasına kaydırır (56 cm) ve park eder |

- **Trafik** (`traffic.py`): senaryodaki `movers:` (yaya: `pedestrians:`) araç yaklaşınca simülasyon
  zamanıyla `set_pose` ile yürür; her koşuda aynı hareket. Gerçek dünya (çarpışma kontrolü) bunları
  `pose/info` ile görür, aracın haritası yalnızca LiDAR ile.
- **Haritada hareketli nesneler:** araç yüksekliğinde görülen hücre normalde bir daha boşaltılmaz
  (yüksek araçların altından geçen ışınlar). Hücre, araya isabet girmeden 10 kez üst üste boş
  görülürse (`sticky_release`) yeniden boşaltılabilir: giden yaya/araç iz bırakmaz.
- **Yol verme:** acil durmadan sonra araç bekler; yol `YIELD_CLEAR` (2 s; 1 s'de yürüyen yaya rota bölgesinden bir an çıkınca araç kalkıp yeniden duruyordu) açık kalınca aynı planla
  devam eder, `YIELD_MAX` (8 s) içinde açılmazsa yeniden planlar. Hemen yeniden planlamak hareketli
  nesneyi aramaya sokuyordu (20 s yol bulunamadı).
- **Yoldan sapma:** araç izlediği yol parçasından `OFF_PATH_LAT` (0.3 m) ya da `OFF_PATH_YAW` (10°)
  fazla saparsa durur ve bulunduğu yerden yeniden planlar (her planın ilk 1 m'si hariç). Yeni bir
  rastgele paralel ortamda (seed 7) bir koşuda geri girişte yön plandan 15–20° geride kaldı, araç
  park yerine ~33° eğik girip kaldırıma 3 cm taştı. Kayıt üzerinde kural, çarpışmadan 26 s önce,
  kaldırımdan uzakta devreye girerdi.
- **Vites değişiminde kontrol:** araç vites değiştirmek için durduğunda, bir sonraki parçanın başından
  `GEAR_LAT` (0.15 m) ya da `GEAR_YAW` (5°) fazla uzaksa bulunduğu yerden yeniden planlar. Yukarıdaki
  çarpışmanın kök nedeni buydu: araç ileri kısmı plandan 0.30 m ötede bitirdi ve tam kilitli geri giriş bu
  farkı kapatamadı. Normal koşularda bu sapma 2 cm'nin altında (bkz. `docs/gazebo_dogrulama.md` 3.6).
- **Önden / geri giriş paralel:** dik ve açılı parkta iki giriş yönü iki ayrı süreçte aynı anda aranır
  (`PARALLEL_OPTIONS`, `goal_select._plan_parallel`). Planlayıcılar saf Python olduğu için thread'ler
  aynı çekirdeği paylaşır; süreçler (fork) gerçekten paralel çalışır. Biri yol bulunca diğerine
  2 × o süre (≥ 1 s) tanınır, sonra durdurulur. Bir sonraki planda son seçilen yön önce sayılır.
  Zor bir otoparkta (rastgele dik, seed 13) toplam süre 126 s → 92 s, planlama beklemesi 76 s → 46 s.
  2D'de aynı başlangıçtan aynı yol, 20.7 s yerine 10.7 s. Normal koşularda süre değişmedi (37–45 s).
  Planlama süresi metriği burada duvar saati süresidir; iki seçeneğin süreleri artık toplanmaz.
- **Hedef düzeltme:** verilen hedefin önü/arkası (dik ve açılı parkta sağı/solu) haritada ölçülür.
  Bir taraf 0.30 m'den darsa ve iki taraf en az 0.20 m farklıysa (çizgiyi aşmış komşu; ortalı ama dar
  park yerinde değil) hedef boşluğun ortasına kaydırılır (en çok 1 m). Ölçülen şeridin %90'ı görülmüş
  ve sonuç 2 s aynı kalmış olmalı: yarım görülmüş ya da hareket eden nesneler hedefi oynatamaz.

## Rastgele ortamlar

```bash
ros2 launch parking_gz park.launch.py scenario:=random                  # her açılışta yeni düzen + başlangıç
ros2 launch parking_gz park.launch.py scenario:=random_parallel
ros2 launch parking_gz park.launch.py scenario:=random_perpendicular layout_seed:=42   # tekrar üretilebilir
ros2 run parking_gz random_eval --n 20 --kind mixed                     # toplu: Gazebo vs 2D, CSV + özet
```

`parking_gz/random_scenario.py` repo'nun YAML şemasında senaryo üretir (2D simülatörde de çalışır):
- **Paralel:** yol genişliği 7–9.5 m; bütün park yerleri aynı uzunlukta çizilir (`slot_pitch`, araç boyunun
  1.25–1.7 katı) ve hedef bunlardan biridir. Araçlar kendi yerlerinin içinde durur, ara sıra boş yer kalır.
  `gap_ratio`, iki komşu arasındaki gerçek boşluğun araç boyuna oranıdır.
- **Dik:** park yeri oranı 1.28–1.6, koridor 5–7 m, 8–12 park yeri, %55–90 doluluk, bazen karşı sıra;
  başlangıç koridorun herhangi bir yerinde, iki yönden.
- **Açılı (diyagonal):** tek yönlü koridor (+x), park yerleri koridora 45–65°, ileri girilir (burun
  içeride); park yeri oranı 1.3–1.6, koridor 4–5.5 m, bazen ters açılı karşı sıra; başlangıç koridorda,
  hedeften önce, trafik yönünde. `scenario:=random_angled`. Planlayıcı keyfi hedef yönüyle çalıştığı
  için repo değişmedi; 2D'de 20/20, Gazebo'da 6/6 başarılı (ilk test).

**Düz mü geri mi giriş (`goal_mode`):** dik ve açılı rastgele senaryolarda (`goal_mode: auto`) aynı park
yeri için iki hedef planlanır — senaryonun hedefi ve 180° çevrilmişi (gövde merkezi aynı) — ve daha
ucuz olan seçilir: maliyet = yol uzunluğu + 3 m × vites değişimi (`parking_gz/goal_select.py`). Bir hedef
çarpışmalıysa veya yolu yoksa diğeri kullanılır; yeniden planlamada seçim baştan yapılır. Log'da
`chose tail-in (tail-in: cost 13.4; nose-in: cost 14.4)` gibi yazılır. 2D'de 20'şer düzende: dik park
15 geri / 5 düz, açılı park 20/20 düz (tek yönlü koridor, başlangıç hedeften önce). Her seçeneğe en fazla
10 s planlama süresi verilir (`OPTION_TIME_LIMIT`; zaman aşımı = "yol yok"). İki seçenek paralel arandığı
için en kötü durum ~10 s'dir (sırayla aranırken ~20 s'ydi). İlk sınır 5 s'ydi; geç görülen alçak bir engelden sonra koridorun ortasından yeniden planlama gerçek dünyada bile 5.9 s sürdü.
Paralel park ve ekibin sabit senaryoları sabit hedefle çalışır. Zorlamak için: `goal_mode:=auto|fixed`.

Launch'ta üretilen düzen 2D'de planlanabilir olana kadar yeniden üretilir; kullanılan `layout_seed`
log'a yazılır. `random_eval` ise filtrelemez (planlayıcı başarısızlıkları da sayılır) ve her düzeni hem
Gazebo'da hem 2D boru hattında (`simulation/run_demo.py` `track`) koşturur;
çıktı `~/parking_gz_results/random_eval_<zaman>/` (`results.csv`, senaryolar, loglar).

## Araç kütüphanesi ve temalar

`ros2 run parking_gz build_vehicles` Fuel önbelleğindeki araçları `assets/vehicles/` altına onarılmış
olarak kopyalar (bozuk doku referansları düzeltilir, dokulara benzersiz ad verilir — Gazebo dokuları
dosya adına göre önbelleğe alır), gri gövde dokularını boyayarak renk çeşitleri üretir ve
`catalog.json` yazar: her çeşit için gerçek boy / gövde genişliği (aynasız) / yükseklik ve modeli
+x'e bakar, merkezde ve tekerlekleri z = 0'da duracak şekilde yerleştiren dönüşüm.

- 28 çeşit: Prius (6 renk), Hatchback (6), SUV (5), Pickup (4), Ambulance, kamyonetler (4), Bus, Fire truck.
- **Kırmızı yalnızca ego araca ayrılmıştır** (`prius_red`); park etmiş araçlarda kırmızı yoktur.
- Rastgele senaryolarda araçlar **gerçek boyutlarıyla** yerleşir (`model:` anahtarı, YAML boy/en =
  katalog); planlayıcı da o boyutu görür. Ekibin sabit senaryolarında araç görseli senaryodaki
  4.5 × 1.8 m dikdörtgene sığdırılır (deney aynen kalır).
- Çalışma alanı dışında süs trafiği: sokakta karşı bordürde, otoparkta uçlarda park etmiş araçlar.

Rastgele senaryolar adlarından tekrarlanabilir bir **tema** ve **günün saati** alır:
`town` (sıva binalar), `city` (karışık / cam binalar), `brick` (tuğla + çit), `park` (çit, bina yok);
ışık `noon | morning | afternoon | golden | overcast`. Bina cepheleri kodla çizilir
(`assets/textures/facades/`, lisans sorunu yok). Sabit senaryolar eski görünümü korur.

### Sahne süsleme (`parking_gz/scene_dressing.py`)

Bütün sahnelerde (sabit senaryolar dahil), yalnızca görsel ve çalışma alanı dışında:
- **Sokak eşyası:** bank + çöp kutusu, yangın musluğu, hız levhası, koni/varil köşesi; kodla yapılmış
  otobüs durağı (cam, "DURAK" tabelası) ve trafik ışıkları; otoparkta "P" levhaları.
- **Yol işaretleri:** yaya geçitleri + durma çizgileri, şerit okları; otopark koridorunda yön okları.
- **Yayalar:** kaldırımlarda 3–7 kişi (Standing / Walking person, Casual female).
- **Zemin:** kodla çizilmiş kaldırım taşı dokusu (tema rengi), asfaltta leke ve yama çeşitleri.
- **Binalar:** ikinci, daha yüksek bina sırası; ön sırada dükkân tenteleri ve tabelaları (MARKET, FIRIN, ECZANE…).
- **Ufuk:** sahnenin çevresinde halka şeklinde uzak bina blokları ve tepeler.

Prosedürel modellerde `<collision>` yok, Fuel `<include>`'ları WorldObstacles atlar → planlama ve deney
sonuçları değişmez (`parallel_hard` sonucu birebir aynı). Performans: RTF ≈ 1.0, 1280×720 kamera
≈ 110–119 fps (süslemeden önce ≈ 114–116 fps); ölçüm: `t_rtf.sh` mantığı (stats topic + kamera fps).

## Engeller dünyadan (Seviye 1, varsayılan `obstacles:=gazebo`)

Planlayıcı engelleri YAML'dan değil, çalışan Gazebo dünyasından alır (`parking_gz/world_obstacles.py`):
dünya dosyasındaki modellerin `<collision>` şekilleri + çalışırken eklenen kutu/silindir/küre, canlı
pozlarla, araç gövdesi yükseklik bandına (0.05–2.0 m) göre zemine izdüşümü alınarak. YAML yalnızca
görevi verir (çalışma alanı, hedef, park yeri, güvenlik payı).

Gazebo arayüzünde:
- **Taşı (T) aracı** ile park etmiş bir aracı sürükle → kalan yol kapanırsa araç durur ve bulunduğu
  yerden yeniden planlar.
- **Şekiller** araç çubuğundan yola kutu bırak → aynı şekilde yeniden planlama.
- Hedef park yerini bir nesneyle doldur → araç bekler; nesneyi kaldırınca devam eder (2 s'de bir dener).

Notlar: Eşdeğerlik testi, değişmemiş dünyada Gazebo'dan okunan engellerin YAML ile aynı olduğunu
doğrular (simetrik fark ≈ 0). Bu bir "yer gerçeği" algısıdır: araç görmediği yerleri de bilir.
gz-transport Python tarafında abonelik ve servis isteği aynı süreçte karıştırılmaz (istekler zaman
aşımına düşüyor / süreç kilitlenebiliyor); sahne bir kez istenir, sonrası yalnızca topic'lerden gelir.

## Yapı

| Dosya | Görev |
|---|---|
| `parking_gz/world_gen.py` | Senaryo YAML → SDF dünya (park etmiş araçlar, park yeri çizgisi, bordürler, ego araç). `ros2 run parking_gz gen_world --scenario X --out f.sdf` |
| `parking_gz/parking_node.py` | Planla → `/ego/odom`'dan arka aks pozu → Pure Pursuit (dt = 0.1 s, sim zamanı) → Ackermann komutları; RViz işaretçileri ve sonuç metrikleri |
| `parking_gz/lidar_mapper.py`, `ground_seg.py`, `sensor_model.py` | LiDAR taramalarından doluluk haritası ve 3B harita; zemin ayrımı; gerçekçi dönüş kaybı |
| `parking_gz/lidar_obstacles.py`, `world_obstacles.py` | Planlama engelleri: aracın haritasından (Seviye 2) / çalışan dünyadan (Seviye 1) |
| `parking_gz/goal_select.py` | Önden / geri giriş seçimi, hedef düzeltme |
| `parking_gz/traffic.py`, `scenarios/dyn_*.yaml` | Hareketli yaya ve araçlar |
| `parking_gz/random_scenario.py`, `random_eval.py` | Rastgele ortam üretimi ve toplu değerlendirme |
| `parking_gz/gz_experiments.py`, `report_figures.py` | Ekibin deney matrisi Gazebo'da; rapor grafikleri |
| `parking_gz/record_video.py`, `make_gif.py`, `search_animation.py`, `planner_comparison.py`, `maneuver_figure.py` | Video, GIF ve figürler |
| `parking_gz/vehicle_assets.py`, `scene_dressing.py` | Araç kütüphanesi, sahne süsleme |
| `parking_gz/common.py` | Repo yolu, Gazebo'ya özgü araç ölçüleri (iz genişliği, tekerlek yarıçapı), bisiklet → Ackermann dönüşümü |
| `launch/park.launch.py` | Gazebo + ros_gz_bridge + düğüm + RViz2 |

Koordinatlar senaryo ile birebir aynıdır; ego modelin çerçevesi arka aks merkezidir (repo'daki `State`).
Araç ölçüleri ve direksiyon sınırları yalnızca repo'daki `VehicleParams`'tan okunur.

## Görünüm ve fizik

Sahne gerçekçi görünür ama deney açısından önemli her şey senaryodan gelir:

- **Ego araç:** Toyota Prius Hybrid görseli. Gövde boyuna yönde 2.70/2.86 oranında küçültülür ki
  çamurluklar repo'nun aks mesafesine (L = 2.7 m) otursun; görsel gövde 4.36 m, fiziksel/çarpışma
  kutusu ise repo'daki 4.5 × 1.8 m ayak izidir.
- **Park etmiş araçlar:** ekibin senaryolarında SUV, Prius, Pickup görselleri senaryodaki araç
  dikdörtgenine sığacak şekilde ölçeklenir; çarpışma geometrisi o dikdörtgendir (deney değişmez).
  Rastgele senaryolarda araçlar gerçek boyundadır ve **gövdenin üstten görünüş dış hattıyla**
  çarpışır (`build_vehicles` modelin yarı yüksekliğe kadar köşe noktalarının dışbükey zarfını çıkarır;
  aynalar hariç, 10–17 köşe, kutunun alanının %88–100'ü: ölçüler aynı, köşeler yuvarlak). Bu çokgen
  YAML'a da `type: polygon` olarak yazılır, yani 2D simülatör, Gazebo fiziği ve LiDAR aynı şekli görür.
- **Ortam:** paralel senaryolar iki şeritli sokak (bordür + kaldırım, orta çizgi, park yeri çizgileri),
  dik senaryolar arka duvarlı otopark (sıra boyunca park çizgileri). Lamba, ağaç, dur levhası.
  Çarpışan tek çevre öğesi y_min'deki bordür/duvar; diğer çalışma alanı sınırları boya çizgisidir.

### Kaynaklar (Gazebo Fuel, Open Robotics)

CC0 1.0: Prius Hybrid, Hatchback (+red, blue), SUV, Pickup, Ambulance, TruckDelivery, Bus, Fire truck,
Lamp Post, Oak tree, Pine Tree, Stop Sign; zemin dokuları Asphalt Plane ve Grass Plane'den.
**CC BY 4.0 (atıf gerekli):** TruckBox — "TruckBox" by Open Robotics,
https://fuel.gazebosim.org/1.0/OpenRobotics/models/TruckBox.
Kullanılmayanlar: House 1–3 ve Gas Station (ogre2'de siyah görünüyor), Fire hydrant (dokusu eksik).
Fuel modelleri ilk çalıştırmada `~/.gz/fuel` altına iner; araçlar `build_vehicles` ile kopyalanır.

`gz sdf -k` Fuel `<include>`'larını çözemez ve hata gibi raporlar; `gz sim` bunları sorunsuz yükler.

Topic'ler: `/ego/odom`, `/ego/steer_fl|fr` (rad), `/ego/wheel_rl|rr` (rad/s), `/parking/planned_path`,
`/parking/driven_path`, `/parking/scene`, `/parking/ego`.

## Ortam notları (WSL)

- OpenGL'in NVIDIA üzerinden çalışması için `/etc/profile.d/wsl-gpu.sh` (`GALLIUM_DRIVER=d3d12`).
- Üniversite ağında WSL içinden DNS engelli; Cloudflare WARP açıkken çalışır.
