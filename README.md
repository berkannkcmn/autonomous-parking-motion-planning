# Autonomous Parking with Nonholonomic Motion Planning

> **Alan:** Autonomous Driving & Optimal Control · **Konu No:** 12 · **Teslim:** ~18 Aralık 2026

Otonom bir aracın, başlangıç konumundan hareket edip park etmiş araçlara ve sınırlara çarpmadan hedef park pozisyonuna ulaşmasını sağlayan bir **planlama + kontrol** sistemi. Sistem, aracın yanlamasına hareket edememesini (nonholonomik kısıt) ve minimum dönüş yarıçapını hesaba katar.

Çalışma 2B bir Python simülatöründe başladı. Aynı planlama ve kontrol kodu daha sonra **ROS 2 Jazzy + Gazebo Harmonic** üzerinde fizik motorlu, LiDAR'lı bir 3B ortama taşındı ([`ros2/parking_gz`](ros2/parking_gz/README.md)). Son sürümde araç, **yalnızca kendi LiDAR verisiyle 36 rastgele ortamın 35'inde** çarpışmasız park etti (bölüm 8.4.2).

![Paralel park, yalnızca LiDAR haritasıyla (4× hızlı)](ros2/parking_gz/media/paralel_park_lidar.gif)

---

## İçindekiler

1. [Proje adı, konu numarası ve grup üyeleri](#01-proje-adı-konu-numarası-ve-grup-üyeleri)
2. [Amaç, problem tanımı ve proje kapsamı](#02-amaç-problem-tanımı-ve-proje-kapsamı)
3. [Kullanılacak yöntemler ve algoritmalar](#03-kullanılacak-yöntemler-ve-algoritmalar)
4. [Yöntem seçim gerekçeleri ve alternatifler](#04-yöntem-seçim-gerekçeleri-ve-alternatifler)
5. [Sistem mimarisi ve temel çalışma akışı](#05-sistem-mimarisi-ve-temel-çalışma-akışı)
6. [Geliştirme araçları / simülasyon ortamı](#06-geliştirme-araçları--simülasyon-ortamı)
7. [Kurulum ve projeyi çalıştırma adımları](#07-kurulum-ve-projeyi-çalıştırma-adımları)
8. [Test, deney, metrik ve örnek çıktılar](#08-test-deney-metrik-ve-örnek-çıktılar)
9. [Yol haritası ve düzenli ilerleme günlüğü](#09-yol-haritası-ve-düzenli-ilerleme-günlüğü)
10. [Araştırma kaynakları ve referanslar](#10-araştırma-kaynakları-ve-referanslar)

---

## 01. Proje adı, konu numarası ve grup üyeleri

- **Proje adı:** Autonomous Parking with Nonholonomic Motion Planning
- **Konu numarası:** 12
- **Alan:** Autonomous Driving & Optimal Control

| Ad Soyad | Öğrenci No | Rol |
|---|---|---|
| Berkan Kocaman | 032390043 | Kişi A: Reeds–Shepp, Hybrid A\*, dinamik yeniden planlama |
| Muhammed Celil Ayhan | 032390059 | Kişi B: RRT\*, smoothing, sonuç grafikleri ve karşılaştırma |
| Umut Çalışkan | 032390066 | Kişi C: ortam, araç modeli, Pure Pursuit, deney betiği |
| Hasan Emre Kartal | 032390081 | Kişi D: metrikler, başarısızlık analizi, README ve demo |

Görev tanımları ve ilgili dosyalar için bkz. [CLAUDE.md](CLAUDE.md), "Görev dağılımı".

---

## 02. Amaç, problem tanımı ve proje kapsamı

### 2.1 Motivasyon

Park etmek, sürücülerin en çok zorlandığı manevralardan biridir: dar alan, park etmiş araçlar ve sınırlı görüş bir araya gelir. Araç yanlamasına hareket edemez ve dönüş yarıçapı sınırlıdır. Bu yüzden iki nokta arasındaki düz bir geometrik yol çoğu zaman **fiziksel olarak uygulanamaz**. Bu kısıtları baştan hesaba katan bir hareket planlayıcısına ihtiyaç vardır.

### 2.2 Problem tanımı

Aracın durumu şu konfigürasyonla tanımlanır:

$$
q = (x,\ y,\ \theta) \in \mathcal{C} = \mathbb{R}^2 \times S^1
$$

Burada $(x, y)$ **arka aks merkezinin** konumu, $\theta$ ise aracın yönelimidir. Verilenler:

- başlangıç konfigürasyonu $q_{start}$,
- hedef park konfigürasyonu $q_{goal}$,
- engellerin kapladığı bölge $\mathcal{O}$ (park etmiş araçlar, kaldırım, duvarlar).

Amaç, aşağıdaki koşulları sağlayan bir yörünge $q(t)$ ve kontrol girdisi $u(t) = (v, \delta)$ bulmaktır:

1. **Kinematik olarak uygulanabilir:** Nonholonomik kısıtı sağlar, $\dot{x}\sin\theta - \dot{y}\cos\theta = 0$.
2. **Sınırlara uyar:** $|\delta| \le \delta_{max}$, yani eğrilik $|\kappa| \le 1/R_{min}$.
3. **Çarpışmasızdır:** Her an $\mathcal{A}(q(t)) \cap \mathcal{O} = \emptyset$. Burada $\mathcal{A}(q)$, aracın $q$ konfigürasyonunda kapladığı alandır.
4. **Hedefe ulaşır:** $\|q(T) - q_{goal}\|$ belirlenen toleransın altındadır.
5. **Maliyeti azaltır:** Yol uzunluğu, vites (ileri ↔ geri) değişim sayısı, direksiyon değişimi ve engellere yakınlık.

### 2.3 Proje hedefleri (beklenen çıktılar)

- 2B sanal park alanında aracın başlangıçtan hedef park pozuna **çarpışmasız** ulaştığının animasyonla gösterilmesi.
- Planlanan yolun kinematik bisiklet modeli üzerinde **Pure Pursuit** ile gerçekten sürülmesi (fiziksel uygulanabilirlik).
- İki planlayıcının karşılaştırılması: **Hybrid A\*** (Reeds–Shepp analitik genişlemeli) ve **RRT\*** (Reeds–Shepp steering).
- Park geometrisi ve hedef değiştiğinde davranış farkının incelenmesi; basit dinamik durum (yeni engel / hedef kayması → yeniden planlama).
- Başarısızlık durumlarının bilimsel analizi.
- **Sonradan eklenen hedef:** aynı sistemin 3B fizik simülasyonunda, hazır engel bilgisi olmadan, yalnızca LiDAR ile park etmesi.

### 2.4 Kapsam

| Kapsam içi | Kapsam dışı |
|---|---|
| 2B düzlemde kinematik bisiklet modeli (arka aks referanslı) | Tam dinamik model (lastik kuvvetleri, kayma) |
| 2B: statik engeller ve bilinen harita (YAML senaryolar) | Konum kestirimi (SLAM): 3B'de odometri simülasyondan hatasız alınır |
| 2B: paralel ve dik park senaryoları (3 zorluk seviyesi) | Boş park yeri arama: hedef park yeri araca verilir |
| 2B: basit dinamik durum, yeni engel / hedef kayması → yeniden planlama | Yaya ve araç hareketinin tahmini, çok araçlı koordinasyon |
| Hybrid A\* ve RRT\* karşılaştırması, Pure Pursuit takibi | Gerçek araç deneyi |
| 3B (Gazebo): paralel, dik ve açılı park; simüle LiDAR ile haritalama; yaya, park yerinden çıkan araç, çizgiyi aşan komşu araç | Aktüatör gecikmesi |

---

## 03. Kullanılacak yöntemler ve algoritmalar

### 3.1 Configuration Space (C-space)

Araç tek bir nokta değil, bir dikdörtgendir. Bu yüzden bir konfigürasyonun çarpışmalı olup olmadığı yönelim $\theta$'ya da bağlıdır:

$$
\mathcal{C}_{free} = \{\, q \in \mathcal{C} \mid \mathcal{A}(q) \cap \mathcal{O} = \emptyset \,\}
$$

Hybrid A\* için C-space $x$, $y$, $\theta$ eksenlerinde ayrıklaştırılır (ör. 0.2 m × 0.2 m × 5°).

### 3.2 Kinematik bisiklet modeli

Arka aks referanslı model:

$$
\dot{x} = v\cos\theta, \qquad
\dot{y} = v\sin\theta, \qquad
\dot{\theta} = \frac{v}{L}\tan\delta
$$

- $L$: dingil mesafesi, $\delta$: ön tekerlek açısı, $v$: hız ($v<0$ geri vites demektir).
- Minimum dönüş yarıçapı: $R_{min} = L / \tan\delta_{max}$.
- Sabit $(v, \delta)$ için adım **analitik olarak** (doğru veya çember yayı) entegre edilir; ayrıklaştırma hatası yoktur (`src/vehicle/bicycle_model.py`).

| Parametre | Sembol | Değer |
|---|---|---|
| Dingil mesafesi | $L$ | 2.7 m |
| Araç uzunluğu / genişliği | — | 4.5 m / 1.8 m |
| Arka çıkıntı (arka aks → arka tampon) | — | 0.9 m |
| Maks. direksiyon açısı | $\delta_{max}$ | 35° |
| Min. dönüş yarıçapı | $R_{min}$ | ≈ 3.86 m |
| Maks. park hızı | $v_{max}$ | 1.5 m/s |

Tüm parametreler tek bir dosyadadır: `src/vehicle/params.py`.

### 3.3 Çarpışma kontrolü

- Araç ayak izi (footprint), arka aks pozundan hesaplanan **shapely dikdörtgen poligonudur**.
- `is_collision`: ayak izi bir engelle kesişiyorsa veya park alanı sınırlarından taşıyorsa `True`.
- `min_clearance`: ayak izinin en yakın engele / duvara olan mesafesi (m); çarpışmada 0.
- **Güvenlik payı:** ayak izi `safety_margin` kadar büyütülebilir.
- **Sürekli kontrol:** planlayıcılar yolu sık örnekler (ör. 0.1 m) ve her pozu kontrol eder. Böylece köşe kesme ve "tünelleme" engellenir.
- **Hızlı ön kontrol:** Araç 4 daireyle örtülür. Engellere olan mesafe 0.05 m'lik bir ızgarada bir kez hesaplanır. Tüm daireler net biçimde serbestse sonuç "çarpışma yok" olur, aksi halde kesin shapely testi karar verir. Sonuç kesin testle birebir aynıdır (testle doğrulanır), açık alanda ~2–3 kat hızlıdır.

### 3.4 Planlama algoritmaları

| Algoritma | Tür | Kısaca | Rolü |
|---|---|---|---|
| **Reeds–Shepp eğrileri** | Analitik | İleri/geri hareketle iki poz arasındaki en kısa yol (48 kelime ailesi); engelleri yok sayar | Hybrid A\*'da analitik genişleme ve heuristic, RRT\*'da steering fonksiyonu |
| **Hybrid A\*** | Arama tabanlı | Sürekli durumlarla 3B ızgarada A\*; motion primitive'ler (sol/düz/sağ × ileri/geri) | Planlayıcı 1 |
| **RRT\*** (Reeds–Shepp steer) | Örnekleme tabanlı | Asimptotik olarak optimal ağaç arama, yeniden bağlama (rewire) | Planlayıcı 2 |
| **Tek RS eğrisi** | Analitik | RS adaylarını kısadan uzuna dener, çarpışmasız ilkini döndürür | Taban çizgisi (baseline); Hybrid A\*'ın analitik genişleme adımı |

**Hybrid A\* maliyet fonksiyonu:**

$$
g = \sum \big( \ell_i \cdot w_{dir}(i) \big) + w_{\delta}\sum|\delta_i| + w_{\Delta\delta}\sum|\delta_i - \delta_{i-1}| + w_{sw}\cdot N_{switch}
$$

Burada $w_{dir}$ geri gitmeye ek ceza katsayısı, $N_{switch}$ vites değişim sayısıdır.

**Heuristic:** $h = \max\big(h_{RS}(q, q_{goal}),\ h_{2D}(q)\big)$

- $h_{RS}$: engelleri yok sayan, kinematik kısıtlara uyan en ucuz Reeds–Shepp adayının **bizim maliyet fonksiyonumuzla** hesaplanan maliyeti (geri çarpanı ve vites cezası dahil). Bu, salt RS uzunluğundan çok daha sıkı bir tahmindir ama kesin olarak kabul edilebilir (admissible) değildir.
- $h_{2D}$: kinematik kısıtları yok sayan, engelleri (yarım araç eni kadar şişirilmiş) dikkate alan 2B Dijkstra mesafesi.

**Uygulama ayrıntıları** (`src/planners/hybrid_astar.py`, varsayılanlar `HybridAStarConfig` içinde):

| Ayar | Değer | Gerekçe |
|---|---|---|
| Izgara | 0.1 m × 0.1 m × 2.5° | Dar park yerlerinde düğümlerin ayrışması için |
| Primitive | 0.2 m yay, 5 direksiyon × ileri/geri | `parallel_hard`'da araç boşluk içinde yalnızca birkaç desimetre hareket edebiliyor; 0.5 m'lik primitive'ler hiç sığmıyor |
| Arama yönü | **Hedeften başlangıca**, sonra yol ters çevrilir | Sıkışık uç park yeridir. Oradan çıkıp açık alandaki başlangıca RS ile bağlanmak kolaydır (`parallel_hard`: hedeften 0.1 s, başlangıçtan zaman aşımı). Kinematik model zamanda tersinir olduğundan geçerlidir. |
| Analitik genişleme | Her 5 genişlemede bir, 48 RS adayı maliyet sırasıyla | Çarpışmasız en ucuz aday kabul edilir |
| Sonlandırma | İlk çözümden sonra açık listede daha ucuz düğüm kalmayana kadar devam | Dik parkta maliyeti ~%30 azaltır (2 → 1 vites değişimi) |
| Mesafe cezası | Sürülen her metre için $20 \cdot (1 - d/0.3)^2$, $d$ = ayak izinin engele mesafesi (m) | Cezasız planlayıcı engellere mm düzeyinde yaklaşıyordu; ceza ile geniş geometrilerde en küçük mesafe 16–27 cm. Yumuşak terimdir, yolu yasaklamaz (bkz. `docs/basarisizlik_analizi.md` §3) |

Planlayıcı her çağrıdan sonra `planner.last_stats` içinde genişleme sayısı, süre, maliyet ve başarısızlık nedenini tutar (deney ve başarısızlık analizi için).

**RRT\* uygulaması** (`src/planners/rrt_star.py`, varsayılanlar `RRTStarConfig` içinde):

| Ayar | Değer | Gerekçe |
|---|---|---|
| Ağaç kökü | **Hedef**; yol sonunda ters çevrilir | Hybrid A\* ile aynı gerekçe: dar uç park yeridir, açık alandaki başlangıca RS ile bağlanmak kolaydır |
| Kenar | Maliyet sırasıyla en çok 6 RS adayı; ilk çarpışmasızı | Maliyet Hybrid A\* ile aynı ağırlıklar: uzunluk × (geri 2), vites değişimi +10 (kenar birleşimleri dahil) |
| Genişletme | En yakın düğümden örneğe giden eğrinin çarpışmasız ilk kısmı, en çok 3 m | Çarpışan genişletmeyi atmak yerine dar alandan adım adım çıkılabilir |
| Örnekleme | %10 hedef, %20 kök çevresinde Gauss (σ = 1.5 m, 30°), kalan düzgün | Kök çevresi örnekleri ağacın park yerinden çıkmasını sağlar |
| Ebeveyn seçimi / rewire | Komşular (yarıçap $\propto (\log n / n)^{1/3}$, en çok 20) alt sınıra göre sıralanır ve budanır; rewire sonrası maliyet alt ağaca yayılır | RRT\* (Karaman & Frazzoli, 2011) |
| Hedefe bağlanma | Her yeni düğümden çarpışmasız RS eğrisi denenir; süre/iterasyon dolana kadar en iyi çözüm tutulur | Hybrid A\*'ın analitik genişlemesinin karşılığı |
| Eğrilik | Aracın en büyük eğriliğinin **0.9**'u | RS kenarları tam kilitte sürer; kontrolcüye düzeltme payı kalmaz. 5 seed × 6 senaryoda Pure Pursuit ile park edebilen yollar: 1.0 → 15/28 (direksiyon hızına duyarlı son kontrolcüyle 26/28), 0.9 → 28/28 |
| Sınırlar | 3000 iterasyon, 10 s | — |

İlk ölçümler (20 seed): `perpendicular_hard` 20/20, `parallel_hard` 15/20 (6000 iterasyonla 17/20). Dar paralel park, rastgele örneklemenin bilinen zayıf noktası olan dar geçit problemidir.

### 3.5 Yol düzeltme (smoothing) ve hız profili

1. **Yol düzeltme: Reeds–Shepp kısayolları** (`src/optimization/smoothing.py`, `run_demo.py --smooth`). Yol üzerinde 0.5 m aralıklı çapa pozlar seçilir (vites noktaları dahil). Her çapadan, daha ucuz ve çarpışmasız **tek bir RS eğrisiyle** ulaşılabilen en uzak çapaya kısayol yapılır. Maliyetin ağırlıkları planlayıcılarla aynıdır: uzunluk × (geri 2), vites değişimi +10, direksiyon değişimi 2/rad. Kısayolun eğriliği yolun kendi en büyük eğriliğini aşmaz; böylece RRT\*'ın takip payı korunur. Engel mesafesi de düşmez. Düzeltilmiş yol, toplam maliyeti **en az %5** düşürüyorsa kullanılır; aksi halde orijinal yol döner.
   - **Etki** (6 senaryo; `hybrid_astar_c2f` + RRT\* 5 seed): Hybrid A\* yollarının hiçbiri değişmiyor (zaten neredeyse optimal). RRT\* yollarının 10/28'i iyileşiyor (maliyet −%7 ile −%48), `perpendicular_hard`'da 3 seed'de gereksiz vites değişimleri 3 → 1. Kapalı döngüde park etme oranı değişmiyor (28/28).
   - **Neden gradyan inişi (Dolgov vd., 2010) değil?** İlk olarak o uygulandı. İki planlayıcının yolları da en büyük eğrilikteki RS yaylarından oluşuyor. Uçlar ve vites noktaları sabitken her adım yayları kirişe doğru çekiyor ve sabit uçlardaki eğriliği sınırın üstüne çıkarıyor (10–40 adımda 0.26 → 0.46–0.70 1/m). Hiçbir aday uygulanabilir olmadı ve yollar değişmedi. Kısayol yöntemi ise tanımı gereği uygulanabilir RS eğrileri üzerinde kalıyor.
   - **Neden %5 eşiği?** Eşik olmadan Hybrid A\* yolları %1–3 kısalıyordu, ama park yerine düz son yaklaşma (3.5 m) geç bir direksiyon geçişiyle değişiyordu ve 6 yolun 2'si kapalı döngüde artık park edemiyordu.
2. **Hız profili:** Pure Pursuit içinde (bölüm 3.6). Yamuk profil, segment sonunda $v=0$.

### 3.6 Yörünge takibi: Pure Pursuit

- Referans yol sabit yönlü (ileri / geri) segmentlere bölünür.
- Aktif segmentte bakış mesafesi (lookahead) $l_d = l_0 + k|v|$ ile hedef nokta seçilir ve direksiyon $\delta = \arctan\!\big(2L\sin\alpha / l_d\big)$ olarak hesaplanır.
- Geri segmentlerde $v<0$ kullanılır ve geometri aynalanır (Snider, 2009).
- Segment sonunda araç **durur**, sonra yön değiştirir.

**Uygulama** (`src/control/pure_pursuit.py`, `PurePursuitController`):

| Karar | Seçim | Gerekçe |
|---|---|---|
| Segment takibi | Yalnızca aktif segment; en yakın nokta yalnızca ileriye doğru aranır | İleri ve geri parçalar üst üste biner; tüm yolda arama yanlış parçaya atlar |
| Bakış mesafesi | $l_0 = 0.5$ m, $k = 0$ | 6 senaryoda {0.5, 0.7, 1.0} m × {0, 0.3} s × {0.5, 1.0} m/s taraması: çarpışmasız ve ≤ 8 cm hatalı tek ayar. Daha uzun bakış `perpendicular_hard`'ın dar geri yaylarını iç taraftan kesiyor (27 cm → çarpışma). |
| Hız | 0.5 m/s, ivme ≤ 1 m/s², segment sonunda $\sqrt{2ad}$ ile sıfıra iner | 1 m/s'de direksiyon hızı sınırı (40°/s) RS eğrilik geçişlerine yetişemiyor |
| Direksiyon | ±35° ve 40°/s ile sınırlı; vites değişiminde araç **dururken** tekerlekler yeni açıya çevrilir | Gerçekçi direksiyon dinamiği |
| Direksiyon hızına duyarlı hız | Önündeki 1.5 m'de gereken direksiyon değişimine göre $v \le \dot\delta_{max} \cdot s / \lvert\Delta\delta\rvert$ | Hybrid A\* yolları tam sağdan tam sola anlık geçiyor; 0.5 m/s'de tekerlekler bunun için ~0.9 m istiyor. Rastgele başlangıçlarda takip hatası 24 cm'ye çıkıyor ve araç çarpıyordu |
| Kısa segmentler | 1 m'den kısa, tek yönlü dönen (S-eğrisi olmayan) segmentlerde bakış mesafesi ≥ 1.5 m | Paralel parkın son kısa (0.2–0.6 m) manevralarında 0.5 m bakış birkaç cm'lik yanal hatayı aracı döndürerek düzeltiyor ve 4–8° yönelim hatası bırakıyordu |
| Segment sonu | Bakış noktası segmentin son yayının **devamına** konur | Düz uzantı kısa tam kilitli parçalarda az direksiyon veriyordu (`parallel_hard` son yönelim hatası 3.8° → 1.5°) |

**Kapalı döngü sonuçları** (`hybrid_astar_c2f` yolları, dt = 0.1 s): 6 nominal senaryonun hepsinde çarpışma yok; son konum hatası ≤ 1 cm, yönelim hatası ≤ 1.2°, RMS takip hatası 2.6–3.4 cm, en büyük takip hatası ≤ 7.7 cm, gerçek ayak izi mesafesi ≥ 16 cm. 60 rastgele başlangıçta (6 senaryo × 10 seed) **60/60** park; son iki düzeltme olmadan 50/60.

**Çarpışma tanımı:** Planlayıcılar 0.1 m büyütülmüş ayak izini kullanır. Sürüş sırasındaki çarpışma ise **gerçek** ayak iziyle kontrol edilir (`env.is_collision(state, margin=0.0)`): güvenlik payı, takip hatasını karşılamak için vardır.

### 3.7 Dinamik durum ve yeniden planlama

Uygulama: `src/planners/replanning.py` (`ReplanningExecutor`). Olaylar senaryo YAML'ının `events:` bölümünde tanımlanır ve **sürüş zamanına** göre tetiklenir. Sürüş zamanı, planlama beklemeleri hariç tutulan simülasyon saatidir; böylece olayın aracın hangi konumunda tetiklendiği bilgisayarın hızına bağlı olmaz ve deneyler tekrarlanabilir.

| Tetikleyici | Ne zaman yeniden planlanır? |
|---|---|
| **Yeni engel** (`type: obstacle`, `box` / `car` / `polygon`) | Yalnızca **kalan yol** artık çarpışmalıysa. Engel aracın üzerine düşerse koşu `obstacle_on_vehicle` ile biter. |
| **Hedef kayması** (`type: goal_shift`) | Her zaman (eski yol yanlış poza gidiyor) |
| **Takip hatası** (yalnızca kontrolcü modunda) | Araç referanstan `max_tracking_error` (0.5 m) fazla saparsa |

- Yeniden planlama aracın **mevcut pozundan** yapılır. Planlama süresince araç durur; ölçülen süre simülasyon saatine bekleme olarak eklenir.
- Kontrolcü yoksa araç planlanan yolu birebir izler ("ideal takip"). Böylece planlama etkileri takip etkilerinden ayrılabilir. `simulation/run_dynamic_demo.py --controller pure_pursuit` ile kapalı döngü çalışır. Kontrolcü yolu bitirdiği halde araç hedef toleransı dışındaysa koşu `goal_not_reached` ile biter.
- **Smoothing:** `ReplanningExecutor(..., smoother=smooth_path)` ilk planı ve her yeniden planı smoothing'den geçirir; süresi planlama süresine dahildir.
- **Başlangıç güvenlik payının içindeyse:** Yeni engel aracın 0.1 m'lik payına girer ama araca değmezse, planlayıcılar `start_in_collision` ile reddeder. Bu durumda yürütücü, başlangıcın serbest kaldığı en büyük payla (0.02 m adımlarla) planlar (`ExecutorConfig.relax_start_margin`, varsayılan açık). Gerçek ayak izi hiç gevşetilmez.
- Sonuç (`ExecutionResult`): başarı, başarısızlık nedeni (`initial_plan_failed`, `replan_failed`, `collision`, `obstacle_on_vehicle`, `timeout`, `goal_not_reached`), her yeniden planlamanın zamanı/nedeni/süresi ve planlayıcının kendi hata nedeni (ör. `goal_in_collision`, `exhausted`).


---

## 04. Yöntem seçim gerekçeleri ve alternatifler

| Seçim | Gerekçe |
|---|---|
| **Hybrid A\*** | Park ve yarı yapılandırılmış ortamlar için literatürde kanıtlanmış bir yöntemdir (DARPA Urban Challenge, Dolgov vd. 2010). Deterministiktir ve aynı girdiye aynı çıktıyı verir. Reeds–Shepp analitik genişlemesi hedefe tam pozla bağlanmayı sağlar. Vites değişimi cezası maliyet fonksiyonuna doğrudan eklenebilir. |
| **RRT\*** | Örnekleme tabanlı ve olasılıksal olarak tamdır (probabilistically complete). Asimptotik olarak optimal bir yöntemdir. Izgara çözünürlüğüne bağlı değildir. Hybrid A\* ile **farklı bir paradigmayı** (arama ↔ örnekleme) temsil ettiği için karşılaştırma bilimsel olarak anlamlıdır. Rastgele olduğundan başarı oranı ve süre dağılımı incelenebilir. |
| **Reeds–Shepp** | İleri/geri hareketle en kısa yolları verir. Park manevraları geri vitese dayandığı için Dubins eğrileri (yalnızca ileri) yetersizdir. |
| **Pure Pursuit** | Basit ve sağlamdır, az parametre gerektirir, düşük hızlı park için yeterlidir. Ekibin kısıtlı süresine uygundur. |
| **Saf Python 2B simülatör** | Kurulumu kolaydır, Windows ve Linux'ta aynı şekilde çalışır. Deneyler hızlı ve tekrarlanabilirdir (seed). Tüm kod incelenebilir. |

**Neden önce 2B, sonra Gazebo?**

- Temel soru **nonholonomik hareket planlama**. Bunun için hızlı ve tekrarlanabilir bir 2B simülatör yeterliydi; yüzlerce deney koşusu (bkz. bölüm 08) onunla yapıldı.
- 2B planlayıcılar ve kontrolcü tamamlanınca, sonuçların fizik motoru ve eksik bilgi altında da geçerli olup olmadığını görmek için **ROS 2 Jazzy + Gazebo Harmonic** eklendi. 2B çekirdek kütüphane olarak kullanılmaya devam eder.
- CARLA kullanılmadı: güçlü bir GPU ve büyük kurulum ister, ihtiyaç duyulan sensörleri ve aracı Gazebo karşıladı.

**Değerlendirilen ama kapsam dışı bırakılan alternatifler:**

| Alternatif | Neden şimdilik yok |
|---|---|
| State Lattice | Primitive kütüphanesi üretimi ek iş gerektirir. Hybrid A\* ile benzer bir paradigmadır. |
| Stanley, MPC (CasADi + IPOPT) | MPC güçlüdür ama ek bağımlılık ve ayar süresi ister. Gelecek iş olarak bırakıldı. |
| Optimizasyon tabanlı iyileştirme (OBCA, Zhang vd.) | Yalnızca referans olarak tartışılacak. NLP çözücü kapsam dışıdır. |
| Düz geometrik yol (holonomik A\*) | Uygulanamaz yolu göstermek için basit bir referans olarak eklenebilir; uygulanmadı (isteğe bağlı). |

---

## 05. Sistem mimarisi ve temel çalışma akışı

```mermaid
flowchart LR
    S["Senaryo (YAML)<br/>simulation/scenarios"] --> E["ParkingEnv<br/>src/environment"]
    E --> P{"Planlayıcı<br/>src/planners"}
    P -->|Hybrid A*| PA["Path<br/>(x, y, yaw, dir)"]
    P -->|RRT*| PA
    RS["Reeds–Shepp<br/>src/planners/reeds_shepp.py"] -.-> P
    PA --> SM["Smoothing<br/>src/optimization"]
    SM --> C["Pure Pursuit<br/>src/control"]
    C -->|"(v, δ)"| V["Bisiklet modeli<br/>src/vehicle"]
    V -->|"durum"| C
    V --> M["Metrikler<br/>src/metrics"]
    V --> A["Animasyon<br/>src/visualization"]
    E -. "is_collision / min_clearance" .-> P
    E -. "yeni engel / hedef kayması" .-> P
```

**Çalışma akışı:**

1. Senaryo YAML dosyasından park alanı, engeller, başlangıç ve hedef okunur (`ParkingEnv.from_scenario`).
2. Planlayıcı, $q_{start}$'tan $q_{goal}$'e ileri/geri segmentlerden oluşan bir `Path` üretir veya başarısızlıkta `None` döndürür.
3. Yol düzeltilir ve segmentlere bölünür.
4. Pure Pursuit her $\Delta t$ adımında $(v, \delta)$ üretir. Bisiklet modeli bir sonraki durumu hesaplar.
5. Yeni engel veya hedef kayması olursa yeniden planlama tetiklenir.
6. Tüm durumlar kaydedilir, metrikler hesaplanır ve animasyon üretilir.

**Ortak arayüz** (`src/common/types.py`, değişiklik için ekip onayı gerekir):

```python
State = tuple[float, float, float]          # (x [m], y [m], yaw [rad])  arka aks
PathPoint = tuple[float, float, float, int] # (x, y, yaw, direction)  +1 ileri, -1 geri
Path = list[PathPoint]

class Planner(Protocol):
    def plan(self, start: State, goal: State, env: "ParkingEnv") -> Path | None: ...

class ParkingEnv:
    def is_collision(self, state: State) -> bool: ...
    def min_clearance(self, state: State) -> float: ...

class Controller(Protocol):
    def step(self, state: State, ref: Path, dt: float) -> tuple[float, float]: ...  # (v, steer)
```

**Klasör yapısı:**

```
autonomous-parking-motion-planning/
├── src/
│   ├── common/          # types.py (ortak arayüz), utils.py (seed, yollar)
│   ├── vehicle/         # params.py, bicycle_model.py, footprint.py
│   ├── environment/     # parking_env.py (YAML → engeller, çarpışma, mesafe)
│   ├── planners/        # reeds_shepp.py, hybrid_astar.py, coarse_to_fine.py, replanning.py, rrt_star.py
│   ├── optimization/    # smoothing.py (Reeds–Shepp kısayolları)
│   ├── control/         # pure_pursuit.py
│   ├── metrics/         # metrics.py (RunMetrics + metrik fonksiyonları)
│   └── visualization/   # animator.py (Matplotlib çizim + animasyon)
├── simulation/
│   ├── scenarios/       # parallel_{easy,medium,hard}.yaml, perpendicular_{...}.yaml, dynamic/*.yaml
│   ├── run_demo.py, run_dynamic_demo.py              # tek senaryo animasyonu
│   ├── run_experiments.py, run_dynamic_experiments.py # deney matrisleri (bölüm 8.4, 8.4.1)
│   ├── failure_analysis.py, failure_plots.py         # başarısızlık analizi (docs/)
│   ├── rrt_iteration_study.py                        # RRT* iterasyon bütçesi ölçümü
│   └── make_figures.py                               # README GIF'leri ve figürleri
├── ros2/parking_gz/     # ROS 2 + Gazebo paketi: dünya üretimi, LiDAR haritası, sürüş düğümü, trafik, video
├── tests/               # pytest
├── results/             # deney CSV'leri, özet tabloları ve analiz figürleri
├── assets/              # README GIF'leri ve figürleri
├── docs/  references/  cv/
├── requirements.txt  pyproject.toml  CLAUDE.md  LICENSE
```

---

## 06. Geliştirme araçları / simülasyon ortamı

| Bileşen | Araç / Kütüphane |
|---|---|
| Dil | Python 3.11+ (3.11 veya 3.12) |
| Sayısal hesaplama | NumPy, SciPy |
| Geometri ve çarpışma | Shapely (≥ 2.0) |
| Görselleştirme | Matplotlib (animasyon → GIF, Pillow) |
| Senaryo tanımı | YAML (PyYAML) |
| Sonuç analizi | pandas, tqdm |
| Test | pytest |
| Sürüm kontrolü | Git + GitHub (feature branch + PR) |
| 3B simülasyon | Gazebo Harmonic, ROS 2 Jazzy, RViz2 (Ubuntu 24.04 veya Windows'ta WSL2) |
| Referans implementasyon | [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (MIT) |

**2B simülatör:** Saf Python kinematik simülatördür ve tek başına çalışır; ROS veya Gazebo kurulumu gerektirmez. Rastgelelik içeren her yer `seed` parametresi alır.

**3B simülasyon:** [`ros2/parking_gz`](ros2/parking_gz/README.md) paketi, `src/` altındaki planlayıcıları ve Pure Pursuit'i fizik motoruyla sürülen Ackermann bir araca bağlar. Araç engelleri simülasyondan hazır (`obstacles:=gazebo`) ya da yalnızca kendi LiDAR haritasından (`obstacles:=lidar`) alır. Ayrıntılar: [docs/gazebo_dogrulama.md](docs/gazebo_dogrulama.md).

**Senaryo dosyası örneği** (`simulation/scenarios/parallel_hard.yaml`; yaw değerleri **derece**, pozlar **arka aks**):

```yaml
name: parallel_hard
type: parallel
difficulty: hard
gap_ratio: 1.3                 # boşluk uzunluğu / araç boyu
bounds: [0.0, 0.0, 32.0, 9.0]  # x_min, y_min, x_max, y_max (sınırlar duvar/kaldırım sayılır)
safety_margin: 0.1             # ayak izi her yönde 0.1 m büyütülür (sert güvenlik payı)
spot: {center: [14.925, 1.25], yaw: 0.0, length: 5.85, width: 2.5}
obstacles:                     # (kısaltılmış: dosyada 4 araç var)
  - {type: car, center: [9.75, 1.25, 0.0]}
  - {type: car, center: [20.1, 1.25, 0.0]}
start: [18.85, 4.25, 0.0]
goal: [13.575, 1.25, 0.0]
```

| Senaryo | Geometri |
|---|---|
| `parallel_easy / medium / hard` | Boşluk = araç boyu × 1.6 / 1.4 / 1.3 (7.2 / 6.3 / 5.85 m) |
| `perpendicular_easy / medium / hard` | Park yeri genişliği = araç eni × 1.6 / 1.4 / 1.25, koridor 7 / 6 / 5 m, geri geri park |
| `dynamic/perpendicular_obstacle` | `perpendicular_easy` + 4 s sürüşten sonra dönüş alanında 1 × 1 m engel → yol bloke → yeniden planlama |
| `dynamic/parallel_goal_shift` | `parallel_medium` + 3 s'de hedef 0.4 m ileri kayar (araç park yerine girerken) |
| `dynamic/parallel_blocked_slot` | `parallel_easy` + 2 s'de park yerinin içine nesne düşer → **beklenen başarısızlık** (`replan_failed` / `goal_in_collision`) |

**PythonRobotics kullanımı:** Uyarlanan her dosyanın başına kaynak dosya, lisans (MIT, © Atsushi Sakai ve katkıcılar) ve yapılan değişiklikler yazılır. Uyarlanan dosyalar aşağıda listelenir:

| Bizim dosya | Kaynak (PythonRobotics) | Durum |
|---|---|---|
| `src/planners/reeds_shepp.py` | — (PythonRobotics'ten **uyarlanmadı**; formüller Reeds & Shepp 1990 §8, simetri yapısı OMPL `ReedsSheppStateSpace` formülasyonu, BSD-3) | Tamamlandı |
| `src/planners/hybrid_astar.py` | — (PythonRobotics'ten **uyarlanmadı**; Dolgov vd. 2010 makalesinden yazıldı) | Tamamlandı |
| `src/planners/coarse_to_fine.py` | — (projeye özgü; Hybrid A\* sarmalayıcısı) | Tamamlandı |
| `src/planners/rrt_star.py` | — (PythonRobotics'ten **uyarlanmadı**; Karaman & Frazzoli 2011 makalesinden yazıldı) | Tamamlandı |
| `src/control/pure_pursuit.py` | — (PythonRobotics'ten **uyarlanmadı**; Snider 2009 raporundan yazıldı) | Tamamlandı |

---

## 07. Kurulum ve projeyi çalıştırma adımları

Gereksinim: **Python 3.11 veya üstü** (3.12.10 ile test edildi), Git. Kurulu sürümü görmek için: Windows'ta `py --list`, Linux/Mac'te `python3 --version`.

### Windows (PowerShell)

```powershell
git clone https://github.com/berkannkcmn/autonomous-parking-motion-planning.git
cd autonomous-parking-motion-planning
py -3 -m venv .venv          # veya belirli sürüm: py -3.11 / py -3.12
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

> **Not:** `Activate.ps1` "running scripts is disabled on this system" hatası verirse, mevcut kullanıcı için betik çalıştırmaya izin verin ve tekrar deneyin:
> ```powershell
> Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned
> ```
> Yalnızca o oturum için: `Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass`

### Linux / macOS (bash/zsh)

```bash
git clone https://github.com/berkannkcmn/autonomous-parking-motion-planning.git
cd autonomous-parking-motion-planning
python3 -m venv .venv        # python3 --version >= 3.11 olmalı
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```

### Çalıştırma (her iki platformda aynı, repo kökünden)

```bash
pytest                                                  # testler
python simulation/run_demo.py --scenario parallel_hard --planner hybrid_astar_c2f --smooth   # tam akış
python simulation/run_demo.py --scenario perpendicular_hard --planner rrt_star --seed 3 --smooth
python simulation/run_demo.py --scenario parallel_easy --planner hybrid_astar_c2f --save results/demo.gif --no-show
python simulation/run_demo.py --scenario parallel_hard --v -1 --steer-deg -30 --duration 5   # planlayıcısız, sabit komut
```

`--planner` seçenekleri: `none`, `hybrid_astar`, `hybrid_astar_c2f` (önce kaba 0.5 m, başarısızsa ince 0.2 m Hybrid A\*), `rrt_star`, `reeds_shepp` (taban çizgisi: aramasız tek RS eğrisi; mevcut senaryoların hiçbirinde çarpışmasız tek eğri yok, bu beklenen bir sonuç). Varsayılan `none`'dır: araç `--v` / `--steer-deg` ile verilen sabit komutla sürer (bisiklet modelini denemek için). Planlayıcı seçilince yol Pure Pursuit ile sürülür.

Dinamik senaryolar (yeni engel / hedef kayması, yeniden planlama):

```bash
python simulation/run_dynamic_demo.py --scenario dynamic/perpendicular_obstacle --planner hybrid_astar_c2f --controller pure_pursuit
python simulation/run_dynamic_demo.py --scenario dynamic/parallel_goal_shift --planner hybrid_astar_c2f --controller pure_pursuit
python simulation/run_dynamic_demo.py --scenario dynamic/parallel_blocked_slot   # beklenen başarısızlık (ideal takip)
```

Deney matrisi (bölüm 8.2) `simulation/run_experiments.py` ile koşulur. Koşular **seri** çalışır, böylece planlama süreleri karşılaştırılabilir. Tam matris bu bilgisayarda ~20 dakika sürüyor.

```bash
python simulation/run_experiments.py                                  # 6 senaryo × 3 planlayıcı × 20 seed
python simulation/run_experiments.py --seeds 3 --planners hybrid_astar_c2f   # hızlı deneme
python simulation/run_experiments.py --scenarios parallel_hard --no-smooth
python simulation/run_experiments.py --summarize-only                  # runs.csv'den özeti yeniden üret
```

Çıktılar `results/experiments/`: `runs.csv` (koşu başına bütün metrikler), `summary.csv`, `summary.md` (bölüm 8.4 tablosu), `meta.json` (bilgisayar, Python sürümü, ayarlar).

Dinamik senaryoların deneyi (bölüm 8.4.1) → `results/dynamic/`:

```bash
python simulation/run_dynamic_experiments.py                          # 3 senaryo × 3 planlayıcı × 20 seed
python simulation/run_dynamic_experiments.py --summarize-only
```

Başarısızlık analizi ([docs/basarisizlik_analizi.md](docs/basarisizlik_analizi.md)) ve RRT\* iterasyon ölçümü:

```bash
python simulation/failure_analysis.py gap-sweep --planner hybrid_astar_c2f --margin 0.1
python simulation/failure_analysis.py gap-sweep --planner rrt_star --seeds 10 --margin 0.1
python simulation/failure_analysis.py obstacle-map --planner hybrid_astar_c2f --scenario parallel_medium --region 10 0 24 9 --time-limit 5 --time 2
python simulation/rrt_iteration_study.py                      # 3000 vs 10 000 iterasyon → results/rrt_iterations/
```

3B simülasyon (Ubuntu 24.04 veya WSL2; kurulum ~4 GB indirir, ayrıntılar [`ros2/parking_gz/README.md`](ros2/parking_gz/README.md)):

```bash
sudo bash ros2/parking_gz/setup_ubuntu.sh
# yeni bir terminalde, yalnızca LiDAR ile:
ros2 launch parking_gz park.launch.py scenario:=random_parallel obstacles:=lidar
ros2 launch parking_gz park.launch.py scenario:=random_perpendicular obstacles:=lidar
ros2 launch parking_gz park.launch.py scenario:=random_angled obstacles:=lidar
```

README görselleri (GIF'ler ve figürler, bölüm 8.5) `assets/` klasörüne üretilir:

```bash
python simulation/make_figures.py all          # veya: gifs | overview | compare | close-call
```

---

## 08. Test, deney, metrik ve örnek çıktılar

### 8.1 Birim testleri

`pytest` ile 151 test (2026-12-12'de hepsi geçti). 3B paketin 19 testi ayrıdır: `cd ros2/parking_gz && python3 -m pytest test -q`. Başlıcaları:

- `tests/test_bicycle_model.py`: düz/geri hareket, dönüş yönü, maksimum direksiyonda tam çember ($R_{min}$ doğrulaması), direksiyon sınırlaması.
- `tests/test_collision.py`: tüm senaryolarda başlangıç ve hedefin çarpışmasız olması, boşluk oranları, engel/sınır çarpışması, yönelime bağlılık, `min_clearance` değeri, güvenlik payı, çalışma anında engel ekleme.
- `tests/test_reeds_shepp.py`, `test_hybrid_astar.py`, `test_coarse_to_fine.py`, `test_rrt_star.py`: uç noktalar, simetri, çarpışmasızlık, eğrilik sınırı, seed ile tekrarlanabilirlik, başarısızlık nedenleri.
- `tests/test_smoothing.py`, `test_pure_pursuit.py`: kısayolların uygulanabilirliği; ileri/geri segment takibi ve 6 senaryoda kapalı döngü park.
- `tests/test_replanning.py`: yeni engel / hedef kayması / takip hatası tetikleyicileri, olay zamanlaması, bitiş koşulu, güvenlik payı gevşetme, smoothing.
- `tests/test_metrics.py`, `test_run_experiments.py`, `test_run_dynamic_experiments.py`, `test_failure_analysis.py`, `test_rrt_iteration_study.py`, `test_scenario_builder.py`, `test_animator.py`: metrikler ve deney/analiz betiklerinin küçük koşuları.

### 8.2 Deney matrisi

**2 park tipi × 3 zorluk × 3 planlayıcı × 20 rastgele başlangıç = 360 koşu**

| Faktör | Seviyeler |
|---|---|
| Park tipi | paralel, dik |
| Zorluk | easy, medium, hard |
| Planlayıcı | Hybrid A\* (kaba→ince, ana), RRT\*, Hybrid A\* (ince, süre karşılaştırması) |
| Başlangıç pozu | 20 rastgele (seed = 0…19): senaryo başlangıcı çevresinde ±3 m, ±0.5 m, ±15°, çarpışmasız (`scenario_builder.random_start`) |

Ek deneyler:

- **Geometri hassasiyeti:** Paralel parkta boşluk oranı (1.05–1.60), dik parkta koridor genişliği (3.5–8 m) taranarak üç planlayıcının yol bulma ve kapalı döngüde park etme oranı, vites değişimi ve en küçük mesafe ölçüldü (RRT\* 10 seed). Sonuçlar: [docs/basarisizlik_analizi.md, bölüm 7](docs/basarisizlik_analizi.md#7-kapalı-döngü-ve-rrt-ile-tekrar-2026-12-03).
- **Dinamik durum:** `simulation/scenarios/dynamic/` altındaki 3 senaryo × 3 planlayıcı × 20 rastgele başlangıç, Pure Pursuit ile kapalı döngü (`simulation/run_dynamic_experiments.py`, sonuçlar bölüm 8.4.1). Engel konumunun etkisi ayrıca 374 konumluk bir haritayla tarandı ([docs/basarisizlik_analizi.md, bölüm 7.3](docs/basarisizlik_analizi.md)).
- **Başarısızlık analizi:** `simulation/failure_analysis.py` (boşluk oranı ve koridor taramaları, dinamik engel konum haritası, Hybrid A\* ablasyonu, çözünürlük deneyi). Bulgular ve figürler: **[docs/basarisizlik_analizi.md](docs/basarisizlik_analizi.md)**. Öne çıkanlar: `exhausted` sonuçları fiziksel imkânsızlık değil; planlayıcı engellere mm düzeyinde yaklaşıyor (maliyette mesafe terimi yok); 0.1 m güvenlik payıyla eski `parallel_hard` (1.2) çözülemez hale geliyordu. **Ekip kararı (2026-12-02):** mesafe cezası + 0.1 m güvenlik payı bütün senaryolarda açık, `parallel_hard` 1.3'e genişletildi; deneylerde ana planlayıcı `hybrid_astar_c2f`.

Zaman metrikleri **tek bir bilgisayarda** ölçülür: Intel Core 12. nesil (Family 6 Model 154), Windows 11, Python 3.12.10 (`results/experiments/meta.json`).

### 8.3 Metrikler

| Metrik | Birim | Açıklama |
|---|---|---|
| Başarı oranı | % | Yol bulundu + takip edildi + tolerans içinde + çarpışma yok |
| Son konum hatası | m | Son poz ile hedef arasındaki Öklid mesafesi |
| Son yönelim hatası | ° | |
| Vites değişim sayısı | adet | |
| Yol uzunluğu | m | |
| Min. engel mesafesi | m | Yol boyunca `min_clearance` minimumu |
| Planlama süresi | ms | |
| RMS takip hatası | m | Sürülen yolun referansa yanal mesafesi |

### 8.4 Sonuç tablosu

6 senaryo × 3 planlayıcı × **20 rastgele başlangıç** (seed 0–19) = 360 koşu, 2026-12-02, tek bilgisayar (Intel 12. nesil, Windows 11, Python 3.12), seri koşu. Her koşu: planla → smoothing → Pure Pursuit (dt = 0.1 s). Başarı = yol bulundu + gerçek ayak iziyle çarpışma yok + son poz 0.1 m / 3° içinde. Hata, mesafe, vites ve uzunluk **başarılı koşuların ortalaması**; planlama süresi **tüm koşuların medyanı**. Ham veri: `results/experiments/runs.csv`.

| Park tipi | Zorluk | Planlayıcı | Başarı (%) | Konum hatası (m) | Yönelim hatası (°) | Vites değişimi | Yol uzunluğu (m) | Min. mesafe (m) | Planlama (ms) | RMS takip (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| Paralel | easy | Hybrid A\* (kaba→ince) | 100 | 0.019 | 0.69 | 1.2 | 8.9 | 0.24 | 38 | 0.030 |
| Paralel | easy | RRT\* | 100 | 0.011 | 0.29 | 1.4 | 8.8 | 0.19 | 3471 | 0.026 |
| Paralel | easy | Hybrid A\* | 95 | 0.017 | 0.88 | 1.2 | 8.7 | 0.22 | 172 | 0.030 |
| Paralel | medium | Hybrid A\* (kaba→ince) | 100 | 0.027 | 1.23 | 1.4 | 8.5 | 0.20 | 206 | 0.031 |
| Paralel | medium | RRT\* | 80 | 0.014 | 0.31 | 1.6 | 8.5 | 0.19 | 1152 | 0.026 |
| Paralel | medium | Hybrid A\* | 100 | 0.028 | 1.29 | 1.4 | 8.5 | 0.20 | 144 | 0.031 |
| Paralel | hard | Hybrid A\* (kaba→ince) | 100 | 0.022 | 1.73 | 3.5 | 8.4 | 0.17 | 166 | 0.030 |
| Paralel | hard | RRT\* | 45 | 0.008 | 0.38 | 3.9 | 8.7 | 0.14 | 622 | 0.024 |
| Paralel | hard | Hybrid A\* | 100 | 0.022 | 1.73 | 3.5 | 8.4 | 0.17 | 135 | 0.030 |
| Dik | easy | Hybrid A\* (kaba→ince) | 100 | 0.013 | 0.02 | 1.0 | 18.7 | 0.25 | 212 | 0.033 |
| Dik | easy | RRT\* | 100 | 0.013 | 0.59 | 1.0 | 18.9 | 0.20 | 3971 | 0.028 |
| Dik | easy | Hybrid A\* | 100 | 0.010 | 0.05 | 1.0 | 18.7 | 0.25 | 1921 | 0.034 |
| Dik | medium | Hybrid A\* (kaba→ince) | 100 | 0.013 | 0.01 | 1.0 | 18.4 | 0.25 | 156 | 0.032 |
| Dik | medium | RRT\* | 100 | 0.014 | 0.67 | 1.4 | 19.8 | 0.21 | 3559 | 0.027 |
| Dik | medium | Hybrid A\* | 100 | 0.009 | 0.05 | 1.0 | 18.4 | 0.25 | 1739 | 0.033 |
| Dik | hard | Hybrid A\* (kaba→ince) | 100 | 0.012 | 0.10 | 1.0 | 18.2 | 0.22 | 963 | 0.033 |
| Dik | hard | RRT\* | 95 | 0.015 | 0.34 | 1.5 | 19.4 | 0.17 | 2796 | 0.027 |
| Dik | hard | Hybrid A\* | 100 | 0.012 | 0.10 | 1.0 | 18.2 | 0.22 | 716 | 0.033 |

**Bulgular**

- **Hybrid A\* (kaba→ince) 120/120** başarı ve dik parkta en hızlısı: medyan 156–963 ms. Saf Hybrid A\* dik easy/medium'da ~1.7–1.9 s (8–11 kat daha yavaş). Paralel parkta kaba aşama çoğu zaman sıkışık hedefte tükendiği için iki sürüm benzer (135–206 ms).
- **RRT\*'ın bütün başarısızlıkları planlama aşamasında** (`max_iterations`): `parallel_hard` 9/20, `parallel_medium` 16/20, `perpendicular_hard` 19/20. Bu, dar geçit problemidir. Sıkışık paralel park, rastgele örneklemenin çok vitesli bir manevrayı bulmasını gerektirir. Planlanabilen **her** RRT\* yolu park etti.
- **Takip:** 360 koşunun hiçbirinde çarpışma yok. Planlanan 359 yolun 358'i tolerans içinde park etti; tek istisna saf Hybrid A\*'ın bir `parallel_easy` koşusu (`goal_not_reached`). RMS takip hatası 2.4–3.4 cm; 0.1 m güvenlik payı bu hatayı rahatça karşılıyor.
- **Yol kalitesi:** Hybrid A\* yolları dik parkta daha kısa (18.2–18.7 m, RRT\* 18.9–19.8 m) ve engellere daha uzak (0.22–0.25 m, RRT\* 0.17–0.21 m). RRT\* paralel parkta biraz daha az yönelim hatası bırakıyor (0.3° / 1–1.7°). Bunun sebebi, eğriliği %90'da tutarak kontrolcüye pay bırakması.
- **Süre:** RRT\* süre bütçesinin çoğunu yolu iyileştirmeye harcadığı için (10 s / 3000 iterasyon) medyan 0.6–4 s. Paralel hard'daki düşük medyan, erken tükenen başarısız koşulardan geliyor.

### 8.4.1 Dinamik senaryolar

3 dinamik senaryo × 3 planlayıcı × **20 rastgele başlangıç** = 180 koşu, 2026-12-03, aynı bilgisayar, seri koşu. Olaylar YAML'daki **sürüş zamanında** tetiklenir. Araç planlama sırasında bekler. Kontrolcü Pure Pursuit'tir. Her benimsenen yol (ilk plan ve yeniden planlar) statik deneylerdeki gibi smoothing'den geçer; smoothing süresi planlama süresine dahildir. Beklenen sonuç:
- `parallel_goal_shift` ve `perpendicular_obstacle`: araç, çarpışmadan ve son poz 0.1 m / 3° içinde olacak şekilde park eder.
- `parallel_blocked_slot`: engel hedef pozun üstüne düşer, yani görev imkânsızdır. Beklenen davranış, aracın `goal_in_collision` ile durmasıdır.

"Yeniden planlama" sütunu, yeniden planlanan koşulardaki en uzun yeniden planlama süresinin medyanıdır. Hata sütunları park eden koşuların ortalamasıdır. Ham veri: `results/dynamic/runs.csv`.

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

**Bulgular**

- **180 koşunun hiçbirinde çarpışma yok.** Park yeri kapandığında üç planlayıcı da 20/20 durumu doğru tanıyıp duruyor (`goal_in_collision`).
- **Hybrid A\* (kaba→ince) ve saf Hybrid A\* 60/60 beklenen sonuç.** Önceki koşuda tek istisna `parallel_goal_shift` seed 18'di (4.3 cm, yönelim 3.7° > 3°):
  - Yeniden planlanan yolun son ileri segmenti 0.99 m'lik bir S-eğrisi (tam sağ, sonra tam sol direksiyon).
  - Pure Pursuit 1 m'den kısa segmentlerde 1.5 m bakış kullanıyordu. Bakış noktası segment sonunun ötesine, son yayın devamına düştüğü için S-eğrisinin ilk yarısı yok sayılıyordu.
  - Düzeltme: uzun bakış yalnızca tek yönlü dönen kısa segmentlerde (paralel parkın son manevraları); kısa S-eğrilerinde 0.5 m. Seed 18: 3.7° → 0.44°, konum 4.3 → 1.3 cm. Statik matriste (360 koşu) park sonuçları değişmedi.
- **RRT\* hedef kaymasında 15/20.** Başarısızlıkların hepsi planlamada (`max_iterations`): 4'ü ilk planda, 1'i yeniden planlamada. Engel senaryosunda 20/20.
- **Yeniden planlama süresi asıl farkı yaratıyor.** Araç planlanırken bekliyor. Kaba→ince ile bu bekleme 0.14–0.30 s. Dik parktaki engelde saf Hybrid A\* ile 2.2 s, RRT\* ile 2.1–3.3 s. Gerçek bir araçta bu fark, engel karşısında birkaç saniye durmak demek.
- **Süre ölçümü notu:** Smoothing'siz ilk koşudaki süreler (`results/dynamic_raw/`) bu koşudakilerin yaklaşık 2 katıydı. Fark, smoothing'in hiç rol oynamadığı `parallel_blocked_slot` ilk planlamasında da aynı oranda görülüyor. Yani farkın nedeni smoothing değil, bilgisayarın o anki durumu. Bu koşunun süreleri, statik deneylerle (bölüm 8.4) tutarlı.
- **Rastgele başlangıç olayın etkisini değiştiriyor:** dik parktaki engel, başlangıca göre koşuların %70–95'inde yolu kesiyor.

### 8.4.2 3B ortam (Gazebo) sonuçları

**Son sürüm, yalnızca LiDAR:** 36 rastgele ortam, her biri farklı seed ile bir kez koşuldu (2026-12, commit `b075b1c`). **35/36 park, çarpışma yok.**

| Grup | Başarı | Son konum hatası |
|---|---|---|
| Paralel | 9/9 | 0.8–2.2 cm |
| Dik | 8/9 | 0.1–1.2 cm |
| Açılı | 9/9 | 0.6–1.9 cm |
| Hareketli (yaya, çıkan araç, çizgiyi aşan komşu) | 9/9 | 0.5–1.9 cm |

Tek başarısızlık dik park ortam 7 (seed 13): iki giriş yönü de 10 s'lik planlama sınırına takıldı, araç çarpmadan durup bekledi.

**Planlayıcı karşılaştırması:** aynı 6 senaryo × 5 seed × 2 planlayıcı, üç düzeyde (180 koşu, çarpışma yok). Bu koşular son sürüş kurallarından (yoldan sapma, vites denetimi) öncedir.

| Planlayıcı | 2B | Gazebo, tam bilgi | Gazebo, LiDAR |
|---|---|---|---|
| Hybrid A\* (kaba→ince) | 30/30 | 30/30 | 30/30 |
| RRT\* | 28/30 | 28/30 | 26/30 |

RRT\*'ın 8 kaybının hepsi `parallel_hard`'da ve nedeni yol bulamamak; 2B'deki dar geçit bulgusuyla uyumlu. Yöntem, grafikler ve başarısızlık incelemeleri: [docs/gazebo_dogrulama.md](docs/gazebo_dogrulama.md).

### 8.5 Örnek çıktılar

Bütün görseller `python simulation/make_figures.py all` ile `assets/` klasörüne üretilir (~1 dk). Animasyonlarda araç ileri giderken mavi, geri giderken turuncu, **gerçek** bir çarpışmada kırmızıdır. Uzun GIF'ler 4 kat hızlı oynar.

**Park animasyonları** (Hybrid A\* kaba→ince + smoothing + Pure Pursuit):

| Paralel, hard (boşluk 1.3 × araç boyu, 3 vites) | Dik, hard |
|---|---|
| ![parallel_hard](assets/parallel_hard.gif) | ![perpendicular_hard](assets/perpendicular_hard.gif) |

**Dinamik durumlar** (`simulation/scenarios/dynamic/`):

| Yeni engel → yeniden planlama → park etti | Park yeri kapandı → görev imkânsız (beklenen başarısızlık) |
|---|---|
| ![perpendicular_obstacle](assets/dynamic_perpendicular_obstacle.gif) | ![parallel_blocked_slot](assets/dynamic_parallel_blocked_slot.gif) |

Sağdaki örnekte engel hedef pozun üzerine düşer. Yürütücü bunu planlayıcı hatasından ayırır: planlayıcı `goal_in_collision` döner, araç durur.

**Altı senaryo** (planlanan yol ileri/geri renkli, sürülen yol kesikli, gri: aracın ara pozları):

![Altı senaryo](assets/scenarios_overview.png)

**Deney matrisi** (bölüm 8.4'teki 360 koşu): başarı oranı ve planlama süresi. RRT\*'ın kaybı dar paralel parkta, süre farkı ise dik parkta belirgin.

![Deney karşılaştırması](assets/experiment_comparison.png)

**Başarısızlık örnekleri:**

- *Dar geometride planlayıcı sınırı:* Hybrid A\* 0.1 m payla 1.25 × araç boyundan kısa boşlukta yol bulamıyor; RRT\* 1.35'in altında %60–70'te kalıyor.

  ![Paralel park, planlayıcı karşılaştırması](results/failure_analysis/gap_sweep_compare_margin0.1.png)

- *Takipte pay tükenmesi:* 3.5 m koridorda araç engele 0.7 cm'ye kadar yaklaşıyor (planlanan yolda 15 cm).

  ![3.5 m koridor](assets/close_call_aisle_3.5m.png)

Ayrıntılar ve diğer figürler: [docs/basarisizlik_analizi.md](docs/basarisizlik_analizi.md).

### 8.6 Tartışma soruları

Cevaplar bölüm 8.4–8.5'teki deneylere ve [docs/basarisizlik_analizi.md](docs/basarisizlik_analizi.md)'ye dayanır. Bütün sayılar 0.1 m güvenlik payıyla ölçüldü.

**1. Hangi geometrilerde hangi planlayıcı daha başarılıdır ve neden?**

Dar geometride Hybrid A\*, geniş geometride iki planlayıcı eşit başarılı; ama Hybrid A\* (kaba→ince) her durumda hem daha güvenilir hem daha hızlı.

- **Dar paralel park, RRT\*'ın zayıf olduğu yer.** Deney matrisinde RRT\* `parallel_hard`'da 9/20, `parallel_medium`'da 16/20 başarılı; Hybrid A\* (kaba→ince) 120 koşunun hepsinde başarılı. Boşluk taramasında Hybrid A\* 1.25 × araç boyundan, RRT\* 1.275'ten itibaren yol buluyor. RRT\* 1.275–1.35 arasında %60–70'te kalıyor, %100'e ancak 1.40'ta ulaşıyor.
- **Neden:** Sıkışık bir boşluğa girmek 3–7 vites değişimli bir manevra gerektiriyor. Bu manevraların C-uzayında kapladığı hacim çok küçük ("dar geçit" problemi). Hybrid A\*'ın sistematik araması, engelleri bilen 2B heuristic'i ve hedefe Reeds–Shepp ile analitik bağlanması bu geçidi deterministik olarak buluyor. RRT\*'ın rastgele örnekleri ise oraya düşmeyi beklemek zorunda: bütün RRT\* başarısızlıkları `max_iterations` ile bitiyor.
- **Dar koridorlu dik park:** Hybrid A\* 3.5–8 m arasındaki 19 koridor genişliğinin hepsinde yol buluyor. RRT\* 4.75 m'nin altında %0–90'da kalıyor.
- **Geniş geometride fark kalite ve sürede:** Dik parkta iki planlayıcı da %95–100 başarılı. Ama Hybrid A\* yolları daha kısa (18.2–18.7 m, RRT\* 18.9–19.8 m) ve engellere daha uzak (0.22–0.25 m, RRT\* 0.17–0.21 m). Planlama süresi kaba→ince ile 156–963 ms, RRT\* ile 2.8–4.0 s.
- **RRT\*'ın tek üstünlüğü:** Eğriliği sınırın %90'ında tuttuğu için paralel parkta daha küçük son yönelim hatası bırakıyor (~0.3°, Hybrid A\* 1–1.7°).

**2. Başarı, hata, hesaplama maliyeti ve güvenlik payı arasındaki ödünleşimler nelerdir?**

- **Güvenlik payı ↔ çözülebilirlik.** 0.1 m'lik pay, takip hatasını (RMS 2.4–3.4 cm, en fazla 7.7 cm) rahatça karşılıyor; takipte hiçbir koşuda çarpışma olmadı. Bedeli: eski `parallel_hard` (1.2 × araç boyu) çözülemez hale geldi ve 1.3'e genişletildi. Hybrid A\* artık 1.25'in altında yol bulamıyor.
- **Mesafe cezası ↔ vites değişimi ↔ süre.** Yumuşak mesafe cezası geniş geometrilerde en küçük mesafeyi 0.4–17 cm'den 21–27 cm'ye çıkardı; planlama süresi ~%20 arttı. Dar geometride ceza vites değişimi cezasıyla yarışıyor: planlayıcı fazladan bir vites değişimi yerine yakın geçmeyi seçiyor. 3.5 m koridorda bu yüzden sürüşte mesafe 0.7 cm'ye iniyor.
- **Hesaplama süresi ↔ başarı (RRT\*).** İterasyon sınırını 3000'den 10 000'e çıkarmak başarıyı %70'ten %84'e çıkarıyor, ama süreyi ~5 katına (2 s → 10 s) çıkarıyor. Yol maliyeti değişmiyor (bölüm 7.4).
- **Çözünürlük ↔ süre (Hybrid A\*).** Kaba→ince strateji önce 0.5 m'lik adımlarla arıyor, gerekirse 0.2 m'ye iniyor. Dik parkta 8–10 kat hız kazandırıyor; maliyet ve mesafe ince çözünürlükle aynı.
- **Planlama süresi dinamik durumda güvenliğe dönüşüyor.** Araç yeniden planlama süresince duruyor. Kaba→ince ile bu bekleme 0.14–0.30 s, saf Hybrid A\* ile 2.2 s, RRT\* ile 2.1–3.3 s (bölüm 8.4.1).
- **Payı gevşetmek ↔ başarı.** Engel aracın payına girdiğinde payı başlangıçta gevşetmek, bu 7 durumun 7'sini çözdü. Bedeli, o yolların takip hatasına daha az pay bırakması.

**3. Takip denetleyicisi planlanan yolun uygulanabilirliğini nasıl etkiliyor?**

Kinematik olarak uygulanabilir bir yol, kontrolcü onu sürebilmedikçe yeterli değil. Pure Pursuit, ayarlandıktan sonra bir başarısızlık kaynağı olmaktan çıktı.

- **Planlayıcı kontrolcüye pay bırakmalı.** RRT\*'ın tam direksiyon kilitli Reeds–Shepp yolları, direksiyon hızı sınırlı (40°/s) Pure Pursuit ile 28 yolun yalnızca 15'inde sürülebildi. Planlamada eğriliği %90'da tutmak bunu 28/28'e çıkardı.
- **Kontrolcü yolun yapısına göre ayarlanmalı.** İlk ayarlar (1 m bakış mesafesi, 1 m/s) `perpendicular_hard`'da çarpıştırıyordu. Hybrid A\* yollarındaki anlık tam sağ ↔ tam sol geçişler için direksiyon hızına duyarlı hız ve kısa segmentlerde uzun bakış gerekti. Rastgele başlangıçlarda park oranı bu düzeltmelerle 50/60'tan 60/60'a çıktı.
- **Ayarlandıktan sonra takip güvenilir.** Deney matrisinde planlanan 359 yolun 358'i, taramalarda Hybrid A\* yollarının 34/34'ü ve RRT\* yollarının 288/288'i park etti. Son konum hatası 1–3 cm.
- **Kısa segmentlerde bakış mesafesi segmentin şekline bağlı.** Tek yönlü kısa yaylarda uzun bakış (1.5 m) yönelimi korurken, kısa bir S-eğrisinde aynı ayar eğrinin ilk yarısını yok sayıyordu (dinamik hedef kayması seed 18: 3.7°). Kural "kısa ve tek yönlü" olarak daraltıldı; Hybrid A\* tabanlı dinamik koşular 60/60.
- **Değerlendirme kuralı da sonucu etkiliyor.** Yürütücü aracı, toleransa girdiği anda, hâlâ hareket halindeyken başarılı sayıyordu. Konum hatası ~8 cm görünüyordu; kontrolcü bitince değerlendirildiğinde ~1.5 cm.

**4. Yöntemlerin zayıf yanlarını ortaya çıkaran senaryolar hangileridir?**

| Senaryo | Ortaya çıkan zayıflık |
|---|---|
| Dar paralel boşluk (≤ 1.35 × araç boyu) | RRT\*: dar geçit, başarı %45–70. Hybrid A\*: 1.25'in altında ayrıklaştırma sınırı (`exhausted`); yol kuramsal olarak var. |
| 3.5 m koridorlu dik park | Mesafe cezası vites cezasına yeniliyor: sürüşte engele 0.7 cm. RRT\* bu genişlikte yol bulamıyor. |
| Park yerinin ağzına düşen yeni engel | Kaba→ince bile 16 konumda yeniden planlayamıyor (12 `exhausted`, 4 `timeout`). Hepsi park yerine giden "tek kapı" bölgesinde. |
| Araca çok yakın düşen engel | Güvenlik payı aracın kendi konumunu "çarpışmalı" yapıyor (`start_in_collision`). Başlangıçta payı gevşetmek çözdü. |
| Hedef kayması | Yeniden planlanan yolun 0.99 m'lik son S-eğrisi, Pure Pursuit'in kısa segment kuralının zayıflığını gösterdi (seed 18, yönelim 3.7°); kural daraltılınca çözüldü (0.44°). RRT\* ilk planda 4/20, yeniden planlamada 1/20 başarısız. |
| Park yerinin kapanması | Beklenen başarısızlık: üç planlayıcı da 20/20 durumu `goal_in_collision` ile tanıyıp çarpmadan duruyor. |

---

## 09. Yol haritası ve düzenli ilerleme günlüğü

### 9.1 Takvim

| Hafta | Tarih | Hedef | Durum (3 Ara) |
|---|---|---|---|
| 1 | 30 Kas – 6 Ara | Altyapı + Reeds–Shepp, Hybrid A\*, RRT\* çalışır halde. **6 Ara: birleştirme** | Tamamlandı; birleştirme 3 Ara'da yapıldı |
| 2 | 7 – 13 Ara | Pure Pursuit, smoothing, `run_experiments.py`, deney matrisinin koşulması | Erken tamamlandı (2 Ara) |
| 3 | 14 – 18 Ara | Dinamik senaryo, başarısızlık analizi, grafikler, README, demo videosu | Tamamlandı; demo videoları 3B ortamdan kaydedildi (depoya yalnızca GIF eklendi) |

```mermaid
gantt
    dateFormat  YYYY-MM-DD
    title Proje Zaman Çizelgesi (gerçekleşen, 3 Ara itibarıyla)
    section Altyapı ve planlayıcılar
    Altyapı (iskelet)           :done, a0, 2026-11-30, 1d
    Reeds–Shepp + Hybrid A*     :done, a1, 2026-11-30, 1d
    Kaba → ince Hybrid A*       :done, a3, 2026-12-02, 1d
    RRT*                        :done, a2, 2026-11-30, 3d
    Birleştirme (PR #1–#16)     :milestone, m1, 2026-12-03, 0d
    section Kontrol ve deneyler
    Pure Pursuit + smoothing    :done, b1, 2026-12-02, 1d
    Deneyler (run_experiments)  :done, b2, 2026-12-02, 1d
    section Analiz ve dokümantasyon
    Dinamik yeniden planlama    :done, c1, 2026-11-30, 4d
    Başarısızlık analizi        :done, c2, 2026-11-30, 4d
    README görselleri           :done, c4, 2026-12-03, 1d
    Demo videosu + final README :c3, 2026-12-14, 5d
    Teslim                      :milestone, m2, 2026-12-18, 0d
```

### 9.2 İlerleme günlüğü

| Tarih | Yapılan çalışma | Mevcut durum / Sorun | Sonraki adım |
|---|---|---|---|
| 2026-11-30 | Proje iskeleti kuruldu: klasör yapısı, ortak arayüz, bisiklet modeli, ParkingEnv (YAML + shapely çarpışma), animatör, 6 senaryo, `run_demo.py`, testler, README/CLAUDE.md | Planlayıcılar, smoothing, Pure Pursuit, metrikler henüz stub | Kişi A: Reeds–Shepp; Kişi B: RRT\* iskeleti; Kişi C: Pure Pursuit + `run_experiments.py` |
| 2026-11-30 | Reeds–Shepp tamamlandı (18 kelime tipi / 48 aday, uç nokta doğrulamalı), `ReedsSheppPlanner` taban çizgisi, 19 test (simetri ve üçgen eşitsizliği dahil) | En kısa RS eğrisi 6 senaryonun hepsinde park etmiş araçlara çarpıyor (beklenen); `reeds_shepp_length` ≈ 48 µs/çağrı | Kişi A: Hybrid A\* (analitik genişleme için `first_collision_free_path` hazır) |
| 2026-11-30 | Hybrid A\* tamamlandı: hedeften arama, maliyet-duyarlı RS heuristic'i, analitik genişleme, optimuma kadar devam; `ParkingEnv`'e mesafe ızgaralı hızlı ön kontrol | 6/6 senaryo çözülüyor (paralel ~0.1 s, dik ≤ 2.7 s). İlk sürüm `parallel_hard`'da zaman aşımına düşüyordu, hedeften arama ile çözüldü. Büyük dolambaçlı açık alanlarda yavaş (~7 s) | Dinamik yeniden planlama (yeni engel / hedef kayması); Pure Pursuit gelince uçtan uca deneme |
| 2026-11-30 | Dinamik yeniden planlama: `ReplanningExecutor` (yeni engel / hedef kayması / takip hatası tetikleyicileri), YAML `events:`, 3 dinamik senaryo, animasyonda beliren engeller ve değişen referans, `run_dynamic_demo.py`, 10 test | Olaylar ilk sürümde planlama süresini içeren saate bağlıydı ve tekrarlanabilir değildi; sürüş zamanına taşındı. Kontrolcü modu sahte bir kontrolcüyle test edildi, Pure Pursuit ile henüz denenmedi | Pure Pursuit gelince kapalı döngü deneme; başarısızlık analizi için engel konumu taraması |
| 2026-11-30 | Başarısızlık analizi altyapısı ve ilk sonuçlar (`failure_analysis.py`, `failure_plots.py`, `scenario_builder.py`), rapor `docs/basarisizlik_analizi.md` | Analiz, Hybrid A\* maliyetinde bir hata ortaya çıkardı (direksiyon cezası primitive başınaydı → metre başına yapıldı). Tek seferlik süre ölçümleri ~2.5 kat gürültülü → medyan kullanılıyor. **Ekip kararı gerekli:** güvenlik payı 0 mı 0.1 m mi? | Ekip kararı; mesafe maliyeti (Voronoi alanı); kaba→ince çözünürlük; RRT\* ve Pure Pursuit gelince analizlerin tekrarı |
| 2026-11-30 | Hybrid A\*'a yumuşak mesafe cezası (varsayılan açık); analizler yeniden koşuldu, rapor güncellendi | 6 senaryonun 5'inde en küçük mesafe 0.6–17 cm → 21–27 cm. Dar geometrilerde (paralel ≤ 1.35, koridor < 4.25 m) hâlâ cm düzeyinde: ceza vites değişimi cezasıyla yarışıyor. **Ekip kararı hâlâ açık:** yalnızca ceza mı, + 0.1 m pay mı? | Ekip kararı; kaba→ince çözünürlük; Pure Pursuit ile kapalı döngü |
| 2026-12-02 | Kaba → ince Hybrid A\* (`CoarseToFinePlanner`, `hybrid_astar_c2f`): önce 0.5 m primitive, başarısızsa 0.2 m; kaba yol için 0.15 m mesafe kapısı; 6 test | Dik park easy/medium 8–10 kat hızlı (1.4–1.6 s → 0.14–0.18 s), maliyet/mesafe ince ile aynı; `perpendicular_hard`'da kapı devreye giriyor (+0.4 s). Mesafe cezasını primitive içindeki her örnekte değerlendirmek denendi, `parallel_hard`'ı kötüleştirdiği için geri alındı | Ekip kararı: deneylerde varsayılan `hybrid_astar` mı `hybrid_astar_c2f` mi; güvenlik payı kararı hâlâ açık |
| 2026-12-02 | Ekip kararları uygulandı: bütün senaryolarda mesafe cezası + 0.1 m güvenlik payı (`safety_margin: 0.1`), `parallel_hard` 1.2 → 1.3 (5.85 m); deneylerde ana planlayıcı `hybrid_astar_c2f` | 6/6 senaryo iki planlayıcıyla da çözülüyor; en küçük mesafe her yerde ≥ 17 cm (`parallel_hard`: 3 cm / 5 vites → 17 cm / 3 vites). Başarısızlık analizi bölüm 1–6 eski ayarlarla ölçüldü | Taramaları yeni varsayılanlarla yeniden koşmak; Pure Pursuit ile kapalı döngü |
| 2026-12-02 | Pure Pursuit tamamlandı: segment bazlı takip, geri vites aynalaması, hız profili ve vites değişiminde durma, direksiyon hızı sınırı, son yayın devamında bakış noktası; yürütücü kontrolcü bitip hedefe varılmadıysa `goal_not_reached` ile duruyor; sürüşte çarpışma gerçek ayak iziyle kontrol ediliyor; 15 test | 6/6 senaryo kapalı döngüde park ediyor: konum ≤ 1.5 cm, yönelim ≤ 1.5°, en büyük takip hatası ≤ 7.7 cm. İlk ayarlar (1 m bakış, 1 m/s) `perpendicular_hard`'da çarpıyordu → tarama ile 0.5 m / 0.5 m/s | Metrikler, RRT\*, smoothing, `run_experiments.py` |
| 2026-12-02 | RRT\* tamamlandı (RS kenarlı, hedeften büyüyen ağaç, çarpışmasız ön ek ile genişletme, kök çevresi örnekleme, ebeveyn seçimi + rewire, her düğümden hedefe RS bağlantısı, `seed` ile tekrarlanabilir); `metrics.py` tamamlandı; 8 + 6 test | RRT\* 20 seed: `perpendicular_hard` 20/20, `parallel_hard` 15/20. Tam kilitli RS yolları Pure Pursuit ile çoğu zaman sürülemiyordu (15/28) → planlamada eğrilik ×0.9 (28/28) | Smoothing, `run_experiments.py` |
| 2026-12-02 | Smoothing tamamlandı: Reeds–Shepp kısayolları (planlayıcılarla aynı maliyet ağırlıkları + direksiyon değişimi, eğrilik girdinin tepesini aşmaz, mesafe düşmez, toplam kazanç ≥ %5); 6 test | Önce Dolgov gradyan inişi denendi: tam kilitli RS yaylarında hiçbir adım uygulanabilir olmadı. Kısayollar RRT\* yollarının 10/28'ini iyileştiriyor (`perpendicular_hard` vites 3 → 1), park oranı değişmiyor; Hybrid A\* yolları değişmiyor | `run_experiments.py` |
| 2026-12-02 | `run_experiments.py` + rastgele başlangıç üreticisi; tam deney matrisi koşuldu (360 koşu, ~9 dk), README 8.4 tablosu dolduruldu; 5 test | Hybrid A\* (kaba→ince) 120/120, Hybrid A\* 119/120, RRT\* 104/120 (bütün başarısızlıklar planlamada: `parallel_hard` 9/20). Takipte hiç çarpışma yok. Pure Pursuit önce rastgele başlangıçlarda 10/60 başarısızdı → direksiyon hızına duyarlı hız + kısa segmentte uzun bakış (60/60) | Başarısızlık analizini RRT\* ve kapalı döngüyle tekrarlamak; GIF'ler; rol eşleştirmesi |
| 2026-12-03 | Başarısızlık analizi kapalı döngüde ve RRT\* ile tekrarlandı (0.1 m pay): boşluk ve koridor taramaları 3 planlayıcıyla (RRT\* 10 seed), Pure Pursuit ile engel haritası; `failure_analysis.py`'ye `--seeds`/`--no-track`, karşılaştırma figürleri; `docs/basarisizlik_analizi.md` bölüm 7; 5 test | Yol bulunan her koşu park etti (Hybrid A\* 34/34, RRT\* 288/288). RRT\* dar geometride geride (paralel 1.275–1.35: %60–70; koridor < 4.75 m: %0–90), başarısızlıklar `max_iterations`. 3.5 m koridorda sürüşte mesafe 0.7 cm'ye iniyor. Engel haritasında yeni durum: engel güvenlik payına girince `start_in_collision` (7 konum) | Başlangıçta payı gevşetmek; RRT\* iterasyon sınırı; GIF'ler |
| 2026-12-03 | README görselleri: `make_figures.py` (4 GIF, altı senaryo özeti, deney karşılaştırması, 3.5 m koridor yakın geçiş figürü), README 8.5 dolduruldu; animatöre `frame_stride` / `view` / `dpi`; 2 test | Animatör aracı büyütülmüş ayak iziyle kırmızıya boyuyordu (0.1 m paydan sonra dar yerlerde sahte "COLLISION"), gerçek ayak izine çevrildi. 3.5 m koridor her adımda ölçülünce 0.7 cm (taramada 0.8 cm, her ikinci poz) | Dinamik senaryoların deney ölçümleri |
| 2026-12-03 | Dinamik senaryoların deneyi: `run_dynamic_experiments.py` (3 senaryo × 3 planlayıcı × 20 rastgele başlangıç, Pure Pursuit), README 8.4.1; yürütücüde kontrolcü modunun bitiş koşulu düzeltildi; 4 test | 180 koşuda çarpışma yok; kapanan park yeri 60/60 doğru tanındı. Hybrid A\* (kaba→ince) 59/60 (1 yönelim 3.7°), RRT\* hedef kaymasında 15/20 (`max_iterations`). Yürütücü araç toleransa girdiği anda (hareket halindeyken) başarı sayıyordu → kontrolcü bitince değerlendiriliyor, konum hatası ~8 cm → ~1.5 cm. Engel haritası değişmedi | Yeniden planlanan yola smoothing; başlangıçta pay; RRT\* iterasyon sınırı |
| 2026-12-03 | PR #1–#16 `main`'e birleştirildi. Yürütücüye `smoother` (her benimsenen yol smoothing'den geçer) ve başlangıçta güvenlik payı gevşetme (`relax_start_margin`) eklendi; dinamik deney smoothing ile yeniden koşuldu; `rrt_iteration_study.py`; 5 test | Engel haritasında payın içindeki 7 konumun 7'si de park etti (yeniden planlanıp park eden 25 → 32, %61 → %78). Smoothing dinamik sonuçları değiştirmedi; seed 18'in nedeni 0.99 m'lik son ileri segment. RRT\* 10 000 iterasyon: başarı %70 → %84, süre ~5 kat, maliyet aynı → varsayılan 3000 kaldı | Kısa son segment; RRT\*'ta ilk çözümden sonra iyileştirmeyi sınırlamak (Kişi B); final rapor, demo |
| 2026-12-03 | Kısa son segment düzeltildi: Pure Pursuit'te uzun bakış (1.5 m) yalnızca tek yönlü dönen kısa segmentlerde, kısa S-eğrilerinde temel bakış (`short_lookahead_on_s_curves=False`); dinamik deney yeniden koşuldu; 2 test | Dinamik `parallel_goal_shift` seed 18: 3.7° → 0.44° (Hybrid A\* ve kaba→ince 60/60). Statik matris regresyon için yeniden koşuldu: park sonuçları aynı (343/360), yalnızca 2 koşuda yönelim hatası < 0.4° değişti. Süreler makine durumu yüzünden %15–35 farklı ölçüldüğü için yayımlanan statik tablo korundu | RRT\*'ta ilk çözümden sonra iyileştirmeyi sınırlamak (Kişi B); final rapor, demo |
| 2026-12-03 | PR #18 birleştirildi, birleşmiş dallar temizlendi; README'deki eski bilgiler düzeltildi (test sayısı 149, Gantt şeması gerçekleşen tarihlere göre) | Teslim için açık iş: demo videosu | Demo videosu ve final README (Kişi D); RRT\* iyileştirme sınırı (Kişi B, isteğe bağlı) |
| 2026-12-03 | README 8.6'daki iki eski bilgi düzeltildi: yeniden planlama süreleri bölüm 8.4.1 ile eşitlendi, "hedef kayması" satırı PR #18 sonrasına göre güncellendi | Teslim için açık iş: demo videosu | Demo videosu ve final README (Kişi D) |
| 2026-12-04 – 12-06 | 3B ortam: `ros2/parking_gz` (ROS 2 Jazzy + Gazebo Harmonic), LiDAR haritası, yalnızca LiDAR ile planlama, acil durma; Hybrid A\* eğrilik payı 0.95; 180 koşuluk 2B ↔ Gazebo karşılaştırması | Hybrid A\* üç düzeyde de 30/30, RRT\* LiDAR ile 26/30; çarpışma yok | Videolar, hareketli ortam |
| 2026-12-10 – 12-12 | Sunum videoları; yaya, çıkan araç ve çizgiyi aşan komşu; yol verme, yoldan sapma ve vites denetimi, hedef düzeltme; giriş yönleri paralel planlanıyor. PR #22 `main`'e birleştirildi | Bir rastgele ortamda kaldırıma çarpma yaşandı; nedeni bulundu, vites denetimi eklendi. Son sürüm 36 ortamın 35'inde park etti, çarpışma yok; biri planlama süresine takıldı | Final rapor ve sunum |
| 2026-12-17 | README 3B çalışmaya göre güncellendi: kapsam, yöntem gerekçesi, kurulum, sonuçlar (8.4.2); proje raporu ve sunum hazırlandı | Statik 2B matris eğrilik payı eklenmeden önceki ayarlarla ölçüldü, tekrarlanmadı | Teslim |

---

## 10. Araştırma kaynakları ve referanslar

1. Dolgov, D., Thrun, S., Montemerlo, M., & Diebel, J. (2010). *Path planning for autonomous vehicles in unknown semi-structured environments.* The International Journal of Robotics Research, 29(5), 485–501. — **Hybrid A\***
2. Reeds, J. A., & Shepp, L. A. (1990). *Optimal paths for a car that goes both forwards and backwards.* Pacific Journal of Mathematics, 145(2), 367–393. — **Reeds–Shepp eğrileri**
3. Karaman, S., & Frazzoli, E. (2011). *Sampling-based algorithms for optimal motion planning.* The International Journal of Robotics Research, 30(7), 846–894. — **RRT\***
4. Paden, B., Čáp, M., Yong, S. Z., Yershov, D., & Frazzoli, E. (2016). *A survey of motion planning and control techniques for self-driving urban vehicles.* IEEE Transactions on Intelligent Vehicles, 1(1), 33–55. — **Survey**
5. Zhang, X., Liniger, A., & Borrelli, F. (2021). *Optimization-based collision avoidance.* IEEE Transactions on Control Systems Technology, 29(3), 972–983 (arXiv:1711.03449). Ayrıca: Zhang, X., Liniger, A., Sakai, A., & Borrelli, F. (2018). *Autonomous parking using optimization-based collision avoidance.* IEEE CDC. — **OBCA**
6. LaValle, S. M. (2006). *Planning Algorithms.* Cambridge University Press. http://lavalle.pl/planning/
7. Snider, J. M. (2009). *Automatic steering methods for autonomous automobile path tracking.* Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-09-08. — **Pure Pursuit / Stanley**
8. Sakai, A. et al. *PythonRobotics: Python sample codes for robotics algorithms.* https://github.com/AtsushiSakai/PythonRobotics (MIT License). arXiv:1808.10703.

Ayrıntılı liste ve notlar: [references/README.md](references/README.md)

---

## Lisans

MIT, bkz. [LICENSE](LICENSE). PythonRobotics'ten uyarlanan kodlar da MIT lisanslıdır ve kaynak notlarıyla belirtilir.
