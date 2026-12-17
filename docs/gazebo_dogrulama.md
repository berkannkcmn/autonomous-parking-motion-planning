# Gazebo doğrulaması: 2D sonuçları fizik simülasyonunda ve LiDAR ile tutuyor mu?

*İlk sürüm 6 Aralık 2026, son güncelleme 17 Aralık 2026 · 180 koşunun ham verileri `results/gazebo/`*

## 1. Soru

Projenin deneyleri (README 8.2) kinematik bisiklet modeliyle çalışan 2D simülatörde yapılıyor. Bu ortam
idealdir: araç komutu anında ve kusursuz uygular, engeller tam olarak bilinir. Bu belge aynı deneyi iki
gerçekçi ortamda tekrarlar ve şu soruya cevap verir: **2D'de bulduğumuz sonuçlar fiziksel bir araçta ve
yalnızca sensörle görülen bir dünyada da geçerli mi?**

## 2. Kurulum

Aynı senaryo, aynı planlayıcı ve **aynı rastgele başlangıç** (`random_start(env, rng(seed))`,
`simulation/run_experiments.py` ile birebir aynı) üç ortamda koşturuldu:

| Ortam | Araç | Engeller nereden |
|---|---|---|
| **2D** | kinematik bisiklet modeli (`run_experiments.run_one`) | senaryo dosyası (tam bilgi) |
| **Gazebo, Seviye 1** | Gazebo Harmonic fizik motoru: tekerlekler, sürtünme, Ackermann direksiyon eklemleri, hız denetleyicileri | çalışan simülasyondan okunur (tam bilgi) |
| **Gazebo, LiDAR (Seviye 2)** | aynı fiziksel araç | **yalnızca araçtaki LiDAR'ların biriktirdiği harita**; görülmemiş alan "boş" sayılır |

Seviye 2'deki sensörler:
- **Tavan LiDAR'ı:** 32 kanal, 360°, −30…+10°, 30 m.
- **Dört köşe LiDAR'ı:** 120°, −45…+15°, 15 m.
- **Gerçekçi dönüş modeli:**
  - 2 cm mesafe gürültüsü,
  - yüzey yansıtıcılığına ve geliş açısına bağlı nokta kaybı (siyah boya %5, beyaz %70, asfalt %10),
  - %1 rastgele kayıp.

Harita, her tarama sütununda zemine göre yükseklik ölçer; bordür gibi 8–10 cm'lik basamakları da engel
sayar. Yol kapanırsa araç durur ve yeniden planlar. Canlı taramada yolun önünde engel varsa acil durur.

Ortak ayarlar:
- **Planlayıcılar:** `hybrid_astar_c2f` (ana planlayıcı) ve `rrt_star`.
- **Senaryolar:** ekibin 6 senaryosu.
- **Tekrar:** senaryo başına 5 rastgele başlangıç (seed 0–4).
- **Toplam:** 6 × 2 × 5 × 3 = **180 koşu**.

Başarı ölçütü repo ile aynıdır: yol bulundu, gerçek ayak iziyle çarpışma yok ve araç hedefe 0.1 m / 3° içinde
durdu. Gazebo koşularında çarpışma ve son konum her zaman gerçek dünyaya göre değerlendirildi, aracın haritasına
göre değil. Bütün koşular tek bilgisayarda ve sırayla yapıldı (WSL2 Ubuntu 24.04, ROS 2 Jazzy, RTX 4050).

## 3. Sonuçlar

### 3.1 Başarı oranı

![Başarı oranı](figures/gazebo_basari.png)

| Senaryo | Hybrid A\*: 2D | Seviye 1 | LiDAR | RRT\*: 2D | Seviye 1 | LiDAR |
|---|---|---|---|---|---|---|
| parallel_easy | 100 | 100 | 100 | 100 | 100 | 100 |
| parallel_medium | 100 | 100 | 100 | 100 | 100 | 100 |
| parallel_hard | 100 | 100 | 100 | 60 | 60 | **20** |
| perpendicular_easy | 100 | 100 | 100 | 100 | 100 | 100 |
| perpendicular_medium | 100 | 100 | 100 | 100 | 100 | 100 |
| perpendicular_hard | 100 | 100 | 100 | 100 | 100 | 100 |
| **Toplam** | **30/30** | **30/30** | **30/30** | 28/30 | 28/30 | 26/30 |

Hiçbir koşuda çarpışma olmadı. Bütün başarısızlıklar "yol bulunamadı" türünden.

### 3.2 Hassasiyet ve yol (başarılı koşuların ortalaması)

| Senaryo | Planlayıcı | Konum hatası (cm) 2D / S1 / LiDAR | Yönelim hatası (°) 2D / S1 / LiDAR | Vites değişimi 2D / S1 / LiDAR | Min. mesafe (m) 2D / S1 / LiDAR |
|---|---|---|---|---|---|
| parallel_easy | Hybrid A\* | 0.7 / 0.6 / 0.7 | 0.20 / 0.15 / 0.14 | 1.2 / 1.2 / 1.2 | 0.20 / 0.20 / 0.20 |
| parallel_medium | Hybrid A\* | 0.8 / 1.4 / 1.1 | 0.35 / 0.27 / 0.23 | 1.6 / 1.6 / 1.8 | 0.19 / 0.18 / 0.18 |
| parallel_hard | Hybrid A\* | 0.6 / 1.7 / 1.5 | 0.19 / 0.07 / 0.31 | 3.6 / 3.6 / 5.8 | 0.13 / 0.13 / 0.14 |
| perpendicular_easy | Hybrid A\* | 0.1 / 0.7 / 0.8 | 0.04 / 0.03 / 0.04 | 1.0 / 1.0 / 1.0 | 0.25 / 0.25 / 0.23 |
| perpendicular_medium | Hybrid A\* | 0.2 / 0.8 / 0.6 | 0.05 / 0.04 / 0.03 | 1.0 / 1.0 / 1.0 | 0.25 / 0.23 / 0.17 |
| perpendicular_hard | Hybrid A\* | 1.8 / 0.7 / 1.2 | 0.03 / 0.01 / 0.03 | 1.0 / 1.0 / 1.0 | 0.18 / 0.18 / 0.17 |
| parallel_easy | RRT\* | 1.2 / 0.9 / 0.7 | 0.30 / 0.05 / 0.02 | 1.4 / 1.4 / 1.6 | 0.19 / 0.19 / 0.19 |
| parallel_medium | RRT\* | 1.3 / 0.9 / 1.1 | 0.28 / 0.03 / 0.05 | 1.8 / 1.8 / 2.0 | 0.19 / 0.19 / 0.18 |
| parallel_hard | RRT\* | 0.9 / 1.0 / 0.3 | 0.45 / 0.14 / 0.24 | 4.7 / 4.7 / 6.0 | 0.14 / 0.14 / 0.16 |
| perpendicular_easy | RRT\* | 1.4 / 0.9 / 0.7 | 0.44 / 0.32 / 0.31 | 1.0 / 1.0 / 1.0 | 0.22 / 0.24 / 0.14 |
| perpendicular_medium | RRT\* | 1.1 / 1.0 / 1.2 | 0.45 / 0.44 / 0.37 | 1.2 / 1.2 / 1.4 | 0.21 / 0.22 / 0.20 |
| perpendicular_hard | RRT\* | 1.5 / 1.3 / 1.4 | 0.40 / 0.35 / 0.30 | 2.0 / 2.0 / 1.8 | 0.17 / 0.16 / 0.19 |

### 3.3 Planlama ve sürüş süresi

Planlama süreleri senaryo başına medyandır. Gazebo'da bir koşudaki **bütün** planlamaların toplamıdır: ilk plan,
yeniden planlamalar ve yol bulunamadığında yapılan tekrar denemeler. Sürüş süresi simülasyon zamanıdır.

![Planlama süresi](figures/gazebo_planlama.png)

| Senaryo | Planlayıcı | Planlama (ms) 2D / S1 / LiDAR | Sürüş (s) 2D / S1 / LiDAR |
|---|---|---|---|
| parallel_easy | Hybrid A\* | 38 / 75 / 203 | 21.2 / 21.1 / 21.5 |
| parallel_medium | Hybrid A\* | 171 / 203 / 153 | 21.8 / 21.8 / 22.9 |
| parallel_hard | Hybrid A\* | 148 / 209 / 1235 | 25.9 / 25.7 / 35.5 |
| perpendicular_easy | Hybrid A\* | 212 / 437 / 860 | 34.7 / 34.8 / 35.3 |
| perpendicular_medium | Hybrid A\* | 224 / 429 / 711 | 33.4 / 33.5 / 34.1 |
| perpendicular_hard | Hybrid A\* | 191 / 388 / 818 | 32.6 / 32.8 / 34.2 |
| parallel_easy | RRT\* | 2538 / 2950 / 5797 | 21.3 / 23.7 / 30.0 |
| parallel_medium | RRT\* | 1281 / 1530 / 5173 | 22.3 / 24.0 / 29.0 |
| parallel_hard | RRT\* | 457 / 2319 / 26210 | 27.8 / 29.1 / 38.3 |
| perpendicular_easy | RRT\* | 3095 / 3747 / 17889 | 40.2 / 43.6 / 60.8 |
| perpendicular_medium | RRT\* | 2593 / 3341 / 11033 | 42.0 / 45.2 / 51.6 |
| perpendicular_hard | RRT\* | 2077 / 2512 / 5304 | 43.4 / 45.7 / 45.0 |

### 3.4 Aracın gözünden bir koşu

Paralel park, yalnızca LiDAR haritasıyla. Gri bilinmeyen, beyaz boş, siyah engel alan; mavi tavan, turuncu ön
köşe, mor arka köşe LiDAR noktaları; yeşil plan, ince kırmızı çizgi sürülen iz, sarı hedef. Hedef park yerinin
konumu araca verilir (boş yer tespiti yapılmaz), çevresi verilmez: uzaktan bilinmiyor (ilk kare), boşluk ve
komşu araçlar yaklaştıkça haritada beliriyor, plan buna göre düzeltiliyor.

![LiDAR haritası, dört an](figures/gazebo_harita.png)

### 3.5 Manevraların özeti

Aynı üç LiDAR koşusunda aracın ana hatları, her 1 m'de ve her vites değişiminde (soluk önce, koyu sonra;
yeşil ileri, turuncu geri). Paralel parkta araç boşluğu geçer, geri girer ve kısa bir ileri hareketle
ortalanır (2 vites değişimi). Dik parkta geçip geri girer (1). Açılı parkta tek hamlede ileri girer (0).
Bu şekiller bir kuraldan değil, Hybrid A\* aramasının en düşük maliyetli yolundan çıkar. Örneğin paralel
parkta tek hamlede ileri giriş, en küçük dönüş yarıçapıyla aracın ön köşesini kaldırıma taşırır.

![Üç park tipinde manevra](figures/gazebo_manevra.png)

### 3.6 Yeni ortamlarla doğrulama (2026-12-11)

Hiç kullanılmamış seed'lerle üretilen rastgele ortamlar (`gen_random`, seed 7–9), yalnızca LiDAR ile,
Hybrid A\* (kaba→ince):

| Ortam | Koşu | Sonuç |
|---|---|---|
| Paralel, seed 7 (boşluk 1.54) | 6 | 5 başarılı, **1 çarpışma** (ilk koşu, aşağıda) |
| Paralel, seed 8 (1.42) / seed 9 (1.42) | 1 / 1 | başarılı (2.1 / 1.5 cm) |
| Dik, seed 7 (park yeri 1.43 × en) | 1 | başarılı (1.0 cm) |
| Açılı, seed 7 (1.55 × en) | 1 | başarılı (1.5 cm) |

**Çarpışmanın nedeni takip, plan değil.** Son plan doğruydu: boşluğu geç, ~65° ile geri gir, düzleş,
kısa ileri düzeltme. Geri girişte aracın yönü plandan sürekli 15–20° geride kaldı. Pure Pursuit konumu
izliyor, yönü doğrudan düzeltmiyor; tam kilitli geri dönüşte bu fark kapanmadı. Araç park yerine ~33° eğik
girdi, sağ arka köşesi kaldırım çizgisini 3 cm geçti. Bu bir tekrarlanabilirlik sorunu da gösteriyor: aynı
ortam LiDAR haritasının zamanlamasına göre farklı planlarla sürülüyor ve 6 koşunun yalnızca birinde bu
durum oluştu.

**Önlem:** araç izlediği yol parçasından 0.3 m ya da 10° fazla saparsa durup bulunduğu yerden yeniden
planlıyor (`parking_node.py`, `OFF_PATH_*`). Çarpışan koşunun kaydı üzerinde kural, ileri kısmın sonunda
(0.30 m yan sapma) devreye girerdi: çarpışmadan 26 s önce, kaldırımdan uzakta. Kural eklendikten sonraki
13 koşunun (bu tablo ve bölüm 3.4'teki altı kayıt) hiçbirinde devreye girmedi, hiçbirinde çarpışma olmadı.
Yani kuralın normal sürüşü bozmadığı görüldü; çarpışmayı canlıda önlediği ise henüz gözlenmedi.

**Kök neden (2026-12-12, 2D yeniden oynatma).** Çarpışan koşunun son planını 2D simülatörde (ideal bisiklet
modeli, aynı Pure Pursuit) yeniden sürdük:

| Deneme | Sonuç |
|---|---|
| Eski plan, planın vites değiştirme noktasından | park (1.0 cm), geri girişte yön farkı ≤ 3° |
| Eski plan, Gazebo'daki aracın **gerçek** vites değiştirme noktasından (plandan 0.30 m ötede) | **çarpışma** (28.38, 1.25); Gazebo'da (28.33, 1.22). Yön farkı 20.5° |
| Aynı gerçek noktadan yeniden plan | park (0.4 cm) |
| Aynı noktadan Pure Pursuit + yön geri beslemesi, kazanç 0.5 / 1 / 2 | çarpışma / çarpışma / park (9 cm) |

Yön gecikmesi sonuçtu, sebep değil. Araç ileri kısmın sonunda plandan 0.30 m ötede durdu. Geri giriş tam
direksiyon kilidiyle planlanmıştı; kırılacak fazladan direksiyon kalmadığı için bu fark kapanamadı. Gazebo'daki
araç planın varsaydığı en küçük dönüş yarıçapını sürebiliyor: kayıtlarda geri ve ileri en büyük eğrilik planın
%96–101'i, çarpışan koşuda %101.

**Önlem 2: vites değişiminde kontrol** (`GEAR_LAT` 0.15 m, `GEAR_YAW` 5°). Araç her vites değişiminde zaten
duruyor. Durduğu yer bir sonraki parçanın başından daha uzaksa, bulunduğu yerden yeniden planlıyor. 84 LiDAR
koşusundaki 200 vites değişiminde sapma medyanı 0.6 cm, %95'lik dilimi 2 cm. Çarpışan koşudaki 0.30 m bunun çok
dışında. 0.3 m'lik yoldan sapma kuralı o koşuda ancak sınırda devreye girerdi. Kural eklendikten sonraki 5 Gazebo
koşusunun beşi de başarılı oldu, kural hiçbirinde devreye girmedi: eski seed 7 sokağı ×2, ana paralel, dik, eşit
park yerli seed 8. Yön geri beslemeli bir kontrolcü yerine yeniden planlama seçildi. Kontrolcü 2D deneylerin de
parçası, ve aynı durumu ancak yüksek kazançla kurtarıyor.

**Not (2026-12-12): rastgele paralel sokak üreteci değişti.** Gerçek bir sokaktaki gibi bütün park
yerleri artık aynı uzunlukta çiziliyor (`slot_pitch`), hedef de bunlardan biri. Komşu araçlar kendi yerlerinin
içinde duruyor; hedefin iki yanındakiler ortak çizgiye 5–25 cm uzakta. `gap_ratio`, iki komşu arasındaki
gerçek boşluğun araç boyuna oranı olarak hesaplanıyor. Önceki sürümde hedef, komşu araçların yerlerinden yaklaşık
1 m uzun görünüyordu. Bu yüzden aynı seed artık farklı bir sokak üretiyor: yukarıdaki tablo eski üreteçle yapıldı.
Yeni üreteçle seed 7, 8 ve 9 paralel sokaklarının üçü de başarılı (0.4 / 1.2 / 0.1 cm, çarpışma yok).
Sunumdaki ana paralel sahne ile dinamik sahneler ekibin sabit senaryolarından geliyor, onlar değişmedi.

### 3.7 Son sürüm: 36 rastgele ortam

Bütün sürüş kuralları eklendikten sonra (commit `b075b1c`) 36 farklı rastgele ortam, yalnızca LiDAR ile ve
Hybrid A\* (kaba→ince) ile birer kez koşuldu. **35'inde araç çarpışmasız park etti, hiçbirinde çarpışma olmadı.**

| Grup | Başarı | Son konum hatası |
|---|---|---|
| Paralel | 9/9 | 0.8–2.2 cm |
| Dik | 8/9 | 0.1–1.2 cm |
| Açılı | 9/9 | 0.6–1.9 cm |
| Hareketli (yaya, çıkan araç, çizgiyi aşan komşu) | 9/9 | 0.5–1.9 cm |

Tek başarısızlık dik park ortam 7'dir (seed 13): önden ve geri girişin ikisi de her denemede 10 s'lik planlama
sınırına takıldı, araç çarpmadan durup 60 s bekledi. Aynı ortam önceki koşularda 92–126 s'de park edebilmişti.
Her ortam bir kez koşulduğu için bu oran yön gösterir, kesin bir başarı olasılığı değildir.

## 4. Bulgular

**1. 2D sonuçları fizikte tutuyor.** Tam bilgiyle (Seviye 1) başarı oranları 2D ile **birebir aynı**: Hybrid A\*
30/30, RRT\* 28/30, ve RRT\* aynı iki başlangıçta başarısız. Vites değişimi sayıları ve engel mesafeleri de aynı.
Konum hatası Gazebo'da biraz değişiyor (0.1–1.8 cm), ama hepsi 10 cm toleransın çok altında. Kinematik modelin
idealleştirmeleri (anında direksiyon, kaymasız tekerlek) bu senaryolarda sonucu değiştirmiyor; 2D deneylerinin
vardığı sonuçlar gerçekçi bir araç modeli için de geçerli.

**2. Hybrid A\* yalnızca sensörle de çalışıyor.** LiDAR ile Hybrid A\* yine 30/30 başarılı, çarpışma yok.
Engellere mesafe çoğunlukla aynı kalıyor; bir senaryoda 0.25'ten 0.17 m'ye iniyor, ama 0.10 m güvenlik payının
üstünde. Bedel planlama süresinde: harita doldukça yol kapanıp yeniden planlandığı için toplam planlama 2D'nin
1–8 katı, ama medyan 0.15–1.2 s. En dar senaryoda (`parallel_hard`) araç harita netleştikçe manevrasını
düzelttiği için vites değişimi 3.6'dan 5.8'e, sürüş süresi 26'dan 36 s'ye çıkıyor.

**3. RRT\* sensörle zayıflıyor, özellikle dar paralel parkta.** RRT\*, `parallel_hard`'da (boşluk = 1.3 × araç
boyu) 2D'de ve Seviye 1'de 3/5 başarılı; LiDAR ile **1/5**. Ek başarısızlıkların (seed 3 ve 4) sebebi şu:
- LiDAR haritası 10 cm'lik hücrelerden oluştuğu için engelleri gerçeğinden 0–10 cm büyük gösteriyor.
- Bu, 1.3 × boyluk boşluğu daha da daraltıyor.
- RRT\* zaten bu senaryoda sınırda (2D'de de 2/5 başarısız). Ayrıca daha geniş dönüşlerle planlıyor (`curvature_scale = 0.9`).
- Sonuçta daralan boşlukta zaman sınırı içinde yol bulamıyor.

Hybrid A\* aynı haritada sorunsuz. LiDAR ile RRT\*'ın planlama süreleri de 2–5 kat artıyor (medyan 5–18 s).
Bu, README'deki "Hybrid A\* dar senaryolarda daha güvenilir" bulgusunu destekliyor ve gerçekçi algıda farkın
büyüdüğünü gösteriyor.

**4. Planlama süresi ortama göre değişiyor.** Gazebo Seviye 1'de planlama 2D'den biraz daha uzun (1.2–2 kat).
Sebebi, engellerin simülasyondan okunması ve düğümün ek işleri; algoritma aynı. Başarısız RRT\* koşularında
Gazebo süresi 8–27 saniyeye çıkıyor, çünkü düğüm yol bulamayınca vazgeçmeden önce (30 s simülasyon zamanı)
tekrar deniyor. 2D'de ise tek deneme yapılıyor.

**5. Haritalama hatası bulundu ve düzeltildi.** İlk LiDAR koşularından sonra, video kaydı sırasında bir dik park
senaryosu üç kez "hedef dolu" diye başarısız oldu. Sebep: haritalama her LiDAR taramasını zamanca en yakın konum
kaydıyla eşliyordu. Bilgisayar yüklüyken taramanın anına ait konum henüz gelmemiş oluyor, 0.06–0.16 s önceki konum
kullanılıyordu. 1.5 m/s'de bu, engellerin haritaya 10–20 cm kaymış çizilmesi demek. Düzeltmeden sonra tarama
kendi anının konum kaydını bekliyor ve konum iki kayıt arasından hesaplanıyor (`lidar_mapper._pose_at`). LiDAR
koşuları düzeltmeden sonra yeniden yapıldı; tablolardaki LiDAR değerleri yeni koşulardır. Düzeltmenin etkisi:

| | Düzeltmeden önce | Düzeltmeden sonra |
|---|---|---|
| Başarı (Hybrid A\* / RRT\*) | 30/30 / 26/30 | 30/30 / 26/30 |
| RRT\* `parallel_hard` min. mesafe | 0.06 m | 0.16 m |
| Konumun tarama zamanından sapması | 0.16 s'ye kadar | 0 s |

Başarı oranları değişmedi, çünkü bu deneyde bilgisayar ek yük altında değildi ve hata nadiren ortaya çıkıyordu.
Ama aracın engele en çok yaklaştığı durum belirgin şekilde düzeldi. Planlama süreleri yeni koşularda biraz daha
uzun; tarama, konum kaydını beklediği için haritaya birkaç milisaniye geç giriyor ve RRT\*'ın rastgele yapısı
nedeniyle süreler koşudan koşuya değişiyor.

## 5. Sınırlılıklar

- **Az tekrar:** Senaryo başına 5 başlangıç var; ekibin ana deneyinde 20. Başarı oranları 20'lik adımlarla
  ölçülüyor. Eğilimler net, ama küçük farkları yorumlarken dikkat gerekir.
- **Sadeleştirilmiş fizik:** Araç modelinde süspansiyon yok. Direksiyon ve tekerlek hızları ideal denetleyicilerle
  sürülüyor (sürtünme ve kütle var, motor modeli yok).
- **Yine de ideal sensör kısımları:** Gerçekçi LiDAR modeli kayıpları ve gürültüyü içeriyor; yağmur, toz,
  hareket bozulması ve kalibrasyon hatası yok.
- **Dinamik engel yok:** 180 koşuluk karşılaştırmada ortam durağan. Hareketli ortamlar yalnızca bölüm 3.7'deki 9 koşuda var.
- **Konum bilgisi hatasız:** Araç kendi konumunu Gazebo'dan alır; konum kestirimi (SLAM) ve odometri kayması yok.
- **Planlama süresinin anlamı:** Gazebo'daki planlama süreleri, düğümün koşu boyunca yaptığı bütün planlamaları
  içeriyor. 2D'deki tek planlamayla birebir karşılaştırılmamalı.

## 6. Tekrar üretmek

```bash
# WSL Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (ros2/parking_gz/README.md, setup_ubuntu.sh)
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 run parking_gz gz_experiments --seeds 5                   # ~1.5 saat; kaldığı yerden devam eder
ros2 run parking_gz gz_experiments --summarize-only --out <klasör>
ros2 run parking_gz report_figures --runs results/gazebo/runs.csv --out docs/figures [--map-run <kayıt klasörü>]
```

Videolar (`ros2/parking_gz/README.md`, "Video kaydı"): üstte 3B sahne, altta aracın LiDAR haritası, vites/hız ve
manevra aşaması. Büyük video dosyaları repoya konmuyor; README'deki küçük GIF bunlardan üretildi.

Çıktılar: `runs.csv` (koşu başına bir satır), `summary.csv`, `summary.md`, `meta.json`, ayrıca her Gazebo
koşusunun logu. Her koşunun sürülen yolu ve planları `~/parking_gz_results/runs/` altında JSON olarak bulunur.
