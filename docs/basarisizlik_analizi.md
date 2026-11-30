# Başarısızlık Analizi: Hybrid A\* Nerede ve Neden Başarısız Oluyor?

> **Durum:** Hybrid A\* ve dinamik yeniden planlama için ilk analiz (2026-11-30). Kontrolcü henüz yok; tüm sonuçlar **planlama düzeyinde** veya **ideal takip** (araç planlanan yolu birebir izler) ile elde edildi. RRT\* hazır olunca aynı analizler `--planner rrt_star` ile tekrarlanacak.
>
> **Yeniden üretme:** Tüm sayılar ve figürler `simulation/failure_analysis.py` ile üretildi. Komutlar her bölümün sonunda; ham veriler `results/failure_analysis/*.csv`.

## Özet

| # | Bulgu | Sonuç |
|---|---|---|
| 1 | Boşluk daraldıkça vites değişimi basamaklı artıyor | ≥ 1.325 × araç boyu: 1 vites değişimi; 1.15'te 6. Geçiş, teorik tek yay sınırına (≈ 1.35) yakın. |
| 2 | Dar boşluklardaki "yol yok" sonuçları **fiziksel imkânsızlık değil** | Boşluk araçtan uzun olduğu sürece bir yol kuramsal olarak vardır. Başarısızlıklar planlayıcının ayrıklaştırma sınırından kaynaklanıyor. |
| 3 | Planlayıcı engellere **milimetrik** yaklaşıyor | Maliyet fonksiyonunda engel mesafesi terimi yok. 0.1 m güvenlik payı ile çözülebilirlik sınırı 1.15'ten 1.275'e kayıyor ve `parallel_hard` (1.2) çözülemez hale geliyor. |
| 4 | Dik parkta koridor genişliği kritik değil | 3.5–8 m arası tüm koridorlar çözüldü; < 4 m'de 3 vites değişimi. |
| 5 | Dinamik engelde başarısızlıklar park yerinin ağzında toplanıyor | Hedefi bloke etmeyen, yol üzerindeki 28 engel konumunun 20'sinde yeniden planlama başarılı (%71). |
| 6 | Tasarım kararlarının etkisi ölçüldü | Hedeften arama `parallel_hard` için zorunlu. Maliyet-duyarlı heuristic perpendicular senaryolarda ≥ 3–5 kat hızlandırıyor. |

Analiz sırasında Hybrid A\* maliyet fonksiyonunda bir **hata** bulundu ve düzeltildi (bkz. [Ek A](#ek-a-analiz-sırasında-bulunan-hata)).

---

## 1. Paralel park: boşluk oranı

Boşluk uzunluğu / araç boyu oranı 1.05'ten 1.60'a 0.025 adımla tarandı (`src/environment/scenario_builder.py`, YAML senaryolarıyla aynı geometri).

![Paralel park boşluk taraması](../results/failure_analysis/gap_sweep_hybrid_astar.png)

**Gözlemler**

- **≥ 1.325:** tek vites değişimi (geri girip küçük bir ileri düzeltme).
- **1.225–1.30:** 2–3, **1.15–1.20:** 4–6 vites değişimi.
- **≤ 1.125:** yol bulunamadı (`exhausted`, 1–15 genişlemede arama uzayı tükeniyor).

**Teorik karşılaştırma.** Park yerine *tek bir son geri yay* ile girmek için klasik geometrik alt sınır:

$$
L_{min} = r_o + \sqrt{R_{of}^2 - (R_{min} - w/2)^2}, \qquad R_{of} = \sqrt{(R_{min} + w/2)^2 + (L + f_o)^2}
$$

($r_o$: arka çıkıntı, $f_o$: ön çıkıntı, $L$: dingil mesafesi). Bizim araç için $L_{min} \approx 6.08$ m $\approx 1.35 \times$ araç boyu (`min_parallel_slot_single_arc`). Gözlenen geçiş (1.325) bu sınıra çok yakın. Biraz altında kalmasının nedeni: planlayıcının yolu son yaydan sonra kısa bir ileri düzeltme içeriyor, bu yüzden son yay hedefte bitmek zorunda değil. Formül ise tam olarak hedefte biten bir yay varsayıyor.

`python simulation/failure_analysis.py gap-sweep`

## 2. "Yol yok" ≠ "yol mümkün değil"

Hybrid A\* yalnızca **çözünürlük-tamdır**: çözüm varsa, yeterince ince bir ızgarada bulur. Ama `exhausted` (arama uzayı tükendi) sonucu, *bu çözünürlükte* yol olmadığı anlamına gelir.

**Kuramsal argüman.** Boşluk araçtan uzunsa ($> 1.0\times$), araç park yerinden *yanlamasına öteleme* ile çıkabilir. Bu holonomik yol, serbest uzayın içinden geçer, çünkü ön ve arka araçlarla arada pozitif boşluk kalır. Reeds–Shepp aracı küçük zamanda yerel kontrol edilebilir (STLC) bir sistemdir. Bu tür sistemlerde serbest uzayın içinden geçen her holonomik yol, kinematik olarak uygulanabilir bir yolla yaklaşıklanabilir (LaValle 2006, bölüm 15; Laumond). Dolayısıyla 1.05–1.10 oranlarında da (çok sayıda manevrayla) bir yol **vardır**. Başarısızlıklar planlayıcının sınırıdır.

**Deneysel destek:** primitive uzunluğu küçültüldükçe çözülebilen en dar boşluk aşağı iniyor:

| Boşluk oranı | 0.2 m (varsayılan) | 0.1 m | 0.05 m |
|---|---|---|---|
| 1.050 | ✗ exhausted (1 genişleme) | ✗ exhausted (17 genişleme) | ✗ exhausted (34 genişleme) |
| 1.075 | ✗ exhausted (1 genişleme) | ✗ exhausted (49 genişleme) | ✗ exhausted (97 genişleme) |
| 1.100 | ✗ exhausted (8 genişleme) | ✗ exhausted (110 genişleme) | ✗ exhausted (210 genişleme) |
| 1.125 | ✗ exhausted (15 genişleme) | ✓ 10 vites, 1059 ms | ✓ 7 vites, 3118 ms |
| 1.150 | ✓ 6 vites, 437 ms | ✓ 5 vites, 1115 ms | ✓ 5 vites, 3281 ms |

≤ 1.10 için denenen hiçbir çözünürlük yeterli olmadı. Aramanın çok az genişlemede (≤ 210) tükenmesi, aracın hedef pozdan *ilk adımı bile* atamadığını gösteriyor. Hedef poz etrafında her iki uçta yalnızca 0.11–0.22 m boşluk var. Daha da ince primitive'ler (ör. 0.02 m) denenebilir, ama çözüm 10+ vites değişimi gerektirecektir. Bu, **pratikte** kabul edilemez bir manevradır.

**Raporda kullanılacak ifade:** "≤ 1.10 oranında Hybrid A\* yol bulamamıştır. Kuramsal olarak bir yol mevcuttur; başarısızlık planlayıcının ayrıklaştırma çözünürlüğünden kaynaklanır ve çözülebilir durumlarda bile gereken vites değişimi sayısı pratik sınırların üzerindedir."

`python simulation/failure_analysis.py resolution`

## 3. Engel mesafesi ve güvenlik payı

Hybrid A\* maliyet fonksiyonu (README §3.4) yol uzunluğu, geri gitme, vites değişimi ve direksiyon terimlerinden oluşur. **Engellere uzaklık terimi yoktur.** Bu yüzden planlayıcı çarpışmasız ama engelleri neredeyse sıyıran yollar seçer:

- Paralel taramada en küçük mesafe ≤ 1.375 oranlarında **0.1–6 cm** (1.175'te 1 mm). Daha geniş boşluklarda 13–25 cm, ama en geniş boşlukta (1.60) yine yalnızca 1.2 cm.
- Dik parkta koridor ne kadar geniş olursa olsun en küçük mesafe **8 cm'yi geçmiyor** (bkz. bölüm 4).

Gerçek bir araçta bu yollar konum hatası ve takip hatası nedeniyle **çarpışma** demektir. Pure Pursuit ile kapalı döngüde bu etki ölçülecek.

Araç ayak izi 0.1 m büyütüldüğünde (`safety_margin = 0.1`):

![Paralel park, 0.1 m güvenlik payı](../results/failure_analysis/gap_sweep_hybrid_astar_margin0.1.png)

- En küçük mesafe ≥ 0.12 m'ye çıkıyor (tanım gereği ≥ 0.1 m).
- Çözülebilirlik sınırı **1.15'ten 1.275'e** kayıyor. **`parallel_hard` (1.2) çözülemez hale geliyor.**

**Ekip kararı gerekiyor.** Deneylerde hangi güvenlik payı kullanılacak?
- **0 m:** Bütün senaryolar çözülür, ama planlanan yollar takipte büyük olasılıkla çarpışır. Bu, başarısızlığı planlayıcıdan kontrolcüye taşır.
- **0.1 m:** Daha gerçekçidir, ama `parallel_hard` için zorluk oranının (ör. 1.3'e) yeniden tanımlanması gerekir.
- **Alternatif:** Maliyete mesafe terimi eklemek (Dolgov vd. 2010'daki Voronoi alanı). Bu, payı sert bir kısıt yerine yumuşak bir tercih yapar.

`python simulation/failure_analysis.py gap-sweep --margin 0.1`

## 4. Dik park: koridor genişliği

Park yeri genişliği 1.4 × araç eni (2.52 m) sabit; koridor 3.5–8 m.

![Dik park koridor taraması](../results/failure_analysis/aisle_sweep_hybrid_astar.png)

- Bütün genişlikler çözüldü. **< 4 m koridorda 3**, ≥ 4 m'de **1** vites değişimi.
- En küçük mesafe koridordan bağımsız olarak hep < 8 cm. Darboğaz koridor değil, park yerine girerken komşu araçların köşeleri.
- Süreler (3 koşunun medyanı) 0.7–3.2 s.

`python simulation/failure_analysis.py aisle-sweep`

## 5. Dinamik engel: konuma göre sonuç haritası

`parallel_medium` senaryosunda araç 1 s sürdükten sonra 1 × 1 m bir engel belirir. Engel merkezi 0.5 m aralıklı bir ızgarada (park etmiş araçlarla çakışmayan 374 konum) tarandı.

![Engel konumu haritası](../results/failure_analysis/obstacle_map_parallel_medium_hybrid_astar.png)

| Sonuç | Konum | Açıklama |
|---|---|---|
| Etkisiz | 232 | Kalan yol serbest; yeniden planlama gerekmedi |
| Yeniden planlandı, park etti | 20 | Yeniden planlama süresi medyan 574 ms (en çok 1284 ms) |
| Planlayıcı yol bulamadı | 8 | 5 × `exhausted`, 3 × `timeout` (5 s sınırı) |
| Hedef bloke | 49 | Engel park yerinin içinde; görev tanım gereği imkânsız (`goal_in_collision`) |
| Geçersiz | 65 | Engel o anda aracın üzerine düşüyor; analiz dışı |

**Asıl soru:** Engel yolu kesiyor ama hedefi bloke etmiyorsa ne olur? Bu tür **28** konumda yeniden planlama **20** kez başarılı (%71), **8** kez başarısız oldu.

Başarısızlıkların hepsi park yerinin **ağzında** (x = 15–16.5 m, y = 3–4 m): engel, aracın geri girerken kıçını süpürdüğü bölgede duruyor. Paralel parkta park yerine girmenin geometrik olarak tek bir "kapısı" var; bu kapı kapanınca bir yol olsa bile çok dar kalıyor. 3 `timeout` konumu (5 s), daha uzun süre verilse çözülebilir mi bilinmiyor; bu bir sonraki adımda test edilecek.

**Sınırlamalar:** Tek senaryo, tek olay zamanı (1 s), tek engel boyutu, ideal takip. Dik park için aynı harita çok daha uzun sürüyor (her yeniden planlama ~1–3 s).

`python simulation/failure_analysis.py obstacle-map --scenario parallel_medium --region 10 0 24 9 --time-limit 5`

## 6. Ablasyon: tasarım kararları tek tek kapatıldığında

Süreler 3 koşunun medyanıdır (aynı bilgisayar, aynı oturum). Tek seferlik ölçümler makine yüküne göre 2.5 kata kadar değişti. Mutlak değerleri değil, **satır içi oranları** karşılaştırın.

| Senaryo | varsayılan | başlangıçtan arama | 0.5 m primitive | salt RS uzunluğu heuristic | ilk çözümde dur |
|---|---|---|---|---|---|
| parallel_easy | 90 ms · 1 vites · maliyet 31.9 | 471 ms · 1 vites · maliyet 34.6 | 30 ms · 1 vites · maliyet 31.9 | 2162 ms · 1 vites · maliyet 31.8 | 141 ms · 1 vites · maliyet 31.9 |
| parallel_medium | 96 ms · 1 vites · maliyet 33.6 | 262 ms · 1 vites · maliyet 34.6 | 28 ms · 1 vites · maliyet 32.9 | 1629 ms · 1 vites · maliyet 32.3 | 133 ms · 1 vites · maliyet 33.6 |
| parallel_hard | 142 ms · 4 vites · maliyet 72.1 | ✗ timeout | ✗ exhausted | 1758 ms · 5 vites · maliyet 81.0 | 187 ms · 4 vites · maliyet 72.1 |
| perpendicular_easy | 3219 ms · 1 vites · maliyet 46.1 | 2520 ms · 1 vites · maliyet 48.5 | 450 ms · 1 vites · maliyet 46.4 | 10012 ms · 1 vites · maliyet 46.1 | 3189 ms · 1 vites · maliyet 46.1 |
| perpendicular_medium | 2377 ms · 1 vites · maliyet 45.4 | 3264 ms · 1 vites · maliyet 48.8 | 281 ms · 1 vites · maliyet 45.8 | 10014 ms · 1 vites · maliyet 45.7 | 2403 ms · 1 vites · maliyet 45.4 |
| perpendicular_hard | 1801 ms · 1 vites · maliyet 45.0 | 2277 ms · 1 vites · maliyet 48.3 | 147 ms · 1 vites · maliyet 45.4 | 10014 ms · 1 vites · maliyet 45.2 | 1791 ms · 1 vites · maliyet 45.0 |

- **Hedeften arama:** `parallel_hard` için **zorunlu** (başlangıçtan arama 10 s'de zaman aşımı). Diğer senaryolarda da yollar %3–9 daha ucuz; süre karşılaştırması karışık (paralel parkta 3–5 kat hızlı, `perpendicular_easy`'de biraz yavaş).
- **0.2 m primitive:** `parallel_hard` için zorunlu (0.5 m primitive boşluğa sığmıyor). Ama dik parkta 0.5 m primitive **7–12 kat daha hızlı** ve maliyeti yalnızca ≤ %1 daha kötü. → Öneri: **önce kaba çözünürlükte dene, başarısızsa inceye geç.**
- **Maliyet-duyarlı RS heuristic'i:** Salt RS uzunluğuna göre paralel parkta 12–24 kat, dik parkta ≥ 3–5 kat hızlı. Dik parkta salt uzunluk heuristic'i 10 s sınırına takılıyor (tablodaki ~10 000 ms değerleri o ana kadar bulunan en iyi yol).
- **İlk çözümde durmak:** Maliyet-duyarlı heuristic ile artık fark yok. İlk bulunan çözüm zaten en iyisi. (Bu karar, heuristic düzeltilmeden önce dik parkta %30 daha iyi yollar sağlıyordu.)

`python simulation/failure_analysis.py ablation --repeats 3`

## 7. Bilinen sınırlamalar

- **Büyük açık alanlar:** Park dışı bir senaryoda (20 m dolambaç) ince çözünürlük + optimuma kadar arama 30 s'ye ulaşıyor. Park senaryolarında görülmedi.
- **Süre ölçümleri gürültülü:** Aynı bilgisayarda bile oturumlar arasında ~2 kat fark var. Rapordaki süre karşılaştırmaları aynı koşu içinde ve medyanla yapılmalı.
- **Kontrolcü yok:** Bütün sonuçlar planlama düzeyinde. Takip hataları ve mm'lik mesafelerin sonuçları henüz ölçülmedi.
- **RS kuyruğunun maliyeti:** Direksiyon değişimi segment geçişlerinde anlık kabul ediliyor (gerçekte direksiyon hızı sınırlı).
- **Tek planlayıcı:** RRT\* ile karşılaştırma bekliyor.

## 8. Önerilen sonraki adımlar

1. **Ekip kararı:** Güvenlik payı (0 / 0.1 m) ve buna göre `parallel_hard` oranı (bölüm 3).
2. Maliyete **engel mesafesi terimi** (Voronoi alanı) eklemek ve bölüm 1/3 taramalarını tekrarlamak.
3. **Kaba → ince** çözünürlük stratejisi (bölüm 6).
4. Pure Pursuit hazır olunca: aynı taramalar kapalı döngüde. Planlanan yol başarılı ama takipte çarpışma oranı nedir?
5. RRT\* hazır olunca: `--planner rrt_star` ile bütün analizler (RRT\* rastgele olduğu için seed başına tekrar).

## Ek A: Analiz sırasında bulunan hata

Ablasyonun ilk sürümünde 0.5 m primitive'ler dik parkta 0.2 m primitive'lerden *daha ucuz* yollar buluyor görünüyordu. Bu beklenmedik bir sonuçtu, çünkü daha kaba çözünürlük daha iyi yol bulmamalı. Sebebi, direksiyon cezasının **primitive başına** eklenmesiydi: aynı yol, 0.2 m primitive'lerle 2.5 kat daha fazla direksiyon cezası topluyordu. Ayrıca RS kuyruğunda direksiyon terimleri hiç yoktu.

Düzeltme: direksiyon cezası artık **metre başına** ($w_\delta |\delta| \ell$). RS kuyruğu da aynı terimlerle maliyetlendiriliyor (kavisli segment = $\pm\delta_{max}$, segment geçişlerinde direksiyon değişimi). Düzeltmeden sonra maliyetler çözünürlükten bağımsız ve ince çözünürlük beklendiği gibi biraz daha iyi (45.0–46.1'e karşı 45.4–46.4).
