# Başarısızlık Analizi: Hybrid A\* Nerede ve Neden Başarısız Oluyor?

> **Durum:** Hybrid A\* ve dinamik yeniden planlama için ilk analiz (2026-11-30). Kontrolcü henüz yok; tüm sonuçlar **planlama düzeyinde** veya **ideal takip** (araç planlanan yolu birebir izler) ile elde edildi. RRT\* hazır olunca aynı analizler `--planner rrt_star` ile tekrarlanacak.
>
> **Planlayıcı ayarı:** Varsayılan `HybridAStarConfig` (mesafe cezası açık: `clearance_cost = 20`, `clearance_safe_dist = 0.3 m`). Mesafe cezası olmadan alınan ölçümler karşılaştırma için bölüm 3'te.
>
> **Ekip kararları (2026-12-02):** (1) Bütün senaryolarda **mesafe cezası + 0.1 m güvenlik payı** kullanılır; bu yüzden `parallel_hard`'ın boşluk oranı 1.2'den **1.3**'e çıkarıldı (bölüm 3.1). (2) Deneylerde ana planlayıcı **`hybrid_astar_c2f`**; planlama süresi `hybrid_astar` için de raporlanır (bölüm 6.1). Bölüm 1–6'daki ölçümler bu kararlardan **önce**, payı 0 ve `parallel_hard` oranı 1.2 iken alındı; `parallel_hard` geçen yerlerde eski geometri kastediliyor.
>
> **Yeniden üretme:** Tüm sayılar ve figürler `simulation/failure_analysis.py` ile üretildi. Komutlar her bölümün sonunda; ham veriler `results/failure_analysis/*.csv`.

## Özet

| # | Bulgu | Sonuç |
|---|---|---|
| 1 | Boşluk daraldıkça vites değişimi basamaklı artıyor | ≥ 1.325 × araç boyu: 1 vites değişimi; 1.15'te 7. Geçiş, teorik tek yay sınırına (≈ 1.35) yakın. |
| 2 | Dar boşluklardaki "yol yok" sonuçları **fiziksel imkânsızlık değil** | Boşluk araçtan uzun olduğu sürece bir yol kuramsal olarak vardır; başarısızlıklar planlayıcının ayrıklaştırma sınırından kaynaklanıyor. |
| 3 | Mesafe cezası olmadan planlayıcı engellere **milimetrik** yaklaşıyordu | Ceza eklendikten sonra geniş geometrilerde en küçük mesafe 16–27 cm. Dar geometrilerde hâlâ 1–8 cm: planlayıcı daha fazla vites değişimi yerine yakın geçmeyi tercih ediyor (ağırlık ödünleşimi). |
| 4 | Dik parkta koridor genişliği kritik değil, ama dar koridor pahalı | 3.5–8 m arası hepsi çözüldü; < 4 m'de 3 vites değişimi ve ~9–10 s planlama süresi. |
| 5 | Dinamik engelde başarısızlıklar park yerinin ağzında toplanıyor | Hedefi bloke etmeyen, yol üzerindeki 29 engel konumunun 20'sinde yeniden planlama başarılı (%69). |
| 6 | Tasarım kararlarının etkisi ölçüldü | Hedeften arama ve 0.2 m primitive `parallel_hard` için zorunlu. Maliyet-duyarlı heuristic aramayı belirgin hızlandırıyor. |
| 7 | Kaba → ince çözünürlük uygulandı (`hybrid_astar_c2f`) | Dik park easy/medium'da 8–10 kat hız; maliyet ve en küçük mesafe ince çözünürlükle aynı. |

Analiz sırasında Hybrid A\* maliyet fonksiyonunda bir **hata** bulundu ve düzeltildi (bkz. [Ek A](#ek-a-analiz-sırasında-bulunan-hata)).

---

## 1. Paralel park: boşluk oranı

Boşluk uzunluğu / araç boyu oranı 1.05'ten 1.60'a 0.025 adımla tarandı (`src/environment/scenario_builder.py`, YAML senaryolarıyla aynı geometri).

![Paralel park boşluk taraması](../results/failure_analysis/gap_sweep_hybrid_astar.png)

**Gözlemler**

- **≥ 1.325:** tek vites değişimi (geri girip küçük bir ileri düzeltme).
- **1.225–1.30:** 2–3, **1.15–1.20:** 5–7 vites değişimi.
- **≤ 1.125:** yol bulunamadı (`exhausted`, 1–15 genişlemede arama uzayı tükeniyor).

**Teorik karşılaştırma.** Park yerine *tek bir son geri yay* ile girmek için klasik geometrik alt sınır:

$$
L_{min} = r_o + \sqrt{R_{of}^2 - (R_{min} - w/2)^2}, \qquad R_{of} = \sqrt{(R_{min} + w/2)^2 + (L + f_o)^2}
$$

($r_o$: arka çıkıntı, $f_o$: ön çıkıntı, $L$: dingil mesafesi). Bizim araç için $L_{min} \approx 6.08$ m $\approx 1.35 \times$ araç boyu (`min_parallel_slot_single_arc`). Gözlenen geçiş (1.325) bu sınıra çok yakın. Biraz altında kalmasının nedeni: planlayıcının yolu son yaydan sonra kısa bir ileri düzeltme içeriyor, bu yüzden son yay hedefte bitmek zorunda değil. Formül ise tam olarak hedefte biten bir yay varsayıyor.

`python simulation/failure_analysis.py gap-sweep`

## 2. "Yol yok" ≠ "yol mümkün değil"

Hybrid A\* yalnızca **çözünürlük-tamdır**: çözüm varsa, yeterince ince bir ızgarada bulur. `exhausted` (arama uzayı tükendi) sonucu ise yalnızca *bu çözünürlükte* yol olmadığı anlamına gelir.

**Kuramsal argüman.** Boşluk araçtan uzunsa ($> 1.0\times$), araç park yerinden *yanlamasına öteleme* ile çıkabilir. Bu holonomik yol, serbest uzayın içinden geçer, çünkü ön ve arka araçlarla arada pozitif boşluk kalır. Reeds–Shepp aracı küçük zamanda yerel kontrol edilebilir (STLC) bir sistemdir. Bu tür sistemlerde serbest uzayın içinden geçen her holonomik yol, kinematik olarak uygulanabilir bir yolla yaklaşıklanabilir (LaValle 2006, bölüm 15; Laumond). Dolayısıyla 1.05–1.10 oranlarında da (çok sayıda manevrayla) bir yol **vardır**. Başarısızlıklar planlayıcının sınırıdır.

**Deneysel destek:** primitive uzunluğu küçültüldükçe çözülebilen en dar boşluk aşağı iniyor:

| Boşluk oranı | 0.2 m (varsayılan) | 0.1 m | 0.05 m |
|---|---|---|---|
| 1.050 | ✗ exhausted (1 genişleme) | ✗ exhausted (17 genişleme) | ✗ exhausted (44 genişleme) |
| 1.075 | ✗ exhausted (1 genişleme) | ✗ exhausted (50 genişleme) | ✗ exhausted (86 genişleme) |
| 1.100 | ✗ exhausted (8 genişleme) | ✗ exhausted (114 genişleme) | ✗ exhausted (218 genişleme) |
| 1.125 | ✗ exhausted (15 genişleme) | ✓ 8 vites, 1213 ms | ✓ 9 vites, 3557 ms |
| 1.150 | ✓ 7 vites, 577 ms | ✓ 7 vites, 1432 ms | ✓ 7 vites, 3858 ms |

≤ 1.10 için denenen hiçbir çözünürlük yeterli olmadı. Aramanın çok az genişlemede (≤ 218) tükenmesi, aracın hedef pozdan *ilk adımları bile* atamadığını gösteriyor. Hedef poz etrafında her iki uçta yalnızca 0.11–0.22 m boşluk var. Daha da ince primitive'ler denenebilir, ama 1.125'te bile 8–9 vites değişimi gerekiyor. Bu, **pratikte** kabul edilemez bir manevradır.

**Raporda kullanılacak ifade:** "≤ 1.10 oranında Hybrid A\* yol bulamamıştır. Kuramsal olarak bir yol mevcuttur; başarısızlık planlayıcının ayrıklaştırma çözünürlüğünden kaynaklanır ve çözülebilir durumlarda bile gereken vites değişimi sayısı pratik sınırların üzerindedir."

`python simulation/failure_analysis.py resolution`

## 3. Engel mesafesi: mesafe cezası ve güvenlik payı

**Sorun.** İlk sürümde Hybrid A\* maliyetinde engel mesafesi terimi yoktu. Planlayıcı çarpışmasız ama engelleri neredeyse sıyıran yollar seçiyordu. Gerçek bir araçta bu yollar konum ve takip hatası nedeniyle **çarpışma** demektir.

**Çözüm: yumuşak mesafe cezası.** Sürülen her metre için, ayak izi mesafesi $d < d_{safe}$ olduğunda $w \cdot (1 - d/d_{safe})^2$ ek maliyet (`clearance_cost` $w = 20$, `clearance_safe_dist` $d_{safe} = 0.3$ m). Güvenlik payından farkı: yolu **yasaklamaz**, yalnızca pahalılaştırır.

**Etkisi** (aynı kod, ceza açık / kapalı):

| Geometri | Ceza yok | Ceza var |
|---|---|---|
| Paralel, oran ≥ 1.375 | 1.2–25 cm (1.60'ta 1.2 cm) | **16–27 cm** |
| Paralel, oran 1.15–1.35 | 0.1–6 cm | 1–17 cm (çoğunda < 3 cm) |
| Dik park, koridor ≥ 4.5 m | 0.4–8 cm | **25 cm** (arka duvar sınırı; hedef poz duvara 0.25 m) |
| Dik park, koridor < 4.25 m | 0–3 cm | 3–5 cm |
| 6 ana senaryodan 5'i (`parallel_hard` hariç) | 0.6–17 cm | **21–27 cm** |

![Paralel park boşluk taraması (mesafe cezası açık)](../results/failure_analysis/gap_sweep_hybrid_astar.png)

**Dar geometrilerde neden işe yaramıyor?** Mesele yalnızca "yer yok" değil. 0.1 m güvenlik paylı tarama (aşağıda), 1.25–1.35 oranlarında ≥ 13 cm mesafeli yolların **var olduğunu** gösteriyor. Ama bu yollar 3–7 vites değişimi gerektiriyor. Mesafe cezası (en çok 20 / m) vites değişimi cezasıyla (10 / değişim) yarışıyor. Kısa bir yakın geçiş, fazladan bir vites değişiminden ucuz geldiği için planlayıcı yakın geçmeyi seçiyor. Bu, maliyet ağırlıklarının bilinçli bir **ödünleşimidir**. Ağırlık artırılarak değiştirilebilir, ama $w = 50$ denemesinde ($d_{safe} = 0.5$ m ile) `parallel_hard` mesafesi *azaldı* (7.3 cm'den 0.5 cm'ye): ceza aramanın yönünü değiştirdiği için etkisi monoton değil.

**Güvenlik payı (sert kısıt)** — ayak izi 0.1 m büyütüldüğünde:

![Paralel park, 0.1 m güvenlik payı](../results/failure_analysis/gap_sweep_hybrid_astar_margin0.1.png)

- En küçük mesafe her zaman ≥ 0.128 m.
- Çözülebilirlik sınırı **1.15'ten 1.25'e** kayıyor. **`parallel_hard` (1.2) çözülemez hale geliyor.**
- Dar oranlarda vites değişimi artıyor (1.325'te 1 yerine 4).

**Ekip kararı (2026-12-02): (b).** Uygulaması bölüm 3.1'de.
- **(a) Yalnızca mesafe cezası (şu anki varsayılan):** Tüm senaryolar çözülür; geniş geometrilerde ≥ 16 cm. Dar senaryolarda (`parallel_hard`, dar koridor) mesafe cm düzeyinde kalır; başarıyı orada takip hassasiyeti belirler.
- **(b) Mesafe cezası + 0.1 m güvenlik payı:** Her yerde ≥ 10 cm. Ama `parallel_hard`'ın oranı ~1.3'e çekilmeli ve dar senaryolarda daha çok vites değişimi olur.

`python simulation/failure_analysis.py gap-sweep --margin 0.1`

### 3.1 Karar (b) uygulandı: mesafe cezası + 0.1 m güvenlik payı

Bütün senaryo dosyalarında `safety_margin: 0.1` (6 ana + 3 dinamik). 0.1 m payla 1.2 oranı çözülemediği için `parallel_hard` 1.3 oranına (5.85 m) genişletildi. Bu oran, 0.1 m paylı taramada 3 vites değişimi ve 17 cm mesafeyle çözülüyordu. Geometri `parallel_scenario(1.3)` ile birebir aynı. Hâlâ tek yay sınırının (≈ 1.35) altında, yani tek manevrayla girilemeyen "zor" bir boşluk.

Yeni senaryolarla iki planlayıcı (3 tekrarın medyanı; mesafe = **büyütülmemiş** ayak izinin yol boyunca en küçük mesafesi):

| Senaryo | `hybrid_astar` | `hybrid_astar_c2f` |
|---|---|---|
| parallel_easy | 80 ms · 1 vites · 0.27 m | 20 ms · 1 vites · 0.24 m |
| parallel_medium | 100 ms · 1 vites · 0.21 m | 133 ms · 1 vites · 0.21 m |
| parallel_hard (1.3) | 112 ms · 3 vites · 0.17 m | 134 ms · 3 vites · 0.17 m |
| perpendicular_easy | 1769 ms · 1 vites · 0.25 m | 185 ms · 1 vites · 0.24 m |
| perpendicular_medium | 1373 ms · 1 vites · 0.25 m | 131 ms · 1 vites · 0.25 m |
| perpendicular_hard | 683 ms · 1 vites · 0.22 m | 884 ms · 1 vites · 0.22 m |

6 senaryonun hepsinde en küçük mesafe **≥ 17 cm** (önceden `parallel_hard`'da 3 cm). Diğer 5 senaryonun yolu pay eklenmeden önceki yolla aynı; pay yalnızca `parallel_hard`'ı etkiliyor.

## 4. Dik park: koridor genişliği

Park yeri genişliği 1.4 × araç eni (2.52 m) sabit; koridor 3.5–8 m.

![Dik park koridor taraması](../results/failure_analysis/aisle_sweep_hybrid_astar.png)

- Bütün genişlikler çözüldü. **< 4 m koridorda 3**, ≥ 4 m'de **1** vites değişimi.
- En küçük mesafe ≥ 4.5 m koridorda 25 cm (arka duvar sınırı), < 4.25 m'de 3–5 cm.
- Süreler (3 koşunun medyanı): ≥ 4.5 m'de 1.2–3.5 s, **3.5 m'de 9.8 s** (10 s sınırına çok yakın). Deneylerde dar koridor kullanılacaksa zaman sınırı artırılmalı.

`python simulation/failure_analysis.py aisle-sweep --repeats 3`

## 5. Dinamik engel: konuma göre sonuç haritası

`parallel_medium` senaryosunda araç 1 s sürdükten sonra 1 × 1 m bir engel belirir. Engel merkezi 0.5 m aralıklı bir ızgarada (park etmiş araçlarla çakışmayan 374 konum) tarandı.

![Engel konumu haritası](../results/failure_analysis/obstacle_map_parallel_medium_hybrid_astar.png)

| Sonuç | Konum | Açıklama |
|---|---|---|
| Etkisiz | 231 | Kalan yol serbest; yeniden planlama gerekmedi |
| Yeniden planlandı, park etti | 20 | Yeniden planlama süresi medyan 942 ms (biri 5 s sınırına ulaştı ve o ana kadarki en iyi yolu döndürdü) |
| Planlayıcı yol bulamadı | 9 | 6 × `exhausted`, 3 × `timeout` (5 s sınırı) |
| Hedef bloke | 49 | Engel park yerinin içinde; görev tanım gereği imkânsız (`goal_in_collision`) |
| Geçersiz | 65 | Engel o anda aracın üzerine düşüyor; analiz dışı |

**Asıl soru:** Engel yolu kesiyor ama hedefi bloke etmiyorsa ne olur? Bu tür **29** konumda yeniden planlama **20** kez başarılı (%69), **9** kez başarısız oldu.

Başarısızlıkların hepsi park yerinin **ağzında** (x = 14.5–16.5 m, y = 3–4 m): engel, aracın geri girerken kıçını süpürdüğü bölgede duruyor. Paralel parkta park yerine girmenin geometrik olarak tek bir "kapısı" var; bu kapı kapanınca bir yol olsa bile çok dar kalıyor. 3 `timeout` konumunda daha uzun süre verilse çözülüp çözülmeyeceği bilinmiyor; bu bir sonraki adımda test edilecek.

**Sınırlamalar:** Tek senaryo, tek olay zamanı (1 s), tek engel boyutu, ideal takip. Dik park için aynı harita çok daha uzun sürüyor (her yeniden planlama ~1–4 s).

`python simulation/failure_analysis.py obstacle-map --scenario parallel_medium --region 10 0 24 9 --time-limit 5`

## 6. Ablasyon: tasarım kararları tek tek kapatıldığında

Süreler 3 koşunun medyanıdır (aynı bilgisayar, aynı oturum). Tek seferlik ölçümler makine yüküne göre 2.5 kata kadar değişti. Mutlak değerleri değil, **satır içi oranları** karşılaştırın. Maliyetler mesafe cezasını **içerir**; bu yüzden "mesafe cezası yok" sütununun maliyeti diğerleriyle doğrudan karşılaştırılamaz.

| Senaryo | varsayılan | başlangıçtan arama | 0.5 m primitive | salt RS uzunluğu heuristic | ilk çözümde dur | mesafe cezası yok |
|---|---|---|---|---|---|---|
| parallel_easy | 105 ms · 1 vites · maliyet 32.2 | 994 ms · 1 vites · maliyet 35.5 | 37 ms · 1 vites · maliyet 32.2 | 2047 ms · 1 vites · maliyet 32.9 | 137 ms · 1 vites · maliyet 37.8 | 135 ms · 1 vites · maliyet 31.9 |
| parallel_medium | 128 ms · 1 vites · maliyet 35.4 | 984 ms · 1 vites · maliyet 36.5 | 48 ms · 1 vites · maliyet 35.8 | 2260 ms · 1 vites · maliyet 34.9 | 130 ms · 1 vites · maliyet 39.6 | 137 ms · 1 vites · maliyet 33.6 |
| parallel_hard | 150 ms · 5 vites · maliyet 95.8 | ✗ timeout | ✗ exhausted | 1793 ms · 5 vites · maliyet 93.9 | 241 ms · 5 vites · maliyet 95.8 | 196 ms · 4 vites · maliyet 72.1 |
| perpendicular_easy | 3994 ms · 1 vites · maliyet 46.2 | 4421 ms · 1 vites · maliyet 49.3 | 387 ms · 1 vites · maliyet 46.5 | 10009 ms · 1 vites · maliyet 46.2 | 2325 ms · 1 vites · maliyet 51.4 | 3331 ms · 1 vites · maliyet 46.1 |
| perpendicular_medium | 3370 ms · 1 vites · maliyet 45.9 | 3895 ms · 1 vites · maliyet 49.3 | 277 ms · 1 vites · maliyet 45.8 | 10018 ms · 1 vites · maliyet 45.9 | 1758 ms · 1 vites · maliyet 64.3 | 2794 ms · 1 vites · maliyet 45.4 |
| perpendicular_hard | 1522 ms · 1 vites · maliyet 46.7 | 2710 ms · 1 vites · maliyet 49.8 | 368 ms · 1 vites · maliyet 52.5 | 10010 ms · 1 vites · maliyet 46.1 | 237 ms · 2 vites · maliyet 81.6 | 2487 ms · 1 vites · maliyet 45.0 |

- **Hedeften arama:** `parallel_hard` için **zorunlu** (başlangıçtan arama 10 s'de zaman aşımı). Diğer senaryolarda da yollar %3–10 daha ucuz; paralel parkta 8–10 kat hızlı.
- **0.2 m primitive:** `parallel_hard` için zorunlu (0.5 m primitive boşluğa sığmıyor). Ama dik parkta 0.5 m primitive **4–12 kat daha hızlı**; maliyet easy/medium'da ≤ %1, hard'da %12 daha kötü. → Öneri: **önce kaba çözünürlükte dene, başarısızsa inceye geç.**
- **Maliyet-duyarlı RS heuristic'i:** Salt RS uzunluğuna göre paralel parkta 12–20 kat hızlı. Dik parkta salt uzunluk heuristic'i 10 s sınırına takılıyor (tablodaki ~10 000 ms değerleri o ana kadar bulunan en iyi yol).
- **Optimuma kadar devam:** Mesafe cezasıyla birlikte yeniden önemli hale geldi. İlk çözümde durmak, 6 senaryonun 5'inde maliyeti %11–75 artırıyor (`perpendicular_hard`'da 2 vites değişimi); `parallel_hard`'da fark yok.
- **Mesafe cezası:** Paralel parkta ve dik parkta süreye etkisi karışık (−%40 ile +%20 arası); `parallel_hard`'da 1 fazla vites değişimi. Mesafeye etkisi bölüm 3'te.

`python simulation/failure_analysis.py ablation --repeats 3`

### 6.1 Kaba → ince çözünürlük (`CoarseToFinePlanner`)

Ablasyondaki öneri `src/planners/coarse_to_fine.py` içinde uygulandı (planlayıcı adı `hybrid_astar_c2f`). Önce 0.5 m primitive'li kaba arama çalışır (en fazla 3 s). Başarısız olursa varsayılan 0.2 m arama, kalan süreyle çalışır. Çıktı yolu her iki aşamada da 0.1 m aralıkla örneklenir.

İlk sürümde kaba yol iki senaryoda engellere belirgin şekilde daha yakın geçiyordu (`parallel_medium` 6 cm, `perpendicular_hard` 11 cm; ince çözünürlükte 21–22 cm). Sebep, mesafe cezasının yalnızca primitive bitişinde değerlendirilmesi (bölüm 7). Cezayı primitive'in bütün örneklerinde değerlendirmek denendi. `parallel_medium` düzeldi, ama `parallel_hard`'da en küçük mesafe 3 cm'den ~0'a düştü. Bu nedenle Hybrid A\* değiştirilmedi. Bunun yerine bir **mesafe kapısı** eklendi: en küçük mesafesi 0.15 m'nin (`clearance_safe_dist`'in yarısı) altında kalan kaba yol kabul edilmez ve ince arama çalışır. İnce arama başarısız olursa kaba yol yedek olarak döner.

| Senaryo | ince (varsayılan) | kaba → ince | kullanılan aşama |
|---|---|---|---|
| parallel_easy | 82 ms · maliyet 32.2 · 0.27 m | 19 ms · maliyet 32.2 · 0.24 m | kaba |
| parallel_medium | 105 ms · maliyet 35.4 · 0.21 m | 120 ms · maliyet 35.4 · 0.21 m | ince (kapı) |
| parallel_hard | 118 ms · maliyet 95.8 · 0.03 m | 127 ms · maliyet 95.8 · 0.03 m | ince (kaba tükendi) |
| perpendicular_easy | 1623 ms · maliyet 46.2 · 0.25 m | 184 ms · maliyet 46.5 · 0.24 m | kaba |
| perpendicular_medium | 1413 ms · maliyet 45.9 · 0.25 m | 137 ms · maliyet 45.8 · 0.25 m | kaba |
| perpendicular_hard | 661 ms · maliyet 46.7 · 0.22 m | 1042 ms · maliyet 46.7 · 0.22 m | ince (kapı) |

(3 tekrarın medyanı, aynı koşu; mesafe = yol boyunca en küçük ayak izi mesafesi.) Kaba aşama `parallel_hard`'da ~10 ms içinde tükeniyor, yani geri düşmenin bedeli küçük. En kötü durum, kapının kaba yolu reddettiği `perpendicular_hard`: +0.4 s. Kaba → ince, hiçbir senaryoda mesafeyi veya maliyeti ince çözünürlüğün belirgin şekilde altına düşürmüyor.

**Ekip kararı (2026-12-02):** Deneylerde (`run_experiments.py`) ana karşılaştırma `hybrid_astar_c2f` ile yapılır; planlama süresi `hybrid_astar` için de raporlanır.

## 7. Bilinen sınırlamalar

- **Büyük açık alanlar:** Park dışı bir senaryoda (20 m dolambaç) ince çözünürlük + optimuma kadar arama 30 s'ye ulaşıyor. Park senaryolarında görülmedi.
- **Süre ölçümleri gürültülü:** Aynı bilgisayarda bile oturumlar arasında ~2 kat fark var. Rapordaki süre karşılaştırmaları aynı koşu içinde ve medyanla yapılmalı.
- **Kontrolcü yok:** Bütün sonuçlar planlama düzeyinde. Takip hatalarının cm'lik mesafelerle etkileşimi henüz ölçülmedi.
- **Mesafe cezası yalnızca primitive bitişlerinde:** Primitive içindeki ara pozlar cezaya girmiyor (0.2 m adımda küçük bir etki). RS kuyruğunda her örnek değerlendiriliyor.
- **RS kuyruğunun maliyeti:** Direksiyon değişimi segment geçişlerinde anlık kabul ediliyor (gerçekte direksiyon hızı sınırlı).
- **Tek planlayıcı:** RRT\* ile karşılaştırma bekliyor.

## 8. Önerilen sonraki adımlar

1. ~~Güvenlik payı kararı~~ → (b) mesafe cezası + 0.1 m pay, uygulandı (bölüm 3.1). Bölüm 1, 4, 5 ve 6 taramaları yeni varsayılanlarla yeniden koşulabilir (`--margin 0.1`).
2. ~~**Kaba → ince** çözünürlük stratejisi~~ → uygulandı (bölüm 6.1); deneylerde ana planlayıcı.
3. Pure Pursuit hazır olunca: aynı taramalar kapalı döngüde. Planlanan yol başarılı ama takipte çarpışma oranı nedir?
4. RRT\* hazır olunca: `--planner rrt_star` ile bütün analizler (RRT\* rastgele olduğu için seed başına tekrar).

## Ek A: Analiz sırasında bulunan hata

Ablasyonun ilk sürümünde 0.5 m primitive'ler dik parkta 0.2 m primitive'lerden *daha ucuz* yollar buluyor görünüyordu. Bu beklenmedik bir sonuçtu, çünkü daha kaba çözünürlük daha iyi yol bulmamalı. Sebebi, direksiyon cezasının **primitive başına** eklenmesiydi: aynı yol, 0.2 m primitive'lerle 2.5 kat daha fazla direksiyon cezası topluyordu. Ayrıca RS kuyruğunda direksiyon terimleri hiç yoktu.

Düzeltme: direksiyon cezası artık **metre başına** ($w_\delta |\delta| \ell$). RS kuyruğu da aynı terimlerle maliyetlendiriliyor (kavisli segment = $\pm\delta_{max}$, segment geçişlerinde direksiyon değişimi). Düzeltmeden sonra (mesafe cezası kapalıyken) maliyetler çözünürlükten bağımsız ve ince çözünürlük beklendiği gibi biraz daha iyi: dik park senaryolarında 45.0–46.1'e karşı 45.4–46.4.
