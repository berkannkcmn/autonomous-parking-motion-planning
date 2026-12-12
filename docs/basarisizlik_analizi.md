# Başarısızlık Analizi: Hybrid A\* Nerede ve Neden Başarısız Oluyor?

> **Durum:** Bölüm 1–6 Hybrid A\* ve dinamik yeniden planlama için ilk analizdir (2026-11-30). Bu bölümlerin sonuçları **planlama düzeyinde** veya **ideal takip** (araç planlanan yolu birebir izler) ile elde edildi. **Bölüm 7 (2026-12-03):** taramalar ekip kararlarından sonraki ayarlarla (0.1 m pay, `hybrid_astar_c2f`), **RRT\* ile** ve **Pure Pursuit ile kapalı döngüde** tekrarlandı.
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
| 8 | Kapalı döngüde takip bir başarısızlık kaynağı değil | Yol bulunan her koşu park etti: tarama noktalarında 34/34 (Hybrid A\*), 288/288 (RRT\*). Tek riskli durum 3.5 m koridor (sürüşte 0.7 cm). |
| 9 | Dar geometride RRT\* Hybrid A\*'ın gerisinde | Paralel: RRT\* 1.275'ten, Hybrid A\* 1.25'ten itibaren çözüyor; 1.275–1.35'te RRT\* %60–70. Dik: koridor < 4.75 m'de RRT\* %0–90, Hybrid A\* %100. |
| 10 | Güvenlik payının dinamik durumda yan etkisi | Yakına düşen bir engel paya girince planlayıcı aracın bulunduğu yerden plan yapamıyordu (7 konum). Başlangıçta payı gevşetmek 7'sini de çözdü (bölüm 7.3). |
| 11 | RRT\*'ın dar geometrideki başarısızlıkları kısmen iterasyon bütçesinden | 10 000 iterasyonla başarı %70 → %84, süre ~5 kat, maliyet aynı (bölüm 7.4). |
| 12 | En dar paralel boşlukta RRT\*'ın ağacı park yerinden çıkamıyor | Başarısız başlangıçlarda 3000 denemede 5–6 düğüm. 10 000 iterasyon ya da örnekleme ayarları çözmüyor; "dar geçit" sorunu (bölüm 7.5). |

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

İlk sürümde kaba yol iki senaryoda engellere belirgin şekilde daha yakın geçiyordu (`parallel_medium` 6 cm, `perpendicular_hard` 11 cm; ince çözünürlükte 21–22 cm). Sebep, mesafe cezasının yalnızca primitive bitişinde değerlendirilmesi (bölüm 8). Cezayı primitive'in bütün örneklerinde değerlendirmek denendi. `parallel_medium` düzeldi, ama `parallel_hard`'da en küçük mesafe 3 cm'den ~0'a düştü. Bu nedenle Hybrid A\* değiştirilmedi. Bunun yerine bir **mesafe kapısı** eklendi: en küçük mesafesi 0.15 m'nin (`clearance_safe_dist`'in yarısı) altında kalan kaba yol kabul edilmez ve ince arama çalışır. İnce arama başarısız olursa kaba yol yedek olarak döner.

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

## 7. Kapalı döngü ve RRT\* ile tekrar (2026-12-03)

Bölüm 1 ve 4'teki taramalar ekip kararlarından sonraki ayarlarla yeniden koşuldu:

- **0.1 m güvenlik payı** (planlamada büyütülmüş ayak izi), mesafe cezası açık.
- **Üç planlayıcı:** `hybrid_astar_c2f` (ana), `hybrid_astar` ve `rrt_star`. RRT\* rastgele olduğu için her tarama noktasında 10 seed (0–9) kullanıldı.
- **Kapalı döngü:** Bulunan her yol `run_experiments.py` ile aynı hattan geçer: smoothing, Pure Pursuit ve kinematik bisiklet modeli. **Park etti** demek iki şart demek: gerçek (büyütülmemiş) ayak izi hiçbir anda engele değmedi ve son poz 0.1 m / 3° içinde kaldı.
- Başlangıç pozu, senaryo üreticisinin sabit başlangıcı (rastgele değil). Böylece fark yalnızca geometriden gelir.

### 7.1 Paralel park: boşluk oranı

![Paralel park, planlayıcı karşılaştırması](../results/failure_analysis/gap_sweep_compare_margin0.1.png)

| Boşluk oranı | Hybrid A\* (kaba→ince) | Hybrid A\* | RRT\* (10 seed): yol bulundu / park etti |
|---|---|---|---|
| ≤ 1.225 | ✗ `exhausted` | ✗ `exhausted` | 0 / 0 (`max_iterations`) |
| 1.25 | ✓ 7 vites | ✓ 7 vites | 0 / 0 |
| 1.275 | ✓ 5 vites | ✓ 5 vites | 6 / 6 (medyan 5 vites) |
| 1.30 (`parallel_hard`) | ✓ 3 vites | ✓ 3 vites | 7 / 7 (medyan 4 vites) |
| 1.325–1.35 | ✓ 3–4 vites | ✓ 3–4 vites | 6–7 / 6–7 (medyan 3 vites) |
| 1.375 | ✓ 1 vites | ✓ 1 vites | 9 / 9 |
| ≥ 1.40 | ✓ 1 vites | ✓ 1 vites | 10 / 10 |

**Gözlemler**

- **Takip bir başarısızlık kaynağı değil.** Yol bulunan her koşuda araç park etti: Hybrid A\*'ta 15/15 oran, RRT\*'ta 125/125 koşu. Son konum hatası ≤ 2.1 cm, yönelim hatası ≤ 1.9°, RMS takip hatası medyan 2.6 cm.
- **Sürüş, mesafeyi planın ±4 cm yakınında tutuyor.** Planlanan ve sürülen yolun en küçük engel mesafesi arasındaki fark −4.2 ile +4.2 cm arasında, medyanı 0.2 cm. Sürüşteki en küçük gerçek mesafe Hybrid A\*'ta 11.8 cm, RRT\*'ta 11.5 cm. 0.1 m güvenlik payı takip hatasını fazlasıyla karşılıyor.
- **Başarısızlık sınırını planlayıcı belirliyor.** Hybrid A\* 1.25'te, RRT\* 1.275'te çözmeye başlıyor. RRT\* tek yay sınırının (≈ 1.35) altında yalnızca %60–70 başarılı. Hybrid A\* deterministik; tek koşusu her seferinde aynı sonucu veriyor.
- **RRT\*'ın dar boşluktaki başarısızlığı süreden değil iterasyon sayısından.** 3000 iterasyon medyan 0.45 s'de (en fazla 2.2 s) bitiyor, 10 s'lik süre sınırına hiç ulaşılmıyor. Dar boşlukta örneklerin çoğu çarpışma yüzünden reddediliyor ve ağaç park yerinin içine yeterince dal uzatamıyor. İterasyon sınırını artırmak bu bölgede başarıyı muhtemelen yükseltir; bu deneyde denenmedi.
- **Kaba → ince ile ince çözünürlük bu taramada aynı yolu buluyor.** Kaba aşamanın yolu 0.15 m mesafe kapısını geçemediği için ince aşama devreye giriyor. Yalnızca ≥ 1.475 oranlarında kaba yol kabul ediliyor (≈ 155 ms'ye karşı ≈ 235 ms).

`python simulation/failure_analysis.py gap-sweep --planner hybrid_astar_c2f` (ve `--planner hybrid_astar`, `--planner rrt_star --seeds 10`)

### 7.2 Dik park: koridor genişliği

Park yeri 1.4 × araç eni, koridor 3.5–8 m. `hybrid_astar_c2f` süreleri 3 tekrarın medyanı; RRT\* her seed için tek ölçüm.

![Dik park, planlayıcı karşılaştırması](../results/failure_analysis/aisle_sweep_compare_margin0.1.png)

| Koridor | Hybrid A\* (kaba→ince) | RRT\* (10 seed): yol bulundu / park etti |
|---|---|---|
| 3.50 m | ✓ 7 vites · 4.2 s · planda 14.5 cm, **sürüşte 0.7 cm** | 0 / 0 |
| 3.75 m | ✓ 3 vites · 3.9 s · 10.4 cm / 18.3 cm | 1 / 1 |
| 4.00 m | ✓ 3 vites · 0.26 s | 5 / 5 |
| 4.25–4.50 m | ✓ 1–3 vites · 0.18–0.25 s | 8–9 / 8–9 |
| ≥ 4.75 m | ✓ 1 vites · 0.11–0.45 s | 10 / 10 |

**Gözlemler**

- **Hybrid A\* her genişlikte park etti (19/19).** RRT\* < 4.75 m koridorda belirgin şekilde geride: 3.5 m'de 0/10, 4.0 m'de 5/10. Başarısızlıkların hepsi yine planlamada (`max_iterations`). Yol bulunan bütün RRT\* koşuları (163/163) park etti.
- **Kapalı döngünün tek riskli noktası 3.5 m koridor.** Hybrid A\*'ın 7 vites değişimli yolu planda 14.5 cm mesafeli. Smoothing bu yolu 5 vites değişimine indiriyor (planda 15.1 cm). Pure Pursuit bu yolu sürerken araç engele **0.7 cm**'ye kadar yaklaştı ama değmedi. Bu değer her simülasyon adımında ölçüldü; taramanın CSV'si her ikinci pozu örneklediği için orada 0.8 cm yazıyor. Kısa ileri/geri segmentlerde takip hatası 0.1 m payın neredeyse tamamını tüketiyor. Diğer bütün genişliklerde sürüşteki en küçük mesafe ≥ 17.9 cm.

![3.5 m koridorda en yakın geçiş](../assets/close_call_aisle_3.5m.png)
- **RRT\* engellere daha yakın geçiyor.** Planlanan yollarda en küçük mesafe 10–11.5 cm: RRT\* yalnızca sert payı biliyor, mesafe cezası yok. Hybrid A\*'ta ≥ 4 m koridorda 15–25 cm. Sürüşte RRT\*'ın en küçük mesafesi 9.8 cm. Takip hatası bu yollarda da bir sorun çıkarmadı.
- **Paylı ve paysız karşılaştırma (bölüm 4).** 0.1 m pay dar koridoru pahalılaştırıyor. 3.5 m'de vites değişimi 3'ten 7'ye çıkıyor. Süre 9.8 s'den 4.2 s'ye düşüyor; bunun bir kısmı kaba→ince'den, bir kısmı payla daralan arama uzayından geliyor. ≥ 4 m'de kaba→ince her yerde < 0.5 s.
- **RRT\*'ın planlama süresi koridor genişledikçe artıyor** (medyan 1.4 s → 3.6 s). Açık alan büyüdükçe 3000 iterasyonun her biri daha çok bağlantı ve rewire denemesi yapıyor. Hybrid A\*'ta da en geniş koridorlarda süre biraz artıyor (0.11 s → 0.45 s).

`python simulation/failure_analysis.py aisle-sweep --planner hybrid_astar_c2f --repeats 3` (ve `--planner rrt_star --seeds 10 --repeats 1`)

### 7.3 Dinamik engel, kapalı döngü

Bölüm 5'teki engel haritası Pure Pursuit ile tekrarlandı: `hybrid_astar_c2f`, 0.1 m pay, aynı 374 konum. Pure Pursuit, ideal takipteki 1 m/s yerine 0.5 m/s ile sürdüğü için olay zamanı **2 s** alındı. Böylece engel belirdiğinde araç kabaca aynı yerde oluyor. Ayarlar değiştiği için sayılar bölüm 5 ile birebir karşılaştırılamaz.

![Engel konumu haritası, kapalı döngü](../results/failure_analysis/obstacle_map_parallel_medium_hybrid_astar_c2f_closedloop.png)

| Sonuç | Konum (ilk koşu) | Konum (başlangıçta pay gevşetilerek) |
|---|---|---|
| Etkisiz | 211 | 211 |
| Yeniden planlandı, park etti | 25 | **32** (7'si gevşetilmiş payla; yeniden planlama medyan 0.50 s, en fazla 1.5 s) |
| Planlayıcı yol bulamadı | 16 (12 × `exhausted`, 4 × `timeout`) | 16 (aynı konumlar) |
| Hedef bloke | 50 | 50 |
| Engel aracın üzerinde (geçersiz) | 65 | 65 |
| **Engel aracın güvenlik payı içinde** | 7 | 0 |

- **Yeni bir başarısızlık türü çıktı: engel gerçek araca değmiyor ama 0.1 m'lik paya giriyor.** Planlayıcı, büyütülmüş ayak izi çarpıştığı için mevcut pozdan plan yapmayı reddediyor (`start_in_collision`). Bu durum bölüm 5'te, pay 0 iken, yoktu. Bu konumlar bir planlayıcı zayıflığı değil, güvenlik payının bir yan etkisi. Ayrı sınıf olarak sayılıyor.
  - **Çözüm (uygulandı):** Başlangıç büyütülmüş ayak iziyle çarpışıyor ama gerçek ayak iziyle çarpışmıyorsa, yürütücü yeniden planlamayı başlangıcın serbest kaldığı en büyük payla yapıyor (0.02 m adımlarla 0.1 m'den aşağı; `ExecutorConfig.relax_start_margin`, varsayılan açık). Kullanılan pay `ReplanRecord.margin_m`'ye yazılıyor. Gerçek ayak izi hiç gevşetilmiyor.
  - Sonuç: 7 konumun **7'si de** yeniden planlanıp çarpışmasız park etti. Kullanılan pay 0–0.08 m (2 konumda 0, yani engel araca 2 cm'den yakındı). Eski davranış `--no-relax` ile alınır.
  - Bedeli: gevşetilmiş pay yalnızca o yeniden planlama için ve bütün yol boyunca geçerli. Yani bu 7 yolda takip hatasına ayrılan pay 0.1 m'den küçük. Yalnızca başlangıç çevresinde gevşetmek daha sıkı bir çözüm olurdu, ama planlayıcıların çarpışma kontrolünü değiştirmeyi gerektirir.
- **Yolu kesen ama hedefi bloke etmeyen 41 konumdan 32'sinde (%78) yeniden planlama ve park başarılı** (gevşetmeden önce 25, %61). Takipte hiç çarpışma olmadı.
- **Başarısızlıklar yine park yerinin ağzında toplanıyor** (x = 14–17 m, y = 3–4.5 m), yani bölüm 5'teki "tek kapı" bölgesinde. 0.1 m pay bu kapıyı daha da daraltıyor: bölüm 5'teki 9 başarısızlığa karşı 16. 4 `timeout` konumu, 5 s sınırında hâlâ çözülemeyen engel konumları.

Bu harita, yürütücünün kontrolcü modundaki bitiş koşulu düzeltildikten sonra (araç toleransa girdiği anda değil, kontrolcü bitince değerlendirilir; README günlüğü 2026-12-03) yeniden koşuldu ve bütün konumların sınıfı aynı kaldı. Figür ve CSV, payın gevşetildiği son koşudan (`replan_margin_m`, `relaxed_margin` sütunları).

`python simulation/failure_analysis.py obstacle-map --planner hybrid_astar_c2f --scenario parallel_medium --region 10 0 24 9 --time-limit 5 --time 2`

### 7.4 RRT\* iterasyon sınırı: 3000 → 10 000

RRT\*'ın dar geometrideki bütün başarısızlıkları `max_iterations` ile bitiyordu. Soru: sorun iterasyon bütçesi mi? Aynı seed'lerle 3000 ve 10 000 iterasyon karşılaştırıldı; 10 s süre sınırı aynı kaldı. Paralel boşluk oranı 1.275–1.375 × 10 seed (yalnız planlama, 0.1 m pay) ve `dynamic/parallel_goal_shift` × 20 rastgele başlangıç (Pure Pursuit, yeniden planlama, smoothing) kullanıldı.

| | 3000 iterasyon | 10 000 iterasyon |
|---|---|---|
| Boşluk taraması: yol bulundu | 35/50 (%70) | 42/50 (%84) |
| Boşluk taraması: planlama süresi (medyan, başarılı) | 2.0 s | 10.0 s (süre sınırı) |
| Boşluk taraması: yol maliyeti (medyan) | 44.6 | 44.6 |
| Hedef kayması: park etti | 15/20 | 16/20 |
| Hedef kayması: ilk planlama (medyan) | 1.9 s | 7.7 s |

- **Bütçe sorunun bir kısmı:** 10 000 iterasyonla başarı %70'ten %84'e çıkıyor; 1.35 ve 1.375 oranları %100. 1.275–1.325 oranlarındaki başarısızlıklar 10 000 iterasyonda da `max_iterations`. Orada sorun dar geçit, bütçe değil.
- **Bedeli süre:** RRT\* yol bulduktan sonra da süre/iterasyon bitene kadar yolu iyileştiriyor. 10 000 iterasyonda bu 10 s'lik süre sınırına kadar sürüyor. Ama medyan maliyet değişmiyor (44.6), yani ek süre yolu iyileştirmiyor.
- **Karar:** Varsayılan 3000'de kaldı. Daha iyi bir değişiklik, ilk çözümden sonra iyileştirmeyi sınırlamak olur: büyük bütçe yalnızca çözüm bulunana kadar harcanır. Hybrid A\*'daki `max_extra_expansions` buna karşılık geliyor. Bu karar RRT\*'ın sahibine (Kişi B) bırakıldı.
- Süreler aynı makinede ama farklı oturumlarda ölçüldü. Örneğin hedef kaymasında 3000 iterasyonla ilk planlama medyanı bu koşuda 1.9 s, README 8.4.1'deki koşuda 1.3 s. Bu yüzden yalnızca aynı koşu içindeki oranlar karşılaştırılmalı.

`python simulation/rrt_iteration_study.py` → `results/rrt_iterations/`

### 7.5 RRT\* dar boşlukta neden başarısız oluyor? (2026-12-11)

Gazebo doğrulamasındaki 8 başarısız koşunun hepsi `parallel_hard` (boşluk oranı 1.3) senaryosunda RRT\*'a
ait (`docs/gazebo_dogrulama.md`). Aynı 5 rastgele başlangıçta (deneylerin seed 0–4'ü) RRT\* tek bir ayar
değiştirilerek çalıştırıldı. Son sütun ağaca eklenen düğüm sayısı (✗ = yol bulunamadı).

| Değişiklik | Başarı | Medyan süre (ms) | Ağaç düğümü (seed 0..4) |
|---|---|---|---|
| varsayılan | 3/5 | 489 | 5✗, 6✗, 266, 8, 185 |
| 10 000 iterasyon (30 s) | 3/5 | 1957 | 10✗, 25✗, 1212, 40, 1288 |
| `curvature_scale` 1.0 | 2/5 | 467 | 5, 13✗, 23✗, 7, 11✗ |
| ağaç başlangıçtan (`search_from_goal=False`) | 0/5 | 4217 | 688✗, 663✗, 648✗, 672✗, 634✗ |
| yerel örnek σ 0.5 m / 10° | 3/5 | 781 | 36, 44✗, 330, 202, 26✗ |
| `max_extend` 1.0 m | 3/5 | 474 | 5✗, 6✗, 331, 8, 168 |

- **Ağaç park yerinden çıkamıyor.** Varsayılan ayarda başarısız iki başlangıçta 3000 denemede ağaca
  yalnızca 5–6 düğüm eklenebildi. Ağaç hedeften (park yerinin içinden) büyüyor. Her adımda rastgele bir
  noktaya en kısa Reeds–Shepp eğrisiyle uzanılıyor; boşluktan çıkmak ise birkaç küçük ileri–geri hamle
  istiyor (Hybrid A\*'ın yolunda 3–4 vites değişimi). Rastgele noktaya giden tek eğri neredeyse her
  zaman komşu araçlara çarpıyor. Küçük ağaç tek başına başarısızlık demek değil: seed 3'te 8 düğümle
  doğrudan bağlantı bulundu.
- **Bütçe ya da örnekleme ayarı çözmüyor.** 10 000 iterasyon aynı iki başlangıcı çözmüyor (ağaç 10–25
  düğüm). Örnekleri park yerinin yakınına toplamak ağacı büyütüyor (26–44 düğüm), ama yine 2/5 başarısız.
  Daha keskin dönüş (`curvature_scale` 1.0) sonucu kötüleştiriyor.
- **Ağacı araçtan büyütmek ters yönden aynı duvara çarpıyor:** ağaç dışarıda 650+ düğüme büyüyor, ama
  hiçbir dal park yerine giremiyor (0/5). Varsayılan `search_from_goal=True` seçimi bu yüzden doğru.
- **Bu, örneklemeli planlayıcıların bilinen "dar geçit" sorunu.** Gerçek bir çözüm ayar değil, algoritma
  değişikliği olurdu: örneğin park yerinin yakınında Hybrid A\* gibi küçük ileri–geri hareketlerle
  genişlemek. Bu, RRT\*'ı Hybrid A\*'a yaklaştırıp karşılaştırmanın anlamını azaltacağı için yapılmadı.
  Başarısızlıklar bir bulgu olarak bırakıldı (Kişi B kararı, 2026-12-11).
- **Gazebo'daki iki "ilerleyip durma" koşusu:** LiDAR modunda iki koşuda araç 7–10 m ilerledikten sonra
  durdu. Yaklaşınca harita değişiyor ve araç park yerinin yakınından yeniden plan istiyor. Sebebin aynı
  dar geçit sorunu olması muhtemel, ama bu ayrıca doğrulanmadı.

`python simulation/rrt_narrow_gap.py [--scenario parallel_hard] [--seeds 5]` (yalnız planlama, ~1 dk).

## 8. Bilinen sınırlamalar

- **Büyük açık alanlar:** Park dışı bir senaryoda (20 m dolambaç) ince çözünürlük + optimuma kadar arama 30 s'ye ulaşıyor. Park senaryolarında görülmedi.
- **Süre ölçümleri gürültülü:** Aynı bilgisayarda bile oturumlar arasında ~2 kat fark var. Rapordaki süre karşılaştırmaları aynı koşu içinde ve medyanla yapılmalı.
- **Kapalı döngü yalnızca bölüm 7'de:** Bölüm 1–6 planlama düzeyinde veya ideal takiple ölçüldü. Bölüm 7'deki kapalı döngü sonuçları sabit başlangıç pozundan; rastgele başlangıçlı kapalı döngü sonuçları README 8.4'te.
- **RRT\* iterasyon sınırı:** Dar geometrilerde RRT\* 3000 iterasyonu süre sınırından çok önce bitiriyor. 10 000 iterasyonla ölçüldü (bölüm 7.4): başarı artıyor ama süre ~5 katına çıkıyor.
- **Mesafe cezası yalnızca primitive bitişlerinde:** Primitive içindeki ara pozlar cezaya girmiyor (0.2 m adımda küçük bir etki). RS kuyruğunda her örnek değerlendiriliyor.
- **RS kuyruğunun maliyeti:** Direksiyon değişimi segment geçişlerinde anlık kabul ediliyor (gerçekte direksiyon hızı sınırlı).

## 9. Önerilen sonraki adımlar

1. ~~Güvenlik payı kararı~~ → (b) mesafe cezası + 0.1 m pay, uygulandı (bölüm 3.1). Bölüm 1, 4, 5 ve 6 taramaları yeni varsayılanlarla yeniden koşulabilir (`--margin 0.1`).
2. ~~**Kaba → ince** çözünürlük stratejisi~~ → uygulandı (bölüm 6.1); deneylerde ana planlayıcı.
3. ~~Pure Pursuit ile kapalı döngü~~ → bölüm 7. Takipte hiç çarpışma olmadı; en kritik durum 3.5 m koridor (0.7 cm).
4. ~~RRT\* ile analizler~~ → bölüm 7.1–7.2 (10 seed). Engel haritası ve ablasyon RRT\* için koşulmadı.
5. ~~Başlangıç pozunda payı gevşetmek~~ → uygulandı (bölüm 7.3): 7 konumun 7'si park etti. Daha sıkı sürüm: payı yalnızca başlangıç çevresinde gevşetmek.
6. ~~RRT\* iterasyon sınırının etkisi~~ → bölüm 7.4: 10 000 iterasyonla başarı %70 → %84, süre ~5 kat. Önerilen: ilk çözümden sonra iyileştirmeyi sınırlamak.
7. Kısa son segment (**çözüldü**): hedef kayması seed 18'de yeniden planlanan yolun son ileri segmenti 0.99 m'lik bir S-eğrisiydi (tam sağ → tam sol). Kısa segmentler için kullanılan 1.5 m bakış noktası segment sonunun ötesindeki yay devamına düştüğünden eğrinin ilk yarısı yok sayılıyor, yönelim hatası 3.7° kalıyordu. Uzun bakış artık yalnızca tek yönlü dönen kısa segmentlerde kullanılıyor: 3.7° → 0.44°. Statik 360 koşuda park sonuçları değişmedi.

## Ek A: Analiz sırasında bulunan hata

Ablasyonun ilk sürümünde 0.5 m primitive'ler dik parkta 0.2 m primitive'lerden *daha ucuz* yollar buluyor görünüyordu. Bu beklenmedik bir sonuçtu, çünkü daha kaba çözünürlük daha iyi yol bulmamalı. Sebebi, direksiyon cezasının **primitive başına** eklenmesiydi: aynı yol, 0.2 m primitive'lerle 2.5 kat daha fazla direksiyon cezası topluyordu. Ayrıca RS kuyruğunda direksiyon terimleri hiç yoktu.

Düzeltme: direksiyon cezası artık **metre başına** ($w_\delta |\delta| \ell$). RS kuyruğu da aynı terimlerle maliyetlendiriliyor (kavisli segment = $\pm\delta_{max}$, segment geçişlerinde direksiyon değişimi). Düzeltmeden sonra (mesafe cezası kapalıyken) maliyetler çözünürlükten bağımsız ve ince çözünürlük beklendiği gibi biraz daha iyi: dik park senaryolarında 45.0–46.1'e karşı 45.4–46.4.
