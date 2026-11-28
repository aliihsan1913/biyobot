# RoachMesh Sürüsü: Kanıt Klasörü

> Bu dosya **kronolojik deney günlüğüdür**: her adımın ham sonuçlarını, denenen ve geri alınan fikirleri ve olumsuz sonuçları
> yapıldığı sırayla içerir. Güncel ve özet sonuçlar için depo kökündeki README dosyalarına bakın. Günlükte geçen
> `NN_.../...` klasörleri deney çıktılarıdır (`evidence/`); büyük oldukları için depoda yoktur. Günlükte adı geçen bazı tek seferlik
> deneme ve tanı betikleri (ayar taramaları, tanı araçları) sade depoda yer almaz; depodaki `tests/` betikleri README'deki sonuçları yeniden üretir.

Ortam: Windows 11 + WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11 (headless gzserver, GPU yok).

## Nasıl çalıştırılır

```
cd ~/biyobot_ws
./start_sim.sh 1                 # 1 böcek, arena (5 böcek için: ./start_sim.sh 5)
./status_sim.sh                  # konumlar, süreçler, gömülme uyarısı
./mode.sh biyobot_1 remote       # kumandaya geç   (./mode.sh all auto = hepsi otonom)
./drive.sh biyobot_1             # klavyeyle sür (i/j/l/,/k)
./stop_sim.sh
```

## Sonuç tablosu

| Adım | Ne | Sonuç | Kanıt |
|---|---|---|---|
| 1 | Temizlik + doğrulama + tek komutla başlat/durdur | ✅ | aşağıda "Adım 1" |
| 2 | Böcek ölçekli test arenası | ✅ 5.85×5.85 m, 0.60 m koridor, molozlu geçit 0.30–0.45 m, 46 duvar, 26 moloz | `02_arena/arena_top.png`, `arena_stats.json` |
| 3 | Kumanda/otonom mod anahtarı | ✅ 7 dk testte otonom 40.6 m yol aldı, ort. 0.105 m/s. Sıkışık geçen süre %2.7, en uzun sıkışma 5.5 sn (kaçış refleksiyle kendi kurtuldu), ziyaret edilen hücre 32/81. AUTO→REMOTE→AUTO geçişleri log'da ve izde görülüyor | `03_modes/modes_track.png`, `summary.json`, `track.csv` |
| 4 | Tek robot haritalama (slam_toolbox, 9 dk, otonom) | ✅ okunabilir harita. Serbest alan kapsaması %48.2, IoU_serbest 0.435, yanlış boş %7.4. SLAM konum hatası RMSE 0.53 m (ilk 40 sn'de 1.3 m, sonra ~0.2 m), saf odometri sapması 4.8 m | `04_map/map_world.png`, `timelapse.gif`, `coverage_time.png/.csv`, `metrics.json`, `biyobot_1_map.pgm/.yaml` (map_saver), `biyobot_1_map_info.txt` (`/map` info), `biyobot_1_align.json`, `bag/` |
| 5 | Geçilebilirlik katmanı ("böcek buradan geçti" = serbest alan kanıtı) | ✅ 5 böcekte kapsama %48.6 → **%63.7**, IoU_serbest 0.443 → **0.552**. SLAM'in kayma yüzünden "dolu" sandığı 2155 hücre düzeltildi (%88.5 doğru). LiDAR'ın hiç görmediği yeni hücre az: 13 hücre, %100 doğru. 1 böcekte etki küçük: %44.0 → %44.7 | `06_swarm_5/traversability.png`, `06_swarm_1/traversability.png`, `traversability_metrics.json` |
| 5b | Temas katmanı ("böcek burada takıldı" = engel kanıtı), LiDAR'ın göremediği 3 cm alçak moloz | ⚠️ SENSÖR ÇALIŞIYOR, KONUM BOZUYOR. Temas noktası gerçek pozla hesaplandığında temasların **%99.1**'i bir engelin yanında ve yaklaşılan 14 alçak bloğun **12**'si bulunuyor. Böceğin kendi SLAM pozuyla ise kesinlik %31.9'a, bulunan blok 3'e düşüyor (bu koşuda SLAM hatası 1.2 m). Haritaya net etki yok | `07_contact/arena_low_top.png`, `07_contact/run_5/contact_layer.png`, `contact_metrics.json`, `bumps.csv` |
| 6 | 1 / 5 / 10 böcek (SLAM düzeltmesi SONRASI) | ✅ **Ana tez kanıtlandı.** 60. saniyede kapsama: 1 böcek %23.0, 5 böcek %49.1, **10 böcek %82.9**. Sonuç: 1 böcek 600 sn'de %55.2 (IoU 0.49); 5 böcek 600 sn'de %62.2 (IoU 0.58); **10 böcek 300 sn'de %86.5, IoU 0.82, yanlış boş %1.05**. SLAM hatası ortancası 0.73 / 0.43 / **0.013 m**. Tüm böcekler son 60 sn'de hareketliydi. 10 böcek: 2.7 GB RAM, RTF 0.56. Not: 10 böcek 300 sn koştu, tablodaki "600sn" değeri son değerin tekrarı | `06_compare/coverage_vs_N.png`, `comparison.md`, `maps_side_by_side.png`, `06_swarm_{1,5,10}/` |
| 6 (eski) | 1 / 5 / 10 böcek, düzeltme ÖNCESİ (`06_before_fix/`) | ⚠️ KISMİ. İlk 60 sn'de kapsama %16.7 / %47.4 / %73.2 (tez destekleniyor). Uzun sürede iki sorun var: (a) 10 böcekte SLAM ~100 sn'den sonra tarama işlemeyi bıraktı (TF/işlem yükü, RTF 0.5); (b) 5 böcekte SLAM konum hatası ~1 m, kaymış duvarlar füzyonda serbest alanı eziyor ve kapsama zamanla %56'dan %48'e düşüyor | `06_compare/coverage_vs_N.png`, `comparison.md/.csv`, `maps_side_by_side.png`, `06_swarm_{1,5,10}/` |
| F2-1 | UWB mutlak konum + jiroskop (offline, kayıtlı koşular) | ✅ / ⚠️ Normal arenada UWB 0.12 m, hiç sıçrama yok. Alçak molozda teker kayıyor; jiroskop + kayma tespitiyle 0.17 m ve 3.7° yön hatası (jiroskopsuz 0.39 m ve 45°). Gerçek haritayla 0.04 m ve %81 temas kesinliği; darboğaz sürünün haritası. Canlı node henüz yok | `10_uwb/`, aşağıda "Faz 2" |
| F2-1c | Canlı merkez haritacı (UWB + jiroskop, SLAM'siz ortak harita) | ✅ Aynı koşuda (arena_low, 5 böcek, 300 sn) kapsama SLAM %56.3'e karşılık **%84.3**, IoU 0.48'e karşılık **0.71**; konum 0.097 m, yön 3.9°, hizalama gerekmez. Zayıf: yanlış boş %9; temas kesinliği SLAM'den düşük (%41 / %56) | `10_uwb/central_low5/central_map.png`, `central_metrics.json` |
| F2-1d | **50 böcek, merkez haritacı (SLAM yok)** | ✅ 50/50 açıldı. 120 sn'de kapsama **%96.5**, IoU **0.833**, konum 0.067 m; merkez tek çekirdeğin %59'u, RTF 0.32, 4.5 GB. SLAM ile 50 böcek hiç çalışmamıştı. Zayıf: yanlış boş %6.9, temas %22 | `10_uwb/central_50/central_map.png`, `central_metrics.json`, `central_50_cpu.txt` |
| F2-1e | Yanlış boş düzeltmesi (tarama-harita eşleştirmesi) | ✅ 50 böcek canlı: yanlış boş %6.9 → **%4.7** (1 hücre toleransla %0.08), duvar doğruluğu 0.58 → **0.74**, kapsama %98, IoU 0.85. Hatanın 791/795'i duvar yüzeyindeki 5 cm'lik hücreydi | `10_uwb/central_50c/`, `fair_false_free.md`, `central_50b/replay_sweep.txt` |
| F2-1f | Temas katmanı düzeltmesi (ZUPT + böcek-böcek filtresi + temas silinmez) | ✅ arena_low, 5 böcek: temas kesinliği %41 → **%68** (aynı koşuda SLAM %40), bulunan alçak blok 3 → **8/8** (gerçek pozla bulunabilenin tamamı), konum 0.097 → 0.079 m | `10_uwb/central_low5b/`, `central_low5c.out` |
| F2-2 | Çapa / kurbağa sıçraması (mağara senaryosu: sabit çapa yalnız girişte) | ⚠️ Çapalar girişten 6.5 m derine ilerledi. Korumasız sürümde aşırı özgüvenli kötü çapalar felakete yol açtı (en kötü hata 7.4 m); bütünlük kontrolüyle en kötü hata 0.57 m. Ama ortanca (0.125 m) ve duvar doğruluğu (0.29) yalnız giriş çapalarından (0.10 m, 0.45) kötü: çapa konumları sabit sapmalı. Küçük arenada giriş çapaları zaten yetiyor; büyük mağara test edilmedi | `10_uwb/cave_A`, `cave_B`, `cave_B2` |
| F2-2b | Çapa pose-graph'ı + kayıp böcek düzeltmesi | ⚠️ / ✅ Pose-graph çapa hatasını düşürmedi (0.178 → 0.162–0.18 m), canlıya eklenmedi. Felaketin kaynağı yanlış ilk trilaterasyondu; çok başlangıç + kayıp tespitiyle B4'te konum 0.099 m, %95 0.27 m (yalnız giriş: 0.10 / 0.43), en kötü böcek 0.16 m | `10_uwb/cave_B3`, `cave_B4`, `pose_graph_sweep.txt` |
| F2-2c | Büyük mağara (11.7 m, 75 m tünel), giriş çapaları vs kurbağa | ⚠️ Giriş çapaları derine ulaşmıyor (4.5–8 m'de hata 0.28–0.37 m). İlk kurbağa kuralı keşfi 3.8 m'de durdurdu; düzeltmeyle keşif 6.6 m'ye döndü, 3–4.5 m'de %95 hata 0.31 → 0.20 m. Ama çapa zinciri 4.7 m'de kaldı; daha derinde kazanç yok (tavuk-yumurta: çapa olmak için iyi konum gerekiyor) | `10_uwb/bigcave_*`, `bigcave_top.png` |
| F2-2d | Çapa zincirini derine uzatma (aday aşaması) | ⚠️ (tek koşu; tekrarlarda zayıfladı, bkz. F2-4) Zincir 4.7 → 6.2 m. 4.5 m ötesinde %95 hata 0.90–0.94 → **0.34–0.39 m** (yalnız giriş çapalarına göre), ortanca 0.28–0.37 → 0.17–0.21 m. Bedeli: sığda %95 hata 0.10 → 0.18 m, kapsama %17.5 → %14. Tek koşu | `10_uwb/bigcave_B3`, `bigcave_B4` |
| F2-3 | Mesh haberleşme (çok sıçramalı radyo, kayıp, kapasite, sakla-ilet) | ✅ Bağlantı zamanın ~%99'u. İlk halde veri kaybı %27, konum belirgin bozuldu (kayıp jiroskop paketi = kayıp dönüş). Jiroskop böcekte integre edilip tarama 2.5 Hz'e indirilince teslim %89–94, konum ideal haberleşme düzeyinde | `10_uwb/bigcave_AM*`, `bigcave_BM*`, `central_mesh.json` |
| F2-4 | Tekrar koşuları (büyük mağara, A ve B, 3'er koşu) | ⚠️ Kurbağa sıçraması 4.5–6 m'de tutarlı biçimde iyi (ortanca 22–40 → 14–26 cm). 6–8 m'de kazanç tutarsız (zincir 4.5–6.2 m arası). Adım 2d'deki "üçte bir" iddiası en iyi koşudan geliyordu. Kapsama bedeli tutarlı (−3 ile −7.5 puan) | `10_uwb/repeat_summary.md`, `bigcave_*_s2`, `bigcave_*_s3` |
| F2-4b | "Zincir yalnız ileri" kuralı (3 koşu) | ❌ Zincir daha derine ulaştı (en fazla 6.4 m) ama 4.5–6 m'de ortanca hata 14–26 cm'den 32–104 cm'ye çıktı (seyrek, bayat çapalar). Geri alındı | `10_uwb/repeat_summary_b5.md`, `bigcave_B5_s*` |
| 7 | 50 robot ölçekleme (60 sim-sn) | ✅ / ⚠️ **Simülatör + böcek katmanı 50 böceği taşıyor** (RTF 0.48, 3.9 GB, 48/50 hareketli). **Böcek başına SLAM ile sınır ~35 böcek** (35'te RTF 0.65, 3.9 GB, kapsama %63.4, yanlış boş %1.31, SLAM hatası ortancası 0.021 m). 50 böcek + 50 SLAM bu makinede yürümedi: 120 sn'de haritaların neredeyse hiçbiri gelmedi, CPU yükü 72 (16 çekirdek), 5.5 GB RAM; koşu elle durduruldu | `09_scale/scale_summary.md`, `09_scale_slam/scale_summary.md`, `09_scale_slam/swarm_{20,35}/map_world.png`, `log_50_kesildi.out` |

## Adım 1: Bulunan ve düzeltilen hatalar

1. **Çarpışma kutusu yanlış eksendeydi (kritik).** Kutu `0.0947 × 0.1563 × 0.0381` idi: 15.6 cm genişlikte, tekerleklerin
   (±5.96 cm) dışına taşıyordu. Görsel gövdenin STL ölçüsü (measure_stl.py + görsel rpy dönüşümü) 10.42 cm boy (X),
   6.31 cm en (Y) ve 2.54 cm yükseklik (Z). Yeni kutu `0.1042 × 0.0631 × 0.0254`, ataleti buna göre hesaplandı. Eski
   "hedef" değer `0.0820 × 0.1094` de X/Y yer değiştirmişti. Sıkışmaların ve z=-0.28'e gömülmenin muhtemel nedeni buydu.
2. **wheel_separation 0.11 idi, gerçek değer 0.1192** (tekerlekler ±0.0596'da). Odometri dönüşleri sistematik olarak hatalı hesaplıyordu.
3. LiDAR doğrulandı: 3.0 m, 90 ışın, ±90° (ön 180°). Menzil değiştirilmedi.
4. Terk edilmiş `biological_chaos` plugin satırı ve `velocity_decay` bloğu kaldırıldı.
5. **Çok robotlu TF çakışması çözüldü.** Yeni şablon `biyobot_template.urdf`, `tools/make_urdf.py` ile robot başına üretiliyor.
   Frame'ler `biyobot_N/odom`, `biyobot_N/base_link`, `biyobot_N/lidar_link`; her robotun kendi robot_state_publisher'ı var (frame_prefix ile).
   TF zinciri `biyobot_1/odom → biyobot_1/lidar_link` doğrulandı.
6. Değerlendirme için robot başına gerçek konum topic'i eklendi: `/biyobot_N/ground_truth` (p3d). Böcek bu bilgiyi kullanmıyor.
7. `~/.bashrc`: GAZEBO_RESOURCE_PATH satırı yok, tekrarlanan GAZEBO_PLUGIN_PATH satırı silindi (yedek: `~/.bashrc.bak_handover`).
8. Eski `start/stop/status_swarm.sh` dosyaları `old/` klasörüne taşındı. Yerlerine `start_sim.sh`, `stop_sim.sh` ve `status_sim.sh` yazıldı.
   Bu script'ler her adımı doğruluyor ve hata olursa log'u gösterip duruyor. Bozuk ROS daemon'unu da sıfırlıyorlar.
   1 ve 5 böcekle test edildi: 5 böcekte gerçek zaman faktörü ≈1.0, hiçbir böcek gömülmedi.

## Adım 4: Notlar (dürüst değerlendirme)

- **Odometri hilesi kapatıldı.** diff_drive varsayılan olarak Gazebo'nun gerçek konumunu odometri diye veriyordu (`odometry_source` = WORLD).
  Artık tekerlek enkoderinden hesaplanıyor (`0`). Bu yüzden kayma birikiyor: 9 dakikada 4.8 m sapma. SLAM bu sapmayı LiDAR ile düzeltiyor.
  Not: Adım 3 testi eski (WORLD) odometriyle yapılmıştı.
- Eski "Message Filter queue is full" hatası artık yok. Gereken: use_sim_time, robot başına robot_state_publisher ve önekli frame'ler.
- Harita Gazebo/RViz olmadan, kaydedilen `/biyobot_1/map` mesajlarından matplotlib ile çiziliyor (`tools/render_map.py`).
  Haritayı dünyaya oturtan hizalama yalnızca değerlendirme içindir. `tools/align_from_bag.py`, SLAM pozlarını gerçek konumla
  eşleştirip (Kabsch) hizalamayı hesaplar. Böcek gerçek konumu hiçbir zaman görmüyor.
- Zayıf noktalar: (a) Böcek duvara bakarak doğduğunda ilk taramalar özelliksiz kalıyor ve SLAM yanlış yönle başlıyor (ilk 40 sn).
  (b) Bazı duvarlar ~10 cm kaymış ya da çift çizilmiş. (c) Enkoder odometrisiyle "sıkışık" geçen süre %2.7'den %11.9'a çıktı.
  Bunun bir kısmı çıkmazlarda yerinde dönmek, ama refleks yine çalışıyor (en uzun sıkışma 5.5 sn). Olası ucuz çözüm: sıkışmayı
  odometri yerine LiDAR taramasının değişmemesinden anlamak.
- RViz ile canlı görmek için (WSLg penceresi): `rviz2 -d ~/biyobot_ws/rviz/biyobot_1.rviz` (sim `SLAM=1 ./start_sim.sh 1` ile açıkken).

## Adım 5: Notlar

- Kullanılan konum, böceğin **kendi tahmini** (SLAM pozu). Gerçek konum yalnızca değerlendirmede kullanılıyor.
  Gövde izi yarıçapı 5 cm (gövde 10 × 13 cm, ihtiyatlı seçim).
- Beklenen fayda "LiDAR'ın görmediği yeri doldurmak" idi, ama bu küçük çıktı: LiDAR öne baktığı için böcek çoğunlukla
  zaten gördüğü yerden geçiyor. Asıl fayda **SLAM hatalarını düzeltmek** oldu: bir böceğin gövdesinin fiziksel olarak
  geçtiği hücre duvar olamaz. Bu da birden çok böceğin kaymış haritalarının birleşirken ürettiği hayalet duvarları siliyor.
- Hatalar (kırmızı, %11.5): SLAM pozu kaydığında böcek duvarın "içinden geçmiş" görünüyor. SLAM düzeldikçe bu oran düşer.
- Fikir (henüz yapılmadı): LiDAR'ın göremeyeceği kadar alçak moloz (yükseklik < ~7 cm) bulunuyor. Böceğin çarpıp kaçış refleksine
  girdiği yerler "temas = engel" kanıtı olarak ters yönde ikinci bir ucuz katman olabilir.
- Canlı sürüm: merkezde `traversability_node.py` çalışıyor (`SLAM=1 ./start_sim.sh N` ile otomatik açılıyor) ve
  `/biyobot_N/traversed` ile `/biyobot_N/map_fused` yayınlıyor. 2 böcekle 60 sn test edildi (`tests/test_traversability_live.sh`):
  6 topic'in hepsi geliyor. Bu kısa sürede füzyonun değiştirdiği hücre sayısı 0'dı. Canlı füzyonun hücre değiştirdiği uzun koşuda henüz doğrulanmadı.

## Adım 5b: Temas katmanı notları

- Arena varyantı `arena_low`: ana arenaya 20 adet 3 cm yüksekliğinde blok eklendi (`tools/make_arena_low.py`).
  LiDAR tarama düzlemi ~4.5 cm'de olduğu için bu blokları göremiyor. Ana arena ve önceki kanıtlar değişmedi.
- **Kaçış refleksi düzeltildi.** Enkoder odometrisinde teker boşa dönünce böcek "hareket ediyorum" sanıyordu ve sıkışmayı fark etmiyordu.
  Artık ikinci bir kanıt da var: ileri komut verildiği halde LiDAR taraması 1 saniye boyunca değişmiyorsa (ortanca fark < 8 mm) böcek sıkışmış sayılıyor.
  Yeni sensör eklenmedi. Refleks her tetiklendiğinde `/biyobot_N/bump` yayınlanıyor.
- Merkez (`traversability_node.py`) bu olaylardan `/biyobot_N/contacts` katmanını üretiyor ve `map_fused`'a ekliyor.
  Temas noktası: gövde merkezinin 8.5 cm önü. Sonradan üzerinden geçilen temas hücresi silinir.
- 5 böcek, 600 sn: 204 temas olayı. Böcek başına 9–67 olay; bir böcek ancak 9 kez takıldı.
- **Sonuç:** Temas "sensörü" çok doğru (gerçek pozla %99.1) ama haritaya yazmak için konum yetmiyor.
  Bu, SLAM'in (ya da Faz 2'deki UWB mutlak konumlandırmanın) neden kritik olduğunun somut kanıtı.
- Dikkat: "LiDAR ile dolu görülen 17/21 alçak blok" metriği güvenilir değil. SLAM haritası kayma yüzünden o kadar dolu
  ki rastgele dolu hücreler alçak blokların üstüne denk geliyor. 204 olaydan sadece 47 hücre kalmasının bir nedeni de
  "sonradan geçildiyse sil" kuralı; bu kural kayan pozla gereğinden fazla temas siliyor olabilir. Bu henüz doğrulanmadı.

## SLAM düzeltmesi (`08_odom/`, `08_slam/`)

**Teşhis.** SLAM'in yön tahmini zaman zaman 90–140° sıçrıyordu. Kök neden odometriydi: yerinde dönerken tekerler kaydığı için
odometri dönüşleri **%11 fazla** sayıyordu. Scan matcher odometrinin ±20° çevresinde arama yaptığından, birikmiş yön hatası
eşleştirmeyi labirentin benzer koridorlarından yanlış birine kilitliyordu.

| Ölçüm | Önce | Sonra |
|---|---|---|
| Boş dünyada 50 sn kumanda testi, son konum hatası (`tests/test_odom.sh`) | 1.89 m, 29.5° | **0.07 m, 3.4°** |
| 5 böcek, 300 sn, odometri sapması | 3–9 m | 0.06–1.3 m |
| 5 böcek, 300 sn, SLAM hatası (robot bazında) | 0.02–1.15 m | **0.02–0.05 m** (4 robottan 3'ü), 0.74 m (1 robot) |
| 5 böcek, kapsama / IoU_serbest | %48.6 / 0.443 (600 sn) | **%77.3 / 0.706** (300 sn) |

Yapılan iki değişiklik:
1. **Etkin tekerlek aralığı kalibre edildi**, 0.1192 → 0.1328 m. Gerçek robotlardaki standart odometri kalibrasyonu (UMBmark benzeri).
2. **SLAM profili v2** (`SLAM_PROFILE`, varsayılan): kalibre odometriye daha çok güven (açı/mesafe sapma cezası ×2),
   dar açı araması (±10°), sıkı döngü kapama (zincir ≥ 10, yanıt eşikleri 0.5/0.6).
   A/B testinde yalnızca kalibrasyon (v1) yetmedi: SLAM hatası 0.38–1.07 m kaldı ve odometriden kötüydü. İkisi birlikte gerekli.

Ek: slam_toolbox ara sıra açılışta hiç tarama almıyor; B koşusunda biyobot_4'te oldu. `start_sim.sh` artık her böceğin
`/map`'inin geldiğini kontrol ediyor, gelmeyenin SLAM'ini bir kez yeniden başlatıyor, yine gelmezse hata veriyor.
Eski 1/5/10 sonuçları `06_before_fix/` klasörüne taşındı.

## Adım 6: Notlar

- Çok robotta ROS iletişimi kilitleniyordu. Üç ayrı neden bulup düzelttim:
  (1) `kill -9` ile ölen süreçlerin `/dev/shm` altında bıraktığı FastDDS dosyaları (197 dosya birikmişti); `stop_sim.sh` artık temizliyor.
  (2) Böcek başına 3 ayrı Python süreci vardı, yani 10 böcekte ~52 DDS katılımcısı. Üç katman artık tek süreçte çalışıyor (`bug_process.py`); node'lar aynı kaldı.
  (3) `timeout` ros2 CLI'yi öldüremiyordu (`-k` eklendi). Doğrulama artık tek node'la yapılıyor (`tools/check_topics.py`).
- Kaynak: 10 böcek + 10 SLAM toplam 2.6 GB RAM, RTF 0.5. 5 böcek 1.6 GB, RTF 0.95.
- Değerlendirme hizalaması `track.csv`'den yapılıyor (`tools/align_from_track.py`), çünkü çok robotta rosbag `/tf`'in çoğunu kaçırıyor.
- Sıradaki iş: SLAM'i hafifletmek (scan seyreltme, daha küçük döngü-kapama araması) ve füzyonu kaymaya dayanıklı yapmak
  (doluluk oylaması: tek robotun "dolu" demesi yetmesin). Ardından 600 sn koşular tekrarlanacak.

## Adım 7: Ölçekleme notları

| Böcek | SLAM | RTF | Zirve RAM | Hareketli (son 30 sn) | Sıkışık zaman | Kapsama / yanlış boş / IoU |
|---|---|---|---|---|---|---|
| 20 | yok | 0.95 | 1.8 GB | 20/20 | %1.6 | — |
| 35 | yok | 0.82 | 2.8 GB | 35/35 | %0.6 | — |
| 50 | yok | 0.48 | 3.9 GB | 48/50 | %5.3 | — |
| 20 | var | 0.88 | 2.4 GB | 20/20 | %0.5 | %69.9 / %1.56 / 0.674 |
| 35 | var | 0.65 | 3.9 GB | 34/35 | %4.3 | %63.4 / %1.31 / 0.617 |
| 50 | var | — | 5.5 GB | — | — | açılışta SLAM haritaları gelmedi, durduruldu |

Ölçeklemeyi mümkün kılan değişiklikler:
- **Robot başına TF topic'i** (`/biyobot_N/tf`, `/biyobot_N/tf_static`). Ortak `/tf`'te her SLAM her robotun TF'ini işliyordu; 20 böcekte haritalar gelmiyordu.
  Merkez node'lar (`track_logger`, `traversability_node`) `tools/tf_multi.py` ile hepsini dinliyor.
- **FastDDS keşif sunucusu** (`127.0.0.1:11811`, `env.sh`). Herkes-herkesi-keşfeder modunda 35 böcekte bazı topic'ler hiç gelmiyordu.
  İnceleme komutları için `ros2s` (süper istemci) kullanılmalı; düz `ros2 topic list` grafiği göremez.
- **Durdurulmuş fizikte spawn** (`gzserver -u`, sonra `/unpause_physics`) + tek süreçli `tools/spawn_many.py` (zaman aşımı + 3 deneme).
  Önceden 50 böceğin spawn'u 3+ saat takılıyordu; şimdi böcek başına < 1 sn.
- `BUGS_PER_PROC=10` (10 böceğin katmanları tek süreçte), `LIDAR_HZ=5`, `ODOM_HZ=20` (`tests/run_scale.sh`).
- `tools/mem_guard.sh`: kullanılabilir RAM 400 MB altına düşerse sim'i durdurur (WSL kilitlenmesin). Bu koşularda tetiklenmedi.
- `ros2 daemon stop` arada bir sonsuza kadar takılıyordu (35'lik SLAM koşusunu 1 saat bekletti). `start_sim.sh`/`stop_sim.sh` artık 15 sn zaman aşımıyla çağırıyor.
  35'lik koşunun hizalama/çizimi bu yüzden sonradan yapıldı (`tests/finish_scale_slam.sh`).

Yorum:
- Darboğaz simülatör değil, **böcek başına SLAM**. Bu zaten tasarım hedefiyle uyumlu: böcekler veri gönderir, füzyon merkezde.
  50+ böcek için bir sonraki adım SLAM'i merkezde hafifletmek (seyrek tarama, paylaşılan çok robotlu SLAM ya da Faz 2'deki UWB mutlak konumu).
- 35 böcekte kapsama 20'den biraz düşük (%63.4 < %69.9). Nedeni muhtemelen 35 robottan en kötüsünün SLAM hatasının 0.75 m olması
  (kaymış duvarlar füzyonda serbest alanı eziyor) ve RTF düşünce kontrol döngülerinin seyrekleşmesi. 60 sn kısa bir pencere; doğrulanmadı.
- Gerçek donanımda böcekler kendi işlemcisinde çalışacağından RTF sınırı simülasyona özgü; merkezi bilgisayarın SLAM/füzyon kapasitesi gerçek sınırdır.

## Faz 2 / Adım 1: UWB mutlak konum (`10_uwb/`)

**Ne yapıldı.** `tools/uwb.py` iki ayrı parçadan oluşuyor:
- **Sensör simülasyonu (`UwbSim`).** Gerçek konumdan gürültülü mesafe üretir. Görüş hattında σ = 5 cm. Araya giren
  her duvar ortalama +12 cm pozitif sapma ve ek gürültü ekler; 4'ten fazla duvarda sinyal yoktur. Ölçümlerin %2'si aykırıdır (yansıma).
  Çapalar dış duvarın üstünde, 25 cm yükseklikte.
- **Merkez tahminci (`Tracker`, böcek başına EKF).** Yalnızca enkoder odometrisi ve UWB mesafelerini görür; gerçek konumu
  ve hangi ölçümün duvardan geçtiğini bilmez. Kötü ölçümleri kendisi ayıklar (innovation kapısı, 3σ). Teker boşa dönüp
  ölçümler art arda reddedilirse belirsizliği büyütür (kilitlenme koruması). Başlangıç yönü bilinmez: 8 yön hipotezi
  çalıştırılır, böcek 10 sn / 0.5 m yürüyünce en tutarlısı seçilir.
- **Haritalı NLOS düzeltmesi.** Merkez kendi haritasından böcek-çapa hattında kaç duvar olduğunu sayar, beklenen sapmayı
  çıkarır ve o ölçüme daha az güvenir. Harita önce geçilebilirlik katmanıyla temizlenir (hayalet duvarlar silinir).
- Konum doğrudan dünya (çapa) çerçevesindedir; SLAM gibi sonradan hizalama gerekmez.

**Offline test.** Kaydedilmiş koşuların odometrisi kullanıldı (`tools/uwb_offline.py`, `tests/run_uwb_*.sh`).
Tahminci nedenseldir: geçmişe bakmaz. Haritalı düzeltme ise koşu sonu haritasını kullanır (iyimser).
10 böcek, `06_swarm_10`, 8 çapa (`ring8`):

| Konum yöntemi | Ortanca hata | %95 | En kötü | Not |
|---|---|---|---|---|
| Saf odometri | 0.22 m | 1.94 m | 8.7 m | başlangıçta gerçekle hizalı |
| SLAM | **0.010 m** | 0.23 m | 1.83 m | gerçekle hizalı (cömert); ara sıra büyük sıçrama |
| UWB + odometri, düzeltmesiz | 0.30 m | 0.62 m | 2.4 m | ölçümlerin %93'ü duvardan geçiyor |
| UWB, haritalı düzeltme (sürünün SLAM haritası, temizlenmiş) | 0.117 m | 0.23 m | | yön hatası ortancası 4.2° |
| UWB, haritalı düzeltme (gerçek harita, üst sınır) | 0.023 m | 0.063 m | | |
| UWB, duvar etkisi yok (tahmincinin tabanı) | 0.008 m | 0.020 m | | |

Diğer yerleşimler (haritalı düzeltme, sürünün haritası): labirent içinde 9 çapa (`inner9`, kurbağa sıçramasının yaklaşık hali)
0.116 m; tek kenarda 3 çapa (`entrance3`, mağara girişi) 0.283 m. 50 böcek (`09_scale/swarm_50`, SLAM yok, düzeltme yok):
0.28 m ortanca. Tohum 2 ile tekrar: 0.311 m (düzeltmesiz), yani sonuç tekrarlanabilir.

**Yorum.**
- Tahminci sağlam: duvar yokken 8 mm. Hatanın tamamı **duvar arkası (NLOS) ölçümlerden** geliyor. Dar labirentte
  böcekten çapaya çizgilerin %88–95'i duvar kesiyor, çapalar labirentin içine konsa bile.
- Haritalı düzeltme hatayı 0.30 → 0.12 m'ye indiriyor. Kalan farkın (gerçek haritayla 2 cm) nedeni sürünün haritasının eksik
  ve kusurlu olması. Harita iyileştikçe konum da iyileşir; bu döngü canlı sistemde doğrulanmalı.
- UWB, SLAM'in yerine değil yanına konmalı. SLAM yerelde çok iyi (1 cm) ama ara sıra 1–2 m sıçrıyor; UWB hiç sıçramıyor,
  sürü için ortak bir dünya çerçevesi veriyor ve işlemci yükü yok denecek kadar az (50 böcek sorun değil).
  İkisinin birleşimi Faz 2 / Adım 5'in (pose-graph) konusu.
- Eski kalibrasyonsuz kayıtta (`07_contact/run_5`, dönüşler %11 fazla sayılıyor) yön hatası 46–50°'ye çıktı ve temas
  kesinliği düzelmedi (%33). Yerinde dönerken UWB yönü göremiyor. Bu yüzden temas testi kalibre odometriyle taze kayıtta tekrarlandı (aşağıda).

**Taze temas testi** (`10_uwb/contact_fresh_5`: arena_low, 5 böcek, 300 sn, kalibre odometri, düzeltilmiş SLAM; `tests/run_uwb_contact_fresh.sh`):

| Temas noktası için konum | Temas kesinliği (engelin 10 cm yakınında) | Bulunan alçak blok (yaklaşılan 13) |
|---|---|---|
| Gerçek konum (tanı) | %100 | 10 |
| SLAM pozu | **%67.1** (eski koşuda %31.9) | 2 |
| UWB, haritalı düzeltme | %47.8 | 6 |
| UWB, düzeltmesiz | %41.2 | 3 |

- Düzeltilmiş SLAM temas kesinliğini %32'den %67'ye çıkardı. UWB burada SLAM'den kötü: konum hatası ortancası 0.40–0.45 m, yön hatası 40–65°.
- **Kök neden: alçak molozda enkoder odometrisi çöküyor.** `tools/odom_diag.py` ile ölçüldü. biyobot_1 gerçekte 10.3 m yol aldı,
  odometri 32.4 m sanıyor; net yön sapması -1785° (yaklaşık 5 tam tur). Böcek 3 cm blokların üstüne tırmanırken teker boşa dönüyor.
  Normal arenada (`06_swarm_10`) odometri neredeyse kusursuz: 30.7 m'ye karşılık 30.6 m.
- Yön gürültüsü ayarı (`UWB_YAW_PER_M` 0.1 / 0.3 / 0.6) ve kilitlenme korumasına yön eklenmesi sonucu değiştirmedi
  (yön hatası 40–44°). Sorun tahmincide değil, girdide: tekerlek yalan söylerken UWB tek başına yönü yeterince hızlı düzeltemiyor.
- Çözüm olarak böceğe **MEMS jiroskop** eklendi (aşağıda).

## Faz 2 / Adım 1b: Jiroskop (IMU) + kayma tespiti (`10_uwb/contact_gyro_5`, `10_uwb/slip/`)

- **Donanım (simülasyon).** URDF şablonuna ucuz MEMS IMU eklendi (`chassis` üzerinde, MPU-6050 sınıfı, 50 Hz, `/biyobot_N/imu`).
  Açısal hız gürültüsü σ 0.002 rad/s; açılış kalibrasyonundan sonra kalan sabit sapma ~0.05°/s, yani 5 dakikada ~15° kayma.
  LiDAR değişmedi. Hız `IMU_HZ` ile ayarlanabilir.
- `track_logger.py` jiroskop açısal hızını integral alıp `gyaw` sütunu olarak yazıyor (böceğin ham verisi, merkezde toplanıyor).
- **Tahminci (`tools/uwb.py`).** Yön değişimi tekerden değil jiroskoptan alınıyor; teker yalnızca yol uzunluğunu veriyor.
  **Kayma tespiti:** teker ile jiroskopun dönüş farkı büyükse teker kayıyor demektir. O adımda teker yoluna az güveniliyor
  (`UWB_SLIP_GAIN`=1.5, fark 3°'ye ulaşınca yol gürültüsü yolun 1.5 katına çıkıyor).
- Taze koşuda (arena_low, 5 böcek, 300 sn) odometri yine çöktü: yol 16.6 m'ye karşılık 31.5 m, net yön sapması 383–1326°.
  **Jiroskobun net yön sapması -0.7° ile 40° arasında** (`tools/odom_diag.py`).

| Konum (aynı koşu, offline) | Ortanca hata | %95 | Yön hatası | Temas kesinliği | Bulunan alçak blok (14) |
|---|---|---|---|---|---|
| Gerçek konum (tanı) | 0 | | | %100 | 11 |
| SLAM | | | | %41.9 | 1 |
| UWB, jiroskopsuz | 0.388 m | | 44.8° | %45.1 | 5 |
| UWB + jiroskop | 0.408 m | 1.84 m | 8.8° | %42.8 | 5 |
| UWB + jiroskop + kayma tespiti | **0.170 m** | 0.42 m | **3.7°** | %45.0 | 5 |
| Aynısı, gerçek haritayla NLOS düzeltmesi (üst sınır) | **0.041 m** | 0.17 m | 2.3° | **%80.8** | 6 |

**Yorum.**
- Jiroskop yönü düzeltti (45° → 4°). Kayma tespiti konumu düzeltti (0.41 → 0.17 m). İkisi birlikte gerekli.
- Kalan hatanın asıl kaynağı artık **haritanın kalitesi**. Merkez, duvar arkası UWB ölçümlerini kendi haritasıyla düzeltiyor.
  Bu koşuda sürünün SLAM haritası zayıf (IoU 0.46); gerçek haritayla aynı yöntem 4 cm ve %81 temas kesinliği veriyor.
- Sonraki adım (önerilen): haritayı SLAM yerine bu UWB + jiroskop pozlarıyla merkezde kurmak. Daha iyi poz daha iyi harita,
  o da daha iyi NLOS düzeltmesi demek; bu döngü canlı çalışan bir merkez node'unda denenmeli (Faz 2 / pose-graph).
- Temas kesinliği gürültülü bir ölçü: temas anları böceğin tam takılıp kaydığı, konumun en kötü olduğu anlar.
  Kayma ayarı 0.6'da %28.6, 1.5'te %45.0 çıktı. Tek koşuluk sonuçtur; tekrarlanmadı.
- SLAM'in temas kesinliği bu koşuda %41.9, önceki taze koşuda %67.1. Aynı ayarlarla koşudan koşuya büyük oynuyor.

## Faz 2 / Adım 1c: Canlı merkez haritacı, SLAM'siz (`10_uwb/central_low5`, `10_uwb/central_smoke`)

- **`uwb_sim_node.py` (simülasyon tarafı).** Gazebo'da UWB eklentisi yok; bu node onun yerine geçiyor. Gerçek konumu okur ve
  `/biyobot_N/uwb` yayınlar (5 Hz, `tools/uwb.py` gürültü modeli). Gerçek konumu gören tek parça budur.
- **`central_mapper_node.py` (merkez).** Böceklerin ham verisini alır: `/odom` (teker), `/imu` (jiroskop), `/uwb`, `/scan`, `/bump`.
  Böcek başına EKF ile konum kestirir (jiroskop + kayma tespiti + haritalı NLOS düzeltmesi). Bütün taramaları **tek bir dünya
  haritasına** işler (log-odds; konum belirsizse tarama işlenmez). NLOS düzeltmesi bu canlı haritayı kullanır. Gerçek konumu görmez.
  Çıktılar: `/central/map`, `/biyobot_N/uwb_pose`. Böcek başına SLAM gerekmez.
- Test: `tests/test_central.sh`; SLAM ile aynı koşuda karşılaştırma `tests/run_central_vs_slam.sh`; değerlendirme `tools/eval_central.py`.

**Aynı koşu (arena_low, 5 böcek, 300 sn):**

| | Böcek başına SLAM | Merkez haritacı (UWB + jiroskop, SLAM yok) |
|---|---|---|
| Harita kapsaması | %56.3 | **%84.3** |
| IoU_serbest | 0.482 | **0.707** |
| Yanlış boş | %10.8 | %9.0 |
| IoU_dolu (1 hücre tolerans) | 0.23 | **0.41** |
| Konum hatası ortancası | (gerçekle hizalanarak ölçülüyor) | **0.097 m**, %95: 0.33 m, yön 3.9° |
| Temas kesinliği | **%56.4** | %41.2 |
| Bulunan alçak blok | 3 | 3 |
| Hizalama | gerçek konumla Kabsch (cömert) | **gerek yok**: doğrudan çapa çerçevesi |

İlk duman testi (normal arena, 2 böcek, 90 sn): konum 0.094 m, yön 2.9°, kapsama %60.4, IoU 0.539.

**Yorum.**
- Merkez haritacı haritada SLAM'i açıkça geçti (kapsama +28 puan, IoU 0.48 → 0.71), üstelik hizalama hilesi olmadan.
  Nedeni: tek ortak harita ve her böcek aynı dünya çerçevesinde. SLAM'de her böcek ayrı harita kuruyor ve birleştirme kaymaları topluyor.
- İşlemci açısından çok ucuz: böcek başına SLAM yok. 50 böcek ölçeklemesindeki darboğazı (Adım 7) bu kaldırmalı; 50 böcekte henüz denenmedi.
- Zayıf noktalar: (a) Yanlış boş alan %9, yani ~10 cm konum hatası duvar kenarlarını taşırıyor. 10 böcekli SLAM'in %1'inden çok kötü.
  (b) Temas katmanı SLAM'den kötü (%41 / %56). 110 temas olayından yalnızca 34 hücre kaldı, çünkü 10 cm hatalı konumla
  "sonradan üzerinden geçildi" kuralı gerçek temasları da siliyor olabilir. Doğrulanmadı.
- Sıradaki iyileştirmeler: tarama işleme menzilini kısaltmak (yön hatası uzak noktaları daha çok kaydırır),
  duvar kenarında serbest alan yazmayı yumuşatmak, 50 böcekle ölçekleme denemesi.

## Faz 2 / Adım 1d: Merkez haritacı ile 50 böcek (`10_uwb/central_50`)

Normal arena, 50 böcek, 120 sim-sn, SLAM yok. Adım 7 ayarları (`BUGS_PER_PROC=10 LIDAR_HZ=5 ODOM_HZ=20`) + `IMU_HZ=20`.
Komut: `tests/run_central_50.sh`.

| Ölçüm | Sonuç |
|---|---|
| Açılış | ✅ 50/50 |
| Harita kapsaması | **%96.5** |
| IoU_serbest / IoU_dolu | **0.833** / 0.582 |
| Yanlış boş | %6.9 |
| Konum hatası ortancası / %95 | **0.067 m** / 0.22 m; yön 5.1°. Robotların ortancası 0.04–0.16 m |
| Merkez node işlemci | **tek çekirdeğin ~%59'u** (Python, tek iş parçacığı) |
| İşlenen tarama | 25 773; üst sınır yaklaşık 30 000 (50 × 5 Hz × 120 sn, konum bulma süresi hariç). Merkez yetişiyor |
| RTF / zirve RAM | 0.32 / 4.5 GB |
| Temas kesinliği | %22.2 (76 olaydan 18 hücre). Zayıf |

**Karşılaştırma.** Adım 7'de 50 böcek + böcek başına SLAM bu makinede hiç çalışmadı: haritalar gelmedi, yük 72.
35 böcek SLAM 60 sn'de %63.4 kapsama verdi. Merkez haritacı **50 böcekle 120 sn'de %96.5 kapsama ve IoU 0.83** veriyor
ve tek çekirdeğin yarısını kullanıyor. Ölçekleme darboğazı kalktı.

**Notlar.**
- RTF 0.48'den (Adım 7, SLAM'siz) 0.32'ye düştü. Ek yük 50 IMU sensörü ve iki ayrı node'un (merkez + `track_logger`) IMU'yu dinlemesi.
  Gerçek donanımda simülasyon yükü olmayacağı için bu simülasyona özgü.
- Yanlış boş %6.9: konum hatası duvar kenarlarını taşırıyor. 10 böcekli SLAM'in %1.05'inden kötü; iyileştirme gerekiyor.
- Temas katmanı 50 böcekte de zayıf (%22). Muhtemel neden, "sonradan geçildi" kuralının ~7 cm hatalı izlerle gerçek temasları silmesi.
  Doğrulanmadı. Normal arenada alçak blok yok; buradaki temaslar duvar ve yüksek moloza çarpmalar.

## Faz 2 / Adım 1e: Yanlış boş alan düzeltmesi (`10_uwb/central_50b`, `10_uwb/central_50c`)

**Teşhis** (`tools/diag_false_free.py`). 795 yanlış boş hücrenin 791'i duvarın **en dış 1 hücresinde** (5 cm); daha derinde neredeyse hiç yok.
Yani kaba hata değil: harita duvar yüzeyini ≤ 5 cm kaydırıyor. `IoU_dolu` zaten 1 hücre tolerans kullanıyordu; yanlış boş
kullanmıyordu. Bu yüzden `render_map.metrics`'e `yanlis_bos_1hucre_tolerans_yuzde` eklendi (eski ölçü aynen duruyor).
Eski koşular da yeniden ölçüldü (`tools/fair_false_free.py`, `10_uwb/fair_false_free.md`):

| Koşu | Yanlış boş (katı) | Yanlış boş (1 hücre tolerans) |
|---|---|---|
| SLAM, 10 böcek 300 sn | %1.05 | %0.04 |
| SLAM, 5 böcek 600 sn | %4.44 | %0.33 |
| Merkez, 50 böcek (düzeltme öncesi) | %6.86 | %0.12 |

**Offline tarama.** Merkez node işlediği taramaları kaydediyor (`central_scans.npz`). `tools/replay_map.py` haritayı farklı
kurallarla yeniden kuruyor; 25 ayar denendi (`10_uwb/central_50b/replay_sweep.txt`).
- "Yapışkan duvar" yanlış boşu %1.2'ye indiriyor ama kapsamayı %93'ten %56–70'e düşürüyor (yanlış yere çizilen duvarlar da kalıcı oluyor). Reddedildi.
- **Seçilen:** tarama-harita eşleştirmesi (`tools/scanmatch.py`) + boş işaretleme menzili 2 m + çarpma noktasının 1.5 hücre gerisine kadar boş yazmama.
  Eşleştirme UWB pozunu ortak haritaya ±10 cm / ±6° içinde oturtuyor; düzeltilmiş poz yalnızca haritaya işlemede kullanılıyor.
  Gerçek harita kullanılmıyor.

**Canlı doğrulama** (`10_uwb/central_50c`: 50 böcek, 120 sn, normal arena):

| | Önce (`central_50`) | **Sonra (`central_50c`)** |
|---|---|---|
| Kapsama | %96.5 | **%98.0** |
| Yanlış boş, katı | %6.86 | **%4.73** |
| Yanlış boş, 1 hücre tolerans | %0.12 | **%0.08** |
| IoU_serbest | 0.833 | **0.852** |
| IoU_dolu (duvar doğruluğu) | 0.582 | **0.737** |
| Konum ortancası / %95 | 0.067 / 0.22 m | 0.061 / 0.19 m |
| Merkez işlemci | tek çekirdeğin %59'u | %77 |
| Eşleştirmeyle düzeltilen tarama | — | 23 662 / 25 501 |
| RTF | 0.32 | 0.27 |

- Canlı sonuç offline'dan daha iyi (katı %5.4 yerine %4.7; duvar 0.62 yerine 0.74). Canlıda iyileşen harita NLOS düzeltmesine de geri besleniyor.
- Katı ölçüde SLAM 10 böcek (%1.05) hâlâ daha iyi; 1 hücre toleransla ikisi aynı düzeyde (%0.04 / %0.08).
  Kalan fark ~6 cm'lik konum hatasından geliyor.
- RTF düşüşünün bir kısmı tarama kaydını 30 sn'de bir diske yazmaktan geliyor (yalnızca test için).
- Merkez node tek çekirdeğin %77'sini kullanıyor. 50 böceğin üstüne çıkmak için eşleştirmeyi seyreltmek ya da node'u bölmek gerekebilir.

## Faz 2 / Adım 1f: Temas katmanı düzeltmesi (`10_uwb/central_low5b`)

**Teşhis** (`tools/diag_contact.py`, eski koşular):
1. **Normal arena, 50 böcek:** gerçek pozla bile temas kesinliği %0. Bu "temaslar" duvar değil, **böcek-böcek çarpışması**.
2. **arena_low, 5 böcek:** temas anında merkez pozu gerçeğin **+17 cm önünde** (genel hata 10 cm). Engele dayanıp iterken iki teker
   eşit boşa dönüyor; dönüş farkı olmadığı için jiroskoplu kayma tespiti bunu yakalayamıyor ve tahmin ileri kayıyor.
   Hata temastan önceki 3 sn'de 0.125 m'den 0.198 m'ye büyüyor.
3. **"Sonradan geçildiyse sil" kuralı alçak molozda yanlış:** gerçek pozla bile 75 doğru temas hücresinin 74'ünü siliyor.
   Böcek 3 cm'lik blokların üstüne tırmanabiliyor.

**Düzeltmeler** (`central_mapper_node.py`):
- **ZUPT (sıfır hız güncellemesi):** ~1 sn önceki taramayla ışınlar değişmemişse (ortanca fark < 8 mm) böcek yerinde sayılır ve teker yolu
  dikkate alınmaz. Kaçış refleksiyle aynı ölçüt; yeni sensör yok. İlk denemede ardışık taramalar (0.1 sn) karşılaştırıldı: ZUPT taramaların
  %49'unda tetiklendi, oysa böcekler gerçekte zamanın %25'inde hareketsizdi. Duvara paralel yavaş giderken ışınlar az değişiyor.
  Genel konum hatası 0.15 m'ye çıktı. 1 sn pencereyle ZUPT oranı %10.8 (gerçek hareketsizliğin altında, ihtiyatlı) ve hata düştü (`tools/diag_zupt.py`).
- **Böcek-böcek filtresi:** temas noktasının 15 cm yakınında başka bir böceğin (merkez tahmini) konumu varsa temas haritaya yazılmaz.
- **Temas silinmez:** üzerinden geçilse de "alçak / tırmanılabilir engel" olarak kalır.

**Sonuç** (arena_low, 5 böcek, 300 sn, aynı koşuda SLAM; `tests/run_contact_fix.sh`):

| | SLAM (aynı koşu) | Merkez, düzeltme öncesi (`central_low5`) | **Merkez, düzeltme sonrası** |
|---|---|---|---|
| Temas kesinliği | %40.0 | %41.2 | **%68.4** |
| Bulunan alçak blok | 2 | 3 | **8** (gerçek pozla bulunabilen: 8) |
| Konum ortancası / %95 | — | 0.097 / 0.33 m | **0.079 / 0.24 m** |
| Kapsama | %55.3 | %84.3 | %84.7 |
| IoU_serbest / IoU_dolu | 0.47 / 0.21 | 0.71 / 0.41 | **0.73 / 0.59** |
| Yanlış boş katı / tolerans | %11.7 / %0.26 | %9.0 / — | **%5.0 / %0.14** |

- Merkez, temas yoluyla **gerçek pozla bulunabilecek alçak blokların hepsini** (8/8) buldu. LiDAR bu blokları göremiyor.
- ZUPT genel konumu da iyileştirdi (0.097 → 0.079 m), çünkü takılma anlarındaki ileri kayma artık birikmiyor.
- Böcek-böcek filtresi bu koşuda 3 olayı ayırdı (5 böcek). 50 böcekte etkisi henüz ölçülmedi.
- Not: `10_uwb/central_low5b/` klasörü 1 sn pencereli son koşuyu içeriyor. Ardışık tarama ZUPT'lu ilk denemenin sonuçları `10_uwb/central_low5b.out` dosyasında.

## Faz 2 / Adım 2: Çapa / kurbağa sıçraması (`10_uwb/cave_A`, `cave_B`, `cave_B2`)

**Mağara senaryosu** (`tools/make_arena_cave.py`, `worlds/arena_cave.*`). Aynı arena; sabit UWB çapası **yalnız girişte**
(sol alt köşede 3 tane: `cave3`). 20 böcek giriş bölgesinden başlıyor (köşeye 0.39–1.71 m). Gerçek bir mağarada istasyon
ancak girişe konabileceği için bu senaryo çevre çapalarından (`ring8`) daha gerçekçi.

**Eklenenler.**
- `uwb_sim_node.py` (`UWB_PEER=1`): böcek-böcek UWB. Her böcek en yakın 8 komşusuna (≤ 3 m, aynı NLOS modeli) mesafe ölçer: `/biyobot_N/uwb_peer`.
- `tools/uwb.py`: tahminci, böcek-çapalara ölçümleri "konumu belirsiz çapa" olarak kullanıyor (çapanın belirsizliği ölçüm gürültüsüne eklenir).
- `central_mapper_node.py` (`LEAPFROG=1`): **çapa rotasyonu.** Merkez böceklerin %25'ini durdurup çapa yapar
  (REMOTE mod + komut yok; biyolojik titreme sürer, böcek kendi karar vermez). Her 10 sn'de en arkadaki (girişe en yakın) eski çapa
  bırakılır; girişten en uzak, iyi konumlu ve diğer çapalardan ≥ 1 m uzak kaşif yeni çapa olur. Rol kaydı: `central_roles.csv`.
- **Çapa bütünlüğü (kenar filtreleme)**, ilk denemeden (B) sonra eklendi:
  terfi için son 60 ölçümün ≥ %80'i tutarlı olmalı (EKF'nin sigma'sı tek başına yetmez); kullanıcıların bir çapaya ölçümlerinde ret > %40 olursa
  ya da çapanın kendi ölçümleri tutarsızlaşırsa (kabul < %60) çapa hemen bırakılır.

**Sonuç** (20 böcek, 300 sn; `tests/run_leapfrog.sh`, `tools/diag_leapfrog.py`):

| | A: yalnız giriş çapaları | B: + kurbağa (korumasız) | **B2: + kurbağa + bütünlük** |
|---|---|---|---|
| Konum ortancası | **0.100 m** | 0.091 m | 0.125 m |
| %95 | 0.43 m | 2.27 m | **0.31 m** |
| En kötü an | 1.02 m | 7.37 m | **0.57 m** |
| Bir böceğin > 0.5 m hatalı geçirdiği süre (en kötü böcek) | %27 | %100 | **%1.7** |
| En derin çapa (girişten) | — | 5.7 m | 6.5 m |
| Kapsama / IoU / duvar IoU | %89.5 / 0.76 / **0.45** | %87.2 / 0.74 / 0.43 | %84.3 / 0.71 / 0.29 |

**Yorum (dürüst).**
- **Korumasız kurbağa sıçraması tehlikeli.** B'de iki böcek 2+ m yanlış konumdayken EKF 7 cm belirsizlik gösterdi (aşırı özgüven),
  çapa yapıldı ve onlara ölçüm alan böcekleri de bozdu (biyobot_1 zamanın %50'sinde > 0.5 m hatalı).
- **Bütünlük kontrolü felaketi önledi:** en kötü hata 7.4 m'den 0.57 m'ye indi. Bu koşuda hiçbir çapa bütünlük yüzünden bırakılmadı;
  kötü adaylar baştan terfi edemedi.
- **Ama B2 ortancada ve haritada A'dan kötü.** Çapa olarak duran böceklerin konumu 0.14–0.32 m sapmalı (duvar arkası ölçümlerin
  sabit sapması durağan çapada ortalanmıyor). Aynı çapaları kullanan tüm böcekler aynı yöne kayıyor, bu da duvarları bulanıklaştırıyor (duvar IoU 0.45 → 0.29).
- **Bu arena küçük (5.85 m):** giriş çapaları ≤ 4 duvar arkasından arenanın çoğuna ulaşıyor, bu yüzden A zaten iyi. Gerçek mağarada
  (onlarca metre) giriş çapaları derine hiç ulaşamaz; asıl fark orada görülür. Bu ölçek henüz test edilmedi.
- Her varyant tek koşu; koşudan koşuya fark olabilir.
- Sonraki adım: çapa konumlarını zamanla birlikte düzelten **pose-graph** (Faz 2 / Adım 5). Durağan çapanın tüm ölçümleri birlikte
  çözülürse sabit sapma azalır. Ayrıca daha büyük bir mağara dünyası gerekiyor.

## Faz 2 / Adım 2b: Çapa pose-graph'ı + kayıp böcek düzeltmesi (`10_uwb/cave_B3`, `cave_B4`)

**Pose-graph (offline, `tools/pose_graph.py`).** Her çapa dönemi bir düğüm (sabit konum). Çapanın durduğu süredeki **tüm** UWB ölçümleri
kenar: sabit giriş çapalarına, diğer çapalara (ikisi birlikte çözülür) ve kaşiflere (merkez tahmini + belirsizliği).
Duvar arkası düzeltmesi merkezin kendi haritasıyla yapılıyor; Huber ağırlıklı Gauss-Newton. Ham ölçümler `CENTRAL_RANGE_LOG=1` ile
`central_ranges.csv`'ye kaydediliyor. Sonuç (`cave_B3/pose_graph_sweep.txt`):

| Ayar | Çapa hatası ortancası (önce, EKF) | Sonra (pose-graph) |
|---|---|---|
| varsayılan | 0.178 m | 0.178 m |
| Huber 1.0 | 0.178 m | 0.162 m |
| kaşif kenarları yok | 0.178 m | 0.181 m |
| NLOS düzeltmesi yok | 0.178 m | 0.256 m |
| **tanı:** gerçek haritayla duvar sayımı | 0.178 m | 0.184 m (kaşifsiz 0.126 m) |
| B4 koşusu, varsayılan | 0.116 m | 0.119 m |

- **Pose-graph belirgin kazanç getirmedi**, canlı sisteme eklenmedi (araç olarak duruyor).
- Sapmanın kaynağı ne harita (gerçek haritayla da 0.13–0.18 m) ne de çapanın kıpırdaması (`tools/diag_anchor_motion.py`:
  durdurulan çapa ortalama 2.7 cm oynuyor, en fazla 16 cm). Kalan hata, girişten 5–6 m derine uzanan zincirde biriken gürültülü
  duvar arkası ölçümlerinden geliyor. Bu ölçekte bu yöntemle silinmiyor.

**Asıl bulgu: felaket hatalarının kaynağı.** B3'te bir böcek (biyobot_6, hiç çapa olmadı) koşu boyunca 8.5 m hatalıydı
(`tools/diag_lost.py`). Böcek ilk trilaterasyonda **yanlış yerel minimuma** düşmüş: gerçek (0.95, 0.95), başlangıç (-1.11, 0.99),
yani arena dışında, giriş çapalarının aynasında. Sonra hiç düzelmemiş. Bütünlük kontrolü onu çapa yapmadı, bu yüzden başkasını bozmadı.
Düzeltmeler (`tools/uwb.py`):
- **Çok başlangıçlı trilaterasyon:** 10 başlangıç noktası, en küçük artıklı çözüm; artık RMS > 0.5 m ise başlatılmıyor.
- **Kayıp böcek tespiti:** son 60 ölçümün kabul oranı < %35 ise tahmin sıfırlanır, konum baştan bulunur.
- Regresyon kontrolü (`tests/run_uwb_regression.sh`): `06_swarm_10` offline sonucu aynı (0.117 m).

**Mağara senaryosu, güncel tablo** (20 böcek, 300 sn, sabit çapa yalnız girişte):

| | A: yalnız giriş | B: kurbağa, korumasız | B2: + bütünlük | B3: + bütünlük (tekrar) | **B4: + bütünlük + çok başlangıç + kayıp tespiti** |
|---|---|---|---|---|---|
| Konum ortancası | 0.100 m | 0.091 m | 0.125 m | 0.127 m | **0.099 m** |
| %95 | 0.43 m | 2.27 m | 0.31 m | 2.17 m | **0.27 m** |
| En kötü böcek ortancası | 0.26 m | 2.54 m | 0.26 m | 8.46 m | **0.16 m** |
| Kapsama / IoU / duvar IoU | %89.5 / 0.76 / 0.45 | %87.2 / 0.74 / 0.43 | %84.3 / 0.71 / 0.29 | %86.1 / 0.71 / 0.23 | %87.0 / **0.75 / 0.46** |
| En derin çapa | — | 5.7 m | 6.5 m | 6.0 m | 5.8 m |

- B4'te kurbağa sıçraması konum ölçülerinin hepsinde yalnız giriş çapalarına eşit ya da daha iyi; %95 hata 0.43'ten 0.27 m'ye indi.
  Harita doğruluğu aynı düzeyde.
- B2 ile B3 aynı ayarlarla çok farklı çıktı (%95: 0.31 / 2.17 m): tek koşuluk sonuçlar oynak. B4 de tek koşu; tekrarlanmadı.
- Küçük arenada giriş çapaları zaten arenanın çoğuna ulaşıyor. Kurbağa sıçramasının asıl faydası büyük mağarada beklenir (test edilmedi).

## Faz 2 / Adım 2c: Büyük mağara (`10_uwb/bigcave_A`, `bigcave_B`, `bigcave_B2`)

**Dünya** (`tools/make_bigcave.py`, `evidence/10_uwb/bigcave_top.png`): 11.7 × 11.7 m (arenanın 4 katı alan), 18 × 18 hücreli
labirent, az döngü (dallanan tünel), 60 cm koridor, 94 moloz, girişten en uzak hücreye **75 m tünel yolu**. Giriş odası 3 × 3 hücre;
20 böcek orada başlıyor. Sabit UWB çapası yalnız giriş köşesinde (`cave3`).
Kod artık dünya boyutundan bağımsız: `render_map` dünya boyunu `_gt.yaml`'daki `arena_w:` satırından okuyor, merkez ızgara boyu
`CENTRAL_N`, UWB örtme haritası `UWB_WORLD`. Eski arenada davranış değişmedi.
Komut: `tests/run_bigcave.sh` (600 sim-sn); derinliğe göre hata: `tools/diag_depth.py`.

| Girişe uzaklık | A: yalnız giriş (ortanca / %95) | B: kurbağa, ilk hali | **B2: kurbağa, en öndeki 3 kaşif çapa yapılmaz** |
|---|---|---|---|
| 0–1.5 m | 0.021 / 0.064 m | 0.024 / 0.087 m | 0.020 / 0.067 m |
| 1.5–3 m | 0.023 / 0.103 m | 0.027 / 0.107 m | 0.021 / 0.087 m |
| 3–4.5 m | 0.065 / 0.309 m | 0.069 / 0.170 m | 0.081 / **0.195 m** |
| 4.5–6 m | 0.284 / 0.937 m | (gidilmedi) | 0.289 / 0.914 m |
| 6–8 m | 0.366 / 0.898 m | (gidilmedi) | 0.329 / 1.145 m |
| En derin nokta / kapsama | 6.7 m / %17.5 | **3.8 m / %10.0** | 6.6 m / %16.4 |
| En derin çapa | — | 3.47 m | 4.71 m |

**Yorum.**
- **Senaryo amacına uygun:** giriş çapaları derine ulaşmıyor. A'da hata 0–3 m'de 2 cm, 4.5–8 m'de 28–37 cm (%95: 0.9 m).
- **İlk kurbağa kuralı keşfi durdurdu:** hep "girişten en uzak" kaşif çapa yapıldığı için cephe sürekli durduruldu.
  Sürü 3.8 m'yi geçemedi (en derin çapa 3.47 m). Dar tünelde duran çapa, reaktif kaşifler için engel sayılıyor.
  En öndeki 3 kaşif muaf tutulunca (B2) keşif A düzeyine döndü.
- **Çapa zinciri derine uzanamıyor (çözülmedi).** Bir böcek ancak kendi konumu iyiyse çapa olabiliyor (belirsizlik < 12 cm,
  ölçümlerin ≥ %80'i tutarlı). Derinde kimsenin konumu iyi değil, bu yüzden zincir 4.7 m'de kaldı ve 4.5 m ötesinde hata A ile aynı.
  Bu bir tavuk-yumurta sorunu. Olası yollar (denenmedi): çapayı iyi konum bölgesinin hemen sınırına bilerek koymak;
  çapa adayını birkaç saniye durdurup ZUPT + çoklu ölçümle konumunu oturttuktan sonra terfi etmek; daha fazla çapa ve daha uzun koşu.
- B2'nin genel ortancası (0.025 m) A'dan (0.062 m) iyi görünüyor, ama bu yanıltıcı: B2'de böcekler daha çok sığda kaldı
  (ortalama derinlik 2.25 m'ye karşı 3.53 m). Adil karşılaştırma derinlik tablosudur.
- Tek koşular; tekrarlanmadı.

## Faz 2 / Adım 2d: Çapa zincirini derine uzatma (`10_uwb/bigcave_B3`, `bigcave_B4`)

**Sorun (B2):** zincir 4.7 m'de kalıyordu. Çapa olmak için sert ölçüt gerekiyordu (sigma < 12 cm, ölçümlerin ≥ %80'i tutarlı);
derinde hareket halindeki hiçbir böcek bunu geçemiyordu. Ayrıca en öndeki 3 kaşif muaftı ve derine zaten az böcek ulaşıyordu.

**Değişiklikler** (`central_mapper_node.py`):
- **Aday aşaması:** gevşek ölçütü (sigma < 25 cm, ≥ %60 tutarlı) geçen böcek önce **aday** olarak durdurulur (REMOTE).
  Durunca ZUPT ve ~10 sn'lik ölçüm birikimi konumunu oturtur. Ardından sert ölçüt uygulanır: geçerse çapa olur, geçmezse bırakılır.
- Yalnız en öndeki **1** kaşif muaf (önceden 3).
- Zinciri uzatan adaylar öncelikli (mevcut bir çapaya 1–2.5 m), sonra en derin olan.
- Denendi ve geri alındı: böcek-çapanın belirsizliğine 10 cm alt sınır (`PEER_SIG_FLOOR`, B4). Sığda biraz iyileştirdi ama derindeki kazancı yok etti.

**Derinliğe göre konum hatası** (büyük mağara, 20 böcek, 600 sn; ortanca / %95):

| Girişe uzaklık | A: yalnız giriş | B2 | **B3: aday aşaması** | B4: B3 + belirsizlik alt sınırı |
|---|---|---|---|---|
| 0–1.5 m | 0.021 / 0.064 | 0.020 / 0.067 | 0.028 / 0.091 | 0.024 / 0.080 |
| 1.5–3 m | 0.023 / 0.103 | 0.021 / 0.087 | 0.030 / 0.180 | 0.028 / 0.141 |
| 3–4.5 m | 0.065 / 0.309 | 0.081 / 0.195 | 0.114 / 0.290 | 0.094 / 0.263 |
| **4.5–6 m** | 0.284 / 0.937 | 0.289 / 0.914 | **0.165 / 0.343** | 0.284 / 0.438 |
| **6–8 m** | 0.366 / 0.898 | 0.329 / 1.145 | **0.214 / 0.393** | 0.335 / 0.525 |
| En derin çapa | — | 4.71 m | 6.16 m | 6.18 m |
| Kapsama / duvar IoU | %17.5 / 0.22 | %16.4 / 0.28 | %14.1 / 0.29 | %13.4 / 0.33 |

**Yorum.**
- **Aday aşaması zinciri 6.2 m'ye taşıdı.** 4.5 m ötesinde %95 hata, yalnız giriş çapalarına göre yaklaşık üçte bire indi
  (0.90–0.94 → 0.34–0.39 m); ortanca 0.28–0.37 → 0.17–0.21 m. Kurbağa sıçramasının ilk net faydası bu.
- Bedeli sığda hafif kötüleşme: 1.5–3 m'de %95 hata 0.10 → 0.18 m. Girişe yakın böcekler çapa böceklere sabit çapalar kadar
  güveniyor; çapaların küçük hataları sığa yayılıyor. Basit alt sınır bunu çözmedi (B4).
- Kapsama biraz düşük (%14 / %17.5): böceklerin ~%25'i çapa ya da aday olarak duruyor.
- Hepsi tek koşu ve koşudan koşuya oynama büyük. B3 / B4 farkının bir kısmı rastlantı olabilir.
- Varsayılan ayar B3.

## Faz 2 / Adım 3: Mesh haberleşme (`10_uwb/bigcave_AM`, `BM`, `AM2`, `BM2`)

**Model** (`tools/mesh.py`, simülasyon tarafı). Ucuz 2.4 GHz / 802.15.4 sınıfı radyo:
- Bağlantı için d ≤ 6 m × 0.55^w olmalı (w = aradaki duvar, gerçek haritadan); 3'ten fazla duvarda bağlantı yok.
- Hop başına kayıp %3 + %8 × duvar sayısı + mesafeyle artış.
- Gateway'e (giriş köşesi) en güvenilir yol bulunur (Dijkstra).
- Kapasite: düğüm başına 12.5 KB/s, gateway 25 KB/s; aşılırsa teslim oranı kapasite/yük oranına düşer. Hop başına gecikme 20 ms.

**Ağ düğümü ve merkez.**
- `mesh_sim_node.py` gerçek konumlardan her böceğin bağlantı durumunu 2 Hz'de yayınlar (`/mesh/state`).
- Merkez (`MESH=1`) bunu yalnız ağ emülatörü olarak kullanır. Her mesaj önce böcekte kuyruğa girer. Bağlıysa yol olasılığıyla teslim edilir,
  değilse böcekte bekler (sakla-ilet, en fazla 60 sn; daha eski veri silinir).
- Gecikmeli gelen ölçümler üretildikleri anın zamanıyla işlenir.
- Komutlar da ağdan gider: bağlı olmayan böceğe çapa rolü verilmez.

**Sonuç** (büyük mağara, 20 böcek, 600 sn; `tests/run_bigcave_mesh.sh`). Derinliğe göre konum hatası, ortanca / %95:

| Girişe uzaklık | A: ideal haberleşme | AM: mesh, ilk hali | **AM2: mesh, düzeltilmiş** | B3: kurbağa, ideal | **BM2: kurbağa + mesh** |
|---|---|---|---|---|---|
| 0–1.5 m | 0.021 / 0.064 | 0.038 / 0.108 | 0.019 / 0.057 | 0.028 / 0.091 | 0.028 / 0.091 |
| 1.5–3 m | 0.023 / 0.103 | 0.038 / 0.174 | 0.024 / 0.193 | 0.030 / 0.180 | 0.030 / 0.188 |
| 3–4.5 m | 0.065 / 0.309 | 0.187 / 0.535 | 0.113 / 0.461 | 0.114 / 0.290 | 0.128 / 0.279 |
| 4.5–6 m | 0.284 / 0.937 | 0.480 / 1.193 | 0.233 / 0.725 | 0.165 / 0.343 | 0.269 / 0.413 |
| 6–8 m | 0.366 / 0.898 | 0.285 / 1.648 | 0.223 / 0.640 | 0.214 / 0.393 | 0.253 / 0.440 |
| Veri teslimi | %100 | %72.6 | **%88.9** | %100 | **%93.9** |
| Bağlı zaman | %100 | %99.8 | %99.3 | %100 | %98.8 |
| Gecikme ortanca / %95 | 0 | 0.12 / 0.18 sn | 0.12 / 0.18 sn | 0 | 0.12 / 0.16 sn |

**Yorum.**
- **Bağlantı sorun değil:** 20 böcek 6 m radyo menzilinde birbirine aktararak zamanın ~%99'unda gateway'e bağlı kaldı.
  Sakla-ilet bu koşularda pek devreye girmedi. Daha seyrek sürüde ya da daha uzun mağarada önem kazanır.
- **Sorun bant genişliği ve kayıptı (ilk hal):** 20 böcek ~30 KB/s üretti, gateway 25 KB/s alıyor. Verinin %27'si kayboldu ve konum
  belirgin bozuldu (3–4.5 m'de ortanca 0.065 → 0.187 m). Kök neden bir tasarım hatasıydı: jiroskop açısal hızı tek tek gönderiliyor,
  merkezde integre ediliyordu, yani her kayıp paket kayıp bir dönüştü.
- **Düzeltme (AM2/BM2):** (1) jiroskop **böcekte** integre edilir, birikmiş yön teker odometrisinin paketine eklenir.
  İkisi de birikimli olduğu için kayıp paket bilgi kaybettirmez (`MESH_BUG_GYRO=1`). (2) Tarama gönderme hızı 2.5 Hz (`MESH_SCAN_HZ`):
  böcek başına ~1.0 KB/s, toplam ~20 KB/s < 25 KB/s. Teslim %73 → %89 (kurbağa ile %94); konum ideal haberleşme düzeyine döndü.
- Kurbağa + mesh (BM2) derinde ideal kurbağadan (B3) biraz kötü (4.5–6 m %95: 0.34 → 0.41 m), yalnız giriş + mesh'ten (AM2: 0.73 m) iyi.
- AM/BM ilk hali şu ayarlarla tekrar üretilebilir: `MESH_BUG_GYRO=0 MESH_SCAN_HZ=0`. Tek koşular; tekrarlanmadı.
- Sonuç: **böcekler ham ölçüm değil birikimli durum göndermeli** (teker konumu, jiroskop yönü). Gerçek donanım tasarımı için somut bir kural.

## Faz 2 / Adım 4: Tekrar koşuları (`10_uwb/repeat_summary.md`)

Büyük mağara, ideal haberleşme, 20 böcek, 600 sn. A (yalnız giriş çapaları) ve B (kurbağa, B3 ayarları), her biri 3 koşu
(UWB gürültü tohumu 1/2/3; biyolojik kaos her koşuda farklı). Komut: `tests/run_repeats.sh`; birleştirme: `tools/aggregate_depth.py`.
Değerler **koşular arası en küçük–en büyük** (cm):

| Girişe uzaklık | A ortanca | B ortanca | A %95 | B %95 |
|---|---|---|---|---|
| 0–1.5 m | 2–3 | 2–3 | 6–10 | 9–9 |
| 1.5–3 m | 2–3 | 3–3 | 10–17 | 11–18 |
| 3–4.5 m | 6–14 | 7–11 | 28–44 | 25–46 |
| **4.5–6 m** | **22–40** | **14–26** | 66–94 | 31–81 |
| 6–8 m | 31–37 | 21–57 | 90–148 | 39–139 |

| | A (3 koşu) | B (3 koşu) |
|---|---|---|
| Kapsama | %17.5 / 17.4 / 21.0 | %14.1 / 13.3 / 13.5 |
| En derin çapa | — | 6.16 / 5.27 / 4.47 m |
| En derin iz | 6.7 / 6.7 / 6.8 m | 6.6 / 6.6 / 6.6 m |

**Sonuç (düzeltilmiş iddia):**
- **4.5–6 m'de kurbağa sıçraması tutarlı biçimde daha iyi:** ortanca 22–40 cm'den 14–26 cm'ye iniyor (aralıklar az örtüşüyor).
  %95 de genelde daha iyi (66–94'e karşı 31–81 cm) ama aralıklar örtüşüyor.
- **6–8 m'de kazanç tutarlı değil.** Zincirin o derinliğe ulaşıp ulaşmadığına bağlı: en derin çapa 4.5 ile 6.2 m arasında değişiyor.
  Önceki "derinde %95 hata üçte bire iniyor" iddiası (Adım 2d) **en iyi koşudan** geliyordu; tekrarlarda geçerli değil.
- 0–4.5 m'de iki yöntem aynı düzeyde.
- **Kapsama bedeli tutarlı:** kurbağa ile 3.3–7.5 puan daha az (böceklerin ~%25'i çapa olarak duruyor).
- Koşudan koşuya oynama büyük. Tek koşuluk sonuçlarla (bu README'deki önceki adımlarda) karar verilmemeli.

## Faz 2 / Adım 4b: "Zincir yalnız ileri" kuralı (B5, 3 koşu, `10_uwb/repeat_summary_b5.md`) — olumsuz sonuç

**Teşhis** (`tools/diag_chain.py`, `tools/diag_deep_sig.py`): B koşularında zincir kopmuyor, yavaş uzuyordu
(bir koşuda en derin çapa 300 sn 2.7 m'de kaldı). Derin kaşiflerin belirsizliği engel değildi: hepsi < 25 cm,
üstelik gerçek hatanın üçte biri kadar iyimser. Sebep seçim kuralıydı: "bir çapaya 1–2.5 m" önceliği giriş çapalarını da sayıyordu,
yeni çapalar yana ya da sığa konuyor ve zincir yerinde dönüyordu (koşu başına 22–41 çapa değişimi).

**Denenen kural (`EXTEND_ONLY=1`):** aday en derin çapadan ≥ 0.5 m derin ve bir çapaya ≤ 3 m olmalı; yoksa kimse terfi etmez.

| Girişe uzaklık | A ortanca / %95 | B ortanca / %95 | **B5 ortanca / %95** |
|---|---|---|---|
| 1.5–3 m | 2–3 / 10–17 | 3–3 / 11–18 | 3–4 / 10–41 |
| 3–4.5 m | 6–14 / 28–44 | 7–11 / 25–46 | 6–36 / 19–64 |
| 4.5–6 m | 22–40 / 66–94 | **14–26 / 31–81** | 32–104 / 49–136 |
| 6–8 m | 31–37 / 90–148 | 21–57 / 39–139 | 26–121 / 48–146 |
| En derin çapa | — | 6.2 / 5.3 / 4.5 m | 5.3 / 6.3 / 6.4 m |

- Zincir daha derine ulaştı ama **derinde hata büyüdü**. Çapalar 3 m'ye varan sıçramalarla, labirentte duvar arkasından konuyor
  ve neredeyse hiç bırakılmıyor (koşu başına 0–1 bırakma). Az sayıda, kötü yerleşmiş, bayatlamış çapa hatayı herkese yayıyor.
- Kural kapatıldı (`EXTEND_ONLY=0`, `CHAIN_MAX=2.5`). Varsayılan yine B3 davranışı.
- Ders: zincirin **derinliği** değil **sık ve taze** olması önemli. Çapa rotasyonu (bırakma) kötü çapaları da temizliyor.

## Yayın hazırlığı: doğruluk kontrolleri (`10_uwb/central_50_simclock`)

- **Test makinesi:** Intel Core i7-12650H (10 çekirdek / 16 iş parçacığı), Windows 11 + WSL2 Ubuntu 22.04 (çekirdek 6.18), WSL'e ayrılan bellek 7.8 GB.
  Bütün süreler simülasyon saniyesidir. RTF her koşunun `resources.txt` dosyasında.
- **Saat:** `mode_mux_node`, `combiner_node` ve `bio_chaos_node` `time.time()` (duvar saati) kullanıyordu ve zamanlayıcıları duvar saatindeydi.
  RTF < 1 olduğunda refleks süreleri, kaos örnekleme aralığı ve zaman aşımları simülasyona göre kısalıyordu (50 böcekte RTF 0.27, yani 3.7 kat).
  Artık hepsi simülasyon saatinde (`sim_clock.py`, `use_sim_time`). `BEHAVIOR_SIM_TIME=0` ile eski davranış geri alınabilir.
  Önceki koşuların RTF'si: 1 / 5 böcek 0.96; 10 böcek 0.56; 20 / 35 böcek SLAM 0.88 / 0.65; arena_low 5 böcek 0.97; büyük mağara 0.79–0.95.
- **50 böcek yeniden ölçüldü** (sim saati, deponun temiz bir kopyasından, 120 sn): kapsama %99.4, IoU 0.87, duvar IoU 0.864, yanlış boş %2.12
  (1 hücre tolerans %0.08), konum ortancası 0.048 m (%95 0.173 m), yön 3.7°, RTF 0.61–0.62, merkez düğüm tek çekirdeğin ~%90'ı, en yüksek bellek 4.5 GB.
  Böcek başına gerçek yol ortancası 9.5 m. Önceki duvar saatli koşu (`central_50c`, RTF 0.27): %98.0 / 0.852 / 0.737 / %4.73.
- **Çapa kayması** (`tools/diag_anchor_drift.py`; bigcave_B3, B_s2, B_s3, cave_B4). REMOTE modda komut yokken `combiner_node` kaos
  titremesini eklemeye devam ediyor. ~30 sn'lik çapa dönemlerinde gerçek net kayma ortancası 3.9–6.4 cm (en fazla 35 cm), toplam yol ~0.55 m.
  Tahminin net kayması 9.2–12.6 cm: ZUPT konumu dondurmuyor, tahmin gerçekten fazla oynuyor. Dönem başı → sonu hata ortancası yaklaşık aynı;
  dönemlerin %25–42'sinde 2 cm'den fazla büyüyor. ZUPT gerçek kaymayı sistematik olarak maskelemiyor.
- **Yinelenen dosyalar kaldırıldı:** `arena_low.spawn` (arena.spawn ile birebir aynıydı) ve `arena_cave.world` / `arena_cave_gt.*`
  (arena dosyalarına sembolik bağlantıydı). `start_sim.sh` artık `SPAWN=` ile başlangıç dosyası alıyor, `arena_*` dünyaları için `arena.spawn`
  kullanıyor. Mağara senaryosu: `WORLD=worlds/arena.world SPAWN=worlds/arena_cave.spawn ARENA=arena`.
- **Yollar:** betikler `BIYOBOT_WS` değişkenini kullanıyor (`env.sh` kendi klasörüne ayarlar; varsayılan `~/biyobot_ws`).
  URDF'deki gövde modeli yolu `__WS__` yer tutucusuyla üretiliyor.
- **Hızlı başlangıç** deponun temiz bir kopyasında (`/tmp`) denendi: 5 böcek açıldı, veri 0.9 sn'de akmaya başladı, `ros2s` 75 topic gördü,
  mod geçişi çalıştı, durdurma çalıştı.
- **Kahraman görseli** (`tools/make_lidar_shot.sh`): Gazebo kamera sensörüyle render. Gazebo'nun kendi ışın görselleştirmesi yalnız GUI'de
  çizildiği için ışınlar, `central_low5b` koşusundaki gerçek bir taramadan (t = 30.9 sn, 90/90 ışın çarpıyor; 3.2 m içinde başka böcek yok)
  ve o anki gerçek konumdan ince çizgiler olarak sahneye eklendi. WSL'in d3d12 sürücüsü ekransız render'da gürültü ürettiği için yazılım render kullanıldı.

## Mimari (siborg katmanları)

```
bio_chaos_node ──/bio_noise──┐
                             ├─ combiner_node (+ kaçış refleksi, HER ZAMAN) ──/cmd_vel──> Gazebo
mode_mux_node ──/control_cmd─┘
   ├─ AUTONOMOUS: LiDAR'a tepki veren reaktif kaşif (plan/hedef yok)
   └─ REMOTE: /remote_cmd aynen iletilir (komut gelmezse durur, titreme sürer)
```
