# RoachMesh — Enkazda Haritalama için Siborg Hamamböceği Sürüsü (Simülasyon)

Böcek boyutunda, ucuz robotlardan oluşan bir sürünün çökmüş ve dar alanların haritasını birlikte çıkarması fikrinin ROS 2 / Gazebo simülasyonu.

<p align="center">
  <img src="docs/images/lidar_bug.png" width="90%"><br>
  <em>Gazebo simülasyonu: böceğin 3 m menzilli, 180° LiDAR ışınları (görselleştirme).</em>
</p>

## Hikâye

Depremden sonra kazazedeler, insanların ve sıradan robotların giremeyeceği kadar dar boşluklarda kalabilir.
Hamamböcekleri tam da bu tür yerlerde dolaşabilen canlılardır.

Bu fikir yeni değil. Bilim insanları gerçek hamamböceklerini sırtlarına küçük elektronik devreler takarak
yönlendirilebilir **siborg böceklere** dönüştürüyor:

- **NTU Singapur** (Hirotaka Sato ve ekibi), siborg hamamböceklerini deprem sonrası arama-kurtarma için geliştiriyor
  ([2021](https://www.ntu.edu.sg/mae/news-events/news/detail/mae-researchers-turn-cockroaches-into-life-saving-cyborg-insects-for-disaster-sites-search-and-rescue-missions),
  [2022](https://www.ntu.edu.sg/research/research-at-ntu/detail/researchers-turn-cockroaches-into-cyborg-insects-for-search-and-rescue-efforts)).
  Singapur ve Japonya'dan araştırmacılar bu böceklerin **sürü halinde** kontrolü üzerine de çalışıyor
  ([NTU](https://ntu.edu.sg/docs/default-source/corporate-ntu/hub-news/singapore-and-japan-scientists-develop-technology-to-control-cyborg-insect-swarms.pdf)).
- **RIKEN** (Japonya), güneş pilli ve telsizli esnek bir sırt çantası taşıyan siborg hamamböceği geliştirdi
  ([2022](https://www.riken.jp/en/news_pubs/research_news/pr/2022/20220905_2/index.html)).

Bu çalışmalar böceği yönlendirmeyi çözüyor. Benim merak ettiğim soru bir sonraki adımdı:
**Onlarca böcek enkaza girince, kurtarma ekibine birlikte nasıl bir harita çıkarırlar?**

RoachMesh bu sorunun simülasyonudur. Yukarıdaki araştırmalardan ilham alır, ama onlarla bağlantılı değildir
ve yaptıklarını yeniden üretmez. Gerçek böcek, gerçek donanım ve kazazede tespiti **yoktur** (bkz. [Sınırlar](#sınırlar)).

Siborg böcek sürüleriyle haritalama daha önce NC State Üniversitesi'nde topolojik yöntemlerle çalışıldı (https://ece.ncsu.edu/2013/software-uses-cyborg-swarm-to-map-unknown-environs). RoachMesh metrik harita, UWB konumlandırma ve bant genişliği sınırlı mesh haberleşme tarafına odaklanıyor.

## Üç temel ilke

1. **Tek pahalı sensör yerine çok sayıda ucuz sensör.** Her böcekte kısa menzilli bir LiDAR (3 m, 180°, 90 ışın) var. Menzil bilerek kısa tutuldu, çünkü böcek ağır yük taşıyamaz.
2. **Böcek bir yapay zekâ değildir.** Rastgele titreme ("biyolojik kaos") her zaman açık. Üstünde, sırttaki çip gibi ince bir kontrol katmanı iki mod arasında geçiş yapar: basit engelden kaçınma (otonom) ve uzaktan kumanda. Plan ve hedef yok.
3. **Böcekler sadece veri yollar.** Harita birleştirme ve konum hesabı enkazın dışındaki merkez bilgisayarda yapılır.

## Ne yapıyor?

- **Ortak harita:** Bütün böceklerin taramaları tek bir haritada birleşir. Her böcekte ayrı harita çıkarmak gerekmez.
- **Konum bulma:** Tekerlek sayacı, ucuz bir jiroskop ve UWB mesafe ölçümü birleştirilir.
- **"Buradan geçti" bilgisi:** Böceğin yürüdüğü yerler boş alan sayılır.
- **"Burada takıldı" bilgisi:** LiDAR'ın göremediği 3 cm'lik moloz, böcek takılınca haritaya işlenir.
- **Çapa böcekler:** Derin mağarada merkez bazı böcekleri durdurup konum referansı yapar, sürü ilerledikçe bunları değiştirir.
- **Telsiz ağı:** Duvarlar, paket kaybı ve böcekten böceğe aktarım simüle edilir.

## Sonuçlar

Hepsi simülasyondan. Süreler simülasyon saniyesidir. Ayrıntılar: [docs/deney_gunlugu.md](docs/deney_gunlugu.md).

| Soru | Cevap | Koşu |
|---|---|---|
| Böcek sayısı artınca harita hızlanıyor mu? | Evet. 60 sn'de alanın 1 böcekle %23'ü, 5 böcekle %49'u, 10 böcekle %83'ü haritalandı | 1 |
| 50 böcekle ne oluyor? | 120 sn'de kapsama **%99,4**, ortanca konum hatası **4,8 cm** | 1 |
| Ortak harita mı, her böcekte ayrı harita mı? | Ortak harita daha iyi: kapsama %55 → %85. 50 böcekle çalışabilen tek yöntem de bu | 1 |
| Jiroskop işe yarıyor mu? | Evet. Molozda tekerlekler kayıyor, sayaç yolu 2 kata kadar fazla sayıyor; jiroskopla yön hatası 45° → 4° | 1 |
| Çapa böcekler yardım ediyor mu? | Girişten 4,5–6 m derinde hata ortancası 22–40 cm → 14–26 cm. Daha derinde kazanç tutarsız | 3 |
| Telsiz ağı sorun çıkarıyor mu? | Bağlantı ~%99 sürdü; asıl sınır veri miktarı. Ham jiroskop verisi yollamak mesajların %27'sini kaybettirdi, jiroskobu böcekte toplayıp yollamak sorunu çözdü | 1 |

> Test makinesi: Intel Core i7-12650H dizüstü, Windows 11 + WSL2 (7,8 GB bellek). 50 böcekte simülasyon gerçek zamanın yaklaşık %62'si hızında çalıştı.

### Gerçek donanım için çıkan dersler

1. Molozda yalnızca tekerlek sayacı yetmez; ucuz bir jiroskop gerekir.
2. Böcekler ham ölçüm değil, **birikmiş durumu** göndermeli. Böylece kaybolan paket bilgi kaybettirmez.
3. Tek merkezi harita, her robotta ayrı harita çıkarmaktan hem daha doğru hem çok daha ucuz.
4. Çapa seçerken tutarlılık kontrolü şart.
5. En öndeki böcek çapa yapılmamalı; durunca dar tüneli tıkar.

## Görseller

| | |
|---|---|
| <img src="docs/images/central_50_bugs.png"> 50 böcek: ortak harita (sol), gerçek arena (sağ) | <img src="docs/images/coverage_vs_n.png"> Böcek sayısına göre kapsama |
| <img src="docs/images/bigcave_swarm.png"> Büyük mağarada 20 böcek | <img src="docs/images/bigcave_bug.png"> Mağarada tek böceğin taraması |
| <img src="docs/images/contact_layer.png"> LiDAR'ın göremediği 3 cm molozun bulunması | <img src="docs/images/timelapse_10_bugs.gif"> 10 böceğin haritalama animasyonu |

## Nasıl çalışıyor?

```mermaid
flowchart LR
  subgraph BUG["Her böcek (x N)"]
    BC[Rastgele titreme, hep açık] --> CB[Birleştirici + kaçış refleksi]
    MM[Mod seçici: OTONOM / KUMANDA] --> CB
    CB --> GZ[(Gazebo)]
    GZ --> S[LiDAR · tekerlek · jiroskop · çarpma]
  end
  S --> C[Merkez bilgisayar: konum tahmini · ortak harita · çapa yönetimi]
  U[UWB simülatörü] --> C
  M[Telsiz ağı simülatörü] -.-> C
  C -- mod komutları --> MM
```

Gazebo'nun gerçek konum bilgisi **yalnızca** sensör simülatörlerinde ve sonuçları ölçen betiklerde kullanılır. Merkez bilgisayar onu hiç görmez.

## Çalıştırma

Gereksinimler: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, `slam_toolbox`, `nav2_map_server`, Python `numpy`, `scipy`, `matplotlib`, `pillow`.

```bash
git clone https://github.com/aliihsan1913/roachmesh.git
cd roachmesh
chmod +x *.sh tools/*.sh tools/ros2s tests/*.sh
source env.sh

./start_sim.sh 5                   # arenada 5 böcek
./status_sim.sh                    # konumlar ve süreçler
./mode.sh biyobot_1 remote         # bir böceği kumandaya al
./drive.sh biyobot_1               # klavyeyle sür
./stop_sim.sh
```

Deneyler (sonuçlar `evidence/` klasörüne yazılır):

```bash
tests/run_central_50.sh 120 50     # 50 böcek, ortak harita
tests/run_bigcave.sh 600 20        # büyük mağara, çapa karşılaştırması
tests/run_bigcave_mesh.sh 600 20   # + telsiz ağı
```

> **Not:** Simülasyon FastDDS keşif sunucusu kullanır. Konuları görmek için `ros2 topic list` yerine `ros2s topic list` yazın.

## Depo yapısı

```
nodes/    böcek davranışları, merkez haritacı, UWB ve telsiz simülatörleri
tools/    dünya üreteçleri, konum tahmin kütüphanesi, değerlendirme araçları
tests/    deney betikleri (her biri bir sonucu yeniden üretir)
worlds/   arena, alçak molozlu arena, büyük mağara
model/    böcek tanımı ve gövde modeli
docs/     deney günlüğü, görseller
```

## Sınırlar

- **Yalnızca simülasyon.** Gerçek böcek, donanım ya da kazazede tespiti yok. Sürü harita çıkarır ama "burada biri var" demez.
- Simülasyondaki "hamamböceği" küçük tekerlekli bir robottur. Gerçek böceğin yönlendirilmesi (sinir veya anten uyarımı) modellenmedi; yalnızca davranış katmanı var.
- UWB, telsiz ve jiroskop gürültüsü makul varsayımlardır, gerçek parçalarla **kalibre edilmedi**.
- **Çoğu sonuç tek koşu.** Sadece çapa karşılaştırması 3 kez tekrarlandı ve koşudan koşuya büyük oynama gösterdi. Sayılar yol göstericidir, kesin değildir.
- 50 böcek dışındaki koşularda davranış zamanlayıcıları gerçek saatle çalıştı; yavaş koşularda böcek refleksleri hedeflenenden hızlıydı (ayrıntı: deney günlüğü).

## Sırada ne var?

- Her sonuç için tekrar koşuları.
- Gürültü modellerinin gerçek donanımla kalibrasyonu.

## Lisans

Kod ve belgeler: [MIT](LICENSE).

Hamamböceği gövde modeli üçüncü taraf eserdir ve MIT kapsamında değildir:
**Pobaby**'nin ["cockroach"](https://www.thingiverse.com/thing:6021191) modeli, [CC BY](https://creativecommons.org/licenses/by/4.0/deed.tr) lisanslıdır. Dosya değiştirilmeden eklenmiştir ([atıf](model/ATTRIBUTION.md)).
