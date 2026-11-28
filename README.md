# SARTEK Savaşan İHA — Otopilot Waypoint Takibi ve RTL (`sartek_otopilot_gorev`)

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![PX4 SITL](https://img.shields.io/badge/PX4-SITL-1E90FF)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-FF6F00)
![Python 3](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)

**SARTEK Savaşan İHA — Aviyonik / Otopilot & Güdüm (Faz 2 — AV-09)** görevi kapsamında geliştirilmiş, sabit kanatlı İHA için ROS 2 Humble Python otopilot ve test YKİ paketidir.

---

## 1. Sistem Mimarisi ve Durum Makinesi

Otopilot düğümü (`otopilot_gorev`), PX4 alt seviye mesajlarından tamamen izole şekilde yalnızca `sartek_msgs` ve `sartek_px4_bridge` üzerinden haberleşir. Uçuş akışı 5 aşamalı bir durum makinesiyle (5 Hz kontrol döngüsü) yönetilir:

~~~mermaid
stateDiagram-v2
    [*] --> KALKIS_BEKLENIYOR
    KALKIS_BEKLENIYOR --> WAYPOINT_BEKLENIYOR : Armed + Irtifa >= 15m + Hold (AUTO.LOITER)
    WAYPOINT_BEKLENIYOR --> OFFBOARD_GECIS : GcsCommand ile ilk waypoint geldi
    OFFBOARD_GECIS --> GOREV_UCUSU : 5 dongu GOTO akisi + OFFBOARD onaylandi
    GOREV_UCUSU --> GOREV_UCUSU : Hedefe ulasildi (<=35m yatay, <=15m irtifa) -> siradaki WP
    GOREV_UCUSU --> RTL_DONUS : Kuyruk bosaldi (tum WP'ler tamamlandi)
    RTL_DONUS --> [*] : AUTO.RTL aktif -> QGC Home ustunde guvenli loiter
~~~

### Paket İçeriği
- **`otopilot_gorev.py`:** Ana otopilot düğümü. Dinamik `deque` kuyruğu sayesinde toplu veya uçuş ortasında parça parça gelen GPS hedeflerini Local ENU koordinatlarına dönüştürür, `OFFBOARD` geçişini yönetir, varışlarda zaman damgalı log tutar ve görev sonunda `RTL` başlatır.
- **`test_yki.py`:** Yer Kontrol İstasyonu simülatörü (mock düğüm). `hibrit` (3 toplu + 3 parçalı), `toplu` (6 nokta tek paket) ve `parcali` (6 nokta 8 sn arayla tek tek) modlarıyla farklı irtifalardaki (`55m–95m`) 6 hedefi yayınlar.

---

## 2. Arayüz Sözleşmesi Uyumu (`INTERFACE_CONTRACT.md`)

- `px4_msgs`, `/fmu/*` veya `/mavros/*` doğrudan kullanılmaz.
- Çoklu İHA namespace uyumu için kaynak kodda tüm topic isimleri başında `/` olmadan göreceli tanımlanmıştır:

| Topic Adı (Göreceli) | Mesaj Tipi | Yön (`otopilot_gorev`) | Amaç |
|---|---|---|---|
| `gorev/telemetry_status` | `sartek_msgs/msg/TelemetryStatus` | Abone (Sub) | ENU konum, irtifa ve PX4 Home koordinatları |
| `gorev/system_health` | `sartek_msgs/msg/SystemHealth` | Abone (Sub) | `is_armed` ve anlık `flight_mode` bilgisi |
| `gorev/gcs_command` | `sartek_msgs/msg/GcsCommand` | Abone (Sub) | `test_yki` üzerinden gelen rota paketleri |
| `gorev/mission_command` | `sartek_msgs/msg/MissionCommand` | Yayıncı (Pub) | `GOTO` hedefi ve seyir hızı emirleri |
| `gorev/vehicle_command` | `std_msgs/msg/String` | Yayıncı (Pub) | `OFFBOARD` ve `RTL` mod geçiş komutları |

---

## 3. Kurulum ve Çalıştırma Rehberi (Tutorial)

### Ön Gereksinimler
- Ubuntu 22.04 LTS, ROS 2 Humble (`rmw_cyclonedds_cpp`), Gazebo Harmonic, PX4 SITL, QGroundControl ve kurulu `sartek_siha_ws`.

### Adım 1 — Paketi Klonlama ve Derleme
~~~bash
cd ~/sartek_siha_ws/src
git clone https://github.com/talhaF2F/sartek_otopilot_gorev.git
cd ~/sartek_siha_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select sartek_otopilot_gorev
source ~/sartek_siha_ws/install/setup.bash
~~~

### Adım 2 — 4 Terminalde Simülasyon Başlatma Sırası
*(Her yeni terminalde önce `source /opt/ros/humble/setup.bash && source ~/sartek_siha_ws/install/setup.bash` çalıştırın.)*

1. **Terminal 1 (Gazebo + PX4 SITL + MicroXRCEAgent):**
~~~bash
ros2 launch sartek_sim sim.launch.py
~~~
2. **Terminal 2 (PX4 Köprüsü — 10 sn sonra):**
~~~bash
ros2 launch sartek_px4_bridge px4_bridge.launch.py
~~~
3. **Terminal 3 (Otopilot Düğümü):**
~~~bash
ros2 run sartek_otopilot_gorev otopilot_gorev
~~~
4. **Terminal 4 (QGroundControl):**
~~~bash
qgroundcontrol &
~~~

### Adım 3 — QGroundControl Sabit Kanat Kalkışı
1. **Plan** sekmesinden **Takeoff** seçin, yeşil `T` noktasını pist boyunca 250–300 m ileri sürükleyip sağ kartta **Done** butonuna basın.
2. **Upload** butonuna tıklayın. *(Eğer `Landing waypoint/pattern required` uyarısı çıkarsa: Q logosu → Vehicle Setup → Parameters → `MIS_TKO_LAND_REQ` değerini `0` yapıp kaydedin ve tekrar Upload edin.)*
3. **Fly** sekmesine geçip **Action / Start Mission** ile uçağı kaldırın. Uçak 50 m'ye çıkıp `Hold` moduna geçtiğinde Terminal 3'te `Waypoint bekleniyor...` mesajı görünür.

### Adım 4 — Test YKİ ile Waypoint Gönderimi (Terminal 4)
~~~bash
# Hibrit mod (3 toplu + 3 parça parça - varsayılan)
ros2 run sartek_otopilot_gorev test_yki

# Sadece toplu mod (6 nokta tek pakette)
ros2 run sartek_otopilot_gorev test_yki --ros-args -p mod:=toplu

# Sadece parçalı mod (6 nokta 8 sn arayla tek tek)
ros2 run sartek_otopilot_gorev test_yki --ros-args -p mod:=parcali
~~~

---

## 4. Temel Uçuş Parametreleri ve Test Özeti

| Parametre (`otopilot_gorev.py`) | Varsayılan | Açıklama |
|---|---|---|
| `seyir_hizi` | `18.0 m/s` | Sabit kanat hedef hava hızı |
| `yatay_kabul_yaricapi` | `35.0 m` | Waypoint varış kabul yarıçapı (dönüş yarıçapına uyumlu) |
| `irtifa_kabul_farki` | `15.0 m` | Hedef irtifa toleransı |
| `min_kalkis_irtifasi` | `15.0 m` | Kalkış tamamlanma güvenlik eşiği |

**Doğrulama Sonucu (Yunuseli Gazebo SITL — `advanced_plane_cam`):**
- Hibrit (`3 toplu + 3 parça`) ve Toplu (`6 tek paket`) modlarda 6 farklı irtifadaki (`55m, 75m, 95m, 70m, 85m, 60m`) hedefe kesintisiz otonom uçuş doğrulandı (örnek tam rota süresi: ~112 sn, final `WP6` irtifası: `62.1m / 60.0m`, ardından otomatik `AUTO.RTL` ile Home konumunda güvenli loiter).

### Temiz Kapatma
~~~bash
pkill -9 -x px4 2>/dev/null || true
pkill -9 -x MicroXRCEAgent 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
~~~
