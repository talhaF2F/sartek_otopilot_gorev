# SARTEK Savaşan İHA — Otopilot Waypoint Takibi ve RTL Görevi (`sartek_otopilot_gorev`)

Bu paket, **SARTEK Savaşan İHA — Aviyonik / Otopilot & Güdüm (Faz 2: AV-09)** görevi kapsamında geliştirilmiş ROS 2 Humble Python paketidir.

## Görev Özeti
- Sabit kanatlı İHA'nın QGroundControl (QGC) üzerinden otonom kalkış yapıp `Hold` (`AUTO.LOITER`) moduna geçmesini bekler.
- Test YKİ düğümünden (`test_yki`) `gorev/gcs_command` (`GcsCommand`) üzerinden **toplu**, **parça parça** veya **hibrit (3 toplu + 3 parçalı)** gönderilen farklı irtifalardaki 6 GPS waypoint noktasını dinamik kuyruğa (`deque`) alır.
- PX4 güvenlik kuralı gereği önce `GOTO` setpoint akışı başlatır, ardından uçağı otomatik olarak `OFFBOARD` moduna geçirir.
- Her waypoint noktasına ulaşıldığında saat damgalı (`[HH:MM:SS]`), süre, hedef/anlık irtifa ve yatay hata logu tutar.
- Tüm noktalar tamamlandığında `RTL` komutu göndererek uçağı QGC Home konumuna döndürür.

## Arayüz ve Sözleşme Uyumu (`INTERFACE_CONTRACT.md` — 281126)
- `px4_msgs` veya `/fmu/*` doğrudan kullanılmaz; tüm iletişim `sartek_msgs` ve `sartek_px4_bridge` üzerinden yapılır.
- Çoklu İHA namespace uyumu için kaynak kodda tüm topic isimleri başında `/` olmadan göreceli (`gorev/telemetry_status`, `gorev/system_health`, `gorev/gcs_command`, `gorev/mission_command`, `gorev/vehicle_command`) tanımlanmıştır.

## Kurulum ve Çalıştırma (`sartek_siha_ws` içinde)

1. Paketi `sartek_siha_ws/src/` içine klonlayın ve derleyin:
~~~bash
cd ~/sartek_siha_ws/src
git clone https://github.com/talhaF2F/sartek_otopilot_gorev.git
cd ~/sartek_siha_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select sartek_otopilot_gorev
source ~/sartek_siha_ws/install/setup.bash
~~~

2. Simülasyon ve köprüyü başlatın (ayrı terminallerde):
~~~bash
ros2 launch sartek_sim sim.launch.py
ros2 launch sartek_px4_bridge px4_bridge.launch.py
~~~

3. Otopilot düğümünü başlatın ve QGC üzerinden sabit kanat kalkışı (`Takeoff`) verin:
~~~bash
ros2 run sartek_otopilot_gorev otopilot_gorev
~~~

4. Uçak kalkışı tamamlayıp `Hold` moduna geçince Test YKİ düğümü ile waypoint gönderin:
~~~bash
# Hibrit mod (3 toplu + 3 parça parça - varsayılan)
ros2 run sartek_otopilot_gorev test_yki

# Sadece toplu mod (6 nokta tek pakette)
ros2 run sartek_otopilot_gorev test_yki --ros-args -p mod:=toplu

# Sadece parçalı mod (6 nokta 8 sn arayla tek tek)
ros2 run sartek_otopilot_gorev test_yki --ros-args -p mod:=parcali
~~~
