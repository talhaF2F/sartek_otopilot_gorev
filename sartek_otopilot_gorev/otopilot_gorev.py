import math
import time
from collections import deque
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sartek_msgs.msg import GcsCommand, MissionCommand, SystemHealth, TelemetryStatus


class OtopilotGorev(Node):
    def __init__(self):
        super().__init__('otopilot_gorev')

        # --- 1. UÇUŞ AYARLARI (Sabit kanatlı İHA için güvenli değerler) ---
        self.seyir_hizi = 18.0            # Uçağın hedefe giderken kullanacağı hız (m/s)
        self.yatay_kabul_yaricapi = 35.0  # Hedefe yatayda 35m yaklaşınca "ulaşıldı" say
        self.irtifa_kabul_farki = 15.0    # Hedef irtifaya 15m yaklaşınca "ulaşıldı" say
        self.min_kalkis_irtifasi = 15.0   # QGC kalkışının tamamlandığını anlamak için en az irtifa

        # --- 2. HAFIZA (DURUM MAKİNESİ DEĞİŞKENLERİ) ---
        # Durum sırası: KALKIS_BEKLENIYOR -> WAYPOINT_BEKLENIYOR -> OFFBOARD_GECIS -> GOREV_UCUSU -> RTL_DONUS
        self.durum = 'KALKIS_BEKLENIYOR'
        self.kuyruk = deque()       # Gelecek waypoint'lerin sıraya dizileceği liste
        self.aktif_wp = None        # Şu an gidilen hedef: (wp_no, lat, lon, alt)
        self.toplam_wp_sayisi = 0   # Kaçıncı waypoint olduğunu numaralandırmak için sayaç

        # Uçaktan gelen en güncel verileri saklayacağımız kutular
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.altitude = 0.0
        self.is_armed = False
        self.flight_mode = 'BILINMIYOR'
        self.telemetri_geldi = False

        # Yunuseli varsayılan Home GPS (PX4 home_set=True olunca otomatik güncellenir)
        self.home_lat = 40.233243
        self.home_lon = 29.005583
        self.home_kilitlendi = False

        # Zamanlayıcı yardımcıları
        self.gorev_baslangic_zamani = None
        self.offboard_istek_zamani = 0.0
        self.son_bilgi_log_zamani = 0.0
        self.offboard_hazirlik_sayaci = 0

        # --- 3. TELSİZ DİNLEYİCİLERİ (SUBSCRIBERS) ---
        # Uçağın anlık konumu ve irtifası
        self.create_subscription(TelemetryStatus, 'gorev/telemetry_status', self.telemetri_cb, 10)
        # Uçağın Armed durumu ve uçuş modu (AUTO.LOITER, OFFBOARD, AUTO.RTL)
        self.create_subscription(SystemHealth, 'gorev/system_health', self.saglik_cb, 10)
        # Test Yer İstasyonundan (test_yki) gelen waypoint paketleri
        self.create_subscription(GcsCommand, 'gorev/gcs_command', self.yki_cb, 10)

        # --- 4. TELSİZ YAYINCILARI (PUBLISHERS) ---
        # Köprüye hedef nokta (GOTO) göndereceğimiz kanal
        self.mission_pub = self.create_publisher(MissionCommand, 'gorev/mission_command', 10)
        # Köprüye mod değiştirme (OFFBOARD / RTL) göndereceğimiz kanal
        self.cmd_pub = self.create_publisher(String, 'gorev/vehicle_command', 10)

        # --- 5. ANA KARAR DÖNGÜSÜ ---
        # Saniyede 5 kez (her 0.2 saniyede bir) kontrol_dongusu fonksiyonunu çalıştır
        self.create_timer(0.2, self.kontrol_dongusu)
        self.get_logger().info(
            'Otopilot Gorev Dugumu baslatildi! QGC uzerinden kalkis (Takeoff) bekleniyor...'
        )

    # ---------------- TELSİZDEN VERİ GELDİKÇE ÇALIŞAN FONKSİYONLAR ----------------

    def telemetri_cb(self, msg: TelemetryStatus):
        """Uçağın anlık ENU konumunu ve Home GPS bilgisini günceller."""
        self.pos_x = float(msg.pos_x)
        self.pos_y = float(msg.pos_y)
        self.pos_z = float(msg.pos_z)
        self.altitude = float(msg.altitude)
        self.telemetri_geldi = True

        # PX4 kalkışta Home konumunu kilitlediğinde gerçek GPS referansını kaydet
        if msg.home_set and msg.home_latitude != 0.0 and msg.home_longitude != 0.0:
            self.home_lat = float(msg.home_latitude)
            self.home_lon = float(msg.home_longitude)
            self.home_kilitlendi = True

    def saglik_cb(self, msg: SystemHealth):
        """Uçağın motor kilidi (is_armed) ve uçuş modunu günceller."""
        self.is_armed = bool(msg.is_armed)
        self.flight_mode = str(msg.flight_mode)

    def yki_cb(self, msg: GcsCommand):
        """Test YKİ'den toplu veya parça parça gelen GPS waypoint'lerini kuyruğa ekler."""
        gelen_adet = min(len(msg.route_latitudes), len(msg.route_longitudes), len(msg.route_altitudes))
        if gelen_adet == 0:
            return

        tip = 'TOPLU' if gelen_adet > 1 else 'PARCA'
        for i in range(gelen_adet):
            self.toplam_wp_sayisi += 1
            lat = float(msg.route_latitudes[i])
            lon = float(msg.route_longitudes[i])
            alt = float(msg.route_altitudes[i])
            self.kuyruk.append((self.toplam_wp_sayisi, lat, lon, alt))

        self.get_logger().info(
            f'[{tip} PAKET] {gelen_adet} yeni waypoint kuyruga eklendi. '
            f'Bekleyen toplam hedef: {len(self.kuyruk)}'
        )

    # ---------------- YARDIMCI HESAPLAMA VE KOMUT FONKSİYONLARI ----------------

    def gps_to_enu(self, lat: float, lon: float, alt: float):
        """GPS (enlem, boylam, irtifa) -> Home referanslı Local ENU (Doğu X, Kuzey Y, Yukarı Z)."""
        dunya_yaricapi = 6378137.0
        d_lat_rad = math.radians(lat - self.home_lat)
        d_lon_rad = math.radians(lon - self.home_lon)
        x_dogu = d_lon_rad * dunya_yaricapi * math.cos(math.radians(self.home_lat))
        y_kuzey = d_lat_rad * dunya_yaricapi
        z_yukari = float(alt)
        return float(x_dogu), float(y_kuzey), float(z_yukari)

    def goto_gonder(self, x: float, y: float, z: float, durum_adi: str):
        """sartek_px4_bridge'e ENU koordinatında GOTO (hedefe git) emri yollar."""
        emir = MissionCommand()
        emir.header.stamp = self.get_clock().now().to_msg()
        emir.command_type = 'GOTO'
        emir.target_x = float(x)
        emir.target_y = float(y)
        emir.target_z = float(z)
        emir.speed = float(self.seyir_hizi)
        emir.state_name = durum_adi
        emir.commander_id = 'otopilot_gorev'
        self.mission_pub.publish(emir)

    def mod_komutu_gonder(self, komut: str):
        """sartek_px4_bridge'e OFFBOARD veya RTL mod komutu yollar."""
        msg = String()
        msg.data = komut
        self.cmd_pub.publish(msg)
        self.get_logger().info(f'>>> PX4 Mod Komutu Gonderildi: {komut}')

    # ---------------- ANA DURUM MAKİNESİ (HER 0.2 SANİYEDE ÇALIŞIR) ----------------

    def kontrol_dongusu(self):
        simdi = time.monotonic()

        if not self.telemetri_geldi:
            if simdi - self.son_bilgi_log_zamani > 3.0:
                self.get_logger().warn('Telemetri verisi bekleniyor... (px4_bridge acik mi?)')
                self.son_bilgi_log_zamani = simdi
            return

        # 1. DURUM: QGC üzerinden otonom kalkışın tamamlanmasını bekle
        if self.durum == 'KALKIS_BEKLENIYOR':
            havada_ve_hazir = (
                self.is_armed
                and self.altitude >= self.min_kalkis_irtifasi
                and self.flight_mode in ('AUTO.LOITER', 'OFFBOARD')
            )
            if havada_ve_hazir:
                self.get_logger().info(
                    f'Kalkis tamamlandi! Mod: {self.flight_mode} | Irtifa: {self.altitude:.1f}m. '
                    'Waypoint bekleniyor...'
                )
                self.durum = 'WAYPOINT_BEKLENIYOR'
            elif simdi - self.son_bilgi_log_zamani > 3.0:
                self.get_logger().info(
                    f'[BEKLENIYOR] Armed: {self.is_armed} | Mod: {self.flight_mode} | '
                    f'Irtifa: {self.altitude:.1f}m (QGC Takeoff bekleniyor)'
                )
                self.son_bilgi_log_zamani = simdi

        # 2. DURUM: Test YKİ'den ilk waypoint gelmesini bekle
        elif self.durum == 'WAYPOINT_BEKLENIYOR':
            if self.kuyruk:
                self.aktif_wp = self.kuyruk.popleft()
                self.offboard_hazirlik_sayaci = 0
                self.durum = 'OFFBOARD_GECIS'
                self.get_logger().info(
                    f'Ilk hedef alindi (WP{self.aktif_wp[0]}). OFFBOARD moduna geciliyor...'
                )
            elif simdi - self.son_bilgi_log_zamani > 3.0:
                self.get_logger().info('Ucak havada (Hold). Test YKI dugumunden waypoint bekleniyor...')
                self.son_bilgi_log_zamani = simdi

        # 3. DURUM: PX4 kuralı gereği önce GOTO akıt, ardından OFFBOARD moduna geç
        elif self.durum == 'OFFBOARD_GECIS':
            wp_no, lat, lon, alt = self.aktif_wp
            tx, ty, tz = self.gps_to_enu(lat, lon, alt)
            self.goto_gonder(tx, ty, tz, 'OFFBOARD_GECIS')
            self.offboard_hazirlik_sayaci += 1

            if self.flight_mode == 'OFFBOARD':
                self.gorev_baslangic_zamani = simdi
                self.durum = 'GOREV_UCUSU'
                self.get_logger().info(
                    f'*** OFFBOARD AKTIF! WP{wp_no} hedefine uciliyor '
                    f'(ENU: X={tx:.1f}m, Y={ty:.1f}m, Irtifa={tz:.1f}m) ***'
                )
            # 5 döngü (1 saniye) boyunca hedef akıttıktan sonra 1.5 saniyede bir OFFBOARD iste
            elif self.offboard_hazirlik_sayaci >= 5 and (simdi - self.offboard_istek_zamani > 1.5):
                self.mod_komutu_gonder('OFFBOARD')
                self.offboard_istek_zamani = simdi

        # 4. DURUM: Aktif waypoint'e uç, ulaşınca zaman damgalı log tut ve sıradakine geç
        elif self.durum == 'GOREV_UCUSU':
            wp_no, lat, lon, alt = self.aktif_wp
            tx, ty, tz = self.gps_to_enu(lat, lon, alt)
            self.goto_gonder(tx, ty, tz, f'WP{wp_no}_TAKIP')

            # Yatay mesafe (Pisagor) ve irtifa farkını hesapla
            yatay_mesafe = math.hypot(tx - self.pos_x, ty - self.pos_y)
            irtifa_farki = abs(tz - self.pos_z)

            if simdi - self.son_bilgi_log_zamani > 2.0:
                self.get_logger().info(
                    f'[WP{wp_no}] Kalan yatay: {yatay_mesafe:.1f}m | '
                    f'Anlik irtifa: {self.pos_z:.1f}m / Hedef: {tz:.1f}m'
                )
                self.son_bilgi_log_zamani = simdi

            # Hedef küresinin içine girdik mi?
            if yatay_mesafe <= self.yatay_kabul_yaricapi and irtifa_farki <= self.irtifa_kabul_farki:
                zaman_damgasi = datetime.now().strftime('%H:%M:%S')
                gecen_sure = simdi - self.gorev_baslangic_zamani
                self.get_logger().info(
                    f'=== [{zaman_damgasi}] WP{wp_no} ULASILDI! | '
                    f'Sure: {gecen_sure:.1f}. sn | '
                    f'Anlik Irtifa: {self.pos_z:.1f}m (Hedef: {tz:.1f}m) | '
                    f'Yatay Hata: {yatay_mesafe:.1f}m ==='
                )

                # Kuyrukta başka waypoint varsa ona geç, yoksa RTL başlat
                if self.kuyruk:
                    self.aktif_wp = self.kuyruk.popleft()
                    yeni_no, y_lat, y_lon, y_alt = self.aktif_wp
                    nx, ny, nz = self.gps_to_enu(y_lat, y_lon, y_alt)
                    self.get_logger().info(
                        f'--> Siradaki hedef WP{yeni_no} '
                        f'(ENU: X={nx:.1f}m, Y={ny:.1f}m, Irtifa={nz:.1f}m)'
                    )
                else:
                    self.durum = 'RTL_DONUS'
                    self.offboard_istek_zamani = 0.0
                    self.get_logger().warn(
                        'TUM WAYPOINT NOKTALARI TAMAMLANDI! RTL komutu gonderiliyor...'
                    )

        # 5. DURUM: Tüm noktalar bitti -> RTL ile QGC Home konumuna dön
        elif self.durum == 'RTL_DONUS':
            if self.flight_mode == 'AUTO.RTL':
                if simdi - self.son_bilgi_log_zamani > 4.0:
                    home_mesafe = math.hypot(self.pos_x, self.pos_y)
                    self.get_logger().info(
                        f'[AUTO.RTL AKTIF] Home konumuna donuluyor... '
                        f'Mesafe: {home_mesafe:.1f}m | Irtifa: {self.pos_z:.1f}m'
                    )
                    self.son_bilgi_log_zamani = simdi
            elif simdi - self.offboard_istek_zamani > 1.5:
                self.mod_komutu_gonder('RTL')
                self.offboard_istek_zamani = simdi


def main(args=None):
    rclpy.init(args=args)
    node = OtopilotGorev()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()