import math
import time

import rclpy
from rclpy.node import Node
from sartek_msgs.msg import GcsCommand


class TestYKI(Node):
    def __init__(self):
        super().__init__('test_yki')

        # Çalıştırma modu parametresi: 'hibrit' (varsayılan), 'toplu' veya 'parcali'
        self.declare_parameter('mod', 'hibrit')
        self.mod = self.get_parameter('mod').get_parameter_value().string_value

        # Otopilot düğümünün dinlediği kanal
        self.pub = self.create_publisher(GcsCommand, 'gorev/gcs_command', 10)

        # Yunuseli Home GPS referansı (README.md)
        home_lat = 40.233243
        home_lon = 29.005583

        # Sabit kanatlı uçağın rahat dönebileceği, farklı irtifalarda 6 hedef (Doğu X, Kuzey Y, İrtifa Z)
        enu_hedefler = [
            (250.0,  100.0, 55.0),  # WP1: 55m
            (450.0,  300.0, 75.0),  # WP2: 75m
            (150.0,  450.0, 95.0),  # WP3: 95m
            (-200.0, 350.0, 70.0),  # WP4: 70m
            (-300.0,  50.0, 85.0),  # WP5: 85m
            (-50.0, -150.0, 60.0),  # WP6: 60m
        ]

        # Metre cinsinden hedefleri gerçek GPS enlem/boylam listesine çevir
        self.gps_hedefler = [
            self.enu_to_gps(home_lat, home_lon, x, y, z) for x, y, z in enu_hedefler
        ]

        self.msg_id = 0
        self.adim = 0

        # Gönderim planını seçilen moda göre paketlere ayır
        if self.mod == 'toplu':
            # 6 noktanın tamamını tek pakette gönder
            self.paketler = [self.gps_hedefler]
        elif self.mod == 'parcali':
            # 6 noktayı tek tek gönder
            self.paketler = [[wp] for wp in self.gps_hedefler]
        else:
            # Hibrit (Varsayılan): İlk 3 nokta TOPLU, sonraki 3 nokta PARÇA PARÇA
            self.paketler = [
                self.gps_hedefler[0:3],
                [self.gps_hedefler[3]],
                [self.gps_hedefler[4]],
                [self.gps_hedefler[5]],
            ]

        # İlk paket için 2 sn, sonraki parçalı paketler için 8 sn bekle
        self.timer = self.create_timer(2.0, self.paket_gonder)
        self.get_logger().info(
            f'Test YKI hazir! Secili mod: "{self.mod}" | Toplam paket sayisi: {len(self.paketler)}'
        )

    @staticmethod
    def enu_to_gps(home_lat: float, home_lon: float, x_dogu: float, y_kuzey: float, z_irtifa: float):
        dunya_yaricapi = 6378137.0
        lat = home_lat + math.degrees(y_kuzey / dunya_yaricapi)
        lon = home_lon + math.degrees(x_dogu / (dunya_yaricapi * math.cos(math.radians(home_lat))))
        return (lat, lon, z_irtifa)

    def paket_gonder(self):
        if self.adim >= len(self.paketler):
            self.get_logger().info('Tum waypoint paketleri otopilota gonderildi. Test YKI gorevini bitirdi.')
            self.timer.cancel()
            return

        paket = self.paketler[self.adim]
        self.msg_id += 1

        msg = GcsCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.msg_id = self.msg_id
        msg.timestamp = time.time()
        msg.command = 'ROUTE'
        msg.target_mission = 'PATROL'
        msg.route_latitudes = [p[0] for p in paket]
        msg.route_longitudes = [p[1] for p in paket]
        msg.route_altitudes = [p[2] for p in paket]

        self.pub.publish(msg)
        tip = 'TOPLU' if len(paket) > 1 else 'PARCA'
        irtifalar = [f'{p[2]:.0f}m' for p in paket]
        self.get_logger().info(
            f'[{tip} GONDERILDI] Paket #{self.msg_id} -> {len(paket)} nokta | Irtifalar: {irtifalar}'
        )

        self.adim += 1

        # İlk paketten sonra parçalı paketler arasında 8 saniye bekle
        if self.adim == 1 and len(self.paketler) > 1:
            self.timer.cancel()
            self.timer = self.create_timer(8.0, self.paket_gonder)


def main(args=None):
    rclpy.init(args=args)
    node = TestYKI()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()