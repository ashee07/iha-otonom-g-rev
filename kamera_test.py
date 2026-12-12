import threading                # Kamerayı ana döngüyü bloklamadan ayrı thread'de okumak için
import time                     # Bekleme ve zaman aşımı (timeout) kontrolleri için
import cv2                      # GStreamer üzerinden görüntüyü alıp ekranda göstermek için
from pymavlink import mavutil # Gimbal'i -90 derece aşağı çevirmek için MAVLink kütüphanesi

# ==============================================================================
# AYARLAR BÖLÜMÜ
# ==============================================================================
MAVLINK_PORT = 10001                              # SITL telemetri bağlantı portu
BAGLANTI_ADRESI = f"udpin:0.0.0.0:{MAVLINK_PORT}" # MAVLink dinleme adresi
KAMERA_UDP_PORT = 5600                            # Gazebo kamerasının H.264 yayın portu

GIMBAL_PITCH_ACISI = -90.0                        # Kamerayı tam yere (-90 derece) baktırma açısı
GIMBAL_ACK_TIMEOUT = 5                            # Gimbal komutunun kabul edilmesini bekleme süresi (sn)
GIMBAL_TEKRAR_ARALIGI = 1.0                       # Onay gelmezse komutu tekrar gönderme aralığı (sn)

BAGLANTI_TIMEOUT = 15                             # Drone bağlantısı bekleme süresi (sn)
KAMERA_TEST_SURESI = 25                           # Kamera penceresinin açık kalma süresi (sn)
KAMERA_THREAD_TIMEOUT = 40                        # Kamera okuma thread'i maksimum çalışma süresi (sn)
GIMBAL_BEKLEME_SURESI = 1.5                       # Gimbal motorunun dönmesi için bekleme süresi (sn)
OKUYUCU_UYKU_SURESI = 0.01                        # Kare gelmediğinde işlemciyi yormama beklemesi (sn)
CIKIS_TUSU = "q"                                  # Pencereyi erken kapatma tuşu

GSTREAMER_PIPELINE = (                            # GStreamer H.264 görüntü alma boru hattı
    f"udpsrc port={KAMERA_UDP_PORT} caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 ! "
    "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! appsink drop=1 max-buffers=1"
)

guncel_kare = None                                # Thread tarafından güncellenen son kamera karesi
kamera_calisiyor = True                           # Kamera thread'inin çalışma durumu bayrağı


def kamera_okuma_threadi():
    global guncel_kare, kamera_calisiyor
    cap = cv2.VideoCapture(GSTREAMER_PIPELINE, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print("HATA: GStreamer kamera akışı açılamadı!")
        kamera_calisiyor = False
        return

    print("Kamera akışı başarıyla açıldı!")
    baslangic = time.time()
    while kamera_calisiyor and (time.time() - baslangic < KAMERA_THREAD_TIMEOUT):
        ret, frame = cap.read()
        if ret:
            guncel_kare = frame
        else:
            time.sleep(OKUYUCU_UYKU_SURESI)

    cap.release()


def gimbal_asagi_baktir():
    print("Drone bağlantısı kuruluyor...")
    master = mavutil.mavlink_connection(BAGLANTI_ADRESI)
    if master.wait_heartbeat(timeout=BAGLANTI_TIMEOUT) is None:
        print("HATA: Drone bağlantısı zaman aşımına uğradı!")
        return False

    print("Gimbal", GIMBAL_PITCH_ACISI, "derece aşağı çevriliyor...")
    baslangic = time.time()
    son_gonderim = 0.0
    while time.time() - baslangic < GIMBAL_ACK_TIMEOUT:
        # Onay gelene kadar komutu saniyede bir tekrar gönder
        if time.time() - son_gonderim >= GIMBAL_TEKRAR_ARALIGI:
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
                0,
                GIMBAL_PITCH_ACISI, 0, 0,   # pitch, roll, yaw (derece)
                0, 0, 0,
                mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
            )
            son_gonderim = time.time()

        # Otopilotun cevabını (COMMAND_ACK) oku
        msg = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if msg and msg.command == mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL:
            if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                time.sleep(GIMBAL_BEKLEME_SURESI)  # Gimbal'in dönmesini bekle
                print("Gimbal komutu kabul edildi.")
                return True
            print("HATA: Gimbal komutu reddedildi, sonuç kodu:", msg.result)
            return False

    print("HATA: Gimbal komutuna onay gelmedi!")
    return False


def kamerayi_ekranda_goster():
    baslangic = time.time()
    goruntu_alindi = False

    while time.time() - baslangic < KAMERA_TEST_SURESI:
        if guncel_kare is not None:
            goruntu_alindi = True
            cv2.imshow("Bolum 3 - Gazebo Kamera Yayini", guncel_kare)
        if cv2.waitKey(1) & 0xFF == ord(CIKIS_TUSU):
            break

    return goruntu_alindi


def main():
    global kamera_calisiyor
    kamera_thread = threading.Thread(target=kamera_okuma_threadi, daemon=True)
    kamera_thread.start()

    try:
        if not gimbal_asagi_baktir():
            return
        if not kamerayi_ekranda_goster():
            print("HATA: Kamera görüntüsü alınamadı. Gazebo'da enable_streaming açık mı?")
        else:
            print("Kamera testi başarıyla tamamlandı.")
    finally:
        kamera_calisiyor = False
        kamera_thread.join()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()