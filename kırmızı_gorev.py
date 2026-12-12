import math                     # Koordinat hesaplamaları için
import subprocess               # Gazebo gimbal topic komutunu göndermek için
import threading                # Kamerayı MAVLink döngüsünü bloklamadan okumak için
import time                     # Bekleme ve zaman aşımı (timeout) kontrolleri için
import cv2                      # GStreamer görüntü alma, HSV dönüşümü ve kutu çizimi için
import numpy as np              # HSV renk eşik dizileri ve morfolojik filtreler için
from pymavlink import mavutil # ArduPilot MAVLink haberleşmesi için

# ==============================================================================
# AYARLAR BÖLÜMÜ
# ==============================================================================
MAVLINK_PORT = 10001                              # SITL telemetri bağlantı portu
BAGLANTI_ADRESI = f"udpin:0.0.0.0:{MAVLINK_PORT}" # MAVLink dinleme adresi
KAMERA_UDP_PORT = 5600                            # Gazebo kamerasının H.264 yayın portu

GUIDED_MOD_NUMARASI = 4                           # ArduCopter GUIDED uçuş modu numarası
RTL_MOD_NUMARASI = 6                              # ArduCopter RTL (eve dönüş) modu numarası
HEDEF_IRTIFA = 10.0                               # Kalkış ve görev irtifası (metre)
IRTIFA_TOLERANSI = 0.5                            # İrtifa kabul hata payı (metre)
KONUM_TOLERANSI = 1.0                             # Hedef noktaya varış kabul yarıçapı (metre)

# Kırmızı şekillerin kalkış noktasına göre metre cinsinden konumu (Gazebo: X=Doğu, Y=Kuzey)
KIRMIZI_HEDEF_DOGU = 10.5                         # Kırmızı şekillerin Doğu (X) konumu (m)
KIRMIZI_HEDEF_KUZEY = 6.0                         # Kırmızı şekillerin Kuzey (Y) konumu (m)
DUNYA_YARICAPI = 6378137.0                        # GPS metre-derece dönüşümü için Dünya yarıçapı (m)

# Gimbal ayarları
GIMBAL_PITCH_ACISI = -90.0                        # MAVLink gimbal pitch açısı (derece)
GIMBAL_GAZEBO_TOPIC = "/gimbal/cmd_pitch"         # Gazebo gimbal eklemi kontrol kanalı
GIMBAL_GAZEBO_PITCH_RAD = 1.57                    # Gazebo'da kamerayı tam yere (-90°) çeviren radyan değeri
GIMBAL_ACK_TIMEOUT = 5                            # Gimbal komutunun kabul edilmesini bekleme süresi (sn)
GIMBAL_TEKRAR_ARALIGI = 1.0                       # Onay gelmezse komutu tekrar gönderme aralığı (sn)

# OpenCV HSV kırmızı renk eşikleri (Kırmızının iki ucu: 0-12 ve 165-180)
KIRMIZI_ALT_1 = np.array([0, 70, 40])             # Alt kırmızı aralığı başlangıcı
KIRMIZI_UST_1 = np.array([12, 255, 255])          # Alt kırmızı aralığı bitişi
KIRMIZI_ALT_2 = np.array([165, 70, 40])           # Üst kırmızı aralığı başlangıcı
KIRMIZI_UST_2 = np.array([180, 255, 255])         # Üst kırmızı aralığı bitişi
MIN_KONTUR_ALANI = 150                            # Küçük gürültüleri elemek için minimum piksel alanı
MORFOLOJI_CEKIRDEK_BOYUTU = 5                     # Maske temizleme çekirdek boyutu (piksel)

# Görselleştirme ayarları
KUTU_RENGI_BGR = (0, 255, 0)                      # Tespit kutusu rengi (Yeşil)
KUTU_KALINLIGI = 3                                # Tespit kutusu çizgi kalınlığı (piksel)
YAZI_OLCEGI = 0.7                                 # Etiket yazı boyutu
YAZI_KALINLIGI = 2                                # Etiket yazı kalınlığı
YAZI_DIKEY_OFSET = 10                             # Etiketin kutu üstünden yüksekliği (piksel)

# Zaman aşımı (Timeout) ve bekleme süreleri (Tüm döngüler timeout korumalı)
BAGLANTI_TIMEOUT = 15                             # Heartbeat bekleme süresi (sn)
MOD_DEGISTIRME_TIMEOUT = 10                       # Uçuş modu değişimi bekleme süresi (sn)
ARM_TIMEOUT = 15                                  # Motor arm etme bekleme süresi (sn)
KALKIS_TIMEOUT = 25                               # 10 metreye yükselme bekleme süresi (sn)
GITME_TIMEOUT = 35                                # Hedef koordinata ulaşma bekleme süresi (sn)
GORUNTU_GOSTERME_SURESI = 10                      # Kırmızı tespiti ekranda gösterme süresi (sn)
INIS_TIMEOUT = 45                                 # RTL ile iniş ve disarm bekleme süresi (sn)
KAMERA_THREAD_TIMEOUT = 180                       # Kamera okuma thread'i maksimum ömrü (sn)
GIMBAL_BEKLEME_SURESI = 1.5                       # Gimbal dönüşü için bekleme süresi (sn)
DONGU_BEKLEME_SURESI = 0.2                        # Telemetri kontrol aralığı (sn)
OKUYUCU_UYKU_SURESI = 0.01                        # Kamera thread bekleme süresi (sn)
CIKIS_TUSU = "q"                                  # Görüntü penceresini erken kapatma tuşu

GSTREAMER_PIPELINE = (                            # GStreamer H.264 görüntü alma boru hattı
    f"udpsrc port={KAMERA_UDP_PORT} caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 ! "
    "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! appsink drop=1 max-buffers=1"
)

guncel_kare = None                                # Kamera thread'inin güncellediği son kare
kamera_calisiyor = True                           # Kamera thread'inin çalışma kontrol bayrağı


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


def baglanti_kur():
    print("ArduPilot SITL bağlantısı kuruluyor...")
    master = mavutil.mavlink_connection(BAGLANTI_ADRESI)
    if master.wait_heartbeat(timeout=BAGLANTI_TIMEOUT) is None:
        print("HATA: Drone bağlantısı zaman aşımına uğradı!")
        return None
    print("Heartbeat alındı! Sistem ID:", master.target_system)
    return master


def gimbal_asagi_baktir(master, aci):
    print("Gimbal", aci, "derece aşağı çevriliyor...")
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
                aci, 0, 0,          # pitch, roll, yaw (derece)
                0, 0, 0,
                mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
            )
            son_gonderim = time.time()

        # Otopilotun cevabını (COMMAND_ACK) oku
        msg = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if msg and msg.command == mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL:
            if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                # Gazebo gimbal eklemini doğrudan 1.57 radyan ile tam aşağı çevir
                subprocess.run(
                    [
                        "gz", "topic", "-t", GIMBAL_GAZEBO_TOPIC,
                        "-m", "gz.msgs.Double", "-p", f"data: {GIMBAL_GAZEBO_PITCH_RAD}"
                    ],
                    check=False
                )
                time.sleep(GIMBAL_BEKLEME_SURESI)  # Gimbal'in dönmesini bekle
                print("Gimbal komutu kabul edildi.")
                return True
            print("HATA: Gimbal komutu reddedildi, sonuç kodu:", msg.result)
            return False

    print("HATA: Gimbal komutuna onay gelmedi!")
    return False


def mod_degistir(master, mod_numarasi, mod_adi):
    print(mod_adi, "moduna geçiliyor...")
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mod_numarasi
    )
    baslangic = time.time()
    while time.time() - baslangic < MOD_DEGISTIRME_TIMEOUT:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and msg.custom_mode == mod_numarasi:
            print("Mod doğrulandı ->", mod_adi)
            return True
    print("HATA:", mod_adi, "moduna geçilemedi!")
    return False


def arm_et(master):
    print("Motorlar ARM ediliyor...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0
    )
    baslangic = time.time()
    while time.time() - baslangic < ARM_TIMEOUT:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print("Motorlar ARM edildi!")
            return True
    print("HATA: Motorlar ARM edilemedi!")
    return False


def kalkis_yap(master, hedef_irtifa):
    print(hedef_irtifa, "metreye kalkış başlatılıyor...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0, 0, 0, hedef_irtifa
    )
    baslangic = time.time()
    while time.time() - baslangic < KALKIS_TIMEOUT:
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1.0)
        if msg:
            mevcut_irtifa = msg.relative_alt / 1000.0
            if mevcut_irtifa >= hedef_irtifa - IRTIFA_TOLERANSI:
                print("Hedef irtifaya ulaşıldı:", round(mevcut_irtifa, 2), "m")
                return True
    print("HATA: Kalkış zaman aşımına uğradı!")
    return False


def baslangic_konumu_al(master):
    baslangic = time.time()
    while time.time() - baslangic < BAGLANTI_TIMEOUT:
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1.0)
        if msg and msg.lat != 0 and msg.lon != 0:
            enlem = msg.lat / 1e7
            boylam = msg.lon / 1e7
            return True, enlem, boylam
    print("HATA: GPS konumu alınamadı!")
    return False, 0.0, 0.0


def metre_ekle(enlem, boylam, kuzey_metre, dogu_metre):
    yeni_enlem = enlem + (kuzey_metre / DUNYA_YARICAPI) * (180.0 / math.pi)
    yeni_boylam = boylam + (dogu_metre / (DUNYA_YARICAPI * math.cos(math.radians(enlem)))) * (180.0 / math.pi)
    return yeni_enlem, yeni_boylam


def iki_nokta_mesafe(enlem1, boylam1, enlem2, boylam2):
    d_lat = math.radians(enlem2 - enlem1) * DUNYA_YARICAPI
    d_lon = math.radians(boylam2 - boylam1) * DUNYA_YARICAPI * math.cos(math.radians(enlem1))
    return math.hypot(d_lat, d_lon)


def noktaya_git(master, hedef_enlem, hedef_boylam, hedef_irtifa):
    print("Kırmızı şekillerin konumuna uçuluyor...")
    master.mav.set_position_target_global_int_send(
        0,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,
        int(hedef_enlem * 1e7),
        int(hedef_boylam * 1e7),
        hedef_irtifa,
        0, 0, 0,
        0, 0, 0,
        0, 0
    )
    baslangic = time.time()
    while time.time() - baslangic < GITME_TIMEOUT:
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1.0)
        if msg:
            mevcut_enlem = msg.lat / 1e7
            mevcut_boylam = msg.lon / 1e7
            mesafe = iki_nokta_mesafe(mevcut_enlem, mevcut_boylam, hedef_enlem, hedef_boylam)
            if mesafe <= KONUM_TOLERANSI:
                print("Kırmızı şekillerin üstüne ulaşıldı!")
                return True
        time.sleep(DONGU_BEKLEME_SURESI)
    print("HATA: Hedef koordinata ulaşılamadı!")
    return False


def kirmiziyi_bul_ve_goster(sure):
    print("Kamera görüntüsünde kırmızı şekiller aranıyor...")
    cekirdek = np.ones((MORFOLOJI_CEKIRDEK_BOYUTU, MORFOLOJI_CEKIRDEK_BOYUTU), np.uint8)
    baslangic = time.time()
    tespit_yapildi = False

    while time.time() - baslangic < sure:
        if guncel_kare is not None:
            kare = guncel_kare.copy()
            hsv = cv2.cvtColor(kare, cv2.COLOR_BGR2HSV)

            # Kırmızının HSV'deki iki ucunu (0-12 ve 165-180) maskele ve birleştir
            maske1 = cv2.inRange(hsv, KIRMIZI_ALT_1, KIRMIZI_UST_1)
            maske2 = cv2.inRange(hsv, KIRMIZI_ALT_2, KIRMIZI_UST_2)
            maske = cv2.bitwise_or(maske1, maske2)

            # Küçük gürültüleri temizle
            maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, cekirdek)
            maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, cekirdek)

            konturlar, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for kontur in konturlar:
                alan = cv2.contourArea(kontur)
                if alan >= MIN_KONTUR_ALANI:
                    tespit_yapildi = True
                    x, y, w, h = cv2.boundingRect(kontur)
                    cv2.rectangle(kare, (x, y), (x + w, y + h), KUTU_RENGI_BGR, KUTU_KALINLIGI)
                    cv2.putText(
                        kare,
                        "KIRMIZI HEDEF",
                        (x, max(y - YAZI_DIKEY_OFSET, 20)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        YAZI_OLCEGI,
                        KUTU_RENGI_BGR,
                        YAZI_KALINLIGI
                    )

            cv2.imshow("Bolum 4 - Kirmizi Hedef Tespiti", kare)

        if cv2.waitKey(1) & 0xFF == ord(CIKIS_TUSU):
            break

    return tespit_yapildi


def rtl_ve_inis(master):
    print("Eve dönüş (RTL) başlatılıyor...")
    if not mod_degistir(master, RTL_MOD_NUMARASI, "RTL"):
        return False

    baslangic = time.time()
    while time.time() - baslangic < INIS_TIMEOUT:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print("Drone indi ve motorlar DISARM edildi!")
            return True
    print("HATA: İniş zaman aşımına uğradı!")
    return False


def main():
    global kamera_calisiyor
    kamera_thread = threading.Thread(target=kamera_okuma_threadi, daemon=True)
    kamera_thread.start()

    try:
        # 1. Drone bağlantısını kur
        master = baglanti_kur()
        if master is None:
            return

        # 2. Kamerayı -90 derece tam aşağı çevir
        if not gimbal_asagi_baktir(master, GIMBAL_PITCH_ACISI):
            return

        # 3. GUIDED moda geç
        if not mod_degistir(master, GUIDED_MOD_NUMARASI, "GUIDED"):
            return

        # 4. Motorları ARM et
        if not arm_et(master):
            return

        # 5. Başlangıç GPS konumunu al
        basarili, baslangic_enlem, baslangic_boylam = baslangic_konumu_al(master)
        if not basarili:
            return

        # 6. 10 metreye kalkış yap
        if not kalkis_yap(master, HEDEF_IRTIFA):
            return

        # 7. Kalkış sonrası gimbal açısını tekrar garantiye al
        if not gimbal_asagi_baktir(master, GIMBAL_PITCH_ACISI):
            return

        # 8. Kırmızı şekillerin bulunduğu (10.5m Doğu, 6m Kuzey) koordinata uç
        hedef_enlem, hedef_boylam = metre_ekle(
            baslangic_enlem, baslangic_boylam,
            KIRMIZI_HEDEF_KUZEY, KIRMIZI_HEDEF_DOGU
        )
        if not noktaya_git(master, hedef_enlem, hedef_boylam, HEDEF_IRTIFA):
            rtl_ve_inis(master)
            return

        # 9. Kırmızı alanları tespit et, kutu çiz ve 10 saniye ekranda göster
        if not kirmiziyi_bul_ve_goster(GORUNTU_GOSTERME_SURESI):
            print("UYARI: Süre boyunca belirlenen eşikte kırmızı hedef tespit edilemedi.")

        # 10. Görev tamamlandı, RTL ile kalkış noktasına dön ve in
        if not rtl_ve_inis(master):
            print("HATA: Otomatik RTL inişi tamamlanamadı!")
    finally:
        # Program nasıl biterse bitsin kamera thread'ini durdur
        kamera_calisiyor = False
        kamera_thread.join()
        cv2.destroyAllWindows()
        print("Program güvenli şekilde sonlandırıldı.")


if __name__ == "__main__":
    main()