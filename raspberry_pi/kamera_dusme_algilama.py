#!/usr/bin/env python3

# =====================================================================
#  RASPBERRY PI KODU - Kamera ile dusme algilama
#  Akilli Acil Durum Istasyonu (TUBITAK 4006-A)
#
#  Ne yapar: Kameradan iskelet cikarir (MediaPipe), dusmeyi ve gorus
#  disina dusmeyi algilar, alarm resmini (atolye + iskelet) MQTT ile
#  uygulamaya yollar, Arduino'ya seri porttan haber verir.
#  Kamera: tavanda, dik asagi bakar (KAMERA_YERI = "tavan"). Dizustu
#  webcam ile yandan denerken KAMERA_YERI = "yan" yapin.
#  Testler (kamera gerekmez): python3 -m unittest discover -s testler
#  Nerede calisir: Raspberry Pi 3 (ya da deneme icin bilgisayar).
#  Calistirma: python3 kamera_dusme_algilama.py
#  Arduino tarafi: arduino/sensor_ve_alarm/sensor_ve_alarm.ino
# =====================================================================

import base64
import json
import math
import os
import sys
import threading
import time
import urllib.request
from collections import deque
from datetime import datetime

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

def _raspberry_pi_mi():
    try:
        with open("/proc/device-tree/model") as f:
            return "raspberry pi" in f.read().lower()
    except OSError:
        return False


PI_MI = _raspberry_pi_mi()

ISTASYON_ADI = "atolye-1"
KAMERA_KAYNAGI = "otomatik"
KAMERA_NO = 0
GENISLIK, YUKSEKLIK = 320, 240
HEDEF_FPS = 5 if PI_MI else 15   # Pi 3 yavas; bilgisayarda daha akici
GORUNTU_GOSTER = True
EN_FAZLA_KISI = 5
ESLESME_MESAFESI = 1.0
# ISKELET_MODU:
#   "resim": her karede kisiler bastan aranir. Yan yana duran iki kisinin
#            ikisi de bulunur (onerilen). Kare basina biraz daha yavas.
#   "video": MediaPipe bir kez buldugu kisiyi izler, yeni kisiyi ancak
#            izledigi kisinin uzaginda arar. Hizli, ama iki kisi yan yana
#            gelince ikincisi kaybolur.
ISKELET_MODU = "resim"
ISKELET_YUMUSATMA = 0.6     # 1.0 = yumusatma yok; dusukse eklemler daha az titrer
CIZIM_HAFIZA_SN = 0.4       # model bir kareyi kacirirsa iskelet bu kadar ekranda kalir
TAKILMA_UYARI_SN = 3.0      # isleme bir adimda bu kadar takilirsa ekrana yazilir
# Pi 3'te hafif "lite" model, bilgisayarda daha isabetli "full" model.
MODEL_TURU = "lite" if PI_MI else "full"
MODEL_DOSYASI = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), f"pose_landmarker_{MODEL_TURU}.task")
MODEL_ADRESI = ("https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
                f"pose_landmarker_{MODEL_TURU}/float16/1/pose_landmarker_{MODEL_TURU}.task")
MIN_GORUNURLUK = 0.5
# --- Kamera yeri ---
# "tavan": kamera tavanda, DIK ASAGI bakiyor (projedeki gercek yerlesim, kutu tavanda).
#          Yukaridan ayakta duran insan kucuk bir leke gibi gorunur (bas, omuz,
#          kalca ust uste); yatan insan ise boydan boya gorunur. Algoritma buna
#          gore calisir: govde ve bacaklar zeminde uzanmis mi, omuzlar alcaldi mi.
# "yan"  : kamera insan boyunda, yandan bakiyor (or. dizustu webcam ile deneme).
KAMERA_YERI = "tavan"
TAVAN_YUKSEKLIGI_M = 3.0      # kameranin zeminden yuksekligi (metre), yerinde olcun
GORUNTU_MERKEZI = (0.5, 0.5)  # kameranin tam altindaki nokta (goruntu genisligi/boyu orani)
# Ayakta ortalama bir yetiskinde eklemlerin zeminden yuksekligi (metre).
EKLEM_YUKSEKLIGI = {"omuz": 1.42, "kalca": 0.95, "diz": 0.50, "ayak": 0.08}
TAVAN_GOVDE_ESIGI = 0.7       # omuz, kalcanin ustunden (omuz genisligi x bu) kaymissa govde yatay
TAVAN_BACAK_ESIGI = 1.3       # ayak bilegi, kalcanin altindan (omuz genisligi x bu) uzaksa bacak yerde
TAVAN_DIZ_ESIGI = 0.75        # ayak bilegi gorunmuyorsa diz icin ayni esik
# Alcalma = omuz genisligi / ayaktaki omuz genisligi. Kisi alcaldikca kameradan
# uzaklasir, omuzlari kucuk gorunur. 3 m tavanda: ayakta 1.0, sandalyede ~0.77,
# comelince ~0.69, yerde oturunca ~0.65, yerde yatinca ~0.55 (yan yatista daha az).
# "otomatik": esikler TAVAN_YUKSEKLIGI_M'den hesaplanir (yatma ile yerde oturma arasi,
# yerde oturma ile sandalye arasi).
TAVAN_ALCAK_ORANI = "otomatik"  # bunun altindaysa kisi yerde yatiyor
TAVAN_DIK_ORANI = "otomatik"    # kalca gorunmese de bunun ustundeyse kisi dik
TAVAN_ANI_ALCALMA = 0.75      # 1 sn icinde omuz genisligi bu orana inerse "ani dusus"
TAVAN_ANI_DEVRILME = 0.4      # 1 sn icinde "govde" bu kadar artarsa (hizla devrildi) "ani dusus"
TAVAN_REF_SN = 30.0           # "ayaktaki omuz genisligi" son 30 sn'deki dik karelerden alinir
# Kapi gibi cikis yerleri (goruntu orani: x0, y0, x1, y1). Kisi burada kaybolursa
# odadan cikmis sayilir, alarm verilmez. Cerceve kenarlari zaten cikis sayilir.
# Ornek: kapi goruntunun sag ortasindaysa [(0.85, 0.35, 1.0, 0.65)]
CIKIS_BOLGELERI = []
YATIS_ACISI = 50
YATIS_EN_BOY = 1.0
YATIS_DIK_ORANI = 0.6      # bas, kalcanin (govde boyu x bu oran)dan fazla yukaridaysa yatmiyor
YATIS_PENCERESI_SN = 1.5   # yatma karari son 1.5 sn'deki karelere bakilarak verilir
YATIS_KARAR_ORANI = 0.7    # karelerin %70'i "yatiyor" derse yatiyor, %30'u derse kalkti
YATIS_MIN_ORNEK = 3
HAREKET_PENCERESI = 1.0
HAREKET_ESIGI = 0.04
BEKLEME_SANIYESI = 5
# Ani bir dususten hemen sonra yere yatip kipirdamayan kisi icin bekleme daha
# kisa (dusus + kipirdamama guclu bir isaret). Hedef: dusmeden sonra 3 sn icinde
# alarm. Yavasca kendisi uzanan kisi (or. makinenin altina giren) icin
# BEKLEME_SANIYESI gecerlidir.
DUSUS_SONRASI_BEKLEME_SN = 1.0
DUSUS_SONRASI_PENCERE_SN = 3.0  # ani dusus, yatmadan en fazla bu kadar once olmali
IPTAL_TEYIT_SN = 1.0
KISA_KAYIP_SN = 1.0         # kisi bu kadar kisa sure gorunmezse sayac devam eder
KAYIP_TOLERANS_SN = 2.0
ALARM_KAYIP_TOLERANS_SN = 300.0  # alarmdaki kisi gorunmese de alarm 5 dk surer
# --- Gorus disina dusme (masa/tezgah arkasi) ---
# Kisi ani bir dusus yapip ya da yatarken gorus alanindan kaybolursa (veya sadece
# ust govdesi gorunup durusu olculemezse) ve GIZLI_BEKLEME_SN boyunca tekrar
# ayakta gorunmezse "gorus_disi_dusme" alarmi verilir. Cerceve kenarindan
# cikan kisi icin alarm verilmez (odadan cikmistir).
ANI_DUSUS_SN = 1.0         # bu sure icinde...
ANI_DUSUS_ORANI = 0.5      # ...ust govde, boyunun bu orani kadar asagi inerse "ani dusus"
GIZLI_PENCERE_SN = 3.0     # ani dusus ile kaybolma arasindaki en fazla sure
GIZLI_BEKLEME_SN = 10.0    # bu kadar gorunmezse alarm
GENIS_ESLESME = 2.5        # supheli kisi kaybolunca yakininda gorunen kisi ayni sayilir
UST_DIK_ACISI = 40         # bas-omuz cizgisi dikeye bu acidan yakinsa "dik oturuyor"
# Kisi odanin ortasinda (kenar ya da kapi degil) hicbir dusme isareti olmadan
# gozden kaybolursa (or. dolap/tezgah arkasina cok hizli dustu, kamera dususu
# goremedi) bu kadar sn sonra "kisi_gorunmuyor" UYARISI gider. Bu alarm degildir:
# buzzer calmaz, uygulamada uyari olarak gosterilir. 0 = kapali.
# Kisinin normalde gozden kayboldugu yerler (raf arkasi) CIKIS_BOLGELERI'ne yazilabilir.
KAYBOLMA_UYARI_SN = 30.0
KENAR_PAYI = 0.08          # cerceve kenarina bu oranda yakin kaybolan kisi cikmis sayilir
KENAR_HAFIZA_SN = 1.0
KENAR_TEMAS_PAYI = 0.03    # vucudu cerceve kenarina degen kisi (yarisi disarida) icin de
# GORUNTU: Ekranda ve alarm resminde CANLI kamera goruntusu kullanilir (koltuk
# oynarsa oda da aninda oynar). Yalnizca insanin VUCUT SILUETI (yapay zekanin
# cikardigi insan maskesi + SILUET_PAYI piksel) silinir; iskeletin etrafindaki
# her yer canlidir. Silinen yere ortamin insansiz son hali konur, ustune iskelet
# cizilir. Boylece kimsenin yuzu/vucudu gorunmez. Video kaydedilmez.
# Ayrica silinir: son GIZLEME_HAFIZA_SN icindeki siluet (model bir kare kacirsa
# bile kisi gorunmesin) + dusmus/supheli kisinin son silueti (masa arkasi).
CANLI_GORUNTU = True          # False: kamera hic kullanilmaz, sadece ogrenilen ortam
GIZLEME_HAFIZA_SN = 0.6       # Pi'de ~3 kare
SILUET_KULLAN = True          # False: siluet yerine iskelet + pay silinir (daha genis)
SILUET_ESIGI = 0.3            # insan maskesinde bu degerin ustu insan sayilir
SILUET_PAYI = 5               # siluetin etrafina eklenen pay (piksel, 320x240'ta)
# Arka plan (insanlarin arkasi): her karede, insan OLMAYAN her piksel canli
# kareden alinir; yani ortam resmi canli goruntunun "insansiz son hali"dir.
# Kisinin kapattigi yere, o yerin kisi gelmeden hemen onceki canli hali konur.
# Kisi cekilince goruntu ziplamaz (ayni resim). Hic bos gorulmemis yerler
# (program acildiginda kisinin durdugu yer) cevreden tahminle doldurulur.
# Insan bolgesi (+ guvenlik payi + son 2 sn) ve o an hareket eden pikseller
# ortama hic islenmez.
# Ortam resmi sifirlanabilir: pencerede "k" tusu, klasore "arka_plan_kaydet"
# adli bos dosya koymak veya MQTT "arka_plan_kaydet".
ISKELET_RESMI_EKLE = True
ISKELET_RESMI_OLCEK = 2
ISKELET_RESMI_KALITE = 70
ISKELET_ZEMIN_RENGI = (60, 60, 60)  # hicbir sey bilinmiyorsa
# Iskelet: siyahimsi cizgi, acik renk kenar (koyu zeminde de gorunsun).
# Eklem noktalari durum rengindedir (yesil normal, turuncu sayiyor, kirmizi alarm).
ISKELET_RENGI = (25, 25, 25)
ISKELET_KENAR_RENGI = (210, 210, 210)
ARKA_PLAN_KULLAN = True
ARKA_PLAN_DOSYASI = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "arka_plan.png")
ARKA_SIFIRLA_TETIK_DOSYASI = "arka_plan_kaydet"
ARKA_HAREKET_ESIGI = 25      # kareler arasi renk farki (0-255) bundan buyukse "hareket"
ARKA_EK_PAY = 6              # ortama islemeden once insan bolgesine eklenen piksel
ARKA_DOLGU_SN = 1.0          # bilinmeyen yerlerin tahmini saniyede bir yenilenir
ARKA_INSAN_PAYI = 0.10       # siluet yoksa iskelete eklenen pay (vucut boyunun orani)
ARKA_KAYDET_SN = 600         # canli guncellenen ortam 10 dk'da bir diske yazilir

# --- MQTT: broker (Mosquitto) Pi'nin kendisinde calisir, uygulama ona baglanir ---
#   atolye/<istasyon>/dusme  : yerde_hareketsiz, gorus_disi_dusme (iskelet resmiyle),
#                              kisi_gorunmuyor (uyari), kisi_tekrar_goruldu, kisi_kalkti
#   atolye/<istasyon>/gaz    : gaz_alarmi, duman_alarmi, gaz_temiz, duman_temiz
#   atolye/<istasyon>/olcum  : sensor degerleri (son deger saklanir / retain)
#   atolye/<istasyon>/durum  : cevrimici/cevrimdisi (retain), arka_plan_sifirlandi, arduino
#   atolye/<istasyon>/komut  : uygulamadan gelen komutlar: arka_plan_kaydet, sustur
# paho-mqtt kurulu degilse MQTT kapali kalir, program yine calisir.
MQTT_KULLAN = True
MQTT_SUNUCU, MQTT_PORT = "localhost", 1883
MQTT_KONU_KOKU = f"atolye/{ISTASYON_ADI}"

# --- Arduino (USB seri): gaz/duman sensorleri, buzzer, RGB isik ---
# pyserial kurulu degilse veya Arduino takili degilse bu kisim kapali kalir.
ARDUINO_KULLAN = True
ARDUINO_PORT = "otomatik"   # ya da "/dev/ttyACM0", Windows'ta "COM3" gibi
ARDUINO_HIZ = 9600
ARDUINO_PING_SN = 10        # Arduino, Pi'den 30 sn haber alamazsa mavi yanip soner
ISKELET_DOSYAYA_KAYDET = False
TAKIP_MIN_GORUNURLUK = 0.1
FPS_RAPOR_SN = 10


OLAY_KONULARI = {
    "yerde_hareketsiz": "dusme", "kisi_kalkti": "dusme", "gorus_disi_dusme": "dusme",
    "acil_buton": "dusme", "acil_buton_iptal": "dusme", "alarm_kapatildi": "dusme",
    "kisi_gorunmuyor": "dusme", "kisi_tekrar_goruldu": "dusme",
    "gaz_alarmi": "gaz", "duman_alarmi": "gaz", "gaz_temiz": "gaz", "duman_temiz": "gaz",
    "olcum": "olcum",
}
MQTT = None  # main() icinde MqttBaglanti ile doldurulur


def veri_gonder(veri):
    # veri: sozluk. Iskelet resmi "iskelet_jpg_base64" anahtarinda (base64 JPEG).
    alt_konu = OLAY_KONULARI.get(veri.get("olay"), "durum")
    if alt_konu != "olcum":
        gosterilecek = dict(veri)
        if gosterilecek.get("iskelet_jpg_base64"):
            kb = len(gosterilecek["iskelet_jpg_base64"]) * 3 // 4 / 1024
            gosterilecek["iskelet_jpg_base64"] = f"<JPEG iskelet resmi, yaklasik {kb:.1f} KB>"
        print(f"[VERI] {alt_konu} ->", json.dumps(gosterilecek, ensure_ascii=False))
    if MQTT is not None:
        MQTT.yayinla(alt_konu, veri, saklansin=(alt_konu == "olcum"))


def guvenli_gonder(veri):
    try:
        veri_gonder(veri)
    except Exception as hata:
        print("[HATA] Veri gonderilemedi:", hata)


KLASOR = os.path.dirname(os.path.abspath(__file__))
PENCERE_ADI = "Iskelet (video yok)"
KANIT_PENCERESI = "Alarm iskelet resmi"
FONT = cv2.FONT_HERSHEY_SIMPLEX
BURUN = 0
SOL_OMUZ, SAG_OMUZ = 11, 12
SOL_KALCA, SAG_KALCA = 23, 24
HAREKET_NOKTALARI = (0, 11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28)
BAGLANTILAR = (
    (0, 1), (1, 2), (2, 3), (3, 7), (0, 4), (4, 5), (5, 6), (6, 8), (9, 10),
    (11, 12), (11, 13), (13, 15), (12, 14), (14, 16),
    (15, 17), (15, 19), (15, 21), (17, 19), (16, 18), (16, 20), (16, 22), (18, 20),
    (11, 23), (12, 24), (23, 24),
    (23, 25), (25, 27), (24, 26), (26, 28),
    (27, 29), (29, 31), (27, 31), (28, 30), (30, 32), (28, 32),
)


def model_hazirla():
    if os.path.exists(MODEL_DOSYASI):
        return
    print(f"[MODEL] {os.path.basename(MODEL_DOSYASI)} bulunamadi, indiriliyor (tek seferlik)...")
    gecici = MODEL_DOSYASI + ".indiriliyor"
    try:
        urllib.request.urlretrieve(MODEL_ADRESI, gecici)
        os.replace(gecici, MODEL_DOSYASI)
        print("[MODEL] Indirildi:", MODEL_DOSYASI)
    except Exception as hata:
        if os.path.exists(gecici):
            os.remove(gecici)
        print("[HATA] Model indirilemedi:", hata)
        print("       Elle indir ve bu dosyanin yanina koy:")
        print("       " + MODEL_ADRESI)
        sys.exit(1)


class Kamera:

    def __init__(self):
        self.pi = None
        self.cap = None

        if KAMERA_KAYNAGI in ("otomatik", "picamera2"):
            try:
                from picamera2 import Picamera2
                self.pi = Picamera2()
                ayar = self.pi.create_preview_configuration(
                    main={"size": (GENISLIK, YUKSEKLIK), "format": "RGB888"})
                self.pi.configure(ayar)
                self.pi.start()
                print("[KAMERA] Pi kamerasi (picamera2) acildi.")
                return
            except Exception as hata:
                if self.pi is not None:
                    try:
                        self.pi.close()
                    except Exception:
                        pass
                self.pi = None
                if KAMERA_KAYNAGI == "picamera2":
                    raise RuntimeError(f"Pi kamerasi acilamadi: {hata}")
                print(f"[KAMERA] picamera2 kullanilamadi ({hata}); OpenCV deneniyor.")

        self.cap = None
        if sys.platform.startswith("win"):
            # Windows'ta varsayilan (MSMF) surucu bazi kameralarda saniyelerce
            # takilabiliyor; DirectShow daha saglam. Acilmazsa varsayilana don.
            self.cap = cv2.VideoCapture(KAMERA_NO, cv2.CAP_DSHOW)
            if not self.cap.isOpened():
                self.cap.release()
                self.cap = None
        if self.cap is None:
            self.cap = cv2.VideoCapture(KAMERA_NO)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, GENISLIK)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, YUKSEKLIK)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(
                "Kamera acilamadi. Kamera takili mi? KAMERA_NO dogru mu? "
                "(Pi kamera modulu icin: sudo apt install python3-picamera2)")
        print(f"[KAMERA] OpenCV kamerasi (no={KAMERA_NO}) acildi.")
        # Kamera ayri bir is parcaciginda surekli okunur, her zaman EN SON kare
        # kullanilir. Isleme yavas kalsa da goruntu geriden gelmez.
        self._kilit = threading.Condition()
        self._son = None
        self._sayac = 0
        self._verilen = 0
        self._hata = 0
        self._calisiyor = True
        self._okuyucu = threading.Thread(target=self._oku_dongu, daemon=True)
        self._okuyucu.start()

    def _oku_dongu(self):
        while self._calisiyor:
            basarili, kare = self.cap.read()
            with self._kilit:
                if basarili and kare is not None:
                    self._son, self._hata = kare, 0
                    self._sayac += 1
                else:
                    self._hata += 1
                self._kilit.notify_all()
            if not basarili:
                time.sleep(0.05)

    def oku(self, bekle_sn=1.0):
        if self.pi is not None:
            return self.pi.capture_array().copy()
        with self._kilit:
            self._kilit.wait_for(
                lambda: self._sayac != self._verilen or not self._calisiyor, bekle_sn)
            if self._sayac == self._verilen:
                return None  # yeni kare gelmedi
            self._verilen = self._sayac
            kare = self._son
        if kare.shape[1] != GENISLIK or kare.shape[0] != YUKSEKLIK:
            kare = cv2.resize(kare, (GENISLIK, YUKSEKLIK))
        return kare

    def kapat(self):
        if self.pi is not None:
            self.pi.stop()
            self.pi.close()
        if self.cap is not None:
            self._calisiyor = False
            with self._kilit:
                self._kilit.notify_all()
            self._okuyucu.join(2)
            self.cap.release()


def ortalama_nokta(noktalar, numaralar):
    secilen = [noktalar[i] for i in numaralar if i in noktalar]
    if not secilen:
        return None
    return (sum(p[0] for p in secilen) / len(secilen),
            sum(p[1] for p in secilen) / len(secilen))


def durus_olc(noktalar):
    omuz = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
    kalca = ortalama_nokta(noktalar, (SOL_KALCA, SAG_KALCA))
    if omuz is None or kalca is None:
        return None

    dx = kalca[0] - omuz[0]
    dy = kalca[1] - omuz[1]
    aci = math.degrees(math.atan2(abs(dx), abs(dy)))

    xler = [p[0] for p in noktalar.values()]
    yler = [p[1] for p in noktalar.values()]
    genislik = max(xler) - min(xler)
    yukseklik = max(yler) - min(yler)

    en_boy = genislik / max(yukseklik, 1.0)
    boyut = max(genislik, yukseklik, 1.0)
    # Bas kalcadan ne kadar yukarida? (govde boyuna oranla) Ayakta ~1.3, yatarken ~0.
    bas = noktalar.get(BURUN, omuz)
    dik_oran = (kalca[1] - bas[1]) / max(math.dist(omuz, kalca), 1.0)
    return aci, en_boy, boyut, dik_oran


def kenara_degiyor(noktalar, tum=None):
    """Vucudun bir kismi cerceve disinda mi? (kisi kadrajdan cikiyor/cikmis)
    tum: gorunurlugu dusuk noktalar da dahil. MediaPipe kadraj disindaki eklemi
    de tahmin eder (koordinati 0-1 disinda, gorunurlugu dusuk). Tavan kamerasinda
    kisi kenardan cikarken once BASI kadrajdan cikar; bunu ancak tum ile gorebiliriz."""
    if tum:
        disarida = sum(1 for i, (x, y) in tum.items()
                       if i not in (noktalar or {}) and i in HAREKET_NOKTALARI
                       and not (0 <= x < GENISLIK and 0 <= y < YUKSEKLIK))
        if disarida >= 2:
            return True
    if not noktalar:
        return False
    xler = [p[0] for p in noktalar.values()]
    yler = [p[1] for p in noktalar.values()]
    px, py = KENAR_TEMAS_PAYI * GENISLIK, KENAR_TEMAS_PAYI * YUKSEKLIK
    return (min(xler) < px or max(xler) > GENISLIK - px
            or min(yler) < py or max(yler) > YUKSEKLIK - py)


def ust_govde_dik(noktalar):
    """Bas omuzlarin ustunde ve govde dik mi? (kalca gorunmese de)"""
    omuz = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
    if omuz is None or BURUN not in noktalar:
        return False
    bx, by = noktalar[BURUN]
    yukari = omuz[1] - by
    if yukari <= 0:
        return False
    return math.degrees(math.atan2(abs(bx - omuz[0]), yukari)) < UST_DIK_ACISI


# ------------------------- TAVAN KAMERASI -------------------------
# Tavandan dik bakan kamerada yuksekteki nokta goruntu merkezinden daha uzakta
# gorunur (perspektif). Ayakta duran birinin omzu, kalcasinin tam ustundedir ama
# goruntuda merkezden disa dogru biraz kaymis gorunur. dikey_sapma() bu beklenen
# kaymayi hesaba katar: omuz kalcanin ustundeyse ~0, kisi yatiyorsa govde boyu kadar.

def dikey_sapma(ust, ust_z, alt, alt_z):
    """'ust' eklem 'alt' eklemin tam ustunde olsaydi goruntude nerede olurdu?
    Gercek konumla bu tahmin arasindaki uzaklik (piksel)."""
    cx, cy = GORUNTU_MERKEZI[0] * GENISLIK, GORUNTU_MERKEZI[1] * YUKSEKLIK
    H = TAVAN_YUKSEKLIGI_M
    k = (H - alt_z) / max(H - ust_z, 0.3)
    return math.hypot(ust[0] - (cx + (alt[0] - cx) * k), ust[1] - (cy + (alt[1] - cy) * k))


def omuz_genisligi(noktalar):
    """Yukaridan omuz genisligi (piksel). Kisi alcaldikca kameradan uzaklasir,
    omuzlari kuculur: ayakta ~1, yerde yatarken ~0.55 (3 m tavanda)."""
    if SOL_OMUZ in noktalar and SAG_OMUZ in noktalar:
        return math.dist(noktalar[SOL_OMUZ], noktalar[SAG_OMUZ])
    if SOL_KALCA in noktalar and SAG_KALCA in noktalar:
        return 1.3 * math.dist(noktalar[SOL_KALCA], noktalar[SAG_KALCA])
    return None


def _alcalma_beklenen(omuz_z):
    """Omuzlar omuz_z yuksekligindeyken beklenen alcalma orani."""
    H = TAVAN_YUKSEKLIGI_M
    return (H - EKLEM_YUKSEKLIGI["omuz"]) / max(H - omuz_z, 0.3)


def tavan_esikleri():
    """(alcak_esigi, dik_esigi). Yatarken omuzlar ~0.12 m, yerde otururken ~0.57 m,
    sandalyede ~0.95 m yukseklikte."""
    yat, otur, sandalye = (_alcalma_beklenen(0.12), _alcalma_beklenen(0.57),
                           _alcalma_beklenen(0.95))
    alcak = (yat + otur) / 2 if TAVAN_ALCAK_ORANI == "otomatik" else TAVAN_ALCAK_ORANI
    dik = (otur + sandalye) / 2 if TAVAN_DIK_ORANI == "otomatik" else TAVAN_DIK_ORANI
    return alcak, dik


def tavan_durus_olc(noktalar, ref_genislik, genislik=None):
    """Tavan kamerasi icin durus. ref_genislik: kisinin ayaktaki omuz genisligi
    (bilinmiyorsa None). genislik: bu karedeki (yumusatilmis) omuz genisligi.
    Dondurur: {"govde", "bacak", "alcalma", "yatiyor", "dik", "genislik"} ya da None."""
    omuz = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
    kalca = ortalama_nokta(noktalar, (SOL_KALCA, SAG_KALCA))
    if omuz is None or kalca is None:
        return None
    w = genislik or omuz_genisligi(noktalar)
    if w is None:
        if not ref_genislik:
            return None
        w = 0.75 * ref_genislik
    ref = max(ref_genislik or w, w)
    olcek = max(w, 0.5 * ref, 2.0)  # yan yatista omuzlar ust uste gelir, cok kuculmesin
    z = EKLEM_YUKSEKLIGI
    govde = dikey_sapma(omuz, z["omuz"], kalca, z["kalca"]) / olcek
    alcalma = w / ref
    ayak = ortalama_nokta(noktalar, (27, 28))
    diz = ortalama_nokta(noktalar, (25, 26))
    if ayak is not None:
        bacak = dikey_sapma(kalca, z["kalca"], ayak, z["ayak"]) / olcek / TAVAN_BACAK_ESIGI
    elif diz is not None:
        bacak = dikey_sapma(kalca, z["kalca"], diz, z["diz"]) / olcek / TAVAN_DIZ_ESIGI
    else:
        bacak = None  # bacaklar gorunmuyor (masa altinda vb.)
    alcak_esigi, dik_esigi = tavan_esikleri()
    govde_yatay = govde >= TAVAN_GOVDE_ESIGI
    # 1) Govde yatay VE bacaklar zeminde uzanmis. Egilme ve comelmede govde yatay
    #    olabilir ama bacaklar kalcanin altindadir.
    # 2) Kisi kameradan bakinca merkezden disa dogru (isinsal) dusmusse, perspektif
    #    govdeyi kisa gosterir; o zaman omuzlarin ne kadar alcaldigina bakilir.
    #    Ayakta referansi bilinmiyorsa (ref_genislik None) bu kullanilmaz.
    yatiyor = govde_yatay and bacak is not None and bacak >= 1.0
    if not yatiyor and ref_genislik:
        if alcalma <= 0.75 * alcak_esigi:
            yatiyor = True  # cok alcak (or. yan yatis: omuzlar ust uste)
        elif alcalma <= alcak_esigi:
            # Yerde oturan kiside govde diktir (govde kucuk); isinsal yatista ~0.5.
            yatiyor = govde >= 0.4 or bacak is None
        elif alcalma <= (alcak_esigi + dik_esigi) / 2:
            # Biraz alcalmis + govde kismen yatay + bacaklar uzanmis: yatiyor.
            # (Yerde oturan kiside govde dik, comelen kiside omuzlar daha yuksek.)
            yatiyor = govde >= 0.55 and bacak is not None and bacak >= 1.0
    dik = (not govde_yatay) and alcalma >= dik_esigi
    return {"govde": govde, "bacak": bacak, "alcalma": alcalma,
            "yatiyor": yatiyor, "dik": dik, "genislik": w}


def ust_govde_gizli_alt_govde_gorunur(noktalar):
    """Tavandan bakinca bas en ustte, en gorunur yerdir. Bas ve omuzlar
    gorunmuyor ama bacaklar gorunuyorsa kisinin ust govdesi bir seyin (masa,
    tezgah) altindadir: kisi yere yakindir."""
    ust = sum(1 for i in (BURUN, SOL_OMUZ, SAG_OMUZ) if i in noktalar)
    alt = sum(1 for i in (SOL_KALCA, SAG_KALCA, 25, 26, 27, 28) if i in noktalar)
    return ust == 0 and alt >= 2


def cikis_bolgesinde(x, y):
    for x0, y0, x1, y1 in CIKIS_BOLGELERI:
        if x0 * GENISLIK <= x <= x1 * GENISLIK and y0 * YUKSEKLIK <= y <= y1 * YUKSEKLIK:
            return True
    return False


class HareketOlcer:

    def __init__(self, pencere_sn):
        self.pencere = pencere_sn
        self.gecmis = deque()

    def olc(self, t, noktalar, boyut):
        secili = {i: noktalar[i] for i in HAREKET_NOKTALARI if i in noktalar}
        self.gecmis.append((t, secili))

        while len(self.gecmis) > 2 and t - self.gecmis[1][0] >= self.pencere:
            self.gecmis.popleft()

        t_eski, eski = self.gecmis[0]
        if len(self.gecmis) < 2 or t - t_eski < self.pencere * 0.5:
            return None

        ortak = [i for i in secili if i in eski]
        if len(ortak) < 4:
            return None

        farklar = sorted(math.dist(secili[i], eski[i]) for i in ortak)
        medyan = farklar[len(farklar) // 2]
        return medyan / boyut


class Kisi:

    def __init__(self, nokta, tum, siluet=None):
        self.nokta = nokta
        self.tum = tum
        self.siluet = siluet  # uint8 0/255 maske (insanin vucudu) ya da None
        kaynak = nokta or tum
        xler = [p[0] for p in kaynak.values()]
        yler = [p[1] for p in kaynak.values()]
        self.merkez = (sum(xler) / len(xler), sum(yler) / len(yler))
        self.boyut = max(max(xler) - min(xler), max(yler) - min(yler), 1.0)


_SILUET_CEKIRDEK = cv2.getStructuringElement(
    cv2.MORPH_ELLIPSE, (2 * SILUET_PAYI + 1, 2 * SILUET_PAYI + 1))


def siluet_al(segmentasyon, genislik, yukseklik):
    try:
        harita = segmentasyon.numpy_view()
    except Exception:
        return None
    if harita.ndim == 3:
        harita = harita[..., 0]
    if harita.shape[:2] != (yukseklik, genislik):
        harita = cv2.resize(harita, (genislik, yukseklik))
    siluet = (harita > SILUET_ESIGI).astype(np.uint8) * 255
    if not siluet.any():
        return None
    return cv2.dilate(siluet, _SILUET_CEKIRDEK)


def kisileri_al(sonuc, genislik, yukseklik):
    kisiler = []
    alt_sinir = min(MIN_GORUNURLUK, TAKIP_MIN_GORUNURLUK)
    siluetler = list(getattr(sonuc, "segmentation_masks", None) or [])
    for sira_no, poz in enumerate(sonuc.pose_landmarks or []):
        nokta, tum = {}, {}
        for no, n in enumerate(poz):
            gorunurluk = 1.0 if n.visibility is None else n.visibility
            x = min(max(n.x * genislik, -genislik), 2 * genislik)
            y = min(max(n.y * yukseklik, -yukseklik), 2 * yukseklik)
            if gorunurluk >= MIN_GORUNURLUK:
                nokta[no] = (x, y)
            if gorunurluk >= alt_sinir:
                tum[no] = (x, y)
        if nokta or tum:
            siluet = None
            if SILUET_KULLAN and sira_no < len(siluetler):
                siluet = siluet_al(siluetler[sira_no], genislik, yukseklik)
            kisiler.append(Kisi(nokta, tum, siluet))
    return kisiler


def bos_bilgi():
    return {"aci": None, "en_boy": None, "hareket": None, "yatiyor": None, "gecen": None,
            "govde": None, "bacak": None, "alcalma": None, "puan": None}


class DusmeTakipcisi:

    def __init__(self, kimlik=0):
        self.kimlik = kimlik
        self.olcer = HareketOlcer(HAREKET_PENCERESI)
        self.durum = "NORMAL"
        self.sayac_basi = None
        self.iptal_basi = None
        self.son_gorulen = None
        self.merkez = None
        self.boyut = None
        self.kisi = None
        self.goruntu = None
        self.bilgi = bos_bilgi()
        self.yazilan_durum = "NORMAL"
        self.yatis_gecmis = deque()  # (t, o karede yatiyor mu)
        self.ust_gecmis = deque()    # (t, ust govde y, boyut)
        self.son_ani_dusus = None
        self.son_yatiyor = False
        self.kenarda = False
        self.son_kenar_t = None
        self.gizli_basi = None
        self.alarm_turu = None
        self.son_kisi = None
        self.son_kisi_t = None
        self.bekleme = BEKLEME_SANIYESI
        self.genislik_gecmis = deque()  # (t, yumusatilmis omuz genisligi) - ani dusus icin
        self.ham_genislik = deque(maxlen=3)
        self.ham_genislik_t = None
        self.ref_gecmis = deque()       # (t, omuz genisligi) dik durulan karelerden
        self.govde_gecmis = deque()     # (t, govde) - hizla devrilme icin
        self.alarm_kapali = False       # uygulamadan kapatildi; kisi kalkana kadar tekrar caldirma
        self.kaybolma_basi = None       # odanin ortasinda gozden kayboldugu an
        self.kaybolma_uyarildi = False

    @property
    def supheli(self):
        return (self.durum != "NORMAL" or self.gizli_basi is not None or self.son_yatiyor
                or self.kaybolma_basi is not None)

    def sifirla(self):
        self.durum = "NORMAL"
        self.sayac_basi = None
        self.iptal_basi = None
        self.gizli_basi = None
        self.alarm_turu = None

    def ref_genislik(self):
        """Kisinin ayakta/dik oturur haldeki omuz genisligi (son TAVAN_REF_SN)."""
        if not self.ref_gecmis:
            return None
        # En buyuk deger degil: titreme yuzunden en buyuk deger hep biraz fazla cikar.
        degerler = sorted(w for _, w in self.ref_gecmis)
        return degerler[int(0.75 * (len(degerler) - 1))]

    def _alarm(self, tur, t, basi):
        if self.alarm_kapali:
            return None  # yardim geldi, alarm kapatildi; kisi kalkinca yeniden etkin
        self.durum = "ALARM"
        self.alarm_turu = tur
        self.sayac_basi = basi
        self.iptal_basi = None
        return self.olay_olustur(tur, t)

    def kayip_mi(self, t):
        if self.durum == "ALARM":
            tolerans = ALARM_KAYIP_TOLERANS_SN
        elif self.gizli_basi is not None:
            tolerans = GIZLI_BEKLEME_SN + 5.0
        elif self.kaybolma_uyarildi:
            tolerans = ALARM_KAYIP_TOLERANS_SN
        elif self.kaybolma_basi is not None:
            tolerans = KAYBOLMA_UYARI_SN + 5.0
        else:
            tolerans = KAYIP_TOLERANS_SN
        return self.son_gorulen is None or (t - self.son_gorulen) > tolerans

    def olay_olustur(self, tur, t):
        return {
            "istasyon": ISTASYON_ADI,
            "olay": tur,
            "kisi_no": self.kimlik,
            "zaman": datetime.now().isoformat(timespec="seconds"),
            "yerde_kalma_sn": round(t - (self.sayac_basi or t), 1),
        }

    def _yatis_karari(self, t, anlik):
        """Tek karelik titremeler karari bozmasin: son birkac kareye bakilir.
        True = yatiyor, False = kalkti/ayakta, None = henuz belli degil."""
        self.yatis_gecmis.append((t, anlik))
        while self.yatis_gecmis and t - self.yatis_gecmis[0][0] > YATIS_PENCERESI_SN:
            self.yatis_gecmis.popleft()
        if len(self.yatis_gecmis) < YATIS_MIN_ORNEK:
            return None
        oran = sum(1 for _, y in self.yatis_gecmis if y) / len(self.yatis_gecmis)
        if oran >= YATIS_KARAR_ORANI:
            return True
        if oran <= 1.0 - YATIS_KARAR_ORANI:
            return False
        return None

    def _dusus_izle(self, t, noktalar, boyut):
        ust = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
        if ust is None and BURUN in noktalar:
            ust = noktalar[BURUN]
        if ust is None:
            return
        onceki_y = self.ust_gecmis[-1][1] if self.ust_gecmis else None
        self.ust_gecmis.append((t, ust[1], boyut))
        while self.ust_gecmis and t - self.ust_gecmis[0][0] > ANI_DUSUS_SN:
            self.ust_gecmis.popleft()
        if len(self.ust_gecmis) < 3 or onceki_y is None:
            return
        en_ust = min(y for _, y, _ in self.ust_gecmis)
        ref = max(b for _, _, b in self.ust_gecmis)
        # Tek karelik sicrama degil: bir onceki kareden de asagi inmis olmali
        # (titreyen nokta bir asagi bir yukari gider, dusen kisi hep asagi).
        if ((ust[1] - en_ust) / max(ref, 1.0) >= ANI_DUSUS_ORANI
                and onceki_y - en_ust >= 0.25 * ref):
            if self.son_ani_dusus is None or t - self.son_ani_dusus > ANI_DUSUS_SN:
                print(f"[DUSUS] #{self.kimlik}: ani dusus algilandi")
            self.son_ani_dusus = t

    def _tavan_dusus_izle(self, t, noktalar):
        """Tavandan: kisi hizla alcalinca omuzlari kameradan uzaklasir, kuculur."""
        px, py = KENAR_TEMAS_PAYI * GENISLIK, KENAR_TEMAS_PAYI * YUKSEKLIK
        if not all(i in noktalar and px <= noktalar[i][0] <= GENISLIK - px
                   and py <= noktalar[i][1] <= YUKSEKLIK - py for i in (SOL_OMUZ, SAG_OMUZ)):
            # Omuzlardan biri gorunmuyor ya da kenarda: genislik yanlis olculur
            # (kisi kadrajdan cikarken "alcaldi" sanilmasin).
            self.genislik_gecmis.clear()
            return
        yumusak = self._yumusak_genislik(noktalar)
        self.genislik_gecmis.append((t, yumusak))
        while self.genislik_gecmis and t - self.genislik_gecmis[0][0] > ANI_DUSUS_SN:
            self.genislik_gecmis.popleft()
        if len(self.genislik_gecmis) < 3:
            return
        en_buyuk = max(g for _, g in self.genislik_gecmis)
        if yumusak <= TAVAN_ANI_ALCALMA * en_buyuk:
            if self.son_ani_dusus is None or t - self.son_ani_dusus > ANI_DUSUS_SN:
                print(f"[DUSUS] #{self.kimlik}: ani alcalma algilandi")
            self.son_ani_dusus = t

    def _merkez_kenarda(self):
        if self.merkez is None:
            return False
        x, y = self.merkez
        px, py = KENAR_PAYI * GENISLIK, KENAR_PAYI * YUKSEKLIK
        return (x < px or x > GENISLIK - px or y < py or y > YUKSEKLIK - py
                or cikis_bolgesinde(x, y))

    def _kalkti(self, t, dusus_unut=False):
        """Kisi kalkmis gorunuyor: sayac iptal, alarm ise teyitten sonra kapanir."""
        self.son_yatiyor = False
        self.alarm_kapali = False
        if dusus_unut:
            self.son_ani_dusus = None
        if self.gizli_basi is not None and self.durum != "ALARM":
            print(f"[DUSUS] #{self.kimlik}: ayakta goruldu, bekleme iptal")
            self.gizli_basi = None
        if self.durum == "SAYIYOR":
            print(f"[DUSUS] #{self.kimlik}: kalkti, sayac iptal")
            self.sifirla()
        elif self.durum == "ALARM":
            if self.iptal_basi is None:
                self.iptal_basi = t
            elif t - self.iptal_basi >= IPTAL_TEYIT_SN:
                olay = self.olay_olustur("kisi_kalkti", t)
                self.sifirla()
                return olay
        return None

    def _dik_gorunuyor(self, noktalar):
        """Kalca gorunmese de kisinin dik (ayakta/oturuyor) oldugu anlasiliyor mu?"""
        if KAMERA_YERI != "tavan":
            return ust_govde_dik(noktalar)
        ref = self.ref_genislik()
        if not ref or SOL_OMUZ not in noktalar or SAG_OMUZ not in noktalar:
            return False
        if self.son_ani_dusus is not None and self.son_gorulen - self.son_ani_dusus <= 1.5:
            return False  # dusmenin ortasinda: omuzlar henuz tam alcalmamis olabilir
        return self._yumusak_genislik(noktalar) >= tavan_esikleri()[1] * ref

    def _yumusak_genislik(self, noktalar):
        """Bu karedeki omuz genisligi, son 3 karenin ortancasi (titreme azalsin)."""
        if self.ham_genislik_t != self.son_gorulen:
            w = omuz_genisligi(noktalar)
            if w is not None:
                self.ham_genislik.append(w)
            self.ham_genislik_t = self.son_gorulen
        if not self.ham_genislik:
            return None
        return sorted(self.ham_genislik)[len(self.ham_genislik) // 2]

    def _olculemiyor(self, t, noktalar=None):
        """Kisi gorunmuyor ya da durusu olculemiyor (or. masa arkasinda)."""
        if noktalar is not None and self._dik_gorunuyor(noktalar):
            return self._kalkti(t, dusus_unut=True)  # sadece ust govde gorunuyor ama dik
        if self.durum == "ALARM":
            return None
        if self.kenarda and self.gizli_basi is not None and self.son_ani_dusus is None:
            # Bacaklari gorunurken kadraj kenarina ulasti: odadan cikiyor.
            print(f"[DUSUS] #{self.kimlik}: kenardan cikiyor, bekleme iptal")
            self.gizli_basi = None
            self.son_yatiyor = False
        if KAMERA_YERI == "tavan" and noktalar:
            if ust_govde_gizli_alt_govde_gorunur(noktalar) and not self.kenarda:
                self.son_yatiyor = True  # bas/omuz masa altinda, bacaklar disarida
            if self.gizli_basi is not None and self.boyut:
                hareket = self.olcer.olc(t, noktalar, self.boyut)
                if hareket is not None and hareket >= 2 * HAREKET_ESIGI:
                    self.gizli_basi = t  # gorunen bacaklari kipirdiyor: bilinci yerinde
        if self.durum == "SAYIYOR":
            # Yatarken durusu olculemez oldu: sayac durur, gorus disi beklemeye gecer.
            self.durum = "NORMAL"
            self.sayac_basi = None
            self.iptal_basi = None
            self.son_yatiyor = True
        if self.gizli_basi is None:
            yeni_dusus = (self.son_ani_dusus is not None
                          and t - self.son_ani_dusus <= GIZLI_PENCERE_SN)
            if ((yeni_dusus or self.son_yatiyor)
                    and not self.kenarda and not self._merkez_kenarda()):
                self.gizli_basi = t
                print(f"[DUSUS] #{self.kimlik}: gorus disinda kaldi, "
                      f"{GIZLI_BEKLEME_SN:.0f} sn bekleniyor")
            return None
        if t - self.gizli_basi >= GIZLI_BEKLEME_SN:
            return self._alarm("gorus_disi_dusme", t, self.gizli_basi)
        return None

    def _kaybolma_kontrol(self, t):
        """Kisi hic gorunmuyor, dusme isareti de yok. Kenardan/kapidan cikmadiysa
        KAYBOLMA_UYARI_SN sonra uyari ver (alarm degil)."""
        if (KAYBOLMA_UYARI_SN <= 0 or self.durum == "ALARM" or self.gizli_basi is not None
                or self.son_gorulen is None or self.kenarda or self._merkez_kenarda()):
            return None
        if self.kaybolma_basi is None:
            self.kaybolma_basi = self.son_gorulen
        if not self.kaybolma_uyarildi and t - self.kaybolma_basi >= KAYBOLMA_UYARI_SN:
            self.kaybolma_uyarildi = True
            print(f"[UYARI] #{self.kimlik}: {KAYBOLMA_UYARI_SN:.0f} sn'dir gorunmuyor "
                  "(kenardan/kapidan cikmadi)")
            olay = self.olay_olustur("kisi_gorunmuyor", t)
            olay["gorunmeyen_sn"] = round(t - self.kaybolma_basi, 1)
            return olay
        return None

    def guncelle(self, t, noktalar, tum=None):
        bilgi = bos_bilgi()
        olay = None

        if noktalar is None:
            if self.kayip_mi(t):
                self.sifirla()
                return self.durum, olay, bilgi
            if self.durum == "SAYIYOR" and t - self.son_gorulen <= KISA_KAYIP_SN:
                # Model bir iki kare kacirdi: sayac durmasin (yoksa 5 sn'lik sayac
                # her kacirilan karede bastan baslar ve alarm hic gelmeyebilir).
                return self.durum, olay, bilgi
            olay = self._olculemiyor(t)
            if olay is None:
                olay = self._kaybolma_kontrol(t)
            return self.durum, olay, bilgi
        if self.kaybolma_basi is not None:
            self.kaybolma_basi = None
            if self.kaybolma_uyarildi:
                self.kaybolma_uyarildi = False
                olay = self.olay_olustur("kisi_tekrar_goruldu", t)
        self.son_gorulen = t
        if kenara_degiyor(noktalar, tum):
            self.son_kenar_t = t
        # Kenar olcumu titrer; son 1 sn icinde kenara degdiyse kenarda say.
        self.kenarda = self.son_kenar_t is not None and t - self.son_kenar_t <= KENAR_HAFIZA_SN
        tavan = KAMERA_YERI == "tavan"
        if tavan:
            self._tavan_dusus_izle(t, noktalar)
        elif self.boyut is not None:
            self._dusus_izle(t, noktalar, self.boyut)

        olcum = durus_olc(noktalar)
        tavan_olcum = None
        if olcum is not None and tavan:
            tavan_olcum = tavan_durus_olc(noktalar, self.ref_genislik(),
                                          self._yumusak_genislik(noktalar))
        if olcum is None or (tavan and tavan_olcum is None):
            olay = self._olculemiyor(t, noktalar)
            return self.durum, olay, bilgi
        aci, en_boy, boyut, dik_oran = olcum

        if tavan:
            anlik = tavan_olcum["yatiyor"]
            if tavan_olcum["dik"] or not self.ref_gecmis:
                self.ref_gecmis.append((t, tavan_olcum["genislik"]))
            while self.ref_gecmis and t - self.ref_gecmis[0][0] > TAVAN_REF_SN:
                self.ref_gecmis.popleft()
            # Hizla devrilme: masa altina dusen kisinin ust govdesi, omuzlari
            # kuculmeden once gozden kaybolabilir; devrilmenin kendisi de isarettir.
            self.govde_gecmis.append((t, tavan_olcum["govde"]))
            while self.govde_gecmis and t - self.govde_gecmis[0][0] > ANI_DUSUS_SN:
                self.govde_gecmis.popleft()
            if (tavan_olcum["govde"] - min(g for _, g in self.govde_gecmis)
                    >= TAVAN_ANI_DEVRILME and not self.kenarda):
                if self.son_ani_dusus is None or t - self.son_ani_dusus > ANI_DUSUS_SN:
                    print(f"[DUSUS] #{self.kimlik}: hizli devrilme algilandi")
                self.son_ani_dusus = t
            bilgi.update(govde=tavan_olcum["govde"], bacak=tavan_olcum["bacak"],
                         alcalma=tavan_olcum["alcalma"], puan=tavan_olcum["govde"])
        else:
            anlik = (aci >= YATIS_ACISI and en_boy >= YATIS_EN_BOY
                     and dik_oran < YATIS_DIK_ORANI)
            bilgi.update(aci=aci, en_boy=en_boy, puan=aci / 45.0)
        karar = self._yatis_karari(t, anlik)
        hareket = self.olcer.olc(t, noktalar, boyut)
        hareketsiz = (hareket is None) or (hareket < HAREKET_ESIGI)
        bilgi.update(hareket=hareket, yatiyor=(karar is True))

        if karar is False:
            olay = self._kalkti(t)
        elif karar is True:
            self.son_yatiyor = True
            if self.gizli_basi is not None and self.durum != "ALARM":
                self.gizli_basi = None  # tekrar gorundu; asagida normal sayac isler
            if self.durum == "NORMAL":
                if hareketsiz:
                    self.durum = "SAYIYOR"
                    self.sayac_basi = t
                    self.iptal_basi = None
                    ani = (self.son_ani_dusus is not None
                           and t - self.son_ani_dusus <= DUSUS_SONRASI_PENCERE_SN)
                    self.bekleme = DUSUS_SONRASI_BEKLEME_SN if ani else BEKLEME_SANIYESI
            elif self.durum == "SAYIYOR":
                if hareketsiz:
                    self.iptal_basi = None
                    if t - self.sayac_basi >= self.bekleme:
                        olay = self._alarm("yerde_hareketsiz", t, self.sayac_basi)
                else:
                    # Yerde hareket ediyor (bilinci yerinde): teyitten sonra sayac sifirlanir.
                    if self.iptal_basi is None:
                        self.iptal_basi = t
                    elif t - self.iptal_basi >= IPTAL_TEYIT_SN:
                        self.sifirla()
                        self.bekleme = BEKLEME_SANIYESI  # kipirdadi: artik "ani dusus" sayilmaz
                        self.son_ani_dusus = None
            elif self.durum == "ALARM":
                self.iptal_basi = None

        if self.durum == "SAYIYOR":
            bilgi["gecen"] = t - self.sayac_basi
        return self.durum, olay, bilgi


def _yumusat_noktalar(yeni, eski, a, sinir):
    sonuc = {}
    for i, (x, y) in yeni.items():
        e = eski.get(i)
        if e is not None and abs(x - e[0]) + abs(y - e[1]) <= sinir:
            sonuc[i] = (a * x + (1 - a) * e[0], a * y + (1 - a) * e[1])
        else:
            sonuc[i] = (x, y)  # buyuk sicrama ya da yeni nokta: oldugu gibi
    return sonuc


def yumusat(kisi, onceki, gecen_sn):
    """Her karede bastan arama ("resim" modu) eklemleri biraz titretir;
    bir onceki kareyle harmanlayarak titremeyi azaltir. Hizli hareket
    (dusme) yumusatilmaz, cunku buyuk sicramalar oldugu gibi gecer."""
    a = ISKELET_YUMUSATMA
    if onceki is None or a >= 1.0 or gecen_sn <= 0 or gecen_sn > 0.5:
        return
    sinir = 0.15 * max(kisi.boyut, onceki.boyut)
    kisi.nokta = _yumusat_noktalar(kisi.nokta, onceki.nokta, a, sinir)
    kisi.tum = _yumusat_noktalar(kisi.tum, onceki.tum, a, sinir)


class Izleyici:

    def __init__(self):
        self.izler = {}
        self.son_kimlik = 0

    def eslestir(self, kisiler):
        adaylar = []
        for kimlik, iz in self.izler.items():
            if iz.merkez is None:
                continue
            for sira, kisi in enumerate(kisiler):
                uzaklik = math.dist(iz.merkez, kisi.merkez)
                sinir = ESLESME_MESAFESI * max(iz.boyut, kisi.boyut)
                if uzaklik <= sinir:
                    adaylar.append((uzaklik, kimlik, sira))
        adaylar.sort()

        eslesme, kullanilan = {}, set()
        for uzaklik, kimlik, sira in adaylar:
            if kimlik in eslesme or sira in kullanilan:
                continue
            eslesme[kimlik] = sira
            kullanilan.add(sira)

        # Dusmus/supheli bir kisi kalkarken iskeleti cok degisir; yakinda yeni
        # biri belirirse ayni kisi say (yoksa eski kayit "gorus disi" alarm verir).
        genis = []
        for kimlik, iz in self.izler.items():
            if kimlik in eslesme or iz.merkez is None or not iz.supheli:
                continue
            for sira, kisi in enumerate(kisiler):
                if sira in kullanilan:
                    continue
                uzaklik = math.dist(iz.merkez, kisi.merkez)
                if uzaklik <= GENIS_ESLESME * max(iz.boyut, kisi.boyut):
                    genis.append((uzaklik, kimlik, sira))
        for uzaklik, kimlik, sira in sorted(genis):
            if kimlik in eslesme or sira in kullanilan:
                continue
            eslesme[kimlik] = sira
            kullanilan.add(sira)
        return eslesme

    def guncelle(self, t, kisiler):
        eslesme = self.eslestir(kisiler)
        eslesenler = set(eslesme.values())

        for sira in range(len(kisiler)):
            if sira not in eslesenler:
                self.son_kimlik += 1
                iz = DusmeTakipcisi(self.son_kimlik)
                self.izler[iz.kimlik] = iz
                eslesme[iz.kimlik] = sira

        olaylar = []
        for kimlik, iz in list(self.izler.items()):
            sira = eslesme.get(kimlik)
            if sira is None:
                iz.kisi = None
                _, olay, iz.bilgi = iz.guncelle(t, None)
            else:
                kisi = kisiler[sira]
                yumusat(kisi, iz.son_kisi, t - (iz.son_kisi_t or t))
                iz.kisi = kisi
                iz.son_kisi, iz.son_kisi_t = kisi, t
                iz.merkez, iz.boyut = kisi.merkez, kisi.boyut
                iz.goruntu = (kisiler, sira)
                _, olay, iz.bilgi = iz.guncelle(t, kisi.nokta, kisi.tum)
            if olay is not None:
                olaylar.append((iz, olay))
            if iz.kayip_mi(t):
                del self.izler[kimlik]
        return olaylar

    def alarmlari_kapat(self):
        for iz in self.izler.values():
            # Yerde/gorus disinda olan kisi icin (yardimcilar yaninda) alarm
            # 5 sn sonra yeniden calmasin; kisi kalkinca normale doner.
            iz.alarm_kapali = iz.durum != "NORMAL" or iz.supheli
            iz.sifirla()
            iz.son_yatiyor = False
            iz.son_ani_dusus = None
            iz.yatis_gecmis.clear()

    def en_kritik(self):
        oncelik = {"ALARM": 2, "SAYIYOR": 1, "NORMAL": 0}
        en_iyi, en_puan = None, None
        for iz in self.izler.values():
            p = iz.bilgi["puan"] if iz.bilgi["puan"] is not None else -1
            puan = (oncelik[iz.durum], p)
            if en_puan is None or puan > en_puan:
                en_iyi, en_puan = iz, puan
        return en_iyi


def yazi_yaz(resim, metin, konum, renk, olcek=0.35):
    kalin = 2 if olcek >= 0.5 else 1
    cv2.putText(resim, metin, konum, FONT, olcek, (0, 0, 0), kalin + 3, cv2.LINE_AA)
    cv2.putText(resim, metin, konum, FONT, olcek, renk, kalin, cv2.LINE_AA)


def insan_maskesi(maske, kisi):
    siluet = getattr(kisi, "siluet", None)
    if siluet is not None:
        # Vucut silueti + bas cevresi (sac/yuz maskeden tasmasin diye kucuk daire).
        cv2.bitwise_or(maske, siluet, dst=maske)
        noktalar = kisi.tum or kisi.nokta
        bas = [noktalar[i] for i in range(0, 11) if i in noktalar]
        if bas:
            pts = np.array(bas, dtype=np.float32)
            cx, cy = pts.mean(axis=0)
            r = max(10, int(0.12 * kisi.boyut))
            cv2.circle(maske, (int(cx), int(cy)), r, 255, -1)
        return
    noktalar = dict(kisi.tum or kisi.nokta)
    omuz = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
    if BURUN in noktalar and omuz is not None:
        bx, by = noktalar[BURUN]
        noktalar["bas_ustu"] = (bx + 0.8 * (bx - omuz[0]), by + 0.8 * (by - omuz[1]))
    if not noktalar:
        return
    pts = np.array(list(noktalar.values()), dtype=np.float32)
    boyut = max(float(pts[:, 0].max() - pts[:, 0].min()),
                float(pts[:, 1].max() - pts[:, 1].min()), 1.0)
    pay = max(8, int(ARKA_INSAN_PAYI * boyut))
    kabuk = cv2.convexHull(pts).astype(np.int32)
    cv2.fillConvexPoly(maske, kabuk, 255)
    cv2.polylines(maske, [kabuk], True, 255, 2 * pay + 1)
    for x, y in pts.astype(np.int32):
        cv2.circle(maske, (int(x), int(y)), pay, 255, -1)


class ArkaPlan:
    """Canli goruntunun insansiz son hali. Insan bolgeleri hic islenmez."""

    def __init__(self, genislik, yukseklik):
        self.boyut = (yukseklik, genislik)
        self._sifirla()
        if os.path.exists(ARKA_PLAN_DOSYASI):
            resim = cv2.imread(ARKA_PLAN_DOSYASI)
            if resim is not None and resim.shape[:2] == self.boyut:
                self.resim[:] = resim
                self.bilinen[:] = 255
                print("[ARKA PLAN] Kayitli atolye resmi yuklendi, canli guncellenecek.")

    def _sifirla(self):
        h, w = self.boyut
        self.resim = np.zeros((h, w, 3), dtype=np.uint8)
        self.bilinen = np.zeros((h, w), dtype=np.uint8)
        self.onceki = None
        self.son_kayit = None
        self._dolgu = None
        self._dolgu_t = None
        self._ek = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * ARKA_EK_PAY + 1, 2 * ARKA_EK_PAY + 1))

    def sifirla_ve_yeniden_ogren(self):
        self._sifirla()
        print("[ARKA PLAN] Ortam resmi sifirlandi, bastan ogreniliyor.")

    def bilinen_orani(self):
        return cv2.countNonZero(self.bilinen) / self.bilinen.size

    def guncelle(self, t, kare, insan):
        """insan: gizlenecek maske (uint8) ya da kisi listesi."""
        if not isinstance(insan, np.ndarray):
            maske = np.zeros(self.boyut, dtype=np.uint8)
            for kisi in insan:
                insan_maskesi(maske, kisi)
            insan = maske
        if self.son_kayit is None:
            self.son_kayit = t
        yasak = cv2.dilate(insan, self._ek) > 0
        if self.onceki is not None:
            # O an kipirdayan piksel (yeni giren, hizli kol) islenmez.
            yasak |= cv2.absdiff(kare, self.onceki).max(axis=2) > ARKA_HAREKET_ESIGI
        self.onceki = kare.copy()
        yaz = ~yasak
        np.copyto(self.resim, kare, where=yaz[..., None])
        self.bilinen[yaz] = 255

        if t - self.son_kayit >= ARKA_KAYDET_SN and self.bilinen_orani() > 0.95:
            self.son_kayit = t
            try:
                cv2.imwrite(ARKA_PLAN_DOSYASI, self.goruntu(t))
            except Exception as hata:
                print("[HATA] Arka plan kaydedilemedi:", hata)

    def goruntu(self, t=None):
        """Ortam resmi; hic gorulmemis yerler cevreden tahminle doldurulur."""
        bilinmeyen = self.bilinen == 0
        if not bilinmeyen.any():
            return self.resim
        if not self.bilinen.any():
            return np.full_like(self.resim, ISKELET_ZEMIN_RENGI)
        if (self._dolgu is None or t is None or self._dolgu_t is None
                or t - self._dolgu_t >= ARKA_DOLGU_SN):
            # Kucuk boyutta (80x60) doldur: Pi 3'te birkac ms.
            h, w = self.boyut
            kucuk = cv2.resize(self.resim, (w // 4, h // 4), interpolation=cv2.INTER_AREA)
            km = cv2.resize(self.bilinen, (w // 4, h // 4), interpolation=cv2.INTER_AREA)
            km = (km < 250).astype(np.uint8) * 255
            dolu = cv2.inpaint(kucuk, km, 5, cv2.INPAINT_TELEA)
            dolu = cv2.GaussianBlur(dolu, (5, 5), 0)
            self._dolgu = cv2.resize(dolu, (w, h), interpolation=cv2.INTER_LINEAR)
            self._dolgu_t = t
        resim = self.resim.copy()
        resim[bilinmeyen] = self._dolgu[bilinmeyen]
        return resim


class MqttBaglanti:
    """Pi'deki broker'a baglanir; olaylari yayinlar, komut konusunu dinler.
    Broker o an yoksa arka planda tekrar tekrar baglanmayi dener."""

    def __init__(self):
        self.istemci = None
        self.komutlar = deque()
        self.bagli = False
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            print("[MQTT] paho-mqtt kurulu degil; MQTT kapali (pip install paho-mqtt).")
            return
        try:
            istemci = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id=f"istasyon-{ISTASYON_ADI}")
        except AttributeError:
            istemci = mqtt.Client(client_id=f"istasyon-{ISTASYON_ADI}")
        istemci.will_set(f"{MQTT_KONU_KOKU}/durum",
                         json.dumps({"istasyon": ISTASYON_ADI, "olay": "cevrimdisi"}),
                         qos=1, retain=True)
        istemci.on_connect = self._baglandi
        istemci.on_disconnect = self._koptu
        istemci.on_message = self._mesaj
        istemci.reconnect_delay_set(1, 30)
        try:
            istemci.connect_async(MQTT_SUNUCU, MQTT_PORT, 30)
            istemci.loop_start()
        except Exception as hata:
            print(f"[MQTT] Baslatilamadi ({hata}); MQTT kapali.")
            return
        self.istemci = istemci

    def _baglandi(self, istemci, _veri, _bayrak, kod, *_):
        if getattr(kod, "is_failure", kod != 0):
            print("[MQTT] Baglanti reddedildi:", kod)
            return
        self.bagli = True
        istemci.subscribe(f"{MQTT_KONU_KOKU}/komut", qos=1)
        self.yayinla("durum", {"istasyon": ISTASYON_ADI, "olay": "cevrimici"}, saklansin=True)
        print(f"[MQTT] Baglandi: {MQTT_SUNUCU}:{MQTT_PORT}, konular {MQTT_KONU_KOKU}/...")

    def _koptu(self, *_):
        if self.bagli:
            print("[MQTT] Baglanti koptu, tekrar denenecek.")
        self.bagli = False

    def _mesaj(self, _istemci, _veri, mesaj):
        metin = mesaj.payload.decode("utf-8", "ignore").strip()
        try:
            metin = json.loads(metin).get("komut", metin)
        except (ValueError, AttributeError):
            pass
        self.komutlar.append(str(metin).strip().lower())

    def yayinla(self, alt_konu, veri, saklansin=False):
        if self.istemci is None:
            return
        self.istemci.publish(f"{MQTT_KONU_KOKU}/{alt_konu}",
                             json.dumps(veri, ensure_ascii=False), qos=1, retain=saklansin)

    def kapat(self):
        if self.istemci is None:
            return
        if self.bagli:
            bilgi = self.istemci.publish(
                f"{MQTT_KONU_KOKU}/durum",
                json.dumps({"istasyon": ISTASYON_ADI, "olay": "cevrimdisi"}),
                qos=1, retain=True)
            try:
                bilgi.wait_for_publish(2)
            except Exception:
                pass
        self.bagli = False
        self.istemci.loop_stop()
        self.istemci.disconnect()


class KomutDinleyici:
    """Disaridan gelen komutlari toplar (MQTT ve tetik dosyasi)."""

    def __init__(self, mqtt=None):
        self.mqtt = mqtt

    def al(self):
        komutlar = []
        if self.mqtt is not None:
            while self.mqtt.komutlar:
                komutlar.append(self.mqtt.komutlar.popleft())
        tetik = os.path.join(KLASOR, ARKA_SIFIRLA_TETIK_DOSYASI)
        if os.path.exists(tetik):
            try:
                os.remove(tetik)
            except OSError:
                pass
            komutlar.append("arka_plan_kaydet")
        return komutlar


def arduino_satiri_coz(satir):
    """Arduino'dan gelen satiri olaya cevirir.
    Protokol (Arduino -> Pi, satir satir, 9600 baud):
      HAZIR                      acildi
      ISINIYOR kalan=45          sensorler isiniyor (sn)
      OLCUM gaz=412 duman=300    periyodik olcum
      ALARM gaz=612              esik asildi (ya da: ALARM duman=700)
      TEMIZ gaz                  deger normale dondu (ya da: TEMIZ duman)
      SUSTURULDU                 buzzer susturuldu
      ACIL / ACIL_IPTAL          acil durum butonuna basildi / iptal edildi
    """
    parcalar = satir.strip().split()
    if not parcalar:
        return None
    komut, degerler = parcalar[0].upper(), {}
    for parca in parcalar[1:]:
        if "=" in parca:
            anahtar, deger = parca.split("=", 1)
            try:
                degerler[anahtar.lower()] = int(deger)
            except ValueError:
                degerler[anahtar.lower()] = deger
        else:
            degerler[parca.lower()] = None
    if komut == "HAZIR":
        return {"olay": "arduino_hazir"}
    if komut == "ISINIYOR":
        return {"olay": "sensor_isiniyor", **degerler}
    if komut == "OLCUM":
        return {"olay": "olcum", **degerler}
    if komut in ("ALARM", "TEMIZ"):
        for tur in ("gaz", "duman"):
            if tur in degerler:
                sonek = "alarmi" if komut == "ALARM" else "temiz"
                olay = {"olay": f"{tur}_{sonek}"}
                if degerler[tur] is not None:
                    olay["deger"] = degerler[tur]
                return olay
    if komut == "SUSTURULDU":
        return {"olay": "buzzer_susturuldu"}
    if komut == "ACIL":
        return {"olay": "acil_buton"}
    if komut == "ACIL_IPTAL":
        return {"olay": "acil_buton_iptal"}
    return None


class Arduino:
    """USB seri ile Arduino. Okuma ayri bir is parcaciginda yapilir;
    kablo cikarilip takilirsa kendiliginden yeniden baglanir."""

    def __init__(self):
        self.seri = None
        self.gelen = deque()
        self.calisiyor = False
        self.kilit = threading.Lock()
        try:
            import serial  # pyserial
            import serial.tools.list_ports
        except ImportError:
            print("[ARDUINO] pyserial kurulu degil; Arduino kapali (pip install pyserial).")
            return
        self.serial = serial
        self.calisiyor = True
        self.is_parcacigi = threading.Thread(target=self._dongu, daemon=True)
        self.is_parcacigi.start()

    def _port_bul(self):
        if ARDUINO_PORT != "otomatik":
            return ARDUINO_PORT
        for port in self.serial.tools.list_ports.comports():
            ad = f"{port.device} {port.description} {port.manufacturer or ''}".lower()
            if any(k in ad for k in ("ttyacm", "ttyusb", "arduino", "ch340", "usb serial")):
                return port.device
        return None

    def _dongu(self):
        uyarildi = False
        while self.calisiyor:
            if self.seri is None:
                port = self._port_bul()
                try:
                    if port is None:
                        raise OSError("Arduino portu bulunamadi")
                    seri = self.serial.Serial(port, ARDUINO_HIZ, timeout=1,
                                              write_timeout=1)
                    with self.kilit:
                        self.seri = seri
                    print(f"[ARDUINO] Baglandi: {port}")
                    uyarildi = False
                except Exception as hata:
                    if not uyarildi:
                        print(f"[ARDUINO] Baglanilamadi ({hata}); 5 sn'de bir denenecek.")
                        uyarildi = True
                    time.sleep(5)
                    continue
            try:
                satir = self.seri.readline().decode("ascii", "ignore").strip()
                if satir:
                    self.gelen.append(satir)
            except Exception as hata:
                if not self.calisiyor:
                    break
                print(f"[ARDUINO] Baglanti koptu ({hata}).")
                with self.kilit:
                    try:
                        self.seri.close()
                    except Exception:
                        pass
                    self.seri = None
                self.gelen.append("KOPTU")

    def gonder(self, komut):
        with self.kilit:
            if self.seri is None:
                return False
            try:
                self.seri.write((komut + "\n").encode("ascii"))
                return True
            except Exception as hata:
                print(f"[ARDUINO] Yazilamadi ({hata}).")
                return False

    def al(self):
        satirlar = []
        while self.gelen:
            satirlar.append(self.gelen.popleft())
        return satirlar

    def kapat(self):
        self.calisiyor = False
        if self.seri is not None:
            try:
                self.seri.close()
            except Exception:
                pass


def gizlenecek_maske(t, kisiler, izleyici):
    """Bu karede silinecek (insan olan / olabilecek) bolgeler."""
    maske = np.zeros((YUKSEKLIK, GENISLIK), dtype=np.uint8)
    for kisi in kisiler:
        insan_maskesi(maske, kisi)
    for iz in izleyici.izler.values():
        if iz.kisi is not None or iz.son_kisi is None:
            continue
        yakin_zamanda = t - iz.son_kisi_t <= GIZLEME_HAFIZA_SN
        if yakin_zamanda or iz.supheli:
            insan_maskesi(maske, iz.son_kisi)
    return maske


def canli_sahne(kare, maske, arka_plan):
    """Canli kare; insan bolgeleri ortamin insansiz son haliyle degistirilir."""
    if arka_plan is not None:
        dolgu = arka_plan.goruntu(time.monotonic())
    else:
        dolgu = np.full_like(kare, ISKELET_ZEMIN_RENGI)
    if not CANLI_GORUNTU:
        return dolgu.copy()
    sahne = kare.copy()
    np.copyto(sahne, dolgu, where=(maske > 0)[..., None])
    return sahne


def iskelet_resmi(iz, zemin=None):
    """Alarm resmi: zemin (canli sahne, insanlar silinmis) + iskeletler."""
    kisiler, sira = iz.goruntu
    k = ISKELET_RESMI_OLCEK
    w, h = GENISLIK * k, YUKSEKLIK * k
    if zemin is not None:
        resim = cv2.resize(zemin, (w, h), interpolation=cv2.INTER_LINEAR)
    else:
        resim = np.full((h, w, 3), ISKELET_ZEMIN_RENGI, dtype=np.uint8)

    def olcekle(noktalar):
        return {i: (p[0] * k, p[1] * k) for i, p in noktalar.items()}

    for i, kisi in enumerate(kisiler):
        if i != sira:
            iskelet_ciz(resim, olcekle(kisi.nokta), ISKELET_RENGI, (0, 200, 0))
    dusen = kisiler[sira]
    dusen_nokta = olcekle(dusen.nokta)
    iskelet_ciz(resim, dusen_nokta, ISKELET_RENGI, (0, 0, 255))

    xler = [p[0] for p in dusen_nokta.values()] or [dusen.merkez[0] * k]
    yler = [p[1] for p in dusen_nokta.values()] or [dusen.merkez[1] * k]
    ex = int(min(max((min(xler) + max(xler)) / 2 - 40, 2), w - 100))
    ey = int(min(max(min(yler) - 10, 16), h - 4))
    yazi_yaz(resim, f"DUSTU #{iz.kimlik}", (ex, ey), (0, 220, 255), 0.6)
    damga = f"{ISTASYON_ADI}  {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}"
    yazi_yaz(resim, damga, (6, h - 8), (255, 255, 255), 0.5)

    basarili, tampon = cv2.imencode(
        ".jpg", resim, [int(cv2.IMWRITE_JPEG_QUALITY), ISKELET_RESMI_KALITE])
    return resim, (tampon.tobytes() if basarili else None)


def _tam(p):
    return (int(p[0]), int(p[1]))


def iskelet_ciz(tuval, noktalar, cizgi_renk=ISKELET_RENGI, nokta_renk=(0, 0, 255),
                kalinlik=3):
    if not noktalar:
        return
    cizgiler = [(_tam(noktalar[a]), _tam(noktalar[b])) for a, b in BAGLANTILAR
                if a in noktalar and b in noktalar]
    for p1, p2 in cizgiler:
        cv2.line(tuval, p1, p2, ISKELET_KENAR_RENGI, kalinlik + 2, cv2.LINE_AA)
    for p1, p2 in cizgiler:
        cv2.line(tuval, p1, p2, cizgi_renk, kalinlik, cv2.LINE_AA)
    for p in noktalar.values():
        cv2.circle(tuval, _tam(p), kalinlik + 1, ISKELET_KENAR_RENGI, -1, cv2.LINE_AA)
        cv2.circle(tuval, _tam(p), kalinlik, nokta_renk, -1, cv2.LINE_AA)


DURUM_RENKLERI = {"NORMAL": (0, 255, 0), "SAYIYOR": (0, 165, 255), "ALARM": (0, 0, 255)}


def canli_ciz(tuval, izleyici, k=1, t=None):
    for iz in izleyici.izler.values():
        kisi = iz.kisi
        if kisi is None and t is not None and iz.son_kisi is not None \
                and t - iz.son_kisi_t <= CIZIM_HAFIZA_SN:
            kisi = iz.son_kisi  # model bu kareyi kacirdi; iskelet yanip sonmesin
        if kisi is None:
            continue
        renk = DURUM_RENKLERI[iz.durum]
        iskelet_ciz(tuval, {i: (p[0] * k, p[1] * k) for i, p in kisi.nokta.items()},
                    ISKELET_RENGI, renk)
        x, y = kisi.merkez
        yazi_yaz(tuval, f"#{iz.kimlik}", (int(x * k) + 6, int(y * k)), renk, 0.55)


def bilgi_yaz(tuval, izleyici, t, kisi_sayisi):
    izler = list(izleyici.izler.values())
    alarm = [iz for iz in izler if iz.durum == "ALARM"]
    sayan = [iz for iz in izler if iz.durum == "SAYIYOR"]
    if alarm:
        durum = "ALARM"
        metin = "ALARM  #" + ",".join(str(iz.kimlik) for iz in alarm)
    elif sayan:
        iz = max(sayan, key=lambda i: t - i.sayac_basi)
        durum = "SAYIYOR"
        metin = f"SAYIYOR #{iz.kimlik}  {t - iz.sayac_basi:.1f}/{iz.bekleme:g} sn"
    else:
        gizli = [iz for iz in izler if iz.gizli_basi is not None]
        if gizli:
            iz = gizli[0]
            durum = "SAYIYOR"
            metin = (f"GORUS DISI #{iz.kimlik}  "
                     f"{t - iz.gizli_basi:.0f}/{GIZLI_BEKLEME_SN:.0f} sn")
        else:
            durum, metin = "NORMAL", "NORMAL"
            kayip = [iz for iz in izler if iz.kaybolma_basi is not None]
            if kayip and KAYBOLMA_UYARI_SN > 0:
                iz = kayip[0]
                metin = (f"GORUNMUYOR #{iz.kimlik}  "
                         f"{min(t - iz.kaybolma_basi, KAYBOLMA_UYARI_SN):.0f}/"
                         f"{KAYBOLMA_UYARI_SN:.0f} sn")
    cv2.putText(tuval, metin, (10, 32), FONT, 0.9, (0, 0, 0), 5)
    cv2.putText(tuval, metin, (10, 32), FONT, 0.9, DURUM_RENKLERI[durum], 2)

    satir = f"kisi:{kisi_sayisi}"
    iz = izleyici.en_kritik()
    if iz is not None and iz.bilgi["puan"] is not None:
        b = iz.bilgi
        hareket = "-" if b["hareket"] is None else f"{b['hareket']:.3f}"
        if b["govde"] is not None:
            bacak = "-" if b["bacak"] is None else f"{b['bacak']:.1f}"
            satir += (f"  #{iz.kimlik} govde:{b['govde']:.1f} bacak:{bacak} "
                      f"alcalma:{b['alcalma']:.2f} hareket:{hareket}")
        else:
            satir += (f"  #{iz.kimlik} aci:{b['aci']:.0f} "
                      f"en/boy:{b['en_boy']:.2f} hareket:{hareket}")
        if iz.bilgi["yatiyor"]:
            satir += " YATIYOR"
    yazi_yaz(tuval, satir, (10, tuval.shape[0] - 12), (230, 230, 230), 0.5)


def ekran_var_mi():
    if sys.platform.startswith("linux"):
        return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    return True


class Paylasim:
    """Pencere (ana is parcacigi) ile isleme is parcacigi arasindaki ortak bilgi."""

    def __init__(self):
        self.kilit = threading.Lock()
        self.dur = threading.Event()
        self.tuval = None          # pencerede gosterilecek son resim
        self.kanit = None          # yeni alarm resmi (ayri pencerede gosterilir)
        self.arka_sifirla = False  # pencerede "k" tusuna basildi
        self.adim = "baslatiliyor"
        self.adim_basi = time.monotonic()

    def adim_ayarla(self, ad):
        self.adim, self.adim_basi = ad, time.monotonic()


def isleme_dongusu(p, goster):
    """Kamera + iskelet + dusme kontrolu + MQTT + Arduino. Ayri is parcaciginda
    calisir; burada bir sey yavaslasa bile pencere donmaz."""
    global MQTT
    kamera = arduino = None
    try:
        p.adim_ayarla("kamera acma")
        try:
            kamera = Kamera()
        except RuntimeError as hata:
            print("[HATA]", hata)
            return

        izleyici = Izleyici()
        arka_plan = ArkaPlan(GENISLIK, YUKSEKLIK) if ARKA_PLAN_KULLAN else None
        resim_modu = ISKELET_MODU != "video"
        print(f"[AYAR] {'Raspberry Pi' if PI_MI else 'Bilgisayar'}: "
              f"model={MODEL_TURU}, hedef {HEDEF_FPS} kare/sn, "
              f"iskelet modu={'resim' if resim_modu else 'video'}")
        p.adim_ayarla("MQTT")
        MQTT = MqttBaglanti() if MQTT_KULLAN else None
        komutlar = KomutDinleyici(MQTT)
        arduino = Arduino() if ARDUINO_KULLAN else None
        arka_sifirla_iste = False
        arduinoya_dusme = None  # Arduino'ya en son bildirilen dusme durumu
        son_ping = 0.0
        secenekler = vision.PoseLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=MODEL_DOSYASI),
            running_mode=(vision.RunningMode.IMAGE if resim_modu
                          else vision.RunningMode.VIDEO),
            num_poses=EN_FAZLA_KISI,
            min_pose_detection_confidence=0.5,
            min_pose_presence_confidence=0.5,
            min_tracking_confidence=0.5,
            output_segmentation_masks=SILUET_KULLAN,
        )

        kare_suresi = 1.0 / HEDEF_FPS
        okuma_hatasi = 0
        rapor_zamani = time.monotonic()
        rapor_kare = 0

        p.adim_ayarla("model yukleme")
        with vision.PoseLandmarker.create_from_options(secenekler) as iskelet_bulucu:
            print(f"[BASLADI] En fazla {EN_FAZLA_KISI} kisi izlenecek. Cikmak icin Ctrl+C"
                  + (" (ya da pencerede q)." if goster else "."))
            while not p.dur.is_set():
                dongu_basi = time.monotonic()

                p.adim_ayarla("kamera okuma")
                kare = kamera.oku()
                if kare is None:
                    okuma_hatasi += 1
                    if okuma_hatasi >= 30:
                        print("[HATA] Kameradan goruntu alinamiyor, cikiliyor.")
                        break
                    p.dur.wait(0.1)
                    continue
                okuma_hatasi = 0

                p.adim_ayarla("iskelet bulma (MediaPipe)")
                rgb = cv2.cvtColor(kare, cv2.COLOR_BGR2RGB)
                mp_goruntu = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                if resim_modu:
                    sonuc = iskelet_bulucu.detect(mp_goruntu)
                else:
                    sonuc = iskelet_bulucu.detect_for_video(
                        mp_goruntu, int(time.monotonic() * 1000))

                p.adim_ayarla("dusme kontrolu")
                t = time.monotonic()
                kisiler = kisileri_al(sonuc, GENISLIK, YUKSEKLIK)
                olaylar = izleyici.guncelle(t, kisiler)
                with p.kilit:
                    if p.arka_sifirla:
                        arka_sifirla_iste, p.arka_sifirla = True, False
                for komut in komutlar.al():
                    print("[KOMUT] Geldi:", komut)
                    if komut == "arka_plan_kaydet":
                        arka_sifirla_iste = True
                    elif komut == "sustur" and arduino is not None:
                        arduino.gonder("SUSTUR")
                    elif komut == "alarm_kapat":
                        # Uygulamadan "yardim geldi / alarmi kapat"
                        izleyici.alarmlari_kapat()
                        if arduino is not None:
                            arduino.gonder("SIFIRLA")
                        guvenli_gonder({"istasyon": ISTASYON_ADI, "olay": "alarm_kapatildi",
                                        "zaman": datetime.now().isoformat(timespec="seconds")})
                    else:
                        print("[KOMUT] Bilinmeyen komut:", komut)

                if arduino is not None:
                    for satir in arduino.al():
                        if satir == "KOPTU":
                            olay = {"olay": "arduino_koptu"}
                            arduinoya_dusme = None
                        else:
                            olay = arduino_satiri_coz(satir)
                            if olay is None:
                                print("[ARDUINO] Anlasilmayan satir:", satir)
                                continue
                            if olay["olay"] == "arduino_hazir":
                                arduinoya_dusme = None  # durumu yeniden bildir
                        olay["istasyon"] = ISTASYON_ADI
                        olay["zaman"] = datetime.now().isoformat(timespec="seconds")
                        guvenli_gonder(olay)
                p.adim_ayarla("arka plan")
                if arka_plan is not None:
                    if arka_sifirla_iste:
                        arka_plan.sifirla_ve_yeniden_ogren()
                        guvenli_gonder({"istasyon": ISTASYON_ADI, "olay": "arka_plan_sifirlandi",
                                        "zaman": datetime.now().isoformat(timespec="seconds")})
                    arka_plan.guncelle(t, kare, gizlenecek_maske(t, kisiler, izleyici))
                arka_sifirla_iste = False

                for iz in izleyici.izler.values():
                    if iz.durum != iz.yazilan_durum:
                        print(f"[DURUM] #{iz.kimlik}: {iz.yazilan_durum} -> {iz.durum}")
                        iz.yazilan_durum = iz.durum

                p.adim_ayarla("goruntu hazirlama")
                gizle = gizlenecek_maske(t, kisiler, izleyici)
                sahne = canli_sahne(kare, gizle, arka_plan)

                for iz, olay in olaylar:
                    olay["gorunen_kisi_sayisi"] = len(kisiler)
                    if (olay["olay"] in ("yerde_hareketsiz", "gorus_disi_dusme",
                                         "kisi_gorunmuyor")
                            and ISKELET_RESMI_EKLE and iz.goruntu is not None):
                        resim, jpeg = iskelet_resmi(iz, sahne)
                        if jpeg is not None:
                            olay["iskelet_jpg_base64"] = base64.b64encode(jpeg).decode("ascii")
                            if ISKELET_DOSYAYA_KAYDET:
                                with open(os.path.join(KLASOR, "son_iskelet.jpg"), "wb") as f:
                                    f.write(jpeg)
                            if goster:
                                with p.kilit:
                                    p.kanit = resim  # pencereyi ana is parcacigi acar
                    guvenli_gonder(olay)

                p.adim_ayarla("arduino")
                if arduino is not None:
                    dusme_var = any(iz.durum == "ALARM" for iz in izleyici.izler.values())
                    if dusme_var != arduinoya_dusme:
                        if arduino.gonder("DUSME" if dusme_var else "TAMAM"):
                            arduinoya_dusme = dusme_var
                    if t - son_ping >= ARDUINO_PING_SN:
                        arduino.gonder("PING")
                        son_ping = t

                if goster:
                    # Canli pencere: canli oda goruntusu, insanlar silinmis + iskeletler.
                    k = 2  # 640x480'de ciz, yazilar net olsun
                    tuval = cv2.resize(sahne, (GENISLIK * k, YUKSEKLIK * k))
                    canli_ciz(tuval, izleyici, k, t)
                    bilgi_yaz(tuval, izleyici, t, len(kisiler))
                    with p.kilit:
                        p.tuval = tuval

                rapor_kare += 1
                if FPS_RAPOR_SN > 0 and t - rapor_zamani >= FPS_RAPOR_SN:
                    print(f"[HIZ] {rapor_kare / (t - rapor_zamani):.1f} kare/sn "
                          f"(son karede {len(kisiler)} kisi)")
                    rapor_zamani, rapor_kare = t, 0

                p.adim_ayarla("bekleme")
                kalan = kare_suresi - (time.monotonic() - dongu_basi)
                if kalan > 0:
                    p.dur.wait(kalan)
    except Exception:
        import traceback
        print("[HATA] Isleme durdu:")
        traceback.print_exc()
    finally:
        p.dur.set()
        if kamera is not None:
            kamera.kapat()
        if arduino is not None:
            arduino.kapat()
        if MQTT is not None:
            MQTT.kapat()


def bekleme_resmi(metin):
    resim = np.full((YUKSEKLIK * 2, GENISLIK * 2, 3), 40, dtype=np.uint8)
    yazi_yaz(resim, metin, (20, YUKSEKLIK), (230, 230, 230), 0.7)
    return resim


def takilma_kontrol(p, uyarilan):
    """Isleme bir adimda uzun sure takilirsa hangi adim oldugunu yazar."""
    adim, basi = p.adim, p.adim_basi
    sure = time.monotonic() - basi
    if sure >= TAKILMA_UYARI_SN and adim != "bekleme" and uyarilan != (adim, basi):
        print(f"[YAVAS] '{adim}' adimi {sure:.1f} sn'dir surmekte "
              "(pencere yine de yanit vermeye devam eder).")
        return (adim, basi)
    return uyarilan


def main():
    model_hazirla()
    goster = GORUNTU_GOSTER and ekran_var_mi()
    p = Paylasim()
    isci = threading.Thread(target=isleme_dongusu, args=(p, goster), daemon=True)
    isci.start()

    # ANA IS PARCACIGI: sadece pencere. cv2.waitKey her ~30 ms'de cagrilir, boylece
    # Windows "Python yanit vermiyor" demez (pencere 5 sn mesaj almazsa der).
    uyarilan = None
    try:
        if goster:
            cv2.namedWindow(PENCERE_ADI, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(PENCERE_ADI, 640, 480)
            bekleme = bekleme_resmi("Baslatiliyor (kamera ve model)...")
            gosterilen = 0
            while not p.dur.is_set():
                with p.kilit:
                    tuval, kanit, p.kanit = p.tuval, p.kanit, None
                cv2.imshow(PENCERE_ADI, tuval if tuval is not None else bekleme)
                if kanit is not None:
                    cv2.namedWindow(KANIT_PENCERESI, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(KANIT_PENCERESI, 640, 480)
                    cv2.imshow(KANIT_PENCERESI, kanit)
                tus = cv2.waitKey(30) & 0xFF
                if tus == ord("q"):
                    break
                if tus == ord("k"):
                    with p.kilit:
                        p.arka_sifirla = True
                gosterilen += 1
                if gosterilen > 10:
                    try:  # pencere X ile kapatildiysa cik
                        if cv2.getWindowProperty(PENCERE_ADI, cv2.WND_PROP_VISIBLE) < 1:
                            break
                    except cv2.error:
                        break
                uyarilan = takilma_kontrol(p, uyarilan)
        else:
            while isci.is_alive():
                isci.join(0.5)
                uyarilan = takilma_kontrol(p, uyarilan)
    except KeyboardInterrupt:
        print("\n[DURDU] Kullanici durdurdu.")
    finally:
        p.dur.set()
        isci.join(5)
        if goster:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
