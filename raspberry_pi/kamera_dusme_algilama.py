#!/usr/bin/env python3

# =====================================================================
#  RASPBERRY PI KODU - Kamera ile dusme algilama
#  Akilli Acil Durum Istasyonu (TUBITAK 4006-A)
#
#  Ne yapar: Kameradan iskelet cikarir (MediaPipe), dusmeyi ve gorus
#  disina dusmeyi algilar, alarm resmini (atolye + iskelet) MQTT ile
#  uygulamaya yollar, Arduino'ya seri porttan haber verir.
#  Kamera: duvarin ust kismina/tavan kosesine takili, egik asagi bakar
#  (KAMERA_YERI = "duvar"; yukseklik, egim, lens acisi ayarlanir). Dizustu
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
# "duvar": guvenlik kamerasi gibi duvarin ust kismina / tavan kosesine takili,
#          odaya EGIK asagi bakiyor (projedeki yerlesim, varsayilan).
# "tavan": tavanin ortasinda, dik asagi bakiyor.
# "yan"  : insan boyunda, yandan bakiyor (or. dizustu webcam ile deneme).
# "duvar" ve "tavan"da program kameranin yuksekligini, egimini ve lens acisini
# bilerek her eklemin odadaki yerini (metre) hesaplar. Boylece kisi kameraya
# dogru ya da kameradan uzaga dogru (goruntude kisa gorunerek) dusse de yatip
# yatmadigi anlasilir. Bu uc ayar yerinde olculup yazilmali.
KAMERA_YERI = "duvar"
KAMERA_YUKSEKLIGI_M = 2.6     # kameranin zeminden yuksekligi (metre)
KAMERA_EGIM_DERECE = 35       # goruntunun ortasinin yatayin kac derece altina baktigi
KAMERA_YATAY_ACI = 90         # lensin yatay gorus acisi (derece; urun bilgisinde yazar)
# Egim aciyi tam olcmek zordur: program, odada dik yuruyen/duran insanlara bakarak
# gercek egimi kendisi bulur (ayarin +-12 derece cevresinde) ve dosyaya kaydeder.
# Kamera yerinden oynatilirsa dosyayi silin (ya da MQTT komutu "egim_sifirla").
EGIM_OGREN = True
EGIM_OGRENME_ARALIGI = 12.0
EGIM_DOSYASI = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kamera_egimi.json")
GORUNTU_MERKEZI = (0.5, 0.5)  # optik eksenin goruntudeki yeri (genislik/boy orani)
# Ayakta ortalama bir yetiskinde eklemlerin zeminden yuksekligi (metre).
EKLEM_YUKSEKLIGI = {"omuz": 1.42, "kalca": 0.95, "diz": 0.50, "ayak": 0.08}
# Ayakta duran kiside omuz kalcanin, kalca ayak bileginin tam ustundedir. Asagidaki
# esikler "ust eklem, alt eklemin ustunden yatayda kac metre kaymis" icindir.
GOVDE_ESIGI_M = 0.28          # omuz-kalca kaymasi bundan fazlaysa govde yatay
BACAK_ESIGI_M = 0.52          # kalca-ayak bilegi kaymasi bundan fazlaysa bacaklar yerde uzanmis
DIZ_ESIGI_M = 0.30            # ayak bilegi gorunmuyorsa kalca-diz icin
# Omuz yuksekligi (metre), kisinin ayaktaki omuz genisliginden hesaplanir.
# Ayakta ~1.42, sandalyede ~0.95, comelince ~0.75, yerde otururken ~0.57, yatarken ~0.12.
OMUZ_ALCAK_M = 0.345          # bunun altindaysa kisi yerde yatiyor (yatma ile yerde oturma arasi)
OMUZ_DIK_M = 0.76             # kalca gorunmese de bunun ustundeyse kisi dik (oturuyor/ayakta)
ANI_ALCALMA_M = 0.5           # 1 sn icinde omuzlar bu kadar alcalirsa "ani dusus"
ANI_DEVRILME_M = 0.25         # 1 sn icinde omuz-kalca kaymasi bu kadar artarsa "hizla devrildi"
REF_SN = 30.0                 # kisinin omuz genisligi son 30 sn'de ayakta durdugu karelerden
GENISLIK_GUVEN_ACISI = 35     # omuz cizgisi goruntude dikeye bundan yakinsa genislik olculmez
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
#   atolye/<istasyon>/komut  : uygulamadan gelen komutlar: arka_plan_kaydet, sustur,
#                              alarm_kapat, egim_sifirla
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


# ---------------------- KAMERA GEOMETRISI (duvar/tavan) ----------------------
# Goruntudeki bir nokta, kameradan cikan bir isindir. Eklemin zeminden yuksekligini
# bilirsek (ayakta duran biri icin EKLEM_YUKSEKLIGI) isinin o yukseklikteki yatay
# duzlemi kestigi yer, eklemin odadaki yeridir (metre; kameranin tam alti 0,0).
# Ayakta duran kiside omuz, kalca ve ayak bilegi boyle hesaplaninca ayni noktaya
# duser. Yatan kiside duzlemler yanlis oldugu icin noktalar birbirinden uzaklasir.

_ogrenilen_egim = None  # EgimOgrenici'nin buldugu egim (None = ayardaki deger)


def _kamera_egimi():
    if KAMERA_YERI == "tavan":
        return 90.0
    return KAMERA_EGIM_DERECE if _ogrenilen_egim is None else _ogrenilen_egim


class EgimOgrenici:
    """Kameranin gercek egimini, dik duran/yuruyen insanlardan ogrenir.

    Dik duran kiside omuz, kalca ve ayak bilegi ayni noktanin ustundedir. Yanlis egimle
    geri izdusumde bu noktalar birbirinden kayar. Son ~300 "dik gibi gorunen" karede,
    omuz-ayak ve kalca-ayak kaymasinin ortancasini en kucuk yapan egim secilir
    (ortanca: arada comelen/egilen kareler sonucu bozmaz)."""

    ORNEK_SAYISI = 300
    ILK_HESAP = 60        # bu kadar ornek birikince ilk tahmin
    HESAP_ARALIGI = 100   # sonra her bu kadar yeni ornekte bir

    def __init__(self, dosya=None):
        global _ogrenilen_egim
        self.ornekler = deque(maxlen=self.ORNEK_SAYISI)
        self.yeni = 0
        self.dosya = dosya
        _ogrenilen_egim = None
        if dosya and os.path.exists(dosya):
            try:
                with open(dosya) as f:
                    veri = json.load(f)
                if (veri.get("ayar_egim") == KAMERA_EGIM_DERECE
                        and veri.get("yukseklik") == KAMERA_YUKSEKLIGI_M):
                    _ogrenilen_egim = float(veri["egim"])
                    print(f"[EGIM] kayitli egim: {_ogrenilen_egim:.1f} derece")
            except (OSError, ValueError, KeyError, TypeError):
                pass

    def sifirla(self):
        global _ogrenilen_egim
        _ogrenilen_egim = None
        self.ornekler.clear()
        self.yeni = 0
        if self.dosya and os.path.exists(self.dosya):
            os.remove(self.dosya)

    def ekle(self, noktalar):
        if not EGIM_OGREN or KAMERA_YERI != "duvar":
            return
        omuz = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
        kalca = ortalama_nokta(noktalar, (23, 24))
        ayak = ortalama_nokta(noktalar, (27, 28))
        if omuz is None or kalca is None or ayak is None:
            return
        boy = ayak[1] - omuz[1]
        # Goruntude kabaca dik ve boyu yeterli (uzaktaki minik iskelet gurultuludur).
        if (boy < 0.12 * YUKSEKLIK or not omuz[1] < kalca[1] < ayak[1]
                or abs(ayak[0] - omuz[0]) > 0.35 * boy):
            return
        self.ornekler.append((omuz, kalca, ayak))
        self.yeni += 1
        ilk = _ogrenilen_egim is None and len(self.ornekler) >= self.ILK_HESAP
        if ilk or self.yeni >= self.HESAP_ARALIGI and len(self.ornekler) >= self.ILK_HESAP:
            self.yeni = 0
            self.hesapla()

    def _hata(self, egim):
        global _ogrenilen_egim
        _ogrenilen_egim = egim
        h = EKLEM_YUKSEKLIGI
        kaymalar = []
        for omuz, kalca, ayak in self.ornekler:
            a = yatay_kayma(omuz, h["omuz"], ayak, h["ayak"])
            b = yatay_kayma(kalca, h["kalca"], ayak, h["ayak"])
            kaymalar.append(9.9 if a is None or b is None else a + b)
        kaymalar.sort()
        return kaymalar[len(kaymalar) // 2]

    def hesapla(self):
        global _ogrenilen_egim
        eski = _ogrenilen_egim
        adaylar = []
        e = KAMERA_EGIM_DERECE - EGIM_OGRENME_ARALIGI
        while e <= KAMERA_EGIM_DERECE + EGIM_OGRENME_ARALIGI + 1e-6:
            adaylar.append((self._hata(e), e))
            e += 0.5
        hata, en_iyi = min(adaylar)
        if hata > 0.25:  # dik insan bulunamadi ya da ayarlar (yukseklik, lens) cok farkli
            _ogrenilen_egim = eski
            return
        _ogrenilen_egim = en_iyi
        if eski is None or abs(eski - en_iyi) >= 0.5:
            print(f"[EGIM] ogrenilen egim: {en_iyi:.1f} derece (ayar {KAMERA_EGIM_DERECE})")
        if self.dosya:
            try:
                with open(self.dosya, "w") as f:
                    json.dump({"egim": en_iyi, "ayar_egim": KAMERA_EGIM_DERECE,
                               "yukseklik": KAMERA_YUKSEKLIGI_M}, f)
            except OSError:
                pass


def isin(nokta):
    """Goruntu noktasindan cikan isinin yonu (dunya: x sag, y ileri, z yukari)."""
    f = (GENISLIK / 2) / math.tan(math.radians(KAMERA_YATAY_ACI / 2))
    x = (nokta[0] - GORUNTU_MERKEZI[0] * GENISLIK) / f
    y = (nokta[1] - GORUNTU_MERKEZI[1] * YUKSEKLIK) / f
    e = math.radians(_kamera_egimi())
    s, c = math.sin(e), math.cos(e)
    return (x, c - y * s, -s - y * c)


def _yatay_birim(nokta):
    """Isinin, kameranin 1 m altindaki duzlemi kestigi yer (ufkun ustundeyse None)."""
    dx, dy, dz = isin(nokta)
    if dz > -1e-3:
        return None
    return (-dx / dz, -dy / dz)


def duzleme(nokta, z):
    """Goruntu noktasinin, zeminden z yuksekligindeki yatay duzlemdeki yeri (m)."""
    b = _yatay_birim(nokta)
    if b is None or z >= KAMERA_YUKSEKLIGI_M:
        return None
    d = KAMERA_YUKSEKLIGI_M - z
    return (b[0] * d, b[1] * d)


def yatay_kayma(ust, ust_z, alt, alt_z):
    """'ust' eklem 'alt' eklemin tam ustunde mi? Aradaki yatay uzaklik (m)."""
    a, b = duzleme(ust, ust_z), duzleme(alt, alt_z)
    if a is None or b is None:
        return None
    return math.dist(a, b)


def goruntuye(x, y, z):
    """Odadaki noktanin (m) goruntudeki yeri (isin()'in tersi)."""
    f = (GENISLIK / 2) / math.tan(math.radians(KAMERA_YATAY_ACI / 2))
    e = math.radians(_kamera_egimi())
    s, c = math.sin(e), math.cos(e)
    vz = z - KAMERA_YUKSEKLIGI_M
    ileri = y * c - vz * s
    if ileri < 0.05:
        return None
    asagi = -y * s - vz * c
    return (GORUNTU_MERKEZI[0] * GENISLIK + f * x / ileri,
            GORUNTU_MERKEZI[1] * YUKSEKLIK + f * asagi / ileri)


def cift_katsayisi(noktalar, sol, sag):
    """Iki eklemin (iki omuz ya da iki kalca) isinlari arasindaki yatay uzaklik,
    kameranin her 1 m altinda. Ikisi de z yuksekligindeyse aralarindaki uzaklik
    = katsayi x (kamera yuksekligi - z). Bu cizgi goruntude "dikey" gorunuyorsa
    (eklemler ust uste ya da kameraya dogru dizili) olcum guvenilmez: None."""
    if sol not in noktalar or sag not in noktalar:
        return None
    p, q = noktalar[sol], noktalar[sag]
    a, b = _yatay_birim(p), _yatay_birim(q)
    if a is None or b is None:
        return None
    # Bu noktada dikey bir cizginin goruntudeki yonu
    orta = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
    yer = duzleme(orta, 1.0)
    if yer is not None:
        u1, u2 = goruntuye(yer[0], yer[1], 1.0), goruntuye(yer[0], yer[1], 1.3)
        if u1 and u2:
            dikey = (u2[0] - u1[0], u2[1] - u1[1])
            cizgi = (q[0] - p[0], q[1] - p[1])
            nd, nc = math.hypot(*dikey), math.hypot(*cizgi)
            if nd > 1.0 and nc > 0:
                cos_aci = abs(dikey[0] * cizgi[0] + dikey[1] * cizgi[1]) / (nd * nc)
                if cos_aci > math.cos(math.radians(GENISLIK_GUVEN_ACISI)):
                    return None
    return math.dist(a, b)


def omuz_katsayisi(noktalar):
    return cift_katsayisi(noktalar, SOL_OMUZ, SAG_OMUZ)


def kalca_katsayisi(noktalar):
    return cift_katsayisi(noktalar, SOL_KALCA, SAG_KALCA)


def _yukseklik(ref, katsayi):
    if not ref or not katsayi:
        return None
    return KAMERA_YUKSEKLIGI_M - ref / max(katsayi, 1e-3)


def _yerde_yatar_gibi(omuz, kalca, ayak):
    """Omuz ve kalca yerde (z~0.12) olsaydi govde ve bacak boylari insan boyuna
    uyar miydi? (yatan kiside govde ~0.47 m, kalca-ayak ~0.85 m)"""
    s, k = duzleme(omuz, 0.12), duzleme(kalca, 0.12)
    if s is None or k is None:
        return False
    if not 0.25 <= math.dist(s, k) <= 0.8:
        return False
    if ayak is not None:
        a = duzleme(ayak, 0.08)
        if a is None or not 0.5 <= math.dist(k, a) <= 1.15:
            return False
    return True


def durus_olc_3b(noktalar, ref=None, katsayilar=None):
    """Duvar/tavan kamerasi icin durus.
    ref: (omuz genisligi, kalca genisligi) metre; kisinin ayakta durdugu karelerden
         olculur (bilinmiyorsa None).
    katsayilar: (omuz, kalca) yumusatilmis katsayilar (yoksa bu kareden).
    Dondurur: {"govde", "bacak", "omuz_y", "kalca_y", "yatiyor", "dik", "ayakta",
               "genislik"} ya da None (omuz/kalca gorunmuyor)."""
    omuz = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ))
    kalca = ortalama_nokta(noktalar, (SOL_KALCA, SAG_KALCA))
    if omuz is None or kalca is None:
        return None
    z = EKLEM_YUKSEKLIGI
    ko, kk = katsayilar or (omuz_katsayisi(noktalar), kalca_katsayisi(noktalar))
    ref_o, ref_k = ref or (None, None)
    omuz_y, kalca_y = _yukseklik(ref_o, ko), _yukseklik(ref_k, kk)
    H = KAMERA_YUKSEKLIGI_M

    def kaymalar(oz, kz):
        g = yatay_kayma(omuz, oz, kalca, kz)
        ayak = ortalama_nokta(noktalar, (27, 28))
        diz = ortalama_nokta(noktalar, (25, 26))
        b = None  # 1.0 = esik; bacaklar gorunmuyorsa (masa arkasinda) None
        if ayak is not None:
            m = yatay_kayma(kalca, kz, ayak, z["ayak"])
            b = None if m is None else m / BACAK_ESIGI_M
        elif diz is not None and kz > z["diz"]:
            m = yatay_kayma(kalca, kz, diz, z["diz"])
            b = None if m is None else m / DIZ_ESIGI_M
        return g, b

    # Ayakta varsayimi: omuz/kalca ayaktaki yuksekliklerinde. Ayakta duran kiside
    # omuz kalcanin, kalca ayak bileginin ustune duser (kaymalar ~0).
    g_ayakta, b_ayakta = kaymalar(z["omuz"], z["kalca"])
    if g_ayakta is None:
        return None
    # (Bacaklar tezgah arkasinda gizliyse yalniz govdeye bakilir.)
    ayakta = g_ayakta < 0.14 and (b_ayakta is None or b_ayakta < 0.5)
    # Tahmini yukseklikler: egik kamerada comelen/oturan kisiyi "ayakta" varsayarak
    # hesaplamak uzakta kaymalari cok buyutur; genisliklerden bulunan yukseklik
    # kullanilir (bulunamazsa ayaktaki yukseklik).
    oz = min(max(omuz_y, 0.05), H - 0.1) if omuz_y is not None else z["omuz"]
    if kalca_y is not None:
        kz = min(max(kalca_y, 0.05), H - 0.1)
    elif omuz_y is not None:
        kz = max(oz - 0.47, 0.08)
    else:
        kz = z["kalca"]
    govde, bacak = kaymalar(oz, kz)
    if govde is None:
        govde, bacak = g_ayakta, b_ayakta
    govde_yatay = govde >= GOVDE_ESIGI_M
    # 1) Govde yatay VE bacaklar yerde uzanmis (egilen/comelen kiside bacaklar
    #    kalcanin altindadir). Omuzlarin yuksekte oldugu guvenilir sekilde
    #    olculmusse (or. yerde oturan, comelen) yatmiyordur.
    # 2) Omuzlar guvenilir sekilde yere cok yakin.
    yatiyor = (govde_yatay and bacak is not None and bacak >= 1.0
               and (omuz_y is None or omuz_y <= OMUZ_ALCAK_M + 0.2))
    if yatiyor and omuz_y is None and KAMERA_YERI != "tavan":
        # Omuz yuksekligi olculemedi (kisi kameraya yandan duruyor ya da yan yatiyor).
        # Egik kamerada "ayakta" varsayimi comelen/oturan kisiyi de yatiyor gibi
        # gosterebilir; "yerde yatiyor" varsayimiyla da boylar tutmali.
        yatiyor = _yerde_yatar_gibi(omuz, kalca, ortalama_nokta(noktalar, (27, 28)))
    if (not yatiyor and omuz_y is None and KAMERA_YERI == "tavan" and not ayakta
            and bacak is not None and bacak >= 1.0):
        # Tepeden bakista yerde yatan kisinin "ayakta" varsayimiyla olculen govdesi
        # gercegin yarisi kadar kisa cikar; omuz yuksekligi de olculemediyse
        # (omuzlar kameraya dogru dizili) "yerde yatiyor" varsayimiyla boylari dene.
        yatiyor = _yerde_yatar_gibi(omuz, kalca, ortalama_nokta(noktalar, (27, 28)))
    if omuz_y is not None and omuz_y <= OMUZ_ALCAK_M:
        yatiyor = True
    dik = (not govde_yatay) and omuz_y is not None and omuz_y >= OMUZ_DIK_M
    genislik = (ko * (H - z["omuz"]) if ko else None,
                kk * (H - z["kalca"]) if kk else None)
    return {"govde": govde, "bacak": bacak, "omuz_y": omuz_y, "kalca_y": kalca_y,
            "yatiyor": yatiyor, "dik": dik, "ayakta": ayakta, "genislik": genislik}


def ust_govde_gizli_alt_govde_gorunur(noktalar):
    """Tavandan bakinca bas en ustte, en gorunur yerdir. Bas ve omuzlar
    gorunmuyor ama bacaklar gorunuyorsa kisinin ust govdesi bir seyin (masa,
    tezgah) altindadir: kisi yere yakindir."""
    ust = sum(1 for i in (BURUN, SOL_OMUZ, SAG_OMUZ) if i in noktalar)
    alt = sum(1 for i in (SOL_KALCA, SAG_KALCA, 25, 26, 27, 28) if i in noktalar)
    return ust == 0 and alt >= 2


def govde_tam_gorunur(noktalar):
    """Iki omuz ve iki kalca gorunuyor mu? (Esya arkasina gecen kiside bir kismi
    gizlenir; o zaman ani dusus olcumleri yanlis olur.)"""
    return all(i in noktalar for i in (SOL_OMUZ, SAG_OMUZ, SOL_KALCA, SAG_KALCA))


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
            "govde": None, "bacak": None, "omuz_y": None, "puan": None}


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
        self.kipirti = 0
        self.konum_gecmis = deque()
        self.dik_sonra = 0
        self.alarm_turu = None
        self.son_kisi = None
        self.son_kisi_t = None
        self.bekleme = BEKLEME_SANIYESI
        self.yukseklik_gecmis = deque()  # (t, omuz yuksekligi) - ani dusus icin
        self.ham_katsayi = (deque(maxlen=3), deque(maxlen=3))  # omuz, kalca
        self.son_katsayi = (None, None)
        self.ham_katsayi_t = None
        self.ref_gecmis = (deque(), deque())  # (t, genislik m) ayakta durulan karelerden
        self.govde_gecmis = deque()     # (t, govde) - hizla devrilme icin
        self.ham_govde = deque(maxlen=3)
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
        """(omuz, kalca) genisligi (m), kisinin ayakta durdugu karelerden (son REF_SN).
        Ortanca: titreme yuzunden en buyuk degerler hep biraz fazla cikar ve az ornekle
        (kisi yeni girdiyse) ust yuzdelik boyu cok kisa, comeleni yatiyor gosterir."""
        sonuc = []
        for gecmis in self.ref_gecmis:
            degerler = sorted(w for _, w in gecmis)
            sonuc.append(degerler[len(degerler) // 2] if degerler else None)
        return tuple(sonuc) if sonuc[0] or sonuc[1] else None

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

    def _omuz_yuksekligi(self, noktalar):
        ref = self.ref_genislik()
        if not ref:
            return None
        return _yukseklik(ref[0], self._yumusak_katsayi(noktalar)[0])

    def _alcalma_izle(self, t, noktalar):
        """Kisi hizla alcalinca (dusunce) omuz yuksekligi kisa surede cok azalir."""
        px, py = KENAR_TEMAS_PAYI * GENISLIK, KENAR_TEMAS_PAYI * YUKSEKLIK
        if not all(i in noktalar and px <= noktalar[i][0] <= GENISLIK - px
                   and py <= noktalar[i][1] <= YUKSEKLIK - py for i in (SOL_OMUZ, SAG_OMUZ)):
            # Omuzlardan biri gorunmuyor ya da kenarda: yanlis olculur
            # (kisi kadrajdan cikarken "alcaldi" sanilmasin).
            self.yukseklik_gecmis.clear()
            return
        h = self._omuz_yuksekligi(noktalar)
        if h is None or not govde_tam_gorunur(noktalar):
            # Kisi esyanin arkasina gecerken bazi eklemler gizlenir, olcum bozulur.
            return
        self.yukseklik_gecmis.append((t, h))
        while self.yukseklik_gecmis and t - self.yukseklik_gecmis[0][0] > ANI_DUSUS_SN:
            self.yukseklik_gecmis.popleft()
        if len(self.yukseklik_gecmis) < 3:
            return
        if max(y for _, y in self.yukseklik_gecmis) - h >= ANI_ALCALMA_M:
            if self.son_ani_dusus is None or t - self.son_ani_dusus > ANI_DUSUS_SN:
                print(f"[DUSUS] #{self.kimlik}: ani alcalma algilandi")
            self.son_ani_dusus = t

    def _yerinde_kayboldu(self, t):
        """Az once (0.5 sn) gorunuyordu, ayaklari gorunmuyordu ve yana yurumuyordu."""
        g = self.konum_gecmis
        if len(g) < 2 or t - g[-1][0] > 0.5 or g[-1][2] or not self.boyut:
            return False
        # Son 0.4 sn dusus hareketinin kendisidir; ondan once yerinde mi duruyordu?
        xs = [x for tt, x, _ in g if tt <= g[-1][0] - 0.35]
        return len(xs) >= 2 and max(xs) - min(xs) < 0.2 * self.boyut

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
        if KAMERA_YERI == "yan":
            return ust_govde_dik(noktalar)
        if self.son_ani_dusus is not None and self.son_gorulen - self.son_ani_dusus <= 1.5:
            return False  # dusmenin ortasinda: omuzlar henuz tam alcalmamis olabilir
        h = self._omuz_yuksekligi(noktalar)
        return h is not None and h >= OMUZ_DIK_M

    def _yumusak_katsayi(self, noktalar):
        """(omuz, kalca) katsayisi: son 3 karenin ortancasi (titreme azalsin).
        Bu karede olculemiyorsa (or. omuzlar ust uste) None."""
        if self.ham_katsayi_t != self.son_gorulen:
            sonuc = []
            for ham, k in zip(self.ham_katsayi,
                              (omuz_katsayisi(noktalar), kalca_katsayisi(noktalar))):
                if k is None:
                    sonuc.append(None)
                    continue
                ham.append(k)
                sonuc.append(sorted(ham)[len(ham) // 2])
            self.son_katsayi = tuple(sonuc)
            self.ham_katsayi_t = self.son_gorulen
        return self.son_katsayi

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
        if KAMERA_YERI != "yan" and noktalar:
            if ust_govde_gizli_alt_govde_gorunur(noktalar) and not self.kenarda:
                self.son_yatiyor = True  # bas/omuz masa altinda, bacaklar disarida
            h = self._omuz_yuksekligi(noktalar)
            if h is not None and h <= OMUZ_ALCAK_M and not self.kenarda:
                self.son_yatiyor = True  # kalcasi esya arkasinda, omuzlari yerde
            if self.gizli_basi is not None and self.boyut:
                hareket = self.olcer.olc(t, noktalar, self.boyut)
                if hareket is not None and hareket >= 2 * HAREKET_ESIGI:
                    # Gorunen bacaklari kipirdiyor: bilinci yerinde. Tek karelik
                    # gurultu/yeniden yakalama sicramasi saymasin: ust uste 2 kare.
                    self.kipirti += 1
                    if self.kipirti >= 2:
                        self.gizli_basi = t
                else:
                    self.kipirti = 0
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
            if (self.gizli_basi is None and self.durum == "NORMAL" and not self.kenarda
                    and self.son_ani_dusus is None and self._yerinde_kayboldu(t)):
                # Ayaklari esyanin arkasindayken yerinde (yana yurumeden) bir anda
                # kayboldu: tezgahin arkasina dusmus olabilir. Kalkip gorunurse iptal.
                print(f"[DUSUS] #{self.kimlik}: esya arkasinda yerinde kayboldu")
                self.son_ani_dusus = t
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
        ust = ortalama_nokta(noktalar, (SOL_OMUZ, SAG_OMUZ)) or noktalar.get(BURUN)
        if ust is not None:
            self.konum_gecmis.append((t, ust[0], 27 in noktalar or 28 in noktalar))
        while self.konum_gecmis and t - self.konum_gecmis[0][0] > 1.2:
            self.konum_gecmis.popleft()
        if kenara_degiyor(noktalar, tum):
            self.son_kenar_t = t
        # Kenar olcumu titrer; son 1 sn icinde kenara degdiyse kenarda say.
        self.kenarda = self.son_kenar_t is not None and t - self.son_kenar_t <= KENAR_HAFIZA_SN
        tavan = KAMERA_YERI != "yan"  # duvar ya da tavan: 3B geometri
        if tavan:
            self._alcalma_izle(t, noktalar)
        elif self.boyut is not None:
            self._dusus_izle(t, noktalar, self.boyut)

        olcum = durus_olc(noktalar)
        tavan_olcum = None
        if olcum is not None and tavan:
            tavan_olcum = durus_olc_3b(noktalar, self.ref_genislik(),
                                       self._yumusak_katsayi(noktalar))
        if olcum is None or (tavan and tavan_olcum is None):
            olay = self._olculemiyor(t, noktalar)
            return self.durum, olay, bilgi
        aci, en_boy, boyut, dik_oran = olcum

        if tavan:
            anlik = tavan_olcum["yatiyor"]
            if tavan_olcum["ayakta"] and not self.kenarda:
                for gecmis, w in zip(self.ref_gecmis, tavan_olcum["genislik"]):
                    if w:
                        gecmis.append((t, w))
            for gecmis in self.ref_gecmis:
                while gecmis and t - gecmis[0][0] > REF_SN:
                    gecmis.popleft()
            # Hizla devrilme: masa altina dusen kisinin ust govdesi, omuzlari
            # kuculmeden once gozden kaybolabilir; devrilmenin kendisi de isarettir.
            # (Uzaktaki kiside bir pikselin titremesi santimlerce kayma yapar:
            # son 3 karenin ortancasi kullanilir.)
            self.ham_govde.append(tavan_olcum["govde"])
            govde_y = sorted(self.ham_govde)[len(self.ham_govde) // 2]
            self.govde_gecmis.append((t, govde_y))
            while self.govde_gecmis and t - self.govde_gecmis[0][0] > ANI_DUSUS_SN:
                self.govde_gecmis.popleft()
            # Tepeden bakista yerdeki govde "ayakta" varsayimiyla ~yarisi kadar gorunur.
            devrilme_esigi = ANI_DEVRILME_M * (0.6 if KAMERA_YERI == "tavan" else 1.0)
            if (govde_y - min(g for _, g in self.govde_gecmis) >= devrilme_esigi
                    and not tavan_olcum["ayakta"] and not self.kenarda
                    and govde_tam_gorunur(noktalar)):
                if self.son_ani_dusus is None or t - self.son_ani_dusus > ANI_DUSUS_SN:
                    print(f"[DUSUS] #{self.kimlik}: hizli devrilme algilandi")
                self.son_ani_dusus = t
            if self.son_ani_dusus is not None and t > self.son_ani_dusus:
                # Ani dusus isaretinden sonra kisi yine dik/ayakta olculuyor:
                # dusmemis, olcum sapmisti (or. dolabin kenarindan gecerken).
                oy = tavan_olcum["omuz_y"]
                dik = tavan_olcum["ayakta"] or (oy is not None and oy >= OMUZ_DIK_M + 0.14)
                if dik:
                    self.dik_sonra += 1
                elif tavan_olcum["yatiyor"]:
                    self.dik_sonra = 0
                if self.dik_sonra >= 2:
                    print(f"[DUSUS] #{self.kimlik}: ani dusus sonrasi yine dik, unutuldu")
                    self.son_ani_dusus = None
                    self.dik_sonra = 0
            else:
                self.dik_sonra = 0
            bilgi.update(govde=tavan_olcum["govde"], bacak=tavan_olcum["bacak"],
                         omuz_y=tavan_olcum["omuz_y"], puan=tavan_olcum["govde"])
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

    def __init__(self, egim_dosyasi=None):
        self.izler = {}
        self.son_kimlik = 0
        self.egim = EgimOgrenici(egim_dosyasi)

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
                if (iz.durum == "NORMAL" and not iz.kenarda and not iz.son_yatiyor
                        and iz.gizli_basi is None):
                    self.egim.ekle(kisi.nokta)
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
            omuz_y = "-" if b["omuz_y"] is None else f"{b['omuz_y']:.2f}m"
            satir += (f"  #{iz.kimlik} govde:{b['govde']:.2f}m bacak:{bacak} "
                      f"omuz:{omuz_y} hareket:{hareket}")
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

        izleyici = Izleyici(EGIM_DOSYASI)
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
                    elif komut == "egim_sifirla":
                        izleyici.egim.sifirla()  # kamera yerinden oynatildi: yeniden ogren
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
