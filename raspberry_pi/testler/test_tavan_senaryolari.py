#!/usr/bin/env python3
# =====================================================================
#  TAVAN KAMERASI SENARYO TESTLERI (gercek kamera gerekmez)
#
#  Calistirma (raspberry_pi klasorunde):
#      python3 -m unittest discover -s testler -v
#  Senaryo tablosu (rapor icin):
#      python3 testler/test_tavan_senaryolari.py --rapor
#
#  Her senaryo tavana monte edilmis (3 m, dik asagi bakan, 90 derece lens,
#  320x240) kamera ile sentetik iskelet verisinden uretilir; 5 farkli rastgele
#  gurultu ile, Pi hizinda (5 kare/sn) ve bilgisayar hizinda (15 kare/sn) denenir.
# =====================================================================

import contextlib
import io
import os
import sys
import unittest

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [BURASI, os.path.dirname(BURASI)]

from types import SimpleNamespace  # noqa: E402

import numpy as np  # noqa: E402

import kamera_dusme_algilama as k  # noqa: E402
import tavan_simulasyon as s  # noqa: E402

TOHUMLAR = (1, 2, 3, 4, 5)
HIZLAR = (5, 15)
ALARMLAR = ("yerde_hareketsiz", "gorus_disi_dusme")
UYARILAR = ALARMLAR + ("kisi_gorunmuyor",)

# Oda: kamera (3.0, 2.25) noktasinin 3 m yukarisinda. Ayakta bir insanin basi
# yaklasik x 1.5-4.5 m, y 1.1-3.4 m arasinda kadrajda kalir.
KAPI = (4.75, 1.6, 5.4, 2.9)  # metre; goruntude sag kenarin biraz icinde
MASA = s.masa(3.4, 4.6, 1.5, 2.3)            # calisma masasi (ust tabla 0.75 m)
BUYUK_MASA = s.masa(1.6, 3.2, 1.2, 2.2)      # buyuk tezgah
DOLAP = s.dolap(2.9, 3.3, 1.2, 2.0, 2.2)     # 2.2 m dolap


def kos(sahne, kisiler, sure, fps, komutlar=None):
    """Senaryoyu calistirir. Dondurur: [(t, olay, kisi_no), ...]"""
    izleyici = k.Izleyici()
    olaylar = []
    komutlar = dict(komutlar or {})
    for j in range(int(sure * fps) + 1):
        t = j / fps
        sonuc = sahne.mediapipe_sonucu(kisiler, t)
        kisiler2d = k.kisileri_al(sonuc, k.GENISLIK, k.YUKSEKLIK)
        for iz, olay in izleyici.guncelle(t, kisiler2d):
            olaylar.append((round(t, 2), olay["olay"], iz.kimlik))
        for zaman in [z for z in komutlar if z <= t]:
            if komutlar.pop(zaman) == "alarm_kapat":
                izleyici.alarmlari_kapat()
                olaylar.append((round(t, 2), "alarm_kapatildi", None))
    return olaylar


def ilk_alarm(olaylar):
    """Ilk alarm ya da "kisi_gorunmuyor" uyarisi."""
    for t, olay, kimlik in olaylar:
        if olay in UYARILAR:
            return t, olay
    return None


def beklenene_uyuyor(alarm, beklenen):
    """beklenen: None ya da [(olay, en_gec_t), ...] (biri yeterli)."""
    if beklenen is None:
        return alarm is None
    return alarm is not None and any(alarm[1] == tur and alarm[0] <= en_gec
                                     for tur, en_gec in beklenen)


def _kamera(gercek_yukseklik=3.0):
    return s.TavanKamerasi(yukseklik=gercek_yukseklik)


def _kapi_bolgesi(kamera):
    """KAPI (metre) -> goruntu orani (zemin seviyesinde)."""
    x0, y0, x1, y1 = KAPI
    u0, v0 = kamera.izdusum((x0, y0, 1.0))
    u1, v1 = kamera.izdusum((x1, y1, 1.0))
    return (u0 / kamera.w, v0 / kamera.h, min(u1 / kamera.w, 1.0), v1 / kamera.h)


# ------------------------------------------------------------------
# Senaryolar: ad -> (aciklama, kurulum(tohum) -> (sahne, kisiler, sure, ayar),
#                    beklenen). beklenen: None = alarm OLMAMALI,
#                    (olay, en_gec_t) = bu alarm en gec bu anda gelmeli.
# ------------------------------------------------------------------

def _sahne(tohum, esyalar=(), kamera=None):
    return s.Sahne(kamera=kamera or _kamera(), esyalar=esyalar, tohum=tohum)


SENARYOLAR = {}


def senaryo(ad, aciklama, beklenen, sure):
    def kaydet(fn):
        SENARYOLAR[ad] = (aciklama, fn, beklenen, sure)
        return fn
    return kaydet


# ---- Dusme OLMAYAN hareketler (alarm vermemeli) ----

@senaryo("yurume", "Odada dolasma", None, 30)
def _(t):
    return _sahne(t), [s.Kisi3B(1.8, 1.5).yuru(4.2, 1.5).yuru(4.2, 3.0).yuru(1.8, 3.0)
                       .yuru(3.0, 2.2).bekle(15)]


@senaryo("egilme", "Egilip yerden bir sey alma (6 sn egik)", None, 20)
def _(t):
    return _sahne(t), [s.Kisi3B(2.2, 1.6, 30).yuru(3.6, 2.8).gecis(s.egilme(), 0.6)
                       .bekle(6).gecis(s.AYAKTA, 0.8).bekle(6)]


@senaryo("comelme", "Comelip ayakkabi baglama (10 sn)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(4.0, 1.6).yuru(2.4, 2.9).gecis(s.comelme_ayakkabi(), 0.8)
                       .bekle(10).gecis(s.AYAKTA, 1.0).bekle(6)]


@senaryo("diz_cokme", "Tek diz yerde ayakkabi baglama (10 sn)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(1.8, 2.8, -40).bekle(2).gecis(s.diz_cokme_ayakkabi(), 0.8)
                       .bekle(10).gecis(s.AYAKTA, 1.0).bekle(6)]


@senaryo("hizli_comelme", "Hizla comelip kalkma (ani alcalma ama dusme degil)", None, 20)
def _(t):
    return _sahne(t), [s.Kisi3B(3.5, 2.6, 150).bekle(2).gecis(s.comelme_ayakkabi(), 0.3)
                       .bekle(4).gecis(s.AYAKTA, 0.5).bekle(4)
                       .gecis(s.egilme(), 0.3).bekle(4).gecis(s.AYAKTA, 0.4).bekle(4)]


@senaryo("sandalye", "Sandalyede 40 sn oturma", None, 45)
def _(t):
    return _sahne(t), [s.Kisi3B(2.2, 2.9, 20).bekle(2).gecis(s.sandalye_oturma(), 1.0)
                       .bekle(40)]


@senaryo("masada_oturma", "Masada oturma, bacaklar masanin altinda (40 sn)", None, 45)
def _(t):
    # Kisi masanin guneyinde, yuzu masaya (kuzeye) donuk; dizleri masa altinda.
    return _sahne(t, [MASA]), [s.Kisi3B(4.0, 2.75, -90).bekle(2)
                               .gecis(s.sandalye_oturma(), 1.0).bekle(40)]


@senaryo("yerde_oturma", "Yerde bacaklar uzanmis oturma (20 sn)", None, 30)
def _(t):
    return _sahne(t), [s.Kisi3B(3.6, 2.0, 160).bekle(2).gecis(s.yerde_oturma(), 1.5)
                       .bekle(20).gecis(s.AYAKTA, 1.5).bekle(4)]


@senaryo("odadan_cikma_kenar", "Odadan cikma (kadraj kenarindan)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(2.5, 2.2).bekle(2).yuru(6.5, 2.2).yok_ol(15)]


@senaryo("odadan_cikma_kapi", "Odadan cikma (kadraj icindeki kapidan)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(2.0, 2.5).bekle(2).yuru(4.4, 2.3).yuru(5.0, 2.3)
                       .yok_ol(15)]


@senaryo("odadan_kosarak_cikma", "Kosarak odadan cikma (ust kenardan)", None, 20)
def _(t):
    return _sahne(t), [s.Kisi3B(3.0, 3.2).bekle(2).yuru(3.0, -0.5, hiz=3.5).yok_ol(15)]


@senaryo("dolap_arkasina_yurume", "Dolap arkasina yuruyup 20 sn gozden kaybolma (dusmeden)",
         None, 30)
def _(t):
    return _sahne(t, [DOLAP]), [s.Kisi3B(3.45, 3.0).bekle(2).yuru(3.45, 1.6).bekle(20)
                                .yuru(3.45, 3.0)]


@senaryo("dolap_arkasinda_uzun", "Dolap arkasinda 40 sn gorunmeden kalma: sadece uyari",
         [("kisi_gorunmuyor", 36.0)], 45)
def _(t):
    return _sahne(t, [DOLAP]), [s.Kisi3B(3.45, 3.0).bekle(2).yuru(3.45, 1.6).bekle(40)]


@senaryo("masa_altina_egilme", "Masanin altina egilip kablo duzeltme (8 sn), kalkma",
         None, 25)
def _(t):
    return _sahne(t, [MASA]), [s.Kisi3B(4.0, 2.65, -90).bekle(2).gecis(s.egilme(80), 0.7)
                               .bekle(8).gecis(s.AYAKTA, 0.8).bekle(8)]


@senaryo("dusup_hemen_kalkma", "Tokezleyip dusme, 1 sn icinde kalkma", None, 20)
def _(t):
    p = s.Kisi3B(2.6, 2.2, 0).bekle(2).dus("on", 0.8).bekle(0.8)
    return _sahne(t), [p.gecis(s.AYAKTA, 1.0).bekle(10)]


@senaryo("masa_arkasina_dusup_kalkma", "Masa arkasina dusup 5 sn sonra kalkma",
         None, 30)
def _(t):
    p = s.Kisi3B(4.0, 2.6, -90).bekle(2).dus("on", 0.8).bekle(5)
    return _sahne(t, [MASA]), [p.gecis(s.AYAKTA, 1.2).bekle(15)]


# ---- DUSMELER (alarm vermeli) ----
# Dusme t=2 sn'de baslar. "en gec" degerleri: gorunur dusme icin 3.5 sn icinde
# (proje hedefi 3 sn: dusus bitiminden itibaren ~2.3 sn), gorus disi icin
# GIZLI_BEKLEME_SN (10 sn) + birkac sn.

@senaryo("dusme_orta_on", "Odanin ortasinda one dusme", [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(2.4, 2.4, 10).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_orta_arka", "Odanin ortasinda arkaya dusme", [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(3.6, 2.2, 0).bekle(2).dus("arka").bekle(12)]


@senaryo("dusme_yana", "Yana dusme", [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(2.6, 1.8, 0).bekle(2).dus("sag").bekle(12)]


@senaryo("dusme_merkezden_disa", "Kameranin altindan disa dogru dusme (perspektif zor)",
         [("yerde_hareketsiz", 6.0)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(3.0, 2.25, 0).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_merkeze_dogru", "Kenardan kameranin altina dogru dusme",
         [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(4.3, 2.6, 195).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_yururken", "Yururken tokezleyip dusme", [("yerde_hareketsiz", 6.0)], 16)
def _(t):
    p = s.Kisi3B(1.8, 2.8).yuru(2.6, 2.6)  # ~0.7 sn yuruyus
    return _sahne(t), [p.bekle(1.3).dus("on").bekle(12)]


@senaryo("bayilma", "Bayilma: dizlerin ustune cokup yavasca yere yigilma",
         [("yerde_hareketsiz", 10.0)], 16)
def _(t):
    p = s.Kisi3B(2.4, 2.8, -20).bekle(2).gecis(s.diz_cokme_ayakkabi(), 0.8)
    return _sahne(t), [p.gecis(s.yatma("on", 30), 1.2).bekle(12)]


@senaryo("masa_arkasina_dusme", "Masa arkasina dusme (ust govde masanin altinda)",
         [("gorus_disi_dusme", 15.0)], 20)
def _(t):
    return _sahne(t, [MASA]), [s.Kisi3B(4.0, 2.6, -90).bekle(2).dus("on").bekle(18)]


# Kisi 0.3-0.4 sn icinde tezgahin/dolabin arkasinda kayboluyor; 5 kare/sn'de kamera
# dususun kendisini ancak bazen goruyor. Gorurse 10 sn'de alarm, goremezse 30 sn'de
# "kisi_gorunmuyor" uyarisi.
@senaryo("tezgah_altina_dusme", "Buyuk tezgahin altina dusup tamamen gozden kaybolma",
         [("gorus_disi_dusme", 15.0), ("kisi_gorunmuyor", 36.0)], 40)
def _(t):
    return _sahne(t, [BUYUK_MASA]), [s.Kisi3B(2.4, 2.45, -90).bekle(2).dus("on")
                                      .bekle(18)]


@senaryo("dolap_arkasina_dusme", "Dolabin yanindan arkasina dusme",
         [("gorus_disi_dusme", 15.0), ("kisi_gorunmuyor", 36.0)], 40)
def _(t):
    return _sahne(t, [DOLAP]), [s.Kisi3B(3.6, 2.3, -90).bekle(2).dus("on").bekle(38)]


@senaryo("dusen_ve_yuruyen", "Iki kisi: biri duser, oteki yanindan gecer",
         [("yerde_hareketsiz", 6.0)], 16)
def _(t):
    return _sahne(t), [s.Kisi3B(2.2, 1.7, 0).bekle(2).dus("on").bekle(14),
                       s.Kisi3B(4.2, 3.1).bekle(1).yuru(1.8, 3.1, hiz=1.0).bekle(10)]


@senaryo("masa_arkasi_yardim_gelir", "Masa arkasina dusen kisiye kapidan yardim gelir",
         [("gorus_disi_dusme", 15.0)], 22)
def _(t):
    return _sahne(t, [MASA]), [
        s.Kisi3B(4.0, 2.6, -90).bekle(2).dus("on").bekle(20),
        s.Kisi3B(6.5, 2.9).yok_ol(5).yuru(3.0, 2.9, hiz=1.0).bekle(20)]


def _ayar(ad):
    """Senaryoya ozel ayar (or. kapi bolgesi)."""
    if ad == "odadan_cikma_kapi":
        return {"CIKIS_BOLGELERI": [_kapi_bolgesi(_kamera())]}
    return {}


@contextlib.contextmanager
def ayarlar(**degerler):
    eski = {a: getattr(k, a) for a in degerler}
    for a, d in degerler.items():
        setattr(k, a, d)
    try:
        yield
    finally:
        for a, d in eski.items():
            setattr(k, a, d)


@contextlib.contextmanager
def sessiz():
    with contextlib.redirect_stdout(io.StringIO()):
        yield


def senaryo_kos(ad, tohum, fps, kamera=None):
    aciklama, kur, beklenen, sure = SENARYOLAR[ad]
    sahne, kisiler = kur(tohum)
    if kamera is not None:
        sahne.kamera = kamera
    with ayarlar(**_ayar(ad)), sessiz():
        return kos(sahne, kisiler, sure, fps)


class TavanSenaryolari(unittest.TestCase):

    def setUp(self):
        self.assertEqual(k.KAMERA_YERI, "tavan")

    def _dene(self, ad, kamera=None, tohumlar=TOHUMLAR, hizlar=HIZLAR):
        aciklama, _, beklenen, _ = SENARYOLAR[ad]
        for fps in hizlar:
            for tohum in tohumlar:
                with self.subTest(senaryo=ad, fps=fps, tohum=tohum):
                    olaylar = senaryo_kos(ad, tohum, fps, kamera)
                    alarm = ilk_alarm(olaylar)
                    self.assertTrue(beklenene_uyuyor(alarm, beklenen),
                                    f"{aciklama}: beklenen {beklenen}, olan {olaylar}")


def _test_ekle(ad):
    def test(self):
        self._dene(ad)
    test.__doc__ = SENARYOLAR[ad][0]
    setattr(TavanSenaryolari, f"test_{ad}", test)


for _ad in SENARYOLAR:
    _test_ekle(_ad)


class KameraYuksekligiFarkli(unittest.TestCase):
    """Ayarda 3 m yaziyor ama kamera 2.8 m ya da 3.2 m'ye takilmis (olcum hatasi).
    Not: 40 cm'lik hatada (2.6 / 3.4 m) dusme olmayan hareketler yine alarm vermiyor
    ama kameranin altindan disa dogru dusme bazen kaciyor. TAVAN_YUKSEKLIGI_M
    yerinde metreyle olculup yazilmali."""

    ONEMLI = ("egilme", "comelme", "sandalye", "yerde_oturma", "dusme_orta_on",
              "dusme_merkezden_disa", "masa_arkasina_dusme")

    def test_farkli_yukseklik(self):
        for h in (2.8, 3.2):
            for ad in self.ONEMLI:
                aciklama, _, beklenen, _ = SENARYOLAR[ad]
                for tohum in (1, 2, 3):
                    with self.subTest(yukseklik=h, senaryo=ad, tohum=tohum):
                        olaylar = senaryo_kos(ad, tohum, 5, _kamera(h))
                        alarm = ilk_alarm(olaylar)
                        if beklenen is None:
                            self.assertIsNone(alarm, olaylar)
                        else:
                            self.assertIsNotNone(alarm, olaylar)
                            self.assertIn(alarm[1], [b[0] for b in beklenen], olaylar)


class AlarmKapatma(unittest.TestCase):

    def test_kapatilan_alarm_kisi_kalkana_kadar_tekrar_calmaz(self):
        p = (s.Kisi3B(2.4, 2.4, 10).bekle(2).dus("on").bekle(20)
             .gecis(s.AYAKTA, 1.2).bekle(4).dus("on").bekle(10))
        with sessiz():
            olaylar = kos(_sahne(1), [p], 40, 5, komutlar={8.0: "alarm_kapat"})
        alarmlar = [t for t, o, _ in olaylar if o in ALARMLAR]
        self.assertEqual(len(alarmlar), 2, olaylar)
        self.assertLess(alarmlar[0], 8.0)
        self.assertGreater(alarmlar[1], 31.0)  # ikinci dusme (t~30) yine alarm verir


class YanKamera(unittest.TestCase):
    """KAMERA_YERI="yan" (dizustu webcam ile deneme) hala calisiyor mu?"""

    def test_yan_kamera_yatma(self):
        with ayarlar(KAMERA_YERI="yan"):
            iz = k.DusmeTakipcisi(1)
            ayakta = {0: (160, 40), 11: (150, 70), 12: (170, 70), 23: (152, 130),
                      24: (168, 130), 27: (152, 220), 28: (168, 220)}
            yatiyor = {0: (60, 200), 11: (90, 195), 12: (90, 205), 23: (150, 195),
                       24: (150, 205), 27: (240, 195), 28: (240, 205)}
            olaylar = []
            with sessiz():
                for j in range(10):
                    iz.guncelle(j * 0.2, ayakta)
                for j in range(10, 60):
                    _, olay, _ = iz.guncelle(j * 0.2, yatiyor)
                    if olay:
                        olaylar.append(olay["olay"])
            self.assertIn("yerde_hareketsiz", olaylar)


class Gizlilik(unittest.TestCase):
    """Canli goruntude ve alarm resminde kisi gorunmemeli, oda canli olmali."""

    def test_kisi_silinir_oda_canli(self):
        w, h = k.GENISLIK, k.YUKSEKLIK
        rnd = np.random.default_rng(0)
        oda = rnd.integers(40, 200, (h, w, 3), dtype=np.uint8)
        arka = k.ArkaPlan.__new__(k.ArkaPlan)
        arka.boyut = (h, w)
        arka._sifirla()
        izleyici = k.Izleyici()

        class Maske:
            def __init__(self, m):
                self.m = m

            def numpy_view(self):
                return self.m

        def kare_ve_kisi(t, kisi_var, sandalye_x):
            kare = oda.copy()
            kare[150:190, sandalye_x:sandalye_x + 30] = (0, 0, 255)  # kirmizi sandalye
            maske = np.zeros((h, w), np.float32)
            kisiler = []
            if kisi_var:
                kare[90:150, 140:180] = (255, 0, 255)  # kisi (mor)
                maske[90:150, 140:180] = 1.0
                lm = [type("L", (), {"x": 0.5, "y": 0.5, "visibility": 0.0})()
                      for _ in range(33)]
                for i, (x, y) in {0: (160, 100), 11: (148, 110), 12: (172, 110),
                                  23: (152, 140), 24: (168, 140)}.items():
                    lm[i] = type("L", (), {"x": x / w, "y": y / h, "visibility": 0.9})()
                sonuc = type("S", (), {"pose_landmarks": [lm],
                                       "segmentation_masks": [Maske(maske)]})()
                kisiler = k.kisileri_al(sonuc, w, h)
            return kare, kisiler

        with sessiz():
            for j in range(10):  # once bos oda
                t = j * 0.2
                kare, kisiler = kare_ve_kisi(t, False, 40)
                izleyici.guncelle(t, kisiler)
                arka.guncelle(t, kare, k.gizlenecek_maske(t, kisiler, izleyici))
            for j in range(10, 20):  # kisi geldi, sandalye oynadi
                t = j * 0.2
                kare, kisiler = kare_ve_kisi(t, True, 100)
                izleyici.guncelle(t, kisiler)
                gizle = k.gizlenecek_maske(t, kisiler, izleyici)
                arka.guncelle(t, kare, gizle)
                sahne = k.canli_sahne(kare, gizle, arka)
        mor = np.all(sahne == (255, 0, 255), axis=2)
        self.assertEqual(int(mor.sum()), 0, "kisinin pikselleri ekranda gorunuyor")
        kirmizi_yeni = np.all(sahne[150:190, 100:130] == (0, 0, 255), axis=2).mean()
        self.assertGreater(kirmizi_yeni, 0.95, "sandalyenin yeni yeri canli gorunmuyor")


class TamDongu(unittest.TestCase):
    """Ana isleme dongusu (kamera -> iskelet -> dusme -> resim) sahte kamera ve
    sahte MediaPipe ile bastan sona calisiyor mu? (gercek zamanli, ~7 sn)"""

    def test_dongu_dusmede_resimli_alarm_uretir(self):
        import threading
        import time as zaman
        sahne = _sahne(1)
        sahne.kacirma = 0
        kisi = s.Kisi3B(2.4, 2.4, 10).bekle(1.5).dus("on").bekle(20)
        baslangic = [None]
        oda = np.random.default_rng(1).integers(40, 200, (k.YUKSEKLIK, k.GENISLIK, 3),
                                                dtype=np.uint8)

        class SahteKamera:
            def oku(self, bekle_sn=1.0):
                zaman.sleep(1 / 15)
                return oda.copy()

            def kapat(self):
                pass

        class SahteBulucu:
            def __enter__(self):
                return self

            def __exit__(self, *_):
                return False

            def detect(self, _resim):
                if baslangic[0] is None:
                    baslangic[0] = zaman.monotonic()
                return sahne.mediapipe_sonucu([kisi], zaman.monotonic() - baslangic[0])

        gonderilen = []
        p = k.Paylasim()
        eski = (k.Kamera, k.vision.PoseLandmarker.create_from_options, k.veri_gonder, k.mp)
        try:
            k.Kamera = SahteKamera
            k.mp = SimpleNamespace(Image=lambda **_: None,  # gercek MediaPipe gerekmesin
                                   ImageFormat=SimpleNamespace(SRGB=None))
            k.vision.PoseLandmarker.create_from_options = staticmethod(
                lambda _secenek: SahteBulucu())
            k.veri_gonder = gonderilen.append
            with ayarlar(MQTT_KULLAN=False, ARDUINO_KULLAN=False, ARKA_PLAN_KULLAN=True,
                         ARKA_PLAN_DOSYASI=os.devnull + ".yok", HEDEF_FPS=15,
                         SILUET_KULLAN=False), sessiz():
                isci = threading.Thread(target=k.isleme_dongusu, args=(p, True))
                isci.start()
                bitis = zaman.monotonic() + 9
                while zaman.monotonic() < bitis and not any(
                        o.get("olay") == "yerde_hareketsiz" for o in gonderilen):
                    zaman.sleep(0.1)
                p.dur.set()
                isci.join(5)
        finally:
            (k.Kamera, k.vision.PoseLandmarker.create_from_options, k.veri_gonder,
             k.mp) = eski
        alarmlar = [o for o in gonderilen if o.get("olay") == "yerde_hareketsiz"]
        self.assertTrue(alarmlar, f"alarm gelmedi: {[o.get('olay') for o in gonderilen]}")
        self.assertTrue(alarmlar[0].get("iskelet_jpg_base64"), "alarmda iskelet resmi yok")
        self.assertIsNotNone(p.tuval, "canli pencere resmi hazirlanmadi")


def rapor():
    """Her senaryo icin: sonuc ve alarm zamani (5 tohum, 5 ve 15 kare/sn)."""
    print(f"| {'Senaryo':58s} | {'Beklenen':18s} | Sonuc | Ne oldu (10 deneme) |")
    print(f"|{'-' * 60}|{'-' * 20}|-------|{'-' * 21}|")
    hepsi_tamam = True
    for ad, (aciklama, _, beklenen, _) in SENARYOLAR.items():
        tamam, sonuclar = True, {}
        for fps in HIZLAR:
            for tohum in TOHUMLAR:
                alarm = ilk_alarm(senaryo_kos(ad, tohum, fps))
                tamam &= beklenene_uyuyor(alarm, beklenen)
                tur = alarm[1] if alarm else "alarm yok"
                sonuclar.setdefault(tur, []).append(alarm[0] - 2.0 if alarm else None)
        hepsi_tamam &= tamam
        bek = "alarm yok" if beklenen is None else " / ".join(b[0] for b in beklenen)
        parcalar = []
        for tur, sureler in sonuclar.items():
            sureler = [x for x in sureler if x is not None]
            zaman = f" {min(sureler):.1f}-{max(sureler):.1f} sn" if sureler else ""
            parcalar.append(f"{len(sonuclar[tur])}x {tur}{zaman}")
        print(f"| {aciklama[:58]:58s} | {bek[:18]:18s} | {'GECTI' if tamam else 'KALDI'} | "
              f"{'; '.join(parcalar)} |")
    return hepsi_tamam


if __name__ == "__main__":
    if "--rapor" in sys.argv:
        sys.exit(0 if rapor() else 1)
    unittest.main()
