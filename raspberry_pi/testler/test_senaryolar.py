#!/usr/bin/env python3
# =====================================================================
#  DUVAR KAMERASI SENARYO TESTLERI (gercek kamera gerekmez)
#
#  Calistirma (raspberry_pi klasorunde):
#      python3 -m unittest discover -s testler -v
#  Senaryo tablosu (rapor icin):
#      python3 testler/test_senaryolar.py --rapor
#
#  Kamera, guvenlik kamerasi gibi duvarin ust kismina takili: 2.6 m yukseklikte,
#  odaya 35 derece egik asagi bakiyor, 90 derece lens, 320x240. Her senaryo
#  sentetik iskelet verisiyle, 5 farkli rastgele gurultuyle, Pi hizinda
#  (5 kare/sn) ve bilgisayar hizinda (15 kare/sn) denenir. Ayrica bazi
#  senaryolar tavandan dik bakan kamerayla da denenir (KAMERA_YERI="tavan").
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
import kamera_simulasyon as s  # noqa: E402

TOHUMLAR = (1, 2, 3, 4, 5)
HIZLAR = (5, 15)
ALARMLAR = ("yerde_hareketsiz", "gorus_disi_dusme")
UYARILAR = ALARMLAR + ("kisi_gorunmuyor",)

# Oda (metre): kamera (3.0, -0.6) noktasinda duvarda, 2.6 m yukseklikte, +y
# yonune (odaya) bakiyor. Kisiler y = 1.5-4.5 m arasinda dolasiyor.
# "Esya arkasi" = esyanin kameraya gore arka tarafi (y daha buyuk).
KAPI = (5.0, 1.8, 5.6, 2.8)                        # sag duvardaki kapi
TEZGAH = s.Kutu("tezgah", 3.2, 4.8, 1.8, 2.4, 0.0, 0.9)    # dolapli calisma tezgahi
UZUN_TEZGAH = s.Kutu("tezgah", 1.0, 3.0, 1.6, 2.2, 0.0, 1.0)
DOLAP = s.dolap(2.2, 3.2, 2.0, 2.4, 2.0)          # 2 m dolap


def kos(sahne, kisiler, sure, fps, komutlar=None, izleyici=None):
    """Senaryoyu calistirir. Dondurur: [(t, olay, kisi_no), ...]"""
    izleyici = izleyici or k.Izleyici()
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


def _kamera(yukseklik=2.6, egim=35.0):
    return s.DuvarKamerasi(yukseklik=yukseklik, egim=egim)


def _kapi_bolgesi(kamera):
    """KAPI (metre, 0-2 m yukseklik) -> goruntu orani kutusu."""
    x0, y0, x1, y1 = KAPI
    noktalar = [kamera.izdusum((x, y, z)) for x in (x0, x1) for y in (y0, y1)
                for z in (0.0, 2.0)]
    us, vs = [p[0] for p in noktalar], [p[1] for p in noktalar]
    return (max(min(us) / kamera.w, 0.0), max(min(vs) / kamera.h, 0.0),
            min(max(us) / kamera.w, 1.0), min(max(vs) / kamera.h, 1.0))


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
    return _sahne(t), [s.Kisi3B(1.8, 1.8).yuru(4.2, 1.8).yuru(4.2, 4.0).yuru(1.8, 4.0)
                       .yuru(3.0, 2.8).bekle(15)]


@senaryo("egilme", "Egilip yerden bir sey alma (6 sn egik)", None, 20)
def _(t):
    return _sahne(t), [s.Kisi3B(2.2, 2.0, 30).yuru(3.6, 3.2).gecis(s.egilme(), 0.6)
                       .bekle(6).gecis(s.AYAKTA, 0.8).bekle(6)]


@senaryo("comelme", "Comelip ayakkabi baglama (10 sn)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(4.0, 2.0).yuru(2.4, 3.3).gecis(s.comelme_ayakkabi(), 0.8)
                       .bekle(10).gecis(s.AYAKTA, 1.0).bekle(6)]


@senaryo("comelme_uzakta_yandan", "Uzakta, kameraya yandan durup comelme (10 sn)",
         None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(3.0, 4.3, 0).bekle(2).gecis(s.comelme_ayakkabi(), 0.8)
                       .bekle(10).gecis(s.AYAKTA, 1.0).bekle(6)]


@senaryo("diz_cokme", "Tek diz yerde ayakkabi baglama (10 sn)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(1.8, 3.2, -40).bekle(2).gecis(s.diz_cokme_ayakkabi(), 0.8)
                       .bekle(10).gecis(s.AYAKTA, 1.0).bekle(6)]


@senaryo("hizli_comelme", "Hizla comelip kalkma (ani alcalma ama dusme degil)", None, 20)
def _(t):
    return _sahne(t), [s.Kisi3B(3.5, 3.0, 150).bekle(2).gecis(s.comelme_ayakkabi(), 0.3)
                       .bekle(4).gecis(s.AYAKTA, 0.5).bekle(4)
                       .gecis(s.egilme(), 0.3).bekle(4).gecis(s.AYAKTA, 0.4).bekle(4)]


@senaryo("sandalye", "Sandalyede 40 sn oturma", None, 45)
def _(t):
    return _sahne(t), [s.Kisi3B(2.2, 3.3, 20).bekle(2).gecis(s.sandalye_oturma(), 1.0)
                       .bekle(40)]


@senaryo("masada_oturma", "Tezgahin arkasinda oturma, bacaklar tezgahin arkasinda (40 sn)",
         None, 45)
def _(t):
    # Kisi tezgahin arkasinda, yuzu kameraya donuk; bacaklari tezgahin arkasinda kalir.
    return _sahne(t, [TEZGAH]), [s.Kisi3B(4.0, 2.55, -90).bekle(2)
                                 .gecis(s.sandalye_oturma(), 1.0).bekle(40)]


@senaryo("yerde_oturma", "Yerde bacaklar uzanmis oturma (20 sn)", None, 30)
def _(t):
    return _sahne(t), [s.Kisi3B(3.6, 2.6, 160).bekle(2).gecis(s.yerde_oturma(), 1.5)
                       .bekle(20).gecis(s.AYAKTA, 1.5).bekle(4)]


@senaryo("odadan_cikma_kenar", "Odadan cikma (kadraj kenarindan)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(2.5, 2.4).bekle(2).yuru(-1.5, 2.4).yok_ol(15)]


@senaryo("odadan_cikma_kapi", "Odadan cikma (kadraj icindeki kapidan)", None, 25)
def _(t):
    return _sahne(t), [s.Kisi3B(2.0, 3.0).bekle(2).yuru(4.6, 2.3).yuru(5.3, 2.3)
                       .yok_ol(15)]


@senaryo("odadan_kosarak_cikma", "Kosarak odadan cikma (kameranin altindan)", None, 20)
def _(t):
    return _sahne(t), [s.Kisi3B(3.0, 3.5).bekle(2).yuru(3.0, -0.5, hiz=3.5).yok_ol(15)]


@senaryo("dolap_arkasina_yurume", "Dolap arkasina yuruyup 20 sn gozden kaybolma (dusmeden)",
         None, 30)
def _(t):
    return _sahne(t, [DOLAP]), [s.Kisi3B(3.9, 3.0).bekle(2).yuru(2.7, 3.0).bekle(20)
                                .yuru(3.9, 3.0)]


@senaryo("dolap_arkasinda_uzun", "Dolap arkasinda 40 sn gorunmeden kalma: sadece uyari",
         [("kisi_gorunmuyor", 36.0)], 45)
def _(t):
    return _sahne(t, [DOLAP]), [s.Kisi3B(3.9, 3.0).bekle(2).yuru(2.7, 3.0).bekle(40)]


@senaryo("masa_altina_egilme", "Tezgahin arkasinda yere egilip 8 sn calisma, kalkma",
         None, 25)
def _(t):
    return _sahne(t, [TEZGAH]), [s.Kisi3B(4.0, 2.7, 90).bekle(2).gecis(s.egilme(80), 0.7)
                                 .bekle(8).gecis(s.AYAKTA, 0.8).bekle(8)]


@senaryo("dusup_hemen_kalkma", "Tokezleyip dusme, 1 sn icinde kalkma", None, 20)
def _(t):
    p = s.Kisi3B(2.6, 2.6, 0).bekle(2).dus("on", 0.8).bekle(0.8)
    return _sahne(t), [p.gecis(s.AYAKTA, 1.0).bekle(10)]


@senaryo("masa_arkasina_dusup_kalkma", "Tezgah arkasina dusup 5 sn sonra kalkma",
         None, 30)
def _(t):
    p = s.Kisi3B(4.0, 2.7, 90).bekle(2).dus("on", 0.8).bekle(5)
    return _sahne(t, [TEZGAH]), [p.gecis(s.AYAKTA, 1.2).bekle(15)]


# ---- DUSMELER (alarm vermeli) ----
# Dusme t=2 sn'de baslar. "en gec" degerleri: gorunur dusme icin 3.5 sn icinde
# (proje hedefi 3 sn), esya arkasina dusme icin GIZLI_BEKLEME_SN (10 sn) + birkac sn.
# Esya arkasina dusen kisinin bir kismi gorunur kalirsa "yerde_hareketsiz",
# tamamen gizlenirse "gorus_disi_dusme" gelir; ikisi de dogru sonuctur.
ESYA_ARKASI = [("yerde_hareketsiz", 15.0), ("gorus_disi_dusme", 15.0)]


@senaryo("dusme_one", "Odanin ortasinda one dusme (goruntude yana)",
         [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(2.4, 2.8, 10).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_arkaya", "Arkaya dusme", [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(3.6, 2.6, 0).bekle(2).dus("arka").bekle(12)]


@senaryo("dusme_yana", "Yana dusme", [("yerde_hareketsiz", 5.5)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(2.6, 3.2, 0).bekle(2).dus("sag").bekle(12)]


@senaryo("dusme_kameraya_dogru", "Kameraya dogru dusme (goruntude kisa gorunur)",
         [("yerde_hareketsiz", 6.0)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(3.0, 3.6, -90).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_kameradan_uzaga", "Kameradan uzaga dusme (goruntude kisa gorunur)",
         [("yerde_hareketsiz", 6.0)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(3.0, 2.2, 90).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_uzakta", "Odanin uzak ucunda dusme", [("yerde_hareketsiz", 6.0)], 15)
def _(t):
    return _sahne(t), [s.Kisi3B(2.6, 4.6, 20).bekle(2).dus("on").bekle(12)]


@senaryo("dusme_yururken", "Yururken tokezleyip dusme", [("yerde_hareketsiz", 6.0)], 16)
def _(t):
    p = s.Kisi3B(1.8, 3.2).yuru(2.6, 3.0)  # ~0.7 sn yuruyus
    return _sahne(t), [p.bekle(1.3).dus("on").bekle(12)]


@senaryo("bayilma", "Bayilma: dizlerin ustune cokup yavasca yere yigilma",
         [("yerde_hareketsiz", 10.0)], 16)
def _(t):
    p = s.Kisi3B(2.4, 3.2, -20).bekle(2).gecis(s.diz_cokme_ayakkabi(), 0.8)
    return _sahne(t), [p.gecis(s.yatma("on", 30), 1.2).bekle(12)]


@senaryo("masa_arkasina_dusme", "Tezgahin arkasina dusme", ESYA_ARKASI, 20)
def _(t):
    return _sahne(t, [TEZGAH]), [s.Kisi3B(4.0, 2.7, 90).bekle(2).dus("on").bekle(18)]


@senaryo("tezgah_arkasina_yana_dusme", "Uzun tezgahin arkasina, tezgah boyunca dusme",
         ESYA_ARKASI + [("kisi_gorunmuyor", 36.0)], 40)
def _(t):
    return _sahne(t, [UZUN_TEZGAH]), [s.Kisi3B(1.4, 2.5, 0).bekle(2).dus("on")
                                       .bekle(38)]


@senaryo("dolap_arkasina_dusme", "Dolabin yanindan arkasina dusme",
         ESYA_ARKASI + [("kisi_gorunmuyor", 36.0)], 40)
def _(t):
    return _sahne(t, [DOLAP]), [s.Kisi3B(3.5, 2.9, 180).bekle(2).dus("on").bekle(38)]


@senaryo("dusen_ve_yuruyen", "Iki kisi: biri duser, oteki onunden gecer",
         [("yerde_hareketsiz", 6.0)], 16)
def _(t):
    return _sahne(t), [s.Kisi3B(2.2, 3.4, 0).bekle(2).dus("on").bekle(14),
                       s.Kisi3B(4.2, 2.6).bekle(1).yuru(1.8, 2.6, hiz=1.0).bekle(10)]


@senaryo("masa_arkasi_yardim_gelir", "Tezgah arkasina dusen kisiye kapidan yardim gelir",
         ESYA_ARKASI, 22)
def _(t):
    return _sahne(t, [TEZGAH]), [
        s.Kisi3B(4.0, 2.7, 90).bekle(2).dus("on").bekle(20),
        s.Kisi3B(6.5, 3.6).yok_ol(5).yuru(3.0, 3.6, hiz=1.0).bekle(20)]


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


TAVAN_AYARI = {"KAMERA_YERI": "tavan", "KAMERA_YUKSEKLIGI_M": 3.0}


def egim_ogret(kamera, fps=5, tohum=1):
    """Kurulumdan sonraki ilk dakikalar: biri odada dolasir, program egimi ogrenir.
    Ogrenen Izleyici'yi dondurur (senaryo ayni Izleyici ile devam eder)."""
    izleyici = k.Izleyici()
    yol = (s.Kisi3B(1.8, 1.8).yuru(4.2, 1.8).yuru(4.2, 4.0).yuru(1.8, 4.0)
           .yuru(1.8, 1.8).yuru(4.2, 4.0).bekle(5))
    with sessiz():
        kos(s.Sahne(kamera=kamera, tohum=100 + tohum), [yol], 40, fps, izleyici=izleyici)
    izleyici.izler.clear()  # ogretici kisi odadan cikti; senaryo yeni kisilerle baslar
    return izleyici


def senaryo_kos(ad, tohum, fps, kamera=None, ayar=None, ogret=False):
    aciklama, kur, beklenen, sure = SENARYOLAR[ad]
    sahne, kisiler = kur(tohum)
    if kamera is not None:
        sahne.kamera = kamera
    with ayarlar(**{**_ayar(ad), **(ayar or {})}):
        izleyici = egim_ogret(sahne.kamera, fps, tohum) if ogret else None
        with sessiz():
            return kos(sahne, kisiler, sure, fps, izleyici=izleyici)


class DuvarSenaryolari(unittest.TestCase):

    def setUp(self):
        self.assertEqual(k.KAMERA_YERI, "duvar")

    def _dene(self, ad, kamera=None, ayar=None, tohumlar=TOHUMLAR, hizlar=HIZLAR):
        aciklama, _, beklenen, _ = SENARYOLAR[ad]
        for fps in hizlar:
            for tohum in tohumlar:
                with self.subTest(senaryo=ad, fps=fps, tohum=tohum):
                    olaylar = senaryo_kos(ad, tohum, fps, kamera, ayar)
                    alarm = ilk_alarm(olaylar)
                    self.assertTrue(beklenene_uyuyor(alarm, beklenen),
                                    f"{aciklama}: beklenen {beklenen}, olan {olaylar}")


def _test_ekle(ad):
    def test(self):
        self._dene(ad)
    test.__doc__ = SENARYOLAR[ad][0]
    setattr(DuvarSenaryolari, f"test_{ad}", test)


for _ad in SENARYOLAR:
    _test_ekle(_ad)


class TavanKamerasi(DuvarSenaryolari):
    """Ayni hareketler, tavandan dik asagi bakan kamerayla (esyasiz senaryolar)."""

    SENARYOLAR = ("yurume", "egilme", "comelme", "diz_cokme", "sandalye", "yerde_oturma",
                  "dusup_hemen_kalkma", "dusme_one", "dusme_arkaya", "dusme_yana",
                  "dusme_yururken", "bayilma", "dusen_ve_yuruyen")

    def setUp(self):
        pass

    def test_tavan(self):
        for ad in self.SENARYOLAR:
            self._dene(ad, kamera=s.TavanKamerasi(), ayar=TAVAN_AYARI, tohumlar=(1, 2, 3))


for _ad in SENARYOLAR:  # alt sinif duvar testlerini tekrar calistirmasin
    setattr(TavanKamerasi, f"test_{_ad}", None)


class OlcumHatasi(unittest.TestCase):
    """Ayarda 2.6 m / 35 derece yaziyor ama kamera biraz farkli takilmis.
    Yukseklik metreyle +-10 cm olculur; egim aciyi tahmin etmek zordur (+-5 derece),
    program onu odada yuruyen insanlardan ogrenir (egim_ogret)."""

    ONEMLI = ("egilme", "comelme", "comelme_uzakta_yandan", "sandalye", "yerde_oturma",
              "dusme_one", "dusme_kameraya_dogru", "dusme_kameradan_uzaga",
              "masa_arkasina_dusme")

    def test_yukseklik_ve_egim_hatasi(self):
        for h, e in ((2.5, 35.0), (2.7, 35.0), (2.6, 30.0), (2.6, 40.0), (2.5, 30.0), (2.7, 40.0)):
            for ad in self.ONEMLI:
                aciklama, _, beklenen, _ = SENARYOLAR[ad]
                for tohum in (1, 2, 3):
                    with self.subTest(yukseklik=h, egim=e, senaryo=ad, tohum=tohum):
                        olaylar = senaryo_kos(ad, tohum, 5, _kamera(h, e), ogret=True)
                        alarm = ilk_alarm(olaylar)
                        if beklenen is None:
                            self.assertIsNone(alarm, olaylar)
                        else:
                            self.assertIsNotNone(alarm, olaylar)
                            self.assertIn(alarm[1], [b[0] for b in beklenen], olaylar)


class EgimOgrenme(unittest.TestCase):
    """Ayardaki egim yanlis girilmis: yuruyen birine bakarak dogrusunu bulur ve kaydeder."""

    def test_egimi_bulur_ve_dosyaya_yazar(self):
        import tempfile
        for gercek in (28.0, 35.0, 42.0):
            with self.subTest(gercek=gercek), tempfile.TemporaryDirectory() as klasor:
                dosya = os.path.join(klasor, "egim.json")
                izleyici = k.Izleyici(dosya)
                yol = (s.Kisi3B(1.8, 1.8).yuru(4.2, 1.8).yuru(4.2, 4.0).yuru(1.8, 4.0)
                       .yuru(3.0, 2.8).bekle(5))
                with sessiz():
                    kos(s.Sahne(kamera=_kamera(2.6, gercek), tohum=7), [yol], 30, 5,
                        izleyici=izleyici)
                self.assertIsNotNone(k._ogrenilen_egim)
                self.assertAlmostEqual(k._ogrenilen_egim, gercek, delta=1.5)
                ogrenilen = k._ogrenilen_egim
                with sessiz():
                    yeni = k.Izleyici(dosya)  # yeniden baslatma: dosyadan okur
                self.assertEqual(k._ogrenilen_egim, ogrenilen)
                yeni.egim.sifirla()
                self.assertIsNone(k._ogrenilen_egim)
                self.assertFalse(os.path.exists(dosya))


class AlarmKapatma(unittest.TestCase):

    def test_kapatilan_alarm_kisi_kalkana_kadar_tekrar_calmaz(self):
        p = (s.Kisi3B(2.4, 2.8, 10).bekle(2).dus("on").bekle(20)
             .gecis(s.AYAKTA, 1.2).bekle(4).dus("on").bekle(10))
        with sessiz():
            olaylar = kos(_sahne(1), [p], 40, 5, komutlar={8.0: "alarm_kapat"})
        alarmlar = [t for t, o, _ in olaylar if o in ALARMLAR]
        self.assertEqual(len(alarmlar), 2, olaylar)
        self.assertLess(alarmlar[0], 8.0)
        self.assertGreater(alarmlar[1], 28.0)  # ikinci dusme (t~28) yine alarm verir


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
        kisi = s.Kisi3B(2.4, 2.8, 10).bekle(1.5).dus("on").bekle(20)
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
