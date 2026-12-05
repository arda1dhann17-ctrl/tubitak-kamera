# =====================================================================
#  DUVAR / TAVAN KAMERASI SIMULASYONU (sentetik iskelet verisi)
#
#  Gercek kamera olmadan dusme algilamayi denemek icin: insanin 3B
#  iskeletini (MediaPipe'in 33 noktasindan kullandiklarimiz) olusturur,
#  duvara (egik) ya da tavana (dik asagi) takili kameraya gore 2B'ye izdusurur.
#  Esyalar (masa, dolap) 3B kutu olarak verilir; kameradan gorunmeyen
#  eklemler "gorunmez" isaretlenir. Cikti, MediaPipe sonucuyla ayni
#  bicimdedir (pose_landmarks: x, y 0-1 arasi, visibility), boylece ana
#  programdaki kisileri_al() ve Izleyici dogrudan beslenebilir.
#
#  Birimler: metre, saniye. Dunya: X saga, Y asagi (goruntuyle ayni yon),
#  Z yukari (zemin = 0). Kamera (x, y, H) noktasinda.
# =====================================================================

import math
import random
from types import SimpleNamespace

# Govde koordinatlari: (ileri, sol, yukari), koku iki ayagin arasi (zeminde).
AYAKTA = {
    0: (0.10, 0.00, 1.62), 2: (0.08, 0.03, 1.66), 5: (0.08, -0.03, 1.66),
    7: (0.00, 0.075, 1.63), 8: (0.00, -0.075, 1.63),
    11: (0.00, 0.20, 1.42), 12: (0.00, -0.20, 1.42),
    13: (0.00, 0.23, 1.12), 14: (0.00, -0.23, 1.12),
    15: (0.03, 0.24, 0.85), 16: (0.03, -0.24, 0.85),
    23: (0.00, 0.15, 0.95), 24: (0.00, -0.15, 0.95),
    25: (0.02, 0.12, 0.50), 26: (0.02, -0.12, 0.50),
    27: (0.00, 0.12, 0.08), 28: (0.00, -0.12, 0.08),
    31: (0.15, 0.12, 0.02), 32: (0.15, -0.12, 0.02),
}
ANA_NOKTALAR = (0, 11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28)
UST_GOVDE = (0, 2, 5, 7, 8, 11, 12, 13, 14, 15, 16)


def _kopya(poz):
    return {i: tuple(p) for i, p in poz.items()}


def _dondur_on(poz, merkez_f, merkez_z, aci, secilen=None):
    """Noktalari (ileri, yukari) duzleminde merkez etrafinda one dogru egdir."""
    c, s = math.cos(math.radians(aci)), math.sin(math.radians(aci))
    yeni = dict(poz)
    for i, (f, l, z) in poz.items():
        if secilen is not None and i not in secilen:
            continue
        df, dz = f - merkez_f, z - merkez_z
        yeni[i] = (merkez_f + df * c + dz * s, l, merkez_z - df * s + dz * c)
    return yeni


def yuruyus(faz):
    """Yururken bacak ve kol salinimi (faz radyan)."""
    poz = _kopya(AYAKTA)
    a = 0.25 * math.sin(faz)
    for ayak, diz, ayakucu, isaret in ((27, 25, 31, 1), (28, 26, 32, -1)):
        f = isaret * a
        poz[ayak] = (f, poz[ayak][1], 0.08 + max(0.0, isaret * 0.05 * math.cos(faz)))
        poz[diz] = (f * 0.5 + 0.03, poz[diz][1], 0.50)
        poz[ayakucu] = (f + 0.15, poz[ayakucu][1], 0.02)
    for bilek, dirsek, isaret in ((15, 13, -1), (16, 14, 1)):
        poz[bilek] = (isaret * a * 0.8 + 0.03, poz[bilek][1], 0.86)
        poz[dirsek] = (isaret * a * 0.3, poz[dirsek][1], 1.12)
    return poz


def egilme(aci=85):
    """Bacaklar duz, govde kalcadan one egik (yerden bir sey almak)."""
    poz = _kopya(AYAKTA)
    for i in (23, 24):
        poz[i] = (-0.10, poz[i][1], 0.95)
    ust = [i for i in poz if i in UST_GOVDE]
    poz = _dondur_on(poz, -0.10, 0.95, aci, ust)
    for omuz, dirsek, bilek in ((11, 13, 15), (12, 14, 16)):
        f, l, z = poz[omuz]
        poz[dirsek] = (f + 0.05, l, z - 0.30)
        poz[bilek] = (f + 0.10, l * 0.8, max(0.05, z - 0.60))
    return poz


def comelme_ayakkabi():
    """Comelip ayakkabi baglama."""
    poz = _kopya(AYAKTA)
    for i, l in ((23, 0.15), (24, -0.15)):
        poz[i] = (-0.22, l, 0.45)
    for i, l in ((25, 0.15), (26, -0.15)):
        poz[i] = (0.22, l, 0.52)
    hf, hz, aci = -0.22, 0.45, math.radians(55)
    for i, l in ((11, 0.20), (12, -0.20)):
        poz[i] = (hf + 0.47 * math.sin(aci), l, hz + 0.47 * math.cos(aci))
    of, oz = poz[11][0], poz[11][2]
    poz[0] = (of + 0.22, 0.0, oz - 0.02)
    poz[2] = (of + 0.20, 0.03, oz + 0.03)
    poz[5] = (of + 0.20, -0.03, oz + 0.03)
    poz[7] = (of + 0.12, 0.075, oz + 0.06)
    poz[8] = (of + 0.12, -0.075, oz + 0.06)
    for dirsek, bilek, l in ((13, 15, 0.22), (14, 16, -0.22)):
        poz[dirsek] = (of + 0.10, l, 0.45)
        poz[bilek] = (0.12, l * 0.6, 0.10)
    return poz


def diz_cokme_ayakkabi():
    """Tek dizi yerde, ayakkabi baglama."""
    poz = _kopya(AYAKTA)
    poz[24], poz[26], poz[28], poz[32] = ((0.0, -0.15, 0.55), (0.38, -0.13, 0.50),
                                          (0.38, -0.12, 0.08), (0.53, -0.12, 0.02))
    poz[23], poz[25], poz[27], poz[31] = ((0.0, 0.15, 0.55), (0.0, 0.13, 0.06),
                                          (-0.42, 0.12, 0.08), (-0.50, 0.12, 0.02))
    ust = [i for i in poz if i in UST_GOVDE]
    kaydir = {i: (f, l, z - 0.40) for i, (f, l, z) in poz.items() if i in ust}
    poz.update(kaydir)
    poz = _dondur_on(poz, 0.0, 0.55, 40, ust)
    for dirsek, bilek, l in ((13, 15, 0.1), (14, 16, -0.2)):
        poz[dirsek] = (0.30, l, 0.45)
        poz[bilek] = (0.45, -0.12, 0.12)
    return poz


def sandalye_oturma():
    poz = _kopya(AYAKTA)
    for i, l in ((23, 0.15), (24, -0.15)):
        poz[i] = (-0.45, l, 0.48)
    for i, l in ((25, 0.13), (26, -0.13)):
        poz[i] = (0.0, l, 0.52)
    for i, (f, l, z) in AYAKTA.items():
        if i in UST_GOVDE:
            poz[i] = (f - 0.45, l, z - 0.47)
    for dirsek, bilek, l in ((13, 15, 0.22), (14, 16, -0.22)):
        poz[dirsek] = (-0.40, l, 0.68)
        poz[bilek] = (-0.15, l * 0.8, 0.56)
    return poz


def yerde_oturma():
    """Yerde, bacaklar onde uzanmis oturma (dusme degil)."""
    poz = _kopya(AYAKTA)
    for i, l in ((23, 0.15), (24, -0.15)):
        poz[i] = (-0.85, l, 0.10)
    for i, l in ((25, 0.12), (26, -0.12)):
        poz[i] = (-0.42, l, 0.13)
    for i, (f, l, z) in AYAKTA.items():
        if i in UST_GOVDE:
            poz[i] = (f - 0.88, l, z - 0.85)
    for dirsek, bilek, l in ((13, 15, 0.24), (14, 16, -0.24)):
        poz[dirsek] = (-0.95, l, 0.30)
        poz[bilek] = (-1.05, l, 0.08)
    return poz


def yatma(yon="on", yuvarlan=0.0):
    """Yerde yatan kisi (yon: dusme yonu). yuvarlan: govde ekseni etrafinda
    donme (0 sirt/yuz ustu, 90 yan yatis)."""
    poz = dusus_anlik(1.0, yon)
    if yuvarlan:
        c, s = math.cos(math.radians(yuvarlan)), math.sin(math.radians(yuvarlan))
        yeni = {}
        for i, (f, l, z) in poz.items():
            dz = z - 0.12
            yeni[i] = (f, l * c - dz * s, 0.12 + max(-0.10, l * s + dz * c))
        poz = yeni
    return poz


_YONLER = {"on": 0.0, "arka": 180.0, "sol": 90.0, "sag": -90.0}


def dusus_anlik(u, yon="on"):
    """Ayakta -> yerde, ayaklar etrafinda devrilme. u: 0 (ayakta) .. 1 (yerde)."""
    u = min(max(u, 0.0), 1.0)
    aci = 90.0 * u * u  # yercekimi: once yavas sonra hizli
    b = math.radians(_YONLER.get(yon, yon) if isinstance(yon, str) else yon)
    cb, sb = math.cos(b), math.sin(b)
    c, s = math.cos(math.radians(aci)), math.sin(math.radians(aci))
    poz = {}
    for i, (f, l, z) in AYAKTA.items():
        # dusme yonunu "ileri" yap, devir, geri cevir
        f2, l2 = f * cb + l * sb, -f * sb + l * cb
        f3, z3 = f2 * c + z * s, -f2 * s + z * c
        z3 = max(z3, 0.0) + 0.10 * u
        poz[i] = (f3 * cb - l2 * sb, f3 * sb + l2 * cb, z3)
    return poz


def karistir(a, b, u):
    u = min(max(u, 0.0), 1.0)
    return {i: tuple(pa + (pb - pa) * u for pa, pb in zip(a[i], b[i])) for i in a}


# ------------------------------------------------------------------
# Senaryo: her kisi icin parcalar listesi. Her parca (sure, fonksiyon);
# fonksiyon u (0..1) alir, (x, y, yon_derece, poz) ya da None (odada yok) verir.
# ------------------------------------------------------------------

class Kisi3B:
    def __init__(self, x, y, yon=0.0):
        self.x, self.y, self.yon = x, y, yon
        self.parcalar = []
        self.poz = AYAKTA

    def _ekle(self, sure, fn):
        self.parcalar.append((sure, fn))
        return self

    def bekle(self, sure, poz=None):
        x, y, h = self.x, self.y, self.yon
        p = poz if poz is not None else self.poz
        self.poz = p
        return self._ekle(sure, lambda u: (x, y, h, p))

    def yuru(self, hedef_x, hedef_y, hiz=1.2):
        x0, y0 = self.x, self.y
        mesafe = math.hypot(hedef_x - x0, hedef_y - y0)
        h = math.degrees(math.atan2(hedef_y - y0, hedef_x - x0)) if mesafe else self.yon
        sure = max(mesafe / hiz, 0.01)
        adim = mesafe / 0.6 * math.pi  # ~0.6 m'de bir adim
        self.x, self.y, self.yon, self.poz = hedef_x, hedef_y, h, AYAKTA
        return self._ekle(sure, lambda u: (x0 + (hedef_x - x0) * u,
                                           y0 + (hedef_y - y0) * u, h, yuruyus(adim * u)))

    def gecis(self, poz, sure):
        x, y, h, eski = self.x, self.y, self.yon, self.poz
        self.poz = poz
        return self._ekle(sure, lambda u: (x, y, h, karistir(eski, poz, u)))

    def dus(self, yon="on", sure=0.8):
        x, y, h = self.x, self.y, self.yon
        self.poz = dusus_anlik(1.0, yon)
        return self._ekle(sure, lambda u: (x, y, h, dusus_anlik(u, yon)))

    def yok_ol(self, sure):
        """Odada degil (or. kapidan cikti)."""
        return self._ekle(sure, lambda u: None)

    def durum(self, t):
        for sure, fn in self.parcalar:
            if t <= sure:
                return fn(t / sure)
            t -= sure
        if not self.parcalar:
            return self.x, self.y, self.yon, self.poz
        return self.parcalar[-1][1](1.0)

    def toplam_sure(self):
        return sum(s for s, _ in self.parcalar)


def dunyaya(x, y, yon, poz):
    c, s = math.cos(math.radians(yon)), math.sin(math.radians(yon))
    return {i: (x + f * c - l * s, y + f * s + l * c, z) for i, (f, l, z) in poz.items()}


class Kutu:
    """Esya: (x0, x1, y0, y1, z0, z1). Masa ustu icin z0=0.70, z1=0.75."""

    def __init__(self, ad, x0, x1, y0, y1, z0, z1):
        self.ad = ad
        self.a = (min(x0, x1), min(y0, y1), min(z0, z1))
        self.b = (max(x0, x1), max(y0, y1), max(z0, z1))

    def kesiyor(self, p, q):
        """p->q dogru parcasi kutunun icinden geciyor mu (uclar haric)."""
        t0, t1 = 1e-6, 1.0 - 1e-6
        for k in range(3):
            d = q[k] - p[k]
            if abs(d) < 1e-12:
                if p[k] < self.a[k] or p[k] > self.b[k]:
                    return False
                continue
            ta, tb = (self.a[k] - p[k]) / d, (self.b[k] - p[k]) / d
            if ta > tb:
                ta, tb = tb, ta
            t0, t1 = max(t0, ta), min(t1, tb)
            if t0 > t1:
                return False
        return True


def masa(x0, x1, y0, y1, yukseklik=0.75):
    return Kutu("masa", x0, x1, y0, y1, yukseklik - 0.05, yukseklik)


def dolap(x0, x1, y0, y1, yukseklik=2.0):
    return Kutu("dolap", x0, x1, y0, y1, 0.0, yukseklik)


class Kamera3B:
    """Igne delikli kamera. (x, y, yukseklik) noktasinda, +y yonune bakar,
    goruntunun ortasi yatayin 'egim' derece altina bakar (90 = dik asagi)."""

    def __init__(self, yukseklik=2.6, egim=35.0, yatay_aci=90.0, genislik=320,
                 yukseklik_px=240, x=3.0, y=-0.6):
        self.H = yukseklik
        self.w, self.h = genislik, yukseklik_px
        self.f = (genislik / 2) / math.tan(math.radians(yatay_aci / 2))
        self.x, self.y = x, y
        e = math.radians(egim)
        self.ileri = (0.0, math.cos(e), -math.sin(e))
        self.sag = (1.0, 0.0, 0.0)
        self.asagi = (0.0, -math.sin(e), -math.cos(e))

    def izdusum(self, p):
        v = (p[0] - self.x, p[1] - self.y, p[2] - self.H)
        zc = sum(a * b for a, b in zip(v, self.ileri))
        if zc < 0.05:
            return (-1e4, -1e4)  # kameranin arkasinda
        xc = sum(a * b for a, b in zip(v, self.sag))
        yc = sum(a * b for a, b in zip(v, self.asagi))
        return (self.w / 2 + self.f * xc / zc, self.h / 2 + self.f * yc / zc)

    def kadrajda(self, u, v):
        return 0 <= u < self.w and 0 <= v < self.h


def DuvarKamerasi(yukseklik=2.6, egim=35.0, **kw):
    """Duvarin ust kismina takili, odaya egik bakan kamera (oda y > 0 tarafinda)."""
    return Kamera3B(yukseklik=yukseklik, egim=egim, **kw)


def TavanKamerasi(yukseklik=3.0, x=3.0, y=2.7, **kw):
    """Tavanda, dik asagi bakan kamera."""
    return Kamera3B(yukseklik=yukseklik, egim=90.0, x=x, y=y, **kw)


class Sahne:
    def __init__(self, kamera=None, esyalar=(), gurultu_px=1.5, kacirma=0.03,
                 tohum=1, gurultu_orani=0.012):
        # MediaPipe kisiyi once bulup o bolgeyi buyutup isledigi icin eklem hatasi
        # kisinin goruntudeki boyuyla orantilidir: gurultu = boy x gurultu_orani
        # (en az gurultu_px / 3). gurultu_px=0 ise hic gurultu yok.
        self.kamera = kamera or DuvarKamerasi()
        self.esyalar = list(esyalar)
        self.gurultu = gurultu_px
        self.gurultu_orani = gurultu_orani
        self.kacirma = kacirma
        self.rnd = random.Random(tohum)

    def mediapipe_sonucu(self, kisiler3b, t):
        """MediaPipe PoseLandmarker sonucuna benzeyen nesne (siluet yok)."""
        k = self.kamera
        kamera_noktasi = (k.x, k.y, k.H)
        pozlar = []
        for kisi in kisiler3b:
            durum = kisi.durum(t)
            if durum is None:
                continue
            noktalar = dunyaya(*durum)
            landmarks = [SimpleNamespace(x=0.0, y=0.0, visibility=0.0) for _ in range(33)]
            gorunen = 0
            izler = [k.izdusum(p) for p in noktalar.values()]
            boy = max(max(q[1] for q in izler) - min(q[1] for q in izler),
                      max(q[0] for q in izler) - min(q[0] for q in izler), 1.0)
            temel = (max(self.gurultu / 3, boy * self.gurultu_orani)
                     if self.gurultu > 0 else 0.0)
            for i, p in noktalar.items():
                u, v = k.izdusum(p)
                ortulu = any(e.kesiyor(p, kamera_noktasi) for e in self.esyalar)
                icerde = k.kadrajda(u, v)
                if ortulu or not icerde:
                    sigma, gor = temel * 3, 0.15
                else:
                    sigma, gor = temel, 0.9
                    if i in ANA_NOKTALAR:
                        gorunen += 1
                u += self.rnd.gauss(0, sigma)
                v += self.rnd.gauss(0, sigma)
                landmarks[i] = SimpleNamespace(x=u / k.w, y=v / k.h,
                                               visibility=gor + self.rnd.uniform(-0.05, 0.05))
            # MediaPipe kisinin cogu gorunmuyorsa onu hic bulamaz; arada kare kacirir.
            if gorunen < 5 or self.rnd.random() < self.kacirma:
                continue
            pozlar.append(landmarks)
        return SimpleNamespace(pose_landmarks=pozlar, segmentation_masks=[])
