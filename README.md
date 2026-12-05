# Akıllı Acil Durum İstasyonu

Atölyeler için düşme, gaz ve duman uyarı sistemi. Raspberry Pi 3 kamerayla düşmeyi algılar. Arduino gaz ve duman sensörlerini okur, buzzer ve RGB ışıkla uyarır. Bildirimler MQTT ile mobil uygulamaya gider.

## Dosyalar

| Dosya | Ne için | Nereye |
| --- | --- | --- |
| `raspberry_pi/kamera_dusme_algilama.py` | Kamera, düşme algılama, MQTT, Arduino ile haberleşme | Raspberry Pi'ye (ya da deneme için PC'ye) |
| `raspberry_pi/kamera_dusme_algilama.pyproj` | Visual Studio proje dosyası | Visual Studio kullanıyorsanız |
| `raspberry_pi/testler/` | Duvar kamerası simülasyonu ve senaryo testleri (gerçek kamera gerekmez) | Bilgisayarda çalıştırılır |
| `arduino/test/` | Arduino kodunu bilgisayarda deneyen test | Bilgisayarda çalıştırılır |
| `arduino/sensor_ve_alarm/sensor_ve_alarm.ino` | Gaz/duman sensörü, buzzer, RGB ışık, acil buton | Arduino'ya (Arduino IDE ile) |

```
Kamera ──> Raspberry Pi (kamera_dusme_algilama.py) ──USB seri──> Arduino (sensörler, buzzer, RGB)
                    │
                    └── MQTT (Mosquitto, Pi'nin üzerinde) ──Wi-Fi──> Mobil uygulama
```

## Raspberry Pi kurulumu

```bash
sudo apt install mosquitto mosquitto-clients python3-picamera2
pip install mediapipe opencv-python numpy paho-mqtt pyserial
```

Mosquitto'nun aynı ağdaki telefonlardan bağlantı kabul etmesi için `/etc/mosquitto/conf.d/atolye.conf` dosyasına şunu yazın, sonra `sudo systemctl restart mosquitto` komutunu çalıştırın:

```
listener 1883
allow_anonymous true
```

> Not: Bu ayar okul ağı içinde deneme içindir. Kalıcı kullanımda kullanıcı adı ve şifre eklenmeli.

Çalıştırma: `python3 raspberry_pi/kamera_dusme_algilama.py`

Bilgisayarda çalıştırılırsa daha isabetli `full` model ve 15 kare/sn, Raspberry Pi'de hafif `lite` model ve 5 kare/sn kullanılır (otomatik).

Canlı pencerede ve alarm resminde oda **canlı** görünür (koltuk oynarsa görüntüde de anında oynar), ama **insanlar her karede silinir**: yapay zekâ modelinin çıkardığı insan silueti (vücudun kendisi + 5 piksel pay) ortamın insansız son haliyle doldurulur ve iskeletin etrafındaki her yer canlı kalır. Üstüne siyahımsı iskelet çizilir (eklem noktaları durum renginde: yeşil normal, turuncu sayıyor, kırmızı alarm). Silinen bölgeye ayrıca son 0,6 sn içindeki siluet (model bir kare kaçırsa bile) ve düşmüş/şüpheli kişinin son silueti (masa arkasında yarım kalsa bile) dahildir. Video kaydedilmez. Kamera görüntüsü hiç istenmezse `CANLI_GORUNTU = False` yapılır.

> Sınır: Model bir kişiyi **hiç** algılamazsa (çok uzak, çok karanlık, büyük kısmı kapalı) o kişi canlı görüntüde görünebilir.

Ortam resmi bekleme olmadan, **her karede** güncellenir: insan olmayan (ve o an kıpırdamayan) her piksel doğrudan canlı kareden alınır. Kişinin kapattığı yere o yerin kişi gelmeden hemen önceki canlı hali konur. Bu yüzden kişi çekilince görüntü zıplamaz. Kişinin arkasında o sırada bir şey değişirse (kişi koltuğun önündeyken koltuk itilirse) kişi çekildiği an yeni hali görünür. Program açıldığında birinin durduğu, hiç boş görülmemiş yerler çevreden tahminle (bulanık) doldurulur, kişi oradan çekilince gerçek görüntü gelir. Güncel ortam 10 dakikada bir `arka_plan.png` dosyasına yazılır.

Ortam resmi istenirse sıfırlanıp baştan öğrenilir:

- Pencerede `k` tuşuna basmak
- Program klasörüne `arka_plan_kaydet` adlı boş bir dosya koymak
- MQTT komutu göndermek (aşağıda)

## Kamera yeri: duvar / tavan köşesi

Kamera normal bir güvenlik kamerası gibi **duvarın üst kısmına ya da tavan köşesine** takılır ve odaya **30-45 derece eğik** bakar (`KAMERA_YERI = "duvar"`, varsayılan). Program kameranın yüksekliğini ve eğimini bildiği için her eklemin odanın zeminindeki yerini hesaplar (3B geometri):

- **Dik duruyor mu:** Ayakta duran kişide omuz kalçanın, kalça ayak bileğinin tam üstündedir. Program bu varsayımla eklemleri zemine izdüşürür; ayakta duranda noktalar üst üste gelir, yatanda gövde ve bacaklar zeminde uzanır (`govde`, `bacak` değerleri).
- **Omuzlar ne kadar yüksekte:** Kişinin omuz genişliği, ayakta yürürken ölçülür. Sonra omuzların görüntüdeki genişliğinden yerden yüksekliği bulunur (ayakta ~1,4 m, sandalyede ~1,1, çömelince ~0,7, yerde yatarken ~0,2). Çömelen ve yerde oturan kişiyi yatan kişiden bu ayırır.
- **Ani düşüş:** 1 sn içinde omuzlar 0,5 m alçalırsa ya da gövde hızla devrilirse. Bacakları tezgahın arkasındayken yerinde bir anda kaybolmak da düşüş işareti sayılır.

Yerinde yapılacak ayarlar (`kamera_dusme_algilama.py` başında):

| Ayar | Ne | Örnek |
| --- | --- | --- |
| `KAMERA_YUKSEKLIGI_M` | Kameranın yerden yüksekliği; metreyle ölçün (±10 cm) | `2.6` |
| `KAMERA_EGIM_DERECE` | Kameranın aşağı bakma açısı (yaklaşık yazın) | `35` |
| `KAMERA_YATAY_ACI` | Lensin yatay görüş açısı (kamera ürün bilgisinde) | `90` |
| `CIKIS_BOLGELERI` | Kadraj içindeki kapılar (ve kişinin normalde gözden kaybolduğu raf arkaları); burada kaybolan kişi odadan çıkmış sayılır | `[(0.85, 0.35, 1.0, 0.65)]` |
| `KAYBOLMA_UYARI_SN` | Odanın ortasında düşme işareti olmadan kaybolan kişi için uyarı süresi (0 = kapalı) | `30` |

**Eğim açısını program kendisi öğrenir:** Açıyı tam ölçmek zordur. Program odada dik yürüyen insanlara bakarak gerçek eğimi (ayarın ±12 derece çevresinde) bulur ve `kamera_egimi.json` dosyasına kaydeder. Kurulumdan sonra biri odada 30-40 sn dolaşsın, ekranda `[EGIM] ogrenilen egim: ...` yazısı görünür. Kamera yerinden oynatılırsa bu dosyayı silin ya da uygulamadan `egim_sifirla` komutu gönderin.

Kamera tavanda dik aşağı bakıyorsa `KAMERA_YERI = "tavan"`; dizüstü bilgisayarın kamerasıyla (yandan) denerken `KAMERA_YERI = "yan"` yapın.

> Kapsama: 90 derecelik lensle 2,6 m'den 35 derece eğik bakan kamera, kameranın ~1 m önünden odanın uzak duvarına kadar ayakta insanı boydan görür (uzaktaki insan küçük görünür, 6-7 m sonrası için çözünürlük denenmeli). Kameranın tam altı görülmez.

## Düşme algılama

- **Görünür düşme:** Kişi yerde yatıyor ve kıpırdamıyorsa `yerde_hareketsiz` alarmı verilir. Ani düşüşten hemen sonra 1 sn kıpırdamamak yeter (`DUSUS_SONRASI_BEKLEME_SN`), yavaşça kendisi uzanan kişi için 5 sn beklenir (`BEKLEME_SANIYESI`). Yatma kararı son 1,5 sn'deki karelerin %70'ine göre verilir; iskelet titremesi yanlış alarm üretmez. Model bir iki kare kaçırsa da sayaç devam eder. Kişi kalkınca sayaç hemen iptal olur.
- **Görüş dışına düşme (masa, tezgah, dolap arkası):** Kişi ani düşüş yaptıktan ya da yattıktan sonra kaybolursa, veya başı ve omuzları görünmeyip yalnızca bacakları görünürse (üst gövdesi masanın altında) 10 sn (`GIZLI_BEKLEME_SN`) beklenir. Bu sürede ayakta görünmezse `gorus_disi_dusme` alarmı verilir. Görünen bacakları kıpırdıyorsa süre baştan başlar (bilinci yerinde).
- **Kişi görünmüyor uyarısı:** Kişi odanın ortasında hiçbir düşme işareti olmadan kaybolur ve 30 sn görünmezse `kisi_gorunmuyor` uyarısı gider (kamera düşüşü göremeyecek kadar hızlı biçimde dolap arkasına düşmüş olabilir). Bu alarm değildir, buzzer çalmaz. Kişi tekrar görünürse `kisi_tekrar_goruldu` gider.
- **Odadan çıkma:** Çerçevenin kenarından ya da `CIKIS_BOLGELERI` içinden kaybolan kişi için alarm ve uyarı verilmez. Kenardan çıkan kişinin önce başı kadrajdan çıkabilir; program bunu da kenardan çıkış sayar.
- **Alarm kapatılınca** (uygulamadan `alarm_kapat`) yerdeki kişi için alarm, kişi kalkana kadar yeniden çalmaz.
- **Acil durum butonu (Arduino):** Kamera kişiyi hiç göremese bile butona basılarak yardım çağrılabilir.

Eşikler (`GOVDE_ESIGI_M`, `OMUZ_ALCAK_M`, `GIZLI_BEKLEME_SN`, `KAYBOLMA_UYARI_SN`) atölyede yapılacak denemelerle ayarlanmalıdır. Canlı pencerenin altındaki satırda `govde`, `bacak`, `omuz` değerleri görünür; ayar yaparken bunlara bakılır.

## Testler

Gerçek kamera olmadan, sentetik iskelet verisiyle: `raspberry_pi/testler/kamera_simulasyon.py` insanın 3B iskeletini oluşturur (yürüme, eğilme, çömelme, oturma, düşme...), duvardaki eğik kameraya göre görüntüye düşürür, masa ve dolapların arkasında kalan eklemleri gizler, gürültü ve kaçırılan kareler ekler.

```bash
cd raspberry_pi
python3 -m unittest discover -s testler -v            # tüm testler
python3 testler/test_senaryolar.py --rapor            # senaryo tablosu

cd ../arduino/test
g++ -std=c++17 -I. test_sensor_ve_alarm.cpp -o arduino_test && ./arduino_test
```

Her senaryo 5 farklı gürültüyle, Pi hızında (5 kare/sn) ve bilgisayar hızında (15 kare/sn) denenir. Senaryolar: eğilme, çömelip ayakkabı bağlama, diz çökme, sandalyede ve masada oturma, yerde oturma, kenardan ve kapıdan odadan çıkma, dolap arkasına yürüme, düşüp hemen kalkma, öne/arkaya/yana düşme, kameraya doğru ve kameradan uzağa düşme, odanın uzak ucunda düşme, bayılma, masa/tezgah/dolap arkasına düşme, iki kişi. Ayrıca kamera ±10 cm yüksekte ya da ±5 derece farklı eğimle takılmış gibi denenir (eğimi kendisi öğrenir), tavan kamerası için kısa bir set de vardır.

> Sınır: Testler sentetik iskeletle yapıldı; gerçek kamerayla MediaPipe'ın bu açıda iskeleti ne kadar iyi bulduğu denenmeli. Bilinen zayıf nokta: kameraya çok yakında, bakış yönü boyunca yan yatan kişi (omuzlar üst üste görünür) bazen yatıyor sayılmaz. Esya arkasına düşmede alarm ~12 sn'de gelir (10 sn bekleme), çünkü kişinin kendisi kalkabilir.

**Birden fazla kişi:** `ISKELET_MODU = "resim"` iken kişiler her karede baştan aranır, böylece yan yana duran iki kişinin ikisi de bulunur. `"video"` modu biraz daha hızlıdır ama MediaPipe yakın duran ikinci kişiyi kaçırır. Pencere ayrı, görüntü işleme ayrı iş parçacığında çalışır; işleme yavaşlasa da pencere donmaz. Bir adım 3 sn'den uzun sürerse ekrana `[YAVAS]` satırıyla hangi adım olduğu yazılır.

## MQTT konuları

`<istasyon>` yerine `ISTASYON_ADI` yazılır (varsayılan değeri `atolye-1`). Bütün mesajlar JSON biçimindedir.

| Konu | Yön | İçerik |
| --- | --- | --- |
| `atolye/<istasyon>/dusme` | Pi → uygulama | `yerde_hareketsiz` ve `gorus_disi_dusme` (iskelet resmi `iskelet_jpg_base64` alanında), `kisi_gorunmuyor` (uyarı, resimli), `kisi_tekrar_goruldu`, `kisi_kalkti`, `acil_buton`, `acil_buton_iptal`, `alarm_kapatildi` |
| `atolye/<istasyon>/gaz` | Pi → uygulama | `gaz_alarmi`, `duman_alarmi` (`deger` ile birlikte), `gaz_temiz`, `duman_temiz` |
| `atolye/<istasyon>/olcum` | Pi → uygulama | `{"olay":"olcum","gaz":412,"duman":300}`, 5 saniyede bir (son değer broker'da saklanır) |
| `atolye/<istasyon>/durum` | Pi → uygulama | `cevrimici` / `cevrimdisi` (saklanır), `arka_plan_sifirlandi`, `arduino_hazir`, `arduino_koptu`, `sensor_isiniyor` |
| `atolye/<istasyon>/komut` | uygulama → Pi | `arka_plan_kaydet` (ortam resmini sıfırla ve baştan öğren), `sustur` (buzzer'ı 5 dk sustur), `alarm_kapat` (yardım geldi: düşme ve acil buton alarmlarını kapat). Düz metin ya da `{"komut":"..."}` |

Telefon olmadan deneme:

```bash
mosquitto_sub -h <pi-ip> -t 'atolye/#' -v
mosquitto_pub -h <pi-ip> -t atolye/atolye-1/komut -m sustur
```

## Arduino

Kod `arduino/sensor_ve_alarm/sensor_ve_alarm.ino` dosyasında. Arduino IDE ile Uno ya da Nano'ya yüklenir. USB kablosuyla Pi'ye takılır. Port otomatik bulunur, gerekirse `ARDUINO_PORT` ayarından elle girilir.

| Parça | Arduino pini |
| --- | --- |
| Gaz sensörü (örn. MQ-5/MQ-6) analog çıkışı (AO) | A0 |
| Duman sensörü (örn. MQ-2) analog çıkışı (AO) | A1 |
| Buzzer (+) | D8 |
| RGB LED kırmızı / yeşil / mavi (220 Ω dirençle) | D9 / D10 / D11 |
| Acil durum butonu (bir ucu D2'ye, diğer ucu GND'ye) | D2 |
| Sensör VCC / GND | 5V / GND |

Ayarlar dosyanın başında bulunur: eşik değerleri (`GAZ_ESIK`, `DUMAN_ESIK`), ortak anotlu LED ve pasif buzzer seçimi. Pasif buzzer kullanılırsa mavi LED'i 11. pinden 6. pine alın (Uno'da `tone()` 11. pinin PWM'ini bozar). MQ sensörleri ilk 60 saniye ısınır, bu sürede alarm verilmez ve ışık mavi yanar. Eşikler atölyede `OLCUM` değerlerine bakılarak ayarlanmalıdır.

Işık ve ses:

| Durum | Işık | Buzzer |
| --- | --- | --- |
| Acil buton | kırmızı, hızlı yanıp söner | hızlı bip |
| Duman | mor, hızlı yanıp söner | hızlı bip |
| Gaz | turuncu, hızlı yanıp söner | hızlı bip |
| Düşme (Pi'den `DUSME`) | kırmızı, yavaş yanıp söner | kesik bip |
| Pi'den 30 sn haber yok | mavi, yanıp söner | sessiz |
| Sensörler ısınıyor | mavi | sessiz |
| Normal | yeşil | sessiz |

Seri protokol (9600 baud, her mesaj bir satır):

- Pi → Arduino: `DUSME`, `TAMAM`, `SUSTUR`, `SIFIRLA`, `PING` (10 sn'de bir)
- Arduino → Pi: `HAZIR`, `ISINIYOR kalan=45`, `OLCUM gaz=412 duman=300`, `ALARM gaz=612`, `ALARM duman=700`, `TEMIZ gaz`, `TEMIZ duman`, `SUSTURULDU`, `ACIL` (butona kısa basış), `ACIL_IPTAL` (3 sn basılı tutma)

Arduino, Pi'den bağımsız olarak da çalışır: gaz ya da duman algılarsa Pi kapalı olsa bile buzzer ve ışıkla uyarır.
