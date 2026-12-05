// Arduino kodunu bilgisayarda calistirip dener:
//   g++ -std=c++17 -I. test_sensor_ve_alarm.cpp -o /tmp/arduino_test && /tmp/arduino_test
#include "Arduino.h"

namespace sahte {
unsigned long zaman = 0;
std::map<int, int> analog, dijital_giris, pwm, dijital_cikis;
int ton = 0;
}
SahteSeri Serial;

#include "../sensor_ve_alarm/sensor_ve_alarm.ino"

static int hata = 0;
#define KONTROL(kosul, mesaj)                                   \
  do {                                                          \
    if (kosul) {                                                \
      printf("  GECTI  %s\n", mesaj);                           \
    } else {                                                    \
      printf("  KALDI  %s (satir %d)\n", mesaj, __LINE__);      \
      hata++;                                                   \
    }                                                           \
  } while (0)

// ms kadar zaman ilerlet, her 10 ms'de loop() cagir
void ilerle(unsigned long ms) {
  for (unsigned long i = 0; i < ms; i += 10) {
    sahte::zaman += 10;
    loop();
  }
}
bool gonderdi(const char *s) { return Serial.giden.find(s) != std::string::npos; }
bool kirmizi() { return sahte::pwm[KIRMIZI_PIN] > 200 && sahte::pwm[YESIL_PIN] < 50; }
bool yesil() { return sahte::pwm[YESIL_PIN] > 200 && sahte::pwm[KIRMIZI_PIN] < 50; }
bool mavi() { return sahte::pwm[MAVI_PIN] > 200 && sahte::pwm[KIRMIZI_PIN] < 50; }
bool buzzer_ottu_mu(unsigned long ms) {  // bu sure icinde buzzer hic acildi mi?
  for (unsigned long i = 0; i < ms; i += 10) {
    sahte::zaman += 10;
    loop();
    if (sahte::dijital_cikis[BUZZER_PIN] == HIGH) return true;
  }
  return false;
}

void sifirdan_baslat(unsigned long baslangic = 0) {
  sahte::zaman = baslangic;
  sahte::analog[GAZ_PIN] = 100;
  sahte::analog[DUMAN_PIN] = 100;
  sahte::dijital_giris.clear();
  Serial.giden.clear();
  Serial.gelen.clear();
  // global durumu sifirla
  okumaSirasi = 0; okumaDoldu = false; gazSayac = dumanSayac = 0;
  gazAlarm = dumanAlarm = dusmeAlarm = acilAlarm = false;
  butonOnceki = false; susturuldu = false; piHicKonusmadi = true;
  sonOkuma = sonOlcumGonderme = sonPiMesaji = 0; gelenUzunluk = 0;
  isinmaBitti = false; acilisZamani = 0;
  setup();
}

int main() {
  printf("Arduino sensor_ve_alarm testleri\n");

  printf("[1] Acilis ve isinma\n");
  sifirdan_baslat();
  KONTROL(gonderdi("HAZIR"), "acilista HAZIR gonderir");
  sahte::analog[GAZ_PIN] = 900;
  ilerle(30000);
  KONTROL(!gonderdi("ALARM"), "isinirken (ilk 60 sn) gaz alarmi vermez");
  KONTROL(gonderdi("ISINIYOR kalan="), "isinirken ISINIYOR gonderir");
  KONTROL(mavi(), "isinirken isik mavi");

  printf("[2] Gaz alarmi, histerezis\n");
  ilerle(32000);
  KONTROL(gonderdi("ALARM gaz="), "isinma bitince gaz alarmi");
  KONTROL(buzzer_ottu_mu(1000), "gaz alarminda buzzer calar");
  Serial.giden.clear();
  sahte::analog[GAZ_PIN] = 380;  // esigin (400) altinda ama histerezis (350) ustunde
  ilerle(3000);
  KONTROL(!gonderdi("TEMIZ gaz"), "esigin hemen altinda alarm surer (histerezis)");
  sahte::analog[GAZ_PIN] = 200;
  ilerle(3000);
  KONTROL(gonderdi("TEMIZ gaz"), "deger dusunce TEMIZ gaz");
  KONTROL(yesil(), "alarm bitince isik yesil");

  printf("[3] Tek bir sicrama alarm vermez\n");
  Serial.giden.clear();
  sahte::analog[DUMAN_PIN] = 1000;
  ilerle(200);
  sahte::analog[DUMAN_PIN] = 100;
  ilerle(3000);
  KONTROL(!gonderdi("ALARM duman"), "tek okumalik duman sicramasi alarm degil");

  printf("[4] Pi'den DUSME / TAMAM / SUSTUR\n");
  Serial.yaz("DUSME\n");
  ilerle(100);
  KONTROL(buzzer_ottu_mu(2000), "DUSME gelince buzzer calar");
  Serial.yaz("SUSTUR\n");
  ilerle(50);
  KONTROL(gonderdi("SUSTURULDU"), "SUSTUR'a SUSTURULDU cevabi");
  KONTROL(!buzzer_ottu_mu(5000), "susturulunca buzzer calmaz");
  KONTROL(kirmizi() || sahte::pwm[KIRMIZI_PIN] == 0, "susturulsa da isik yanip soner");
  Serial.yaz("TAMAM\r\n");  // Windows satir sonu da olur
  ilerle(100);
  KONTROL(yesil(), "TAMAM gelince isik yesil");

  printf("[5] Susturma 5 dk sonra biter\n");
  Serial.yaz("DUSME\n");
  ilerle(301000);
  Serial.yaz("PING\n");
  KONTROL(buzzer_ottu_mu(2000), "5 dk sonra susturma biter, dusme alarmi yine calar");
  Serial.yaz("SIFIRLA\n");
  ilerle(100);

  printf("[6] Acil buton\n");
  Serial.giden.clear();
  sahte::dijital_giris[BUTON_PIN] = LOW;
  ilerle(200);
  sahte::dijital_giris[BUTON_PIN] = HIGH;
  ilerle(100);
  KONTROL(gonderdi("ACIL\n"), "kisa basis ACIL gonderir");
  KONTROL(buzzer_ottu_mu(1000), "acil durumda buzzer calar");
  Serial.giden.clear();
  sahte::dijital_giris[BUTON_PIN] = LOW;
  ilerle(3200);
  sahte::dijital_giris[BUTON_PIN] = HIGH;
  ilerle(100);
  KONTROL(gonderdi("ACIL_IPTAL"), "3 sn basili tutunca ACIL_IPTAL");
  KONTROL(!gonderdi("ACIL\n"), "uzun basis birakilinca tekrar ACIL gondermez");
  Serial.giden.clear();
  sahte::dijital_giris[BUTON_PIN] = LOW;  // titresim: 20 ms
  ilerle(20);
  sahte::dijital_giris[BUTON_PIN] = HIGH;
  ilerle(200);
  KONTROL(!gonderdi("ACIL"), "20 ms'lik titresim ACIL sayilmaz");

  printf("[7] Pi sustu (30 sn haber yok)\n");
  Serial.yaz("PING\n");
  ilerle(100);
  ilerle(31000);
  bool mavi_gordu = false;
  for (int i = 0; i < 200; i++) { ilerle(10); if (mavi()) mavi_gordu = true; }
  KONTROL(mavi_gordu, "Pi 30 sn konusmazsa mavi yanip soner");
  KONTROL(!buzzer_ottu_mu(2000), "Pi yokken buzzer sessiz");

  printf("[8] Cok uzun satir tasma yapmaz\n");
  Serial.yaz(std::string(100, 'X') + "\nDUSME\n");
  ilerle(100);
  KONTROL(dusmeAlarm, "100 karakterlik bozuk satirdan sonra DUSME yine anlasilir");
  Serial.yaz("TAMAM\n");
  ilerle(100);

  printf("[9] millis() 49,7 gunde basa doner\n");
  sifirdan_baslat(4294967295UL - 120000UL);  // tasmadan 2 dk once acilmis
  ilerle(65000);                              // isinma bitti
  KONTROL(isinmaBitti, "isinma bitti");
  ilerle(70000);                              // millis() basa dondu
  sahte::analog[GAZ_PIN] = 900;
  ilerle(3000);
  KONTROL(gonderdi("ALARM gaz="), "millis basa dondukten sonra gaz alarmi yine calisir");

  printf("\n%s (%d hata)\n", hata ? "KALDI" : "HEPSI GECTI", hata);
  return hata ? 1 : 0;
}
