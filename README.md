# 3Drecon: Android için hızlı 3B ortam tarayıcı

## ⬇ [Son sürümü indir: 3Drecon v3.1 APK](https://github.com/iskenderozkul/3Drecon/raw/main/dist/3Drecon-latest.apk)

Bu bağlantı her zaman en son sürümü verir. Sabit sürüm:
[3Drecon-v3.1.apk](https://github.com/iskenderozkul/3Drecon/raw/main/dist/3Drecon-v3.1.apk)

- Android 8.0 veya üstü, ARM telefon ve **Google Play Services for AR (ARCore)** gerekir.
- v3.0'ın üzerine doğrudan kurulur. **v2.x yüklüyse önce kaldırın:** imza anahtarı farklı,
  Android üzerine kurmaz. Kaldırmadan önce saklamak istediğiniz
  modelleri paylaşın: uygulama silinince kayıtlı dosyalar da silinir.

## Kullanım

1. Uygulamayı açın, kamera izni verin. Tarama kendiliğinden başlar.
2. Telefonu odada gezdirin. Taranan yüzeyler çizgi ağıyla kaplanır; ağ olmayan yer henüz
   taranmamıştır. Ayrıntı istediğiniz nesneye yaklaşın ve yavaşlayın.
3. **3B model** ile modeli çevirip bakın, yaklaşık en × boy × yükseklik ölçüsünü görün.
4. **Kaydet** ile GLB, OBJ veya PLY olarak kaydedip paylaşın.

| Düğme | İşlevi |
|---|---|
| Sıfırla | Onay ister, modeli siler, taramayı yeniden başlatır |
| İşaret | Ekranın ortasındaki yüzeye işaret koyar |
| Orta düğme | Taramayı duraklatır / sürdürür |
| 3B model | Modeli açar: tek parmak döndürür, iki parmak yakınlaştırır ve taşır |
| Kaydet | GLB (önerilen), OBJ, PLY |
| Sağ üst | Mesh görünümü (**Çizgi** / **Düz renk**), ölçümler, günlük, klasik motor |

## v3.1'de ne değişti

v3.0 gerçek bir telefonda (HONOR REA-NX9) denendi; o taramanın günlüğündeki sorunlar düzeltildi.

- **Mesafeye göre mesh.** Uzakta ve düz yüzeyde 5 cm, orta mesafede 2,5 cm, yakındaki nesnede
  1,25 cm ızgara. Hızlı harekette ızgara kabalaşır, yavaş çekimde incelir.
- **Düz yüzeyler düz.** Zemin, duvar ve masalar düzlem olarak tanınır, her karede Kalman
  tarzı güncellenir ve mesh bu düzleme ütülenir.
- **Daha az boşluk.** ARCore'un düşük güvenli saydığı derinlik atılmıyor, düşük ağırlıkla kullanılıyor.
- **Kaymaya anında düzeltme.** Her kare mevcut modele hizalanır. Aynı yere dönünce ikinci bir
  duvar oluşmaz, havada kalan parçalar silinir. Konum sıçrarsa eski yüzey aranır, tarama sürer.
- **İşaretler modele bağlı**; ARCore bağlantı noktalarıyla birlikte kaymaz.
- **Kamera rengi yok.** Mesh çizgi veya düz renktir. Yalnızca bu, v3.0 motorunun işlemci
  yükünü yaklaşık %13 azalttı. Kaydedilen modeller de tek renktir.

### Ölçüm

Bilgisayardaki x86_64 emülatörde yapay oda. Derinlik hatası telefonun günlüğüne benzetildi:

| | v3.0 | v3.1 |
|---|---|---|
| Düz yüzeyde dalgalanma | 13,2° | 0,2° |
| Ortanca yüzey hatası | 11,6 mm | 1,9 mm |
| Görünen yüzeyin kaplanan kısmı | %90,4 | %97,6 |
| Üçgen sayısı | 160 bin | 79 bin |
| Derinlik karesi başına işlemci | 45 ms | 30 ms |
| Kayma varken havada kalan yüzey (12 sn / 15 sn tarama) | %10,9 / %19,7 | %2,0 / %0,7 |
| Yakın çekimde ortanca hata | 4,2 mm | 0,7 mm |
| Yakın çekimde kare başına işlemci | 17 ms | 28 ms |

**v3.1 henüz gerçek telefonda denenmedi**; telefondaki sayılar farklı olacaktır.

## Sınırlar

- En iyi sonuç Depth API destekleyen telefonlarda alınır. Diğerlerinde derinlik kameradan
  hesaplanır; bu daha yavaş ve daha kabadır.
- Ayna, cam, parlak yüzey ve çok yakın nesneler doğru ölçülmez.
- Uzakta 5 cm'den, yakında 1–2 cm'den ince ayrıntılar kaybolabilir; köşeler hafif yuvarlanır. Ölçüler yaklaşıktır, imalat için kullanmayın.
- Tarama bellekte tutulur. Kapatmadan önce kaydedin.

## Derleme

Android SDK 35, NDK 27.0.12077973, CMake 3.22.1 ve JDK 17+ gerekir.

```bash
./gradlew :app:assembleRelease      # app/build/outputs/apk/release/
./gradlew :app:testDebugUnitTest    # Kotlin birim testleri
```

Sürüm derlemesi yerel hata ayıklama anahtarıyla imzalanır; başka bir bilgisayarda
derlenen APK bunun üzerine kurulmaz.

### Telefonsuz test

Çalışan bir emülatörle yerel kod doğrudan sınanır:

```bash
tools/native-bench.sh app/src/test/cpp/fusion_test.cpp x86_64        # doğruluk testleri
tools/native-bench.sh app/src/test/cpp/engine_regression.cpp x86_64  # motor regresyonu
tools/native-bench.sh app/src/test/cpp/scan_benchmark.cpp x86_64 app/src/main/cpp 12 1 phone -- 12 1 phone,drift -- 10 0.6 phone,near  # telefon hatası, kayma, yakın çekim
tools/native-bench.sh app/src/test/cpp/scan_benchmark.cpp arm64 app/src/main/cpp 12 1 classic  # klasik motor
```

Arayüzü yapay bir odayla denemek için (yalnızca hata ayıklama derlemesinde bulunur):

```bash
./gradlew :app:installDebug -PreconEmulator=true
adb shell am start -n com.example.mobile3drecon/com.example.debug.SimulatedScanActivity
```

Sentetik mesh self-test'i artık her açılışta çalışmaz, bkz. [SELFTEST.md](SELFTEST.md).

## Kod yapısı

| Yer | Görev |
|---|---|
| `app/src/main/cpp/core/` | Motor, kare kuyruğu, derinlik hazırlama |
| `app/src/main/cpp/fusion/` | Füzyon, düzlemler, hizalama ve yüzey çıkarma |
| `app/src/main/cpp/gl/`, `io/`, `mesh/` | Çizim, dışa aktarma, ölçü |
| `app/src/main/cpp/tango/`, `tsdf/`, `mvs/` | Klasik motor ve derinlik sensörsüz yol |
| `app/src/main/java/com/example/` | ARCore oturumu ve Compose arayüzü |

Eski motorun ayrıntıları: [docs/classic-engine.md](docs/classic-engine.md).
