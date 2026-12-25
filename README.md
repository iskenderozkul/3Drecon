# 3Drecon: Android için hızlı 3B ortam tarayıcı

## ⬇ [Son sürümü indir: 3Drecon v3.0 APK](https://github.com/iskenderozkul/3Drecon/raw/main/dist/3Drecon-latest.apk)

Bu bağlantı her zaman en son sürümü verir. Sabit sürüm:
[3Drecon-v3.0.apk](https://github.com/iskenderozkul/3Drecon/raw/main/dist/3Drecon-v3.0.apk)

- Android 8.0 veya üstü, ARM telefon ve **Google Play Services for AR (ARCore)** gerekir.
- **Eski sürüm yüklüyse önce kaldırın.** v3.0 farklı bir anahtarla imzalandı, bu yüzden
  Android onu eski sürümün üzerine kurmaz. Kaldırmadan önce saklamak istediğiniz
  modelleri paylaşın: uygulama silinince kayıtlı dosyalar da silinir.

## Kullanım

1. Uygulamayı açın, kamera izni verin. Tarama kendiliğinden başlar.
2. Telefonu odada yavaşça gezdirin. Taranan yüzeyler 10 cm'lik turkuaz ızgarayla kaplanır;
   ızgara olmayan yer henüz taranmamıştır.
3. **3B model** ile modeli çevirip bakın, yaklaşık en × boy × yükseklik ölçüsünü görün.
4. **Kaydet** ile GLB, OBJ veya PLY olarak kaydedip paylaşın.

| Düğme | İşlevi |
|---|---|
| Sıfırla | Onay ister, modeli siler, taramayı yeniden başlatır |
| İşaret | Ekranın ortasındaki yüzeye işaret koyar |
| Orta düğme | Taramayı duraklatır / sürdürür |
| 3B model | Modeli açar: tek parmak döndürür, iki parmak yakınlaştırır ve taşır |
| Kaydet | GLB (önerilen), OBJ, PLY |
| Sağ üst | Görünüm modları, ölçümler, günlük, klasik motor |

## v3.0'da ne değişti

- **Yeni füzyon çekirdeği** (`app/src/main/cpp/fusion/`): 2,5 cm voksel, çok iş parçacıklı.
  Yalnızca değişen bloklar yeniden üçgenlenir; yumuşatma ayrı iş parçacığında yapılır.
- **Kareler artık boşa atılmıyor.** Eski motor hareket hâlinde geçerli derinlik karelerinin
  çoğunu eliyordu. Taramanın yavaş ve boşluklu olmasının ana nedeni buydu.
- 3B görüntüleyici, oda ölçüsü, GLB kaydı, Türkçe ve sadeleştirilmiş arayüz, kısa tarama ipuçları.
- Yayınlanan APK artık hata ayıklama derlemesi değil, optimize sürüm derlemesidir.

### Ölçüm

Aynı 12 saniyelik yapay oda taraması, aynı arm64 kodu, bilgisayardaki Android emülatöründe:

| | Yeni motor | Klasik motor (Tango) |
|---|---|---|
| İşlenen kare | 149 / 180 | 17 / 180 |
| Görünen yüzeyin kaplanan kısmı | %96,6 | %17,0 |
| Ortanca yüzey hatası | 1,9 mm | 2,5 mm |

**Bu sayılar yapay ve temiz derinlik verisiyle, emülatörde alındı. v3.0 henüz gerçek bir
telefonda denenmedi.** Telefonda hız, kapsama ve hata farklı olacaktır; tablo yalnızca iki
motoru karşılaştırır.

## Sınırlar

- En iyi sonuç Depth API destekleyen telefonlarda alınır. Diğerlerinde derinlik kameradan
  hesaplanır; bu daha yavaş ve daha kabadır.
- Ayna, cam, parlak yüzey ve çok yakın nesneler doğru ölçülmez.
- 2,5 cm'den ince ayrıntılar kaybolabilir. Ölçüler yaklaşıktır, imalat için kullanmayın.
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
tools/native-bench.sh app/src/test/cpp/scan_benchmark.cpp arm64 app/src/main/cpp 12 1          # yeni motor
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
| `app/src/main/cpp/fusion/` | Yeni füzyon ve yüzey çıkarma |
| `app/src/main/cpp/gl/`, `io/`, `mesh/` | Çizim, dışa aktarma, ölçü |
| `app/src/main/cpp/tango/`, `tsdf/`, `mvs/` | Klasik motor ve derinlik sensörsüz yol |
| `app/src/main/java/com/example/` | ARCore oturumu ve Compose arayüzü |

Eski motorun ayrıntıları: [docs/classic-engine.md](docs/classic-engine.md).
