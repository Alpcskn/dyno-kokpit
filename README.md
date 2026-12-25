# Dyno Kokpit — Pico 2 W Saf BLE (NUS) & USB Serial

Raspberry Pi Pico 2 W / Pico W için Nordic UART Service (NUS) tabanlı **BLE + USB Serial** motor dyno firmware'i ve GitHub Pages üzerinden telefon/bilgisayara kurulabilen çevrimdışı **PWA** arayüzü.

## Dosya Yapısı

- `Dyno_BLE_USB/Dyno_BLE_USB.ino` — Pico 2 W / Pico W (veya `USE_BLE 0` ile düz Pico) çift çekirdekli firmware.
- `index.html` — Mat siyah kokpit PWA arayüzü (Web Bluetooth + WebSerial + yerel test arşivi).
- `manifest.json` — Uygulama manifest dosyası (SVG + PNG + maskable ikonlar).
- `sw.js` — Çevrimdışı Service Worker (HTML için network-first, statik varlıklar için cache-first).
- `icon.svg`, `icon-192.png`, `icon-512.png`, `icon-maskable-512.png` — Uygulama ikonları.

## Arduino IDE Ayarları (`arduino-pico`)

1. **Tools → Board:** `Raspberry Pi Pico 2 W` (veya `Raspberry Pi Pico W`)
2. **Tools → IP/Bluetooth Stack:** `IPv4 + Bluetooth` (`arduino-pico 6.0.0` `rpipico2w` için FQBN: `rp2040:rp2040:rpipico2w:ipbtstack=ipv4btcble`)
3. Bluetooth olmayan düz Pico / Pico 2 için sketch başındaki `#define USE_BLE 0` değerini kullanın.

## Donanım Pinleri (Varsayılan)

| İşlev | Pin |
| --- | --- |
| Buzzer | `GP8` |
| Durum LED | `GP13` |
| ESC PWM Sinyali | `GP2` (`GP2`, `GP3`, `GP12`, `GP26` desteklenir; ADC ile çakışamaz) |
| HX711 SCK / DOUT | `GP10` / `GP11` (`16-6` ve `14-15` profilleri de mevcut) |
| Batarya Voltaj ADC | `GP26` (`ADC0`) |
| INA169 Akım ADC | `GP27` (`ADC1`) |

## Yapılan Düzeltmeler

- **BLE Yazma Handle & CCCD:** `bleWriteCallback` artık `BTstackLib`'in geçirdiği gerçek `bleRxValueHandle` değerini eşler (`CHAR_ID_RX` geriye dönük yedekli) ve CCCD yazma olaylarını işler.
- **BLE Thread-Safety & Kuyruk:** `BluetoothLock` koruması eklendi; uzun rapor aktarımı sırasında periyodik `/api/status` yanıtlarının kuyruğu şişirmesi engellendi; arayüzde ağır istekler sırasında polling duraklatılır ve BLE zaman aşımı `25 s` olarak ayarlandı.
- **4–7 Haneli PIN:** Numpad'in 4. rakamda otomatik gönderme hatası giderildi; yeni PIN yalnızca 4–7 rakam kabul eder.
- **USB WebSerial Temiz Kapatma:** `pipeTo()` promise'leri beklenerek bağlantı kesilince yeniden bağlanmayı engelleyen `locked stream` hatası düzeltildi.
- **URL Decode & Güvenli JSON:** Tam `%XX` / `+` URL çözme (Türkçe karakterler ve `#` dahil), tam parametre adı eşleme, JSON string kaçışı (`"`, `\`, kontrol karakterleri) ve sonsuz döngü riski olmayan sıra-bağımsız kalibrasyon JSON ayrıştırıcı eklendi.
- **Güvenlik:** `RESET_PIN`, `SET_PIN`, `BLE 0`, `STREAM`, `TARE` ve `CAL_ZERO` CLI komutları yalnızca USB üzerinden çalışacak şekilde kısıtlandı. ESC pini ile ADC pin çakışması hem arayüzde hem firmware'de engellendi.
- **Non-blocking Auto-Zero & Core 1 Emniyeti:** Otomatik dara/sıfır akım Core 0'ı bloklamaz, yalnızca taze HX711 okuması varsa offset günceller ve Core 1 testten önce tamamlanmasını bekler. Test sonu ve çift yönlü dönüş rampalarında `eStopReq`/emniyet limitleri kontrol edilir; azalan taramalar başlangıç PWM'ine yumuşak rampa ile çıkar; EEPROM kaydında `__dmb()` bellek bariyeri kullanılır ve Core 1 onayı yoksa flash yazma ertelenir.
- **Grafik, Birim & PWA:** A/B kıyaslama PWM değerine göre hizalandı; birim (`g`, `kgf`, `N`) tepe kartı ve osiloskop ölçeğine bağlandı; tek yönlü / 3D ESC için hızlı PWM butonları dinamikleşti; HTML kaçışı ve hata yakalama eklendi; PNG/maskable ikonlar ve güvenli `sw.js` önbellekleme eklendi.

## Tarayıcı Uyumluluğu

- **Android / PC:** Chrome veya Edge (Web Bluetooth ve masaüstünde WebSerial destekli).
- **iOS:** Safari Web Bluetooth desteklemez; **Bluefy** tarayıcısı ile kullanabilirsiniz.

## CLI Notları

- Seri monitörden `PWM <deger>` gönderildiğinde fail-safe gereği `3.5 s` içinde heartbeat (`STATUS`/`PING`) gelmezse motor durur.
- `HELP` komutu güncel tüm komut listesini yazdırır.
