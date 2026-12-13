#include <Arduino.h>
#include <Wire.h>

// --- SENSÖR KÜTÜPHANELERİ ---
#include "HX711.h"
#include <Adafruit_ADS1X15.h>
#include <Adafruit_BMP280.h>
#include "SparkFun_SCD30_Arduino_Library.h"

/* --- PİN TANIMLAMALARI --- */
#define PIN_MQ4 36         // VP pini (Metan)
#define PIN_MQ7 39         // VN pini (CO)

#define PIN_NEM_1 34       // 1. Nem Sensörü
#define PIN_NEM_2 35       // 2. Nem Sensörü

#define LOADCELL_1_DT  32  // 1. Loadcell (HX711)
#define LOADCELL_1_SCK 33

#define LOADCELL_2_DT  25  // 2. Loadcell (HX711)
#define LOADCELL_2_SCK 26

#define I2C_SDA 21         // ESP32 I2C Pinleri
#define I2C_SCL 22

// UART2 Pinleri (Master ile haberleşmek için)
#define RXD2 16
#define TXD2 17

/* --- HABERLEŞME AYARLARI --- */
#define SYNC_BYTE 0xAA 

/* --- VERİ YAPISI (MASTER İLE BİREBİR AYNI OLMALIDIR) --- */
typedef struct __attribute__((packed)) {
    uint16_t mq4_val;      // ppm (Metan)
    uint16_t mq7_val;      // ppm (CO)
    uint16_t nem_1_val;    // % (Relative Humidity)
    uint16_t nem_2_val;    // % (Relative Humidity)
    float    ph_val;       // pH değeri
    int32_t  raw_weight_1; // Gram
    int32_t  raw_weight_2; // Gram
    float    co2;          // ppm
    float    temperature;  // Celcius
    float    pressure;     // Pascal (Pa) 
    uint8_t  checksum;      
} SensorData_t;

SensorData_t sensorData;

/* --- SENSÖR NESNELERİ --- */
HX711 scale1;
HX711 scale2;
Adafruit_ADS1115 ads; // ADS1115 nesnesi (pH için)
Adafruit_BMP280 bmp;  // BMP280 nesnesi
SCD30 scd30;          // SCD30 nesnesi

// --- CHECKSUM HESAPLAMA ---
uint8_t calcChecksum(uint8_t *data, size_t length) {
    uint8_t chk = 0;
    for (size_t i = 0; i < length - 1; i++) {
        chk ^= data[i];
    }
    return chk;
}

void setup() {
    // Hata ayıklama için Serial0 (USB)
    Serial.begin(115200);
    
    // Master ile haberleşme için Serial2
    // ESP32'de UART2 başlatılıyor: RX=16, TX=17
    Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

    // I2C Başlatma
    Wire.begin(I2C_SDA, I2C_SCL);

    // --- SENSÖR BAŞLATMALARI ---
    
    // 1. Loadcell Kurulumu
    scale1.begin(LOADCELL_1_DT, LOADCELL_1_SCK);
    scale1.set_scale(2280.f); // Geçici kalibrasyon değeri (Gr için ayarla)
    scale1.tare();            // Başlangıçta darayı al

    // 2. Loadcell Kurulumu
    scale2.begin(LOADCELL_2_DT, LOADCELL_2_SCK);
    scale2.set_scale(2280.f); // Geçici kalibrasyon değeri (Gr için ayarla)
    scale2.tare();            // Başlangıçta darayı al

    // ADS1115 Kurulumu (pH Sensörü için)
    if (!ads.begin()) {
        Serial.println("HATA: ADS1115 bulunamadı!");
    }

    // BMP280 Kurulumu (I2C adresi genellikle 0x76 veya 0x77'dir)
    if (!bmp.begin(0x76)) { 
        Serial.println("HATA: BMP280 bulunamadı!");
    }

    // SCD30 Kurulumu
    if (!scd30.begin()) {
        Serial.println("HATA: SCD30 bulunamadı!");
    }

    Serial.println("Slave ESP32 Baslatildi. Veriler okunuyor...");
}

unsigned long last_read_time = 0;

void loop() {
    
    // Her 500 ms'de bir sensörleri oku ve Master'a gönder
    if (millis() - last_read_time >= 500) {
        last_read_time = millis();

        // ---------------------------------------------------------
        // 1. ANALOG SENSÖR OKUMALARI VE KALİBRASYONLARI
        // ---------------------------------------------------------
        
        // MQ4 (Metan): 0-4095 arasını 0-10000 ppm arası mapliyoruz (Geçici formül)
        int mq4_raw = analogRead(PIN_MQ4);
        sensorData.mq4_val = map(mq4_raw, 0, 4095, 0, 10000); 

        // MQ7 (CO): 0-4095 arasını 0-1000 ppm arası mapliyoruz (Geçici formül)
        int mq7_raw = analogRead(PIN_MQ7);
        sensorData.mq7_val = map(mq7_raw, 0, 4095, 0, 1000);

        // Toprak Nemi 1: Kuruyken 4095, ıslakken ~1200 gelir (0-100% RH arasına çeviriyoruz)
        int nem1_raw = analogRead(PIN_NEM_1);
        int nem1_mapped = map(nem1_raw, 4095, 1200, 0, 100);
        sensorData.nem_1_val = constrain(nem1_mapped, 0, 100);

        // Toprak Nemi 2
        int nem2_raw = analogRead(PIN_NEM_2);
        int nem2_mapped = map(nem2_raw, 4095, 1200, 0, 100);
        sensorData.nem_2_val = constrain(nem2_mapped, 0, 100);

        // ---------------------------------------------------------
        // 2. I2C VE DİJİTAL SENSÖR OKUMALARI
        // ---------------------------------------------------------
        
        // Loadcell Ağırlıkları (Gram)
        sensorData.raw_weight_1 = (int32_t)scale1.get_units(10); // 3 okuma ortalaması
        sensorData.raw_weight_2 = (int32_t)scale2.get_units(10);

        // BMP280 (Sıcaklık ve Basınç)
        sensorData.temperature = bmp.readTemperature(); // Celcius
        sensorData.pressure = bmp.readPressure();       // Pascal (Pa)

        // SCD30 (CO2) - Sensör hazırsa veriyi al
        if (scd30.dataAvailable()) {
            sensorData.co2 = scd30.getCO2(); // ppm
        }

        // ADS1115 ile pH Okuması (A0 pinine bağlı olduğunu varsayıyoruz)
        int16_t adc0 = ads.readADC_SingleEnded(0);
        float voltage = ads.computeVolts(adc0); 
        // Endüstri standardı pH kalibrasyonu (2.5V = 7 pH, Eğim = ~0.18V/pH)
        // Kendi probuna göre 7.0 ve 0.18 değerlerini ayarlayabilirsin.
        sensorData.ph_val = 7.0 + ((2.5 - voltage) / 0.18); 

        // ---------------------------------------------------------
        // 3. VERİYİ PAKETLE VE MASTER'A GÖNDER
        // ---------------------------------------------------------
        
        // Checksum hesapla
        sensorData.checksum = calcChecksum((uint8_t*)&sensorData, sizeof(SensorData_t));

        // Master cihaza Serial2 üzerinden veriyi yolla
        Serial2.write(SYNC_BYTE);
        Serial2.write((uint8_t*)&sensorData, sizeof(SensorData_t));
        
        // İsteğe bağlı: Hata ayıklama için Serial0 (USB) üzerinden yazdır
        // Serial.printf("Sıcaklık: %.2f C | Basınç: %.2f Pa | pH: %.2f | Nem1: %% %d\n", 
        //               sensorData.temperature, sensorData.pressure, sensorData.ph_val, sensorData.nem_1_val);
    }
}