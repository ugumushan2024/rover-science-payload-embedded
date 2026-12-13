#include <Arduino.h>

/* --- HABERLEŞME AYARLARI --- */
#define SYNC_BYTE 0xAA 

// Slave ESP32 ile haberleşmek için UART2 pinleri (ESP32'de standart RX2 ve TX2)
#define SLAVE_RX_PIN 16
#define SLAVE_TX_PIN 17

/* --- PİN AYARLARI --- */
#define LED_PIN 2 
#define YELLOW_LED_PIN 18
#define GREEN_LED_PIN 21
#define RED_LED_PIN 19

/* --- DC MOTOR PİNLERİ --- */
#define DC1_RPWM 32
#define DC1_LPWM 33
#define DC2_RPWM 25
#define DC2_LPWM 26
#define DC3_RPWM 27
#define DC3_LPWM 14

/* --- LEDC PWM KANALLARI (0-5) --- */
#define CH_DC1_R 0
#define CH_DC1_L 1
#define CH_DC2_R 2
#define CH_DC2_L 3
#define CH_DC3_R 4
#define CH_DC3_L 5

#define PWM_FREQ 5000 
#define PWM_RES 8     

/* --- VERİ YAPILARI --- */
typedef struct __attribute__((packed)) {
    uint16_t mq4_val;      
    uint16_t mq7_val;      
    uint16_t nem_1_val;    // % 
    uint16_t nem_2_val;    // % 
    float    ph_val;       
    int32_t  raw_weight_1; 
    int32_t  raw_weight_2; 
    float    co2;          // ppm 
    float    temperature;  // Celcius
    float    pressure;     // Pascal (Pa) 
    uint8_t  checksum;      
} SensorData_t;

typedef struct __attribute__((packed)) {
    int16_t dc1_speed;       
    int16_t dc2_speed;       
    int16_t dc3_speed;       
    int32_t master_stepper1_target; 
    int32_t master_stepper2_target; 
    int32_t slave_stepper1_target;  
    int32_t slave_stepper2_target;  
    uint8_t stop_all;        
    uint8_t led_green;       
    uint8_t led_yellow;      
    uint8_t led_red;         
    uint8_t checksum;       
} MotorCommand_t;

// Global veri tutucular
SensorData_t latestSensorData; // Artık fake değil, Slave'den gelen güncel veri burada tutulacak
MotorCommand_t incomingMotorCommand;

// --- CHECKSUM HESAPLAMA ---
uint8_t calcChecksum(uint8_t *data, size_t length) {
    uint8_t chk = 0;
    for (size_t i = 0; i < length - 1; i++) {
        chk ^= data[i];
    }
    return chk;
}

// --- MOTOR SÜRME FONKSİYONU ---
void controlMotor(uint8_t ch_R, uint8_t ch_L, int16_t direction) {
    if (direction > 0) {
        ledcWrite(ch_R, 255);
        ledcWrite(ch_L, 0);
    } 
    else if (direction < 0) {
        ledcWrite(ch_R, 0);
        ledcWrite(ch_L, 255);
    } 
    else {
        ledcWrite(ch_R, 0);
        ledcWrite(ch_L, 0);
    }
}

void setup() {
    // 1. Orin ile haberleşme (Serial 0)
    Serial.begin(115200);  
    Serial.setTimeout(10); 

    // 2. Slave ESP32 ile haberleşme (Serial 2)
    Serial2.begin(115200, SERIAL_8N1, SLAVE_RX_PIN, SLAVE_TX_PIN);
    Serial2.setTimeout(10);

    // Başlangıçta sensör verisini sıfırla ki çöp veri gitmesin
    memset(&latestSensorData, 0, sizeof(SensorData_t));

    // --- PİN KURULUMLARI ---
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    
    pinMode(GREEN_LED_PIN, OUTPUT);
    pinMode(YELLOW_LED_PIN, OUTPUT);
    pinMode(RED_LED_PIN, OUTPUT);
    
    digitalWrite(GREEN_LED_PIN, LOW);
    digitalWrite(YELLOW_LED_PIN, LOW);
    digitalWrite(RED_LED_PIN, LOW);

    // --- DC MOTOR PWM KURULUMU ---
    ledcSetup(CH_DC1_R, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DC1_L, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DC2_R, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DC2_L, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DC3_R, PWM_FREQ, PWM_RES);
    ledcSetup(CH_DC3_L, PWM_FREQ, PWM_RES);

    ledcAttachPin(DC1_RPWM, CH_DC1_R);
    ledcAttachPin(DC1_LPWM, CH_DC1_L);
    ledcAttachPin(DC2_RPWM, CH_DC2_R);
    ledcAttachPin(DC2_LPWM, CH_DC2_L);
    ledcAttachPin(DC3_RPWM, CH_DC3_R);
    ledcAttachPin(DC3_LPWM, CH_DC3_L);

    controlMotor(CH_DC1_R, CH_DC1_L, 0);
    controlMotor(CH_DC2_R, CH_DC2_L, 0);
    controlMotor(CH_DC3_R, CH_DC3_L, 0);
}

unsigned long last_send_time = 0;

void loop() {
    
    // =========================================================
    // 1. SLAVE ESP32'DEN SENSÖR VERİLERİNİ DİNLE (Serial2)
    // =========================================================
    while (Serial2.available() > 0) {
        if (Serial2.peek() == SYNC_BYTE) 
        {
            if (Serial2.available() >= (sizeof(SensorData_t) + 1)) 
            {
                Serial2.read(); // SYNC_BYTE'ı tüket
                
                SensorData_t temp_sensor;
                Serial2.readBytes((uint8_t*)&temp_sensor, sizeof(SensorData_t));
                
                // Checksum doğruysa veriyi kabul et ve global değişkene yaz
                if (calcChecksum((uint8_t*)&temp_sensor, sizeof(SensorData_t)) == temp_sensor.checksum) {
                    latestSensorData = temp_sensor;
                }
            }
            else {
                break; // Paket henüz tam gelmediyse while'dan çık, birazdan tamamlanır
            }
        } 
        else {
            Serial2.read(); // Hatalı veriyse veya senkronizasyon kaydıysa çöp baytı at
        }
    }

    // =========================================================
    // 2. GÜNCEL SENSÖR VERİSİNİ ORİN'E GÖNDER (Serial0)
    // =========================================================
    // Her 500ms'de bir en son geçerli (latestSensorData) paketi Orin'e iletir
    if (millis() - last_send_time >= 500) { 
        last_send_time = millis();
        
        Serial.write(SYNC_BYTE);
        Serial.write((uint8_t*)&latestSensorData, sizeof(SensorData_t));
    }

    // =========================================================
    // 3. ORİN'DEN GELEN MOTOR KOMUTLARINI OKU VE İŞLE (Serial0)
    // =========================================================
    while (Serial.available() > 0) {
        if (Serial.peek() == SYNC_BYTE) 
        {
            if (Serial.available() >= (sizeof(MotorCommand_t) + 1)) 
            {
                Serial.read(); // SYNC_BYTE'ı tüket
                
                MotorCommand_t temp_motor;
                Serial.readBytes((uint8_t*)&temp_motor, sizeof(MotorCommand_t));
                
                if (calcChecksum((uint8_t*)&temp_motor, sizeof(MotorCommand_t)) == temp_motor.checksum) {
                    incomingMotorCommand = temp_motor;
                    
                    if (incomingMotorCommand.led_green) digitalWrite(GREEN_LED_PIN, HIGH);
                    else digitalWrite(GREEN_LED_PIN, LOW);
                    
                    if (incomingMotorCommand.led_yellow) digitalWrite(YELLOW_LED_PIN, HIGH);
                    else digitalWrite(YELLOW_LED_PIN, LOW);
                    
                    if (incomingMotorCommand.led_red) digitalWrite(RED_LED_PIN, HIGH);
                    else digitalWrite(RED_LED_PIN, LOW);
                    
                    if (incomingMotorCommand.stop_all == 1) {
                        controlMotor(CH_DC1_R, CH_DC1_L, 0);
                        controlMotor(CH_DC2_R, CH_DC2_L, 0);
                        controlMotor(CH_DC3_R, CH_DC3_L, 0);
                    } else {
                        controlMotor(CH_DC1_R, CH_DC1_L, incomingMotorCommand.dc1_speed);
                        controlMotor(CH_DC2_R, CH_DC2_L, incomingMotorCommand.dc2_speed);
                        controlMotor(CH_DC3_R, CH_DC3_L, incomingMotorCommand.dc3_speed);
                    }
                }
            }
            else {
                break;
            }
        } 
        else {
            Serial.read();
        }
    }
}