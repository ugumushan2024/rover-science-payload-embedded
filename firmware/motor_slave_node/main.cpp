#include <Arduino.h>
#include <TMCStepper.h>

/* --- HABERLEŞME AYARLARI --- */
#define SYNC_BYTE 0xAA 

// Master Haberleşmesi (Serial0)
#define MASTER_RX_PIN 3 
#define MASTER_TX_PIN 1

// TMC2209 UART Haberleşmesi (Serial2)
#define TMC_RX_PIN 16
#define TMC_TX_PIN 17

/* --- DC MOTOR PİNLERİ (BTS7960) --- */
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

/* --- STEP MOTOR PİNLERİ --- */
#define STEP1_PIN 23
#define DIR1_PIN  22

#define STEP2_PIN 19
#define DIR2_PIN  18

/* --- STEP MOTOR DURUM VE ZAMANLAYICI DEĞİŞKENLERİ --- */
const unsigned long STEP_DELAY_MICROS = 800; // Hız ayarı

int stepper1_state = 0; // 1: İleri (Aç), -1: Geri (Kapat), 0: Dur
int stepper2_state = 0;

unsigned long last_step_time_1 = 0;
unsigned long last_step_time_2 = 0;

bool step1_level = false;
bool step2_level = false;

/* --- TMC2209 AYARLARI --- */
#define R_SENSE 0.11f
TMC2209Stepper driver1(&Serial2, R_SENSE, 0b00);
TMC2209Stepper driver2(&Serial2, R_SENSE, 0b01);

// Sıkışma (Stall) Eşiği. 0 = Tamamen kilitlendi, 510 = Motor boşta dönüyor.
// Kapağın sertliğine göre bu değeri (örneğin 20 ile 100 arası) deneme yanılma ile bulmalısın.
#define STALL_THRESHOLD 40  

unsigned long last_stall_check = 0;

/* --- VERİ YAPISI --- */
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

MotorCommand_t incomingCommand;

uint8_t calcChecksum(uint8_t *data, size_t length) {
    uint8_t chk = 0;
    for (size_t i = 0; i < length - 1; i++) {
        chk ^= data[i];
    }
    return chk;
}

void controlDCMotor(uint8_t ch_R, uint8_t ch_L, int16_t direction) {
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
    Serial.begin(115200);
    Serial.setTimeout(10);
    
    // TMC2209 UART Başlatma
    Serial2.begin(115200, SERIAL_8N1, TMC_RX_PIN, TMC_TX_PIN);

    // --- STEP MOTOR PİN AYARLARI ---
    pinMode(STEP1_PIN, OUTPUT);
    pinMode(DIR1_PIN, OUTPUT);
    pinMode(STEP2_PIN, OUTPUT);
    pinMode(DIR2_PIN, OUTPUT);

    digitalWrite(STEP1_PIN, LOW);
    digitalWrite(STEP2_PIN, LOW);

    // --- TMC2209 STALLGUARD KURULUMU ---
    driver1.begin();
    driver1.toff(5);
    driver1.rms_current(800);
    driver1.microsteps(16);
    driver1.TCOOLTHRS(0xFFFFF); // StallGuard'ı her hızda aktif et
    driver1.SGTHRS(100);        // Hassasiyet ayarı (0-255 arası. İhtiyaca göre değiştir)

    driver2.begin();
    driver2.toff(5);
    driver2.rms_current(800);
    driver2.microsteps(16);
    driver2.TCOOLTHRS(0xFFFFF);
    driver2.SGTHRS(100);

    // --- DC MOTOR KURULUMU ---
    // (Buralar aynı)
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
}

void loop() {
    // =========================================================
    // 1. MASTER'DAN KOMUTLARI DİNLE
    // =========================================================
    while (Serial.available() > 0) {
        if (Serial.peek() == SYNC_BYTE) 
        {
            if (Serial.available() >= (sizeof(MotorCommand_t) + 1)) 
            {
                Serial.read(); 
                
                MotorCommand_t temp_motor;
                Serial.readBytes((uint8_t*)&temp_motor, sizeof(MotorCommand_t));
                
                if (calcChecksum((uint8_t*)&temp_motor, sizeof(MotorCommand_t)) == temp_motor.checksum) {
                    incomingCommand = temp_motor;
                    
                    if (incomingCommand.stop_all == 1) {
                        controlDCMotor(CH_DC1_R, CH_DC1_L, 0);
                        controlDCMotor(CH_DC2_R, CH_DC2_L, 0);
                        controlDCMotor(CH_DC3_R, CH_DC3_L, 0);
                        stepper1_state = 0;
                        stepper2_state = 0;
                    } 
                    else {
                        controlDCMotor(CH_DC1_R, CH_DC1_L, incomingCommand.dc1_speed);
                        controlDCMotor(CH_DC2_R, CH_DC2_L, incomingCommand.dc2_speed);
                        controlDCMotor(CH_DC3_R, CH_DC3_L, incomingCommand.dc3_speed);

                        // Komut -1 (kapat) veya 1 (aç) geldiğinde motoru harekete geçir
                        if (incomingCommand.slave_stepper1_target == 1) {
                            digitalWrite(DIR1_PIN, HIGH);
                            stepper1_state = 1;
                        } else if (incomingCommand.slave_stepper1_target == -1) {
                            digitalWrite(DIR1_PIN, LOW);
                            stepper1_state = -1;
                        } else {
                            stepper1_state = 0;
                        }

                        if (incomingCommand.slave_stepper2_target == 1) {
                            digitalWrite(DIR2_PIN, HIGH);
                            stepper2_state = 1;
                        } else if (incomingCommand.slave_stepper2_target == -1) {
                            digitalWrite(DIR2_PIN, LOW);
                            stepper2_state = -1;
                        } else {
                            stepper2_state = 0;
                        }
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

    // =========================================================
    // 2. KAPANMA ZORLANMASINI (STALLGUARD) KONTROL ET
    // =========================================================
    // Sürücüye sürekli soru sorup sistemi yavaşlatmamak için 50ms'de bir soruyoruz
    if (millis() - last_stall_check >= 50) {
        last_stall_check = millis();

        // Varsayım: -1 komutu kapağı KAPATMA (sıkışma ihtimali olan) yöndür
        if (stepper1_state == -1) {
            uint16_t load1 = driver1.SG_RESULT(); // Sürücüden mekanik yük değerini al
            if (load1 < STALL_THRESHOLD) {        // Değer eşiğin altına düştüyse (Kapak kapandı!)
                stepper1_state = 0;               // Motoru durdur
                digitalWrite(STEP1_PIN, LOW);
            }
        }

        if (stepper2_state == -1) {
            uint16_t load2 = driver2.SG_RESULT(); 
            if (load2 < STALL_THRESHOLD) {        
                stepper2_state = 0;               
                digitalWrite(STEP2_PIN, LOW);
            }
        }
    }

    // =========================================================
    // 3. KÜTÜPHANESİZ STEP MOTOR SÜRME İŞLEMİ (NON-BLOCKING)
    // =========================================================
    if (stepper1_state != 0) {
        if (micros() - last_step_time_1 >= STEP_DELAY_MICROS) {
            last_step_time_1 = micros();
            step1_level = !step1_level;
            digitalWrite(STEP1_PIN, step1_level);
        }
    } else {
        digitalWrite(STEP1_PIN, LOW);
        step1_level = false;
    }

    if (stepper2_state != 0) {
        if (micros() - last_step_time_2 >= STEP_DELAY_MICROS) {
            last_step_time_2 = micros();
            step2_level = !step2_level;
            digitalWrite(STEP2_PIN, step2_level);
        }
    } else {
        digitalWrite(STEP2_PIN, LOW);
        step2_level = false;
    }
}