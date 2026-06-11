
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>

#define DHTPIN 32
#define DHTTYPE DHT11

#define MQ2_PIN 34

#define BUZZER_PIN 5
#define BUTTON_PIN 19       // Tombol 1: Simulasi Deteksi Api (Interupsi)
#define BUTTON_PEMADAM 18   // Tombol 2: Pemadam Air & Reset Manual (Polling)

#define LED_EMERGENCY 13
#define LED_FAN 16
#define LED_SPRINKLER 17

LiquidCrystal_I2C lcd(0x20, 16, 2);
DHT dht(DHTPIN, DHTTYPE);

QueueHandle_t sensorDataQueue;
SemaphoreHandle_t emergencySem;
SemaphoreHandle_t actuatorMutex;

typedef struct {
  float temperature;
  int smoke;
} SensorData;

SensorData latestData;
float lastValidTemp = 0;
volatile bool alarmTriggered = false;

// Handler Task untuk Monitoring Watchdog
TaskHandle_t Handle_Sensor, Handle_Alarm, Handle_Actuator, Handle_Display, Handle_Watchdog;

// ================= INTERRUPT SERVICE ROUTINE =================
void IRAM_ATTR flameISR() {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;

  // Berikan semaphore ke TaskAlarmControl secara instan
  xSemaphoreGiveFromISR(emergencySem, &xHigherPriorityTaskWoken);

  if (xHigherPriorityTaskWoken == pdTRUE) {
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

// ================= TASK 1: SENSOR READ =================
void TaskSensorRead(void *pvParameters) {
  SensorData data;
  TickType_t lastWakeTime = xTaskGetTickCount();

  while (1) {
    float temp = dht.readTemperature();

    if (!isnan(temp)) {
      lastValidTemp = temp;
    }

    data.temperature = lastValidTemp;
    data.smoke = analogRead(MQ2_PIN);

    latestData = data;

    // Gunakan Overwrite karena kita hanya butuh data paling baru/aktual
    xQueueOverwrite(sensorDataQueue, &data);

    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(50)); // Periode 50ms
  }
}

// ================= TASK 2: ALARM CONTROL =================
void TaskAlarmControl(void *pvParameters) {
  while (1) {
    // Menunggu interupsi dari flameISR (Tombol Kebakaran ditekan)
    if (xSemaphoreTake(emergencySem, portMAX_DELAY)) {
      
      // Ambil Mutex untuk mengubah state global secara aman
      if (xSemaphoreTake(actuatorMutex, pdMS_TO_TICKS(20))) {
        alarmTriggered = true; 
        
        Serial.println("[ALARM] FIRE DETECTED VIA INTERRUPT!");
        
        xSemaphoreGive(actuatorMutex);
      }
    }
  }
}

// ================= TASK 3: ACTUATOR CONTROL =================
void TaskActuatorControl(void *pvParameters) {
  SensorData data;
  TickType_t lastWakeTime = xTaskGetTickCount();

  while (1) {
    if (xQueuePeek(sensorDataQueue, &data, 0)) {
      
      if (xSemaphoreTake(actuatorMutex, pdMS_TO_TICKS(20))) {

        // -----------------------------------------------------------------
        // ACTION 1: CEK TOMBOL RESET / PEMADAM (PIN 18)
        // -----------------------------------------------------------------
        if (digitalRead(BUTTON_PEMADAM) == LOW) {
          alarmTriggered = false; // Reset interupsi manual
          
          // Matikan semua secara paksa
          digitalWrite(LED_SPRINKLER, LOW);
          digitalWrite(LED_FAN, LOW);
          digitalWrite(LED_EMERGENCY, LOW);
          noTone(BUZZER_PIN);
          
          Serial.println("[SYSTEM] Manual Reset Sukses.");
          vTaskDelay(pdMS_TO_TICKS(200)); // Anti-bounce
        } 
        
        // -----------------------------------------------------------------
        // ACTION 2: LOGIKA OTOMATIS MULTI-STAGE (NON-LATCHING SUHU)
        // -----------------------------------------------------------------
        else {
          
          // STAGE A: CRITICAL / BAHAYA TOTAL (Suhu > 45C atau Tombol Interupsi Aktif)
          if (data.temperature > 45.0 || alarmTriggered == true) {
            digitalWrite(LED_SPRINKLER, HIGH); // Air/Sprinkler menyala penuh!
            digitalWrite(LED_FAN, HIGH);       // LED Kipas menyala penuh!
            digitalWrite(LED_EMERGENCY, HIGH); 
            tone(BUZZER_PIN, 1500);            // Nada sirine tinggi (1.5 kHz) konstan
          }
          
          // STAGE B: WARNING / PERINGATAN (Suhu 35C-45C atau Asap Pekat)
          else if (data.temperature >= 35.0 || data.smoke > 2000) {
            digitalWrite(LED_SPRINKLER, LOW);  // Air/Sprinkler otomatis mati saat suhu turun
            digitalWrite(LED_FAN, HIGH);       // LED Kipas tetap dinyalakan
            
            // Efek LED kedip lambat & sirine putus-putus untuk status Warning
            if ((xTaskGetTickCount() % 1000) < 500) {
              digitalWrite(LED_EMERGENCY, HIGH);
              tone(BUZZER_PIN, 800);           // Nada peringatan lebih rendah (800 Hz)
            } else {
              digitalWrite(LED_EMERGENCY, LOW);
              noTone(BUZZER_PIN);
            }
          }
          
          // STAGE C: SAFE / AMAN NORMAL
          else {
            digitalWrite(LED_SPRINKLER, LOW);
            digitalWrite(LED_FAN, LOW);
            digitalWrite(LED_EMERGENCY, LOW);
            noTone(BUZZER_PIN);
          }
          
        }

        xSemaphoreGive(actuatorMutex);
      }
    }

    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(100)); // Periode eksekusi 100ms
  }
}

// ================= TASK 4: DISPLAY =================
void TaskDisplay(void *pvParameters) {
  TickType_t lastWakeTime = xTaskGetTickCount();
  while (1) {
    lcd.clear();

    lcd.setCursor(0, 0);
    lcd.print("T:");
    lcd.print(latestData.temperature, 1);
    lcd.print("C");

    // Tampilkan info status alarm secara dinamis berdasarkan prioritas kondisi aktual
    lcd.setCursor(9, 0);
    if (latestData.temperature > 45.0 || alarmTriggered) {
      lcd.print("[FIRE]");
    } 
    else if (latestData.temperature >= 35.0 || latestData.smoke > 2000) {
      lcd.print("WARNING"); 
    } 
    else {
      lcd.print("[SAFE]");
    }

    lcd.setCursor(0, 1);
    lcd.print("Smoke:");
    lcd.print(latestData.smoke);

    // Logging data ke Serial Monitor
    Serial.print("Temp: "); Serial.print(latestData.temperature);
    Serial.print(" | Smoke: "); Serial.print(latestData.smoke);
    Serial.print(" | Alarm State: "); 
    if (latestData.temperature > 45.0 || alarmTriggered) Serial.println("CRITICAL (FIRE)");
    else if (latestData.temperature >= 35.0 || latestData.smoke > 2000) Serial.println("WARNING");
    else Serial.println("SAFE");

    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(500)); // Periode 500ms
  }
}

// ================= TASK 5: WATCHDOG =================
void TaskWatchdog(void *pvParameters) {
  TickType_t lastWakeTime = xTaskGetTickCount();

  while (1) {
    // Memantau sisa memori terkecil untuk analisis sub-bab Stack Health laporan akhir
    Serial.println("\n--- [WATCHDOG HEALTH REPORT] ---");
    Serial.print("Stack Sensor Left   : "); Serial.println(uxTaskGetStackHighWaterMark(Handle_Sensor));
    Serial.print("Stack Alarm Left    : "); Serial.println(uxTaskGetStackHighWaterMark(Handle_Alarm));
    Serial.print("Stack Actuator Left : "); Serial.println(uxTaskGetStackHighWaterMark(Handle_Actuator));
    Serial.print("Stack Display Left  : "); Serial.println(uxTaskGetStackHighWaterMark(Handle_Display));
    Serial.print("Stack Watchdog Left : "); Serial.println(uxTaskGetStackHighWaterMark(Handle_Watchdog));
    Serial.println("--------------------------------");

    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(1000)); // Periode 1000ms
  }
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  Wire.begin(21, 22);
  dht.begin();
  delay(2000);

  lcd.init();
  lcd.backlight();

  // Inisialisasi Output
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_EMERGENCY, OUTPUT);
  pinMode(LED_FAN, OUTPUT);
  pinMode(LED_SPRINKLER, OUTPUT);

  // Inisialisasi Input Tombol (Pull-up Internal)
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUTTON_PEMADAM, INPUT_PULLUP);

  // Pastikan aktuator mati saat startup
  digitalWrite(BUZZER_PIN, LOW);
  noTone(BUZZER_PIN);

  // Pasang Interupsi Eksternal khusus untuk pemicu kebakaran/api (Tombol 1)
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), flameISR, FALLING);

    // Inisialisasi primitif RTOS (Mutex otomatis mengaktifkan protokol Priority Inheritance / PIP)
  sensorDataQueue = xQueueCreate(1, sizeof(SensorData));
  emergencySem    = xSemaphoreCreateBinary();
  actuatorMutex   = xSemaphoreCreateMutex();

  // Pembuatan dan pengaturan prioritas Tasks dengan memasang Handle untuk Watchdog
  xTaskCreate(TaskSensorRead, "Sensor", 4096, NULL, 4, &Handle_Sensor);
  xTaskCreate(TaskAlarmControl, "Alarm", 4096, NULL, 5, &Handle_Alarm);
  xTaskCreate(TaskActuatorControl, "Actuator", 4096, NULL, 3, &Handle_Actuator);
  xTaskCreate(TaskDisplay, "Display", 4096, NULL, 2, &Handle_Display);
  xTaskCreate(TaskWatchdog, "Watchdog", 2048, NULL, 1, &Handle_Watchdog);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Fire System RTOS");
  lcd.setCursor(0, 1);
  lcd.print("Group 5 Ready");
  delay(5000);
}

void loop() {
  // Dikosongkan karena menggunakan FreeRTOS Scheduler
}
