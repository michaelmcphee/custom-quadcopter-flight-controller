// Test of the bare ESP32 module, a Seeed XIAO ESP32-S3: memory, a 500 Hz log over USB, and Wi-Fi.
// check.py sends the commands and judges the answers. Limits are there, not here.
//
// Uses no pin except the LED. LED: slow blink = running, fast blink = somebody is on our Wi-Fi.
// Commands over USB, one per line:
//   info         chip and memory
//   log <n>      n lines at 500 Hz: D,<counter>,<board time in us>,<six numbers that follow from the counter>
//   echo <text>  sends the line back
//   wifi on      makes its own network with a new random password, and sends UDP packets back
//   wifi off
//   status       longest step of the 500 Hz task since the last status, Wi-Fi clients, signal of the first one
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include <esp_psram.h>
#include <esp_system.h>
#include <esp_wifi.h>

const char *SSID = "drone-test";
const uint16_t UDP_PORT = 4210;
const uint32_t STEP_US = 2000;  // 500 Hz, the rate of the IMU log and of our controllers
// 30 kB/s of log, so about a quarter of a second in which the PC may be busy with something else
const size_t USB_BUFFER = 8192;
// What each of the six numbers adds per line, modulo 65536. Same list in check.py
const uint32_t PATTERN[6] = {1, 3, 7, 1009, 4001, 30011};

volatile uint32_t logTotal = 0;  // lines wanted, 0 when no log runs
volatile uint32_t worstUs = 0;
volatile bool resetWorst = true;
bool wifiOn = false;
WiFiUDP udp;

void IRAM_ATTR onStep(void *task) {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR((TaskHandle_t)task, &woken);
  portYIELD_FROM_ISR(woken);
}

// Stands in for the control loop: fixed steps, high priority, and never waits for USB or Wi-Fi.
// A hardware timer on this core wakes it. vTaskDelayUntil would not do: core 0 counts the ticks for both cores, and Wi-Fi
// blocks core 0 for up to 0.5 ms at a time. On the drone, the interrupt of the IMU takes the place of this timer.
void sampleTask(void *) {
  hw_timer_t *timer = timerBegin(1000000);  // counts us. Its interrupt belongs to the core that runs this line
  timerAttachInterruptArg(timer, onStep, xTaskGetCurrentTaskHandle());
  timerAlarm(timer, STEP_US, true, 0);
  uint32_t last = micros(), sent = 0, dropped = 0;
  char line[96];
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t now = micros(), step = now - last;
    last = now;
    if (resetWorst) {
      worstUs = 0;
      resetWorst = false;
    } else if (step > worstUs) {
      worstUs = step;
    }
    if (logTotal == 0) continue;
    if (sent < logTotal) {
      int n = snprintf(line, sizeof(line), "D,%lu,%lu", (unsigned long)sent, (unsigned long)now);
      for (uint32_t p : PATTERN) n += snprintf(line + n, sizeof(line) - n, ",%d", (int)((sent * p) & 0xFFFF) - 32768);
      n += snprintf(line + n, sizeof(line) - n, "\n");
      // With a timeout of 0 the whole line goes into the buffer or none of it does
      if (Serial.write((const uint8_t *)line, n) != (size_t)n) dropped++;
      sent++;
    } else {
      // Keeps trying, because the buffer may still be full of lines
      int n = snprintf(line, sizeof(line), "log end dropped=%lu\n", (unsigned long)dropped);
      if (Serial.write((const uint8_t *)line, n) == (size_t)n) logTotal = sent = dropped = 0;
    }
  }
}

void sendInfo() {
  esp_chip_info_t chip;
  esp_chip_info(&chip);
  uint32_t flash = 0;  // what the flash chip itself reports, not what this program was built for
  esp_flash_get_physical_size(NULL, &flash);
  Serial.printf("info chip=%s rev=%d.%d cores=%d flash=%lu psram=%lu core=%s idf=%s reset=%d\n", ESP.getChipModel(), chip.revision / 100,
                chip.revision % 100, chip.cores, (unsigned long)flash, (unsigned long)(psramFound() ? esp_psram_get_size() : 0),
                ESP_ARDUINO_VERSION_STR, esp_get_idf_version(), (int)esp_reset_reason());
}

void startWifi() {
  // A new password at every start, so that none is ever written down. Made after the radio is on, which feeds the random generator
  static const char LETTERS[] = "abcdefghijkmnpqrstuvwxyz23456789";  // 32 of them
  char password[17] = {};
  // Otherwise every start saves its settings to flash memory. Erasing a block of it freezes both cores for 34 to 38 ms,
  // and in simulation our PID does not survive 18 ms. Nothing may write to flash while the drone flies.
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  for (int i = 0; i < 16; i++) password[i] = LETTERS[esp_random() % 32];
  WiFi.setSleep(false);
  wifiOn = WiFi.softAP(SSID, password, 1, 0, 1) && udp.begin(UDP_PORT);
  if (wifiOn) Serial.printf("wifi ssid=%s password=%s ip=%s port=%u\n", SSID, password, WiFi.softAPIP().toString().c_str(), UDP_PORT);
  else Serial.println("wifi failed");
}

void stopWifi() {
  udp.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiOn = false;
  Serial.println("wifi off");
}

void sendStatus() {
  wifi_sta_list_t list = {};
  if (wifiOn) esp_wifi_ap_get_sta_list(&list);
  Serial.printf("status worst_us=%lu clients=%d signal=%d\n", (unsigned long)worstUs, list.num, list.num ? list.sta[0].rssi : 0);
  resetWorst = true;
}

void runCommand(const char *text) {
  if (!strcmp(text, "info")) sendInfo();
  else if (!strncmp(text, "log ", 4)) logTotal = strtoul(text + 4, NULL, 10);
  else if (!strncmp(text, "echo ", 5)) Serial.println(text);
  else if (!strcmp(text, "wifi on")) startWifi();
  else if (!strcmp(text, "wifi off")) stopWifi();
  else if (!strcmp(text, "status")) sendStatus();
  else Serial.println("unknown command");
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.setTxBufferSize(USB_BUFFER);
  Serial.setTxTimeoutMs(0);  // the default waits 100 ms, which would stop a control loop whenever the PC does not read
  Serial.begin();
  // Wi-Fi itself runs on core 0, but Arduino handles its events on core 1 with priority 19. The loop has to be above that
  xTaskCreatePinnedToCore(sampleTask, "sample", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);
}

void loop() {
  static char text[64];
  static size_t length = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      text[length] = 0;
      runCommand(text);
      length = 0;
    } else if (c != '\r' && length < sizeof(text) - 1) {
      text[length++] = c;
    }
  }

  if (wifiOn) {
    static uint8_t packet[256];
    int size = udp.parsePacket();
    if (size > 0) {
      size = udp.read(packet, sizeof(packet));
      udp.beginPacket(udp.remoteIP(), udp.remotePort());
      udp.write(packet, size);
      udp.endPacket();
    }
  }

  uint32_t half = wifiOn && WiFi.softAPgetStationNum() ? 100 : 500;
  digitalWrite(LED_BUILTIN, (millis() / half) % 2 ? HIGH : LOW);  // on when low
  delay(1);
}
