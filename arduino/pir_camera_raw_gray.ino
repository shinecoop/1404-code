/*
  ESP32-CAM (AI Thinker) + HC-SR501 PIR sensor + microSD
  Raw grayscale version: sends plain pixel values (0-255) over serial.

  LED on GPIO33 shows the sensor state:
    - Sensor warming up (not ready): slow blink, 1 s ON / 1 s OFF
    - Motion detected:               fast blink, 5 Hz (100 ms ON / 100 ms OFF)
    - No motion:                     LED OFF
    - Camera or SD card failed:      LED solid ON (check Serial Monitor)

  Each time motion starts, a grayscale photo is:
    1. saved to the microSD card as /photo_<n>.pgm (the previous one is deleted)
    2. sent over serial at 115200 baud as raw pixel bytes, framed as:
         IMG_START <filename> <width> <height>\n
         <width*height bytes, one per pixel, row by row from the top-left>
         \nIMG_END\n
       Each byte is one pixel: 0 = black, 255 = white.
    3. analyzed on the PC (MATLAB -> Claude bus-photo-analyzer skill); the result
       comes back on the same serial line as one text line:
         <1,2>\n   0 none, 1 person, 2 wheelchair, 3 bike, 5 unclear, E error
       Code 5 makes the camera take a new photo (up to MAX_RETAKES times).

  Wiring:
    HC-SR501 VCC -> ESP32-CAM 5V
    HC-SR501 GND -> ESP32-CAM GND
    HC-SR501 OUT -> ESP32-CAM GPIO13
*/

#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include <Preferences.h>

// ---------- Settings ----------
// Raw grayscale is 1 byte per pixel. At 115200 baud (~11.5 KB/s):
//   FRAMESIZE_QQVGA  160 x 120  ->  19 KB  ->  ~2 s per photo
//   FRAMESIZE_QVGA   320 x 240  ->  77 KB  ->  ~7 s per photo
//   FRAMESIZE_VGA    640 x 480  -> 307 KB  -> ~27 s per photo
const framesize_t FRAME_SIZE = FRAMESIZE_QVGA;
const long SERIAL_BAUD = 115200;

// ---------- Pins ----------
const int PIR_PIN = 12;
const int LED_PIN = 33;   // Built-in red LED, active LOW

// AI Thinker ESP32-CAM camera pins
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ---------- Timing ----------
const unsigned long WARMUP_MS        = 1000; // PIR stabilization time
const unsigned long SLOW_HALF_PERIOD = 1000;  // 1 s on, 1 s off
const unsigned long FAST_HALF_PERIOD = 100;   // 5 Hz

// ---------- Analysis result outputs ----------
// Pins set HIGH while the matching code is in the latest result, for
// RESULT_HOLD_MS. -1 = not used. On the AI Thinker ESP32-CAM most pins are
// taken by the camera and SD card; GPIO13 and GPIO4 (flash LED) are the free
// ones. Pick pins that don't clash with your PIR wiring.
const int PERSON_OUT_PIN     = 2;
const int WHEELCHAIR_OUT_PIN = -1;
const int BIKE_OUT_PIN       = -1;
const unsigned long RESULT_HOLD_MS = 10000;
const uint8_t MAX_RETAKES = 2;   // retakes allowed per motion event on code 5

// Latest result (read these anywhere in your own code)
bool personSeen = false;
bool wheelchairSeen = false;
bool bikeSeen = false;
bool nothingSeen = false;
bool resultError = false;
unsigned long resultTime = 0;
bool resultActive = false;
uint8_t retakes = 0;

// ---------- State ----------
enum State { WARMING_UP, NO_MOTION, MOTION };

State state = WARMING_UP;
bool ledIsOn = false;
unsigned long lastToggle = 0;
unsigned long startTime = 0;

Preferences prefs;
uint32_t lastPhotoNum = 0;  // 0 = no photo saved yet

// ---------- LED helpers ----------
void setLed(bool on) {
  digitalWrite(LED_PIN, on ? LOW : HIGH); // active LOW
  ledIsOn = on;
}

void blinkLed(unsigned long halfPeriod) {
  unsigned long now = millis();
  if (now - lastToggle >= halfPeriod) {
    lastToggle = now;
    setLed(!ledIsOn);
  }
}

void haltWithError(const char *msg) {
  Serial.println(msg);
  setLed(true);
  while (true) {
    delay(1000);
  }
}

// ---------- Camera ----------
bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;

  config.pixel_format = PIXFORMAT_GRAYSCALE;  // 1 byte per pixel, 0-255
  config.frame_size   = FRAME_SIZE;
  config.jpeg_quality = 12;                   // not used for grayscale

  if (psramFound()) {
    config.fb_count    = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode   = CAMERA_GRAB_LATEST;  // always return a fresh frame
  } else {
    config.fb_count    = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

// ---------- SD card ----------
bool initSD() {
  // "true" = 1-bit mode, keeps GPIO4, 12 and 13 free
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("SD card mount failed");
    return false;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    Serial.println("No SD card inserted");
    return false;
  }
  return true;
}

String photoPath(uint32_t num) {
  return "/photo_" + String(num) + ".pgm";
}

// Save as PGM: a tiny text header followed by the raw pixel bytes.
// Most image viewers (and MATLAB's imread) can open .pgm files.
bool savePGM(const String &path, camera_fb_t *fb) {
  File file = SD_MMC.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return false;
  }
  file.printf("P5\n%u %u\n255\n", fb->width, fb->height);
  size_t written = file.write(fb->buf, fb->len);
  file.close();
  return written == fb->len;
}

// ---------- Serial transfer ----------
void sendRawOverSerial(camera_fb_t *fb, const String &name) {
  Serial.printf("\nIMG_START %s %u %u\n", name.c_str(), fb->width, fb->height);
  Serial.write(fb->buf, fb->len);
  Serial.print("\nIMG_END\n");
  Serial.flush();
}

// Capture a photo, save it, send it to the PC, then delete the previous one
void takePhoto() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    return;
  }

  uint32_t newNum = lastPhotoNum + 1;
  String newPath = photoPath(newNum);

  bool saved = savePGM(newPath, fb);
  if (saved) {
    Serial.printf("Saved %s (%u x %u)\n", newPath.c_str(), fb->width, fb->height);
  } else {
    Serial.println("SD write failed, keeping previous photo");
    SD_MMC.remove(newPath);
  }

  sendRawOverSerial(fb, newPath.substring(1)); // drop leading "/"
  esp_camera_fb_return(fb);

  if (!saved) return;

  // Only delete the old photo after the new one is safely saved
  if (lastPhotoNum > 0) {
    String oldPath = photoPath(lastPhotoNum);
    if (SD_MMC.exists(oldPath)) {
      SD_MMC.remove(oldPath);
      Serial.printf("Deleted %s\n", oldPath.c_str());
    }
  }

  lastPhotoNum = newNum;
  prefs.putUInt("lastPhoto", lastPhotoNum); // survives reboots
}

// ---------- Results from the PC ----------
void setOut(int pin, bool on) {
  if (pin >= 0) digitalWrite(pin, on ? HIGH : LOW);
}

void clearResult() {
  personSeen = wheelchairSeen = bikeSeen = nothingSeen = resultError = false;
  setOut(PERSON_OUT_PIN, false);
  setOut(WHEELCHAIR_OUT_PIN, false);
  setOut(BIKE_OUT_PIN, false);
  resultActive = false;
}

void handleResult(const char *msg) {
  Serial.printf("Result received: <%s>\n", msg);

  bool retake = false;
  clearResult();
  for (const char *p = msg; *p; p++) {
    switch (*p) {
      case '0': nothingSeen = true;    break;
      case '1': personSeen = true;     break;
      case '2': wheelchairSeen = true; break;
      case '3': bikeSeen = true;       break;
      case '5': retake = true;         break;
      case 'E': resultError = true;    break;
      default: break;  // commas, spaces
    }
  }

  if (retake) {
    if (retakes < MAX_RETAKES) {
      retakes++;
      Serial.printf("Photo unclear, retaking (%u/%u)\n", retakes, MAX_RETAKES);
      takePhoto();
      lastToggle = millis();
    } else {
      Serial.println("Photo still unclear, giving up until next motion");
    }
    return;
  }

  setOut(PERSON_OUT_PIN, personSeen);
  setOut(WHEELCHAIR_OUT_PIN, wheelchairSeen);
  setOut(BIKE_OUT_PIN, bikeSeen);
  resultActive = true;
  resultTime = millis();

  // ---- Add your own actions here ----
  // e.g. if (wheelchairSeen) deployRamp();
  //      if (bikeSeen) openBikeRack();

  Serial.printf("person=%d wheelchair=%d bike=%d none=%d error=%d\n",
                personSeen, wheelchairSeen, bikeSeen, nothingSeen, resultError);
}

// Collect "<...>" messages from the PC without blocking
void readResults() {
  static char buf[16];
  static uint8_t len = 0;
  static bool inMsg = false;

  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '<') {
      inMsg = true;
      len = 0;
    } else if (inMsg && c == '>') {
      buf[len] = '\0';
      inMsg = false;
      handleResult(buf);
    } else if (inMsg && len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else if (inMsg) {
      inMsg = false;  // too long, not a result message
    }
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(LED_PIN, OUTPUT);
  pinMode(PIR_PIN, INPUT_PULLDOWN);
  setLed(false);
  if (PERSON_OUT_PIN >= 0)     pinMode(PERSON_OUT_PIN, OUTPUT);
  if (WHEELCHAIR_OUT_PIN >= 0) pinMode(WHEELCHAIR_OUT_PIN, OUTPUT);
  if (BIKE_OUT_PIN >= 0)       pinMode(BIKE_OUT_PIN, OUTPUT);
  clearResult();

  if (!initCamera()) haltWithError("Stopping: camera error");
  if (!initSD())     haltWithError("Stopping: SD card error");

  prefs.begin("pircam", false);
  lastPhotoNum = prefs.getUInt("lastPhoto", 0);
  Serial.printf("Last saved photo number: %u\n", lastPhotoNum);

  startTime = millis();
  lastToggle = startTime;
  setLed(true);
  Serial.println("PIR warming up...");
}

// ---------- Loop ----------
void loop() {
  readResults();

  unsigned long now = millis();
  if (resultActive && now - resultTime >= RESULT_HOLD_MS) {
    clearResult();
  }

  State newState;
  if (now - startTime < WARMUP_MS) {
    newState = WARMING_UP;
  } else if (digitalRead(PIR_PIN) == HIGH) {
    newState = MOTION;
  } else {
    newState = NO_MOTION;
  }

  if (newState != state) {
    state = newState;
    setLed(state != NO_MOTION);

    switch (state) {
      case WARMING_UP:
        Serial.println("Warming up");
        break;
      case MOTION:
        Serial.println("Motion detected!");
        retakes = 0;
        takePhoto();  // one photo each time motion starts
        break;
      case NO_MOTION:
        Serial.println("No motion");
        break;
    }

    lastToggle = millis(); // restart blink timing after the photo transfer
  }

  switch (state) {
    case WARMING_UP: blinkLed(SLOW_HALF_PERIOD); break;
    case MOTION:     blinkLed(FAST_HALF_PERIOD); break;
    case NO_MOTION:  setLed(false);              break;
  }
}
