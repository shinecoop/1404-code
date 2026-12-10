
/*
  ESP32-CAM (AI Thinker) + HC-SR501 PIR sensor
  Raw grayscale version: sends plain pixel values (0-255) over serial.

  LED on GPIO33 shows the sensor state:
    - Sensor warming up (not ready): slow blink, 1 s ON / 1 s OFF
    - Motion detected:               fast blink, 5 Hz (100 ms ON / 100 ms OFF)
    - No motion:                     LED OFF
    - Camera failed:                 LED solid ON (check Serial Monitor)

  Each time motion starts, a grayscale photo is sent directly from camera
  memory over serial at 115200 baud as raw pixel bytes, framed as:
         IMG_START <filename> <width> <height>\n
         <width*height bytes, one per pixel, row by row from the top-left>
         \nIMG_END\n
       Each byte is one pixel: 0 = black, 255 = white.
  The photo is analyzed on the PC (MATLAB -> Claude bus-photo-analyzer skill),
  and the result comes back on the same serial line as one text line:
         <1,2>\n   0 none, 1 person, 2 wheelchair, 3 bike, 5 unclear, E error
       Code 5 makes the camera take a new photo (up to MAX_RETAKES times).

  Wiring:
    HC-SR501 VCC -> ESP32-CAM 5V
    HC-SR501 GND -> ESP32-CAM GND
    HC-SR501 OUT -> ESP32-CAM GPIO12
    Person output     -> ESP32-CAM GPIO2  (solid while person seen)
    Wheelchair/bike   -> ESP32-CAM GPIO14 (dots = wheelchair, dashes = bike,
                                           solid = both)
*/

#include "esp_camera.h"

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
// Each signal stays on until a result arrives without its code. GPIO2 and GPIO14 are available
// because this sketch does not initialize or use the microSD card.
//   PERSON_OUT_PIN (IO2):    person           -> solid ON
//   MOBILITY_OUT_PIN (IO14): wheelchair       -> short flashes (dots)
//                            bike             -> long flashes  (dashes)
//                            wheelchair+bike  -> solid ON
const int PERSON_OUT_PIN   = 2;
const int MOBILITY_OUT_PIN = 14;
const unsigned long DOT_ON_MS  = 150;  // wheelchair flash length
const unsigned long DASH_ON_MS = 600;  // bike flash length
const unsigned long FLASH_OFF_MS = 200; // gap between flashes
const uint8_t MAX_RETAKES = 2;   // retakes allowed per motion event on code 5

// Latest result (read these anywhere in your own code)
bool personSeen = false;
bool wheelchairSeen = false;
bool bikeSeen = false;
bool nothingSeen = false;
bool resultError = false;
unsigned long flashStart = 0;  // when the IO14 flash pattern started
uint8_t retakes = 0;

// ---------- State ----------
enum State { WARMING_UP, NO_MOTION, MOTION };

State state = WARMING_UP;
bool ledIsOn = false;
unsigned long lastToggle = 0;
unsigned long startTime = 0;

uint32_t photoNum = 0;  // resets when the board restarts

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


// ---------- Serial transfer ----------
void sendRawOverSerial(camera_fb_t *fb, const String &name) {
  Serial.printf("\nIMG_START %s %u %u\n", name.c_str(), fb->width, fb->height);
  // Send in chunks so the IO14 flash pattern keeps running during the transfer
  const size_t CHUNK = 128;
  for (size_t i = 0; i < fb->len; i += CHUNK) {
    size_t n = (fb->len - i < CHUNK) ? fb->len - i : CHUNK;
    Serial.write(fb->buf + i, n);
    updateMobilityOut();
  }
  Serial.print("\nIMG_END\n");
  Serial.flush();
}

// Capture a photo and send it directly to the PC without using an SD card.
void takePhoto() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    return;
  }

  photoNum++;
  String name = "photo_" + String(photoNum) + ".pgm";
  sendRawOverSerial(fb, name);
  esp_camera_fb_return(fb);
}

// ---------- Results from the PC ----------
void setOut(int pin, bool on) {
  if (pin >= 0) digitalWrite(pin, on ? HIGH : LOW);
}

void clearResult() {
  personSeen = wheelchairSeen = bikeSeen = nothingSeen = resultError = false;
  setOut(PERSON_OUT_PIN, false);
  setOut(MOBILITY_OUT_PIN, false);
}

// Drive IO14: dots for wheelchair, dashes for bike, solid for both.
// Called from loop() and during photo transfers so the pattern never pauses.
void updateMobilityOut() {
  if (!wheelchairSeen && !bikeSeen) {
    setOut(MOBILITY_OUT_PIN, false);
    return;
  }
  if (wheelchairSeen && bikeSeen) {
    setOut(MOBILITY_OUT_PIN, true);
    return;
  }
  unsigned long onMs = wheelchairSeen ? DOT_ON_MS : DASH_ON_MS;
  unsigned long phase = (millis() - flashStart) % (onMs + FLASH_OFF_MS);
  setOut(MOBILITY_OUT_PIN, phase < onMs);
}

// Each signal stays on while its code keeps arriving, and turns off as soon
// as a result arrives without it (so <0> turns everything off).
// 5 (unclear) turns everything off, then retakes. E (error) changes nothing.
void handleResult(const char *msg) {
  Serial.printf("Result received: <%s>\n", msg);

  bool gotNone = false, gotPerson = false, gotWheelchair = false, gotBike = false;
  bool retake = false;
  resultError = false;
  for (const char *p = msg; *p; p++) {
    switch (*p) {
      case '0': gotNone = true;       break;
      case '1': gotPerson = true;     break;
      case '2': gotWheelchair = true; break;
      case '3': gotBike = true;       break;
      case '5': retake = true;        break;
      case 'E': resultError = true;   break;
      default: break;  // commas, spaces
    }
  }

  if (retake) {
    clearResult();  // reset everything on an unclear photo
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

  if (resultError) {
    Serial.println("Analysis error, outputs unchanged");
    return;
  }

  bool oldWheelchair = wheelchairSeen, oldBike = bikeSeen;
  nothingSeen    = gotNone;
  personSeen     = gotPerson;
  wheelchairSeen = gotWheelchair;
  bikeSeen       = gotBike;

  // Restart the flash pattern only when it changes, so it doesn't stutter
  if (wheelchairSeen != oldWheelchair || bikeSeen != oldBike) {
    flashStart = millis();
  }
  setOut(PERSON_OUT_PIN, personSeen);
  updateMobilityOut();

  // ---- Add your own actions here ----
  // e.g. if (wheelchairSeen) deployRamp();
  //      if (bikeSeen) openBikeRack();

  Serial.printf("person=%d wheelchair=%d bike=%d none=%d\n",
                personSeen, wheelchairSeen, bikeSeen, nothingSeen);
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
  if (MOBILITY_OUT_PIN >= 0)   pinMode(MOBILITY_OUT_PIN, OUTPUT);
  clearResult();

  if (!initCamera()) haltWithError("Stopping: camera error");

  startTime = millis();
  lastToggle = startTime;
  setLed(true);
  Serial.println("PIR warming up...");
}

// ---------- Loop ----------
void loop() {
  readResults();

  unsigned long now = millis();
  updateMobilityOut();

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
