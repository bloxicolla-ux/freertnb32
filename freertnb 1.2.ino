#include <Arduino.h>
#include <cJSON.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <U8g2lib.h>
#include <BluetoothSerial.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <JPEGDEC.h>
#include <time.h>
#include <math.h>

#define BTN_LEFT 16
#define BTN_RIGHT 17
#define BTN_BACK 18
#define BTN_OK 19
#define LED_PIN 23
#define BUZZER_PIN 4

#define NOVA_VERSION "FREERTNB32"
#define OLED_SDA 21
#define OLED_SCL 22

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
BluetoothSerial SerialBT;
Preferences prefs;
WebServer fileServer(80);
File uploadFile;
bool fileServerStarted = false;
bool filesAP = false;
static void stopFiles() {
  if (fileServerStarted) fileServer.stop();
  fileServerStarted = false;
  if (filesAP) WiFi.softAPdisconnect(true);
  filesAP = false;
}
static int jumpY, jumpV;
static uint8_t platformCoins;
static bool platformGrounded;

String uploadFileName;

enum Page {
  HOME, NOTES, CLOCK_PAGE, WIFI_PAGE, NETWORK_PAGE, WEATHER_PAGE,
  BLUETOOTH_PAGE, GAMES_PAGE, GAME_PAGE, APPS_PAGE, APP_PAGE,
  BROWSER_PAGE, FILES_PAGE, SETTINGS_PAGE, HELP_PAGE, SECURITY_PAGE, MENU_PAGE, PERF_PAGE, REKM_PAGE, PHOTO_PAGE
};

Page page = HOME;
const char *menuItems[] = {
  "Browser", "Notes", "Clock", "Bluetooth", "Weather", "WiFi",
  "Network", "Security Tools", "Games", "Applications", "Files", "Settings", "Help", "Performance"
};
const uint8_t MENU_COUNT = sizeof(menuItems) / sizeof(menuItems[0]);

const char *gameNames[] = {
  "Pong", "Breakout", "Space Invaders", "Flappy Bird", "Dino Run",
  "Memory", "Tic-Tac-Toe", "2048", "Reaction", "Clicker",
  "Car Racing", "Asteroids", "Snake", "Dodge", "Target", "Catch", "Stopwatch", "Coin Toss", "Higher Lower", "Math Sprint", "Number Hunt", "Lane Survival", "Rock Paper Scissors", "Even or Odd", "Quick Tap", "Coin Kingdom"
};
const uint8_t GAME_COUNT = sizeof(gameNames) / sizeof(gameNames[0]);

const char *appNames[] = {
  "Word", "Calc", "Calendar", "Music Maker", "Jokes", "Player", "Get Started", "Task Manager", "Stopwatch", "Flashlight", "Dice Roller", "Uptime", "Scoreboard", "WiFi Signal", "System Info", "Storage", "Network Info", "Video Guide"
};
const uint8_t APP_COUNT = sizeof(appNames) / sizeof(appNames[0]);

struct Keys {
  bool l, r, b, o;
  bool pl, pr, pb, po;
  bool longBack;
  unsigned long backAt;
} key;

int menuIndex = 0, gameIndex = 0, appIndex = 0, listOffset = 0;
int selected = 0;
bool reactionReady = false;
bool bluetoothStarted = false;
bool backLongSent = false;
bool editingCalendar = false;
bool ledEnabled = true, soundEnabled = true;
unsigned long lastFrame = 0, lastClockDraw = 0;
const uint32_t heapFloor = 12000, tlsFloor = 48000;
bool deadScreen = false;
bool stopwatchRunning = false;
uint32_t stopwatchAt = 0, stopwatchElapsed = 0;
int webChoice = 0;
int homeStyle = 0, settingsRow = 0, taskRow = 0, scoreRow = 0;
bool aodEnabled = true, aodActive = false, waking = false;
uint8_t bootStyle = 0;
const char *bootNames[] = {"Progress", "Orbit", "Off"};
uint32_t lastInput = 0, lastAodDraw = 0, sentFrames = 0;
uint32_t benchAt = 0, benchFirst = 0, benchFrames = 0, benchMs = 0;
bool benchRunning = false, benchCanceled = false;
struct BenchMode { const char *name; uint32_t duration; uint16_t work, interval; };
const BenchMode benchModes[] = {
  {"Quick 10s", 10000, 0, 0}, {"Full 1m", 60000, 0, 0},
  {"Stress 5m", 300000, 8192, 0}, {"Stress 10m", 600000, 8192, 0},
  {"Extreme 20m", 1200000, 32768, 0}, {"silhueta of an extreme stress test", 3600000, 0, 1000}
};
uint8_t benchMode = 0, benchResultMode = 0;
uint32_t benchMinHeap = 0, benchLastFrame = 0;
uint64_t benchOps = 0;
volatile uint32_t benchMix = 1;
bool autoWeather = false, brightDisplay = true;
const char *settingsItems[] = {"Home layout", "OLED brightness", "Sound", "Status LED", "Weather location", "Idle display", "Boot animation"};
constexpr int settingsCount = sizeof(settingsItems)/sizeof(settingsItems[0]);
void drawList(const char *, const char **, int, int);
bool readingNews = false;
int dice = 1;
const char *webChoices[] = {"Open address", "Wikipedia", "Onet", "CNN", "Search Wikipedia",
  "Poland | RMF24", "USA | NPR", "UK | BBC", "Ukraine | Pravda",
  "Slovakia | Spectator", "Estonia | ERR", "Latvia | LSM", "Lithuania | LRT", "Open bookmark", "Save last page"};
const char *webLinks[] = {nullptr, "https://en.m.wikipedia.org/wiki/ESP32", "https://www.onet.pl/", "https://lite.cnn.com/", nullptr,
  "https://www.rmf24.pl/fakty/polska/feed", "https://feeds.npr.org/1001/rss.xml",
  "https://feeds.bbci.co.uk/news/rss.xml", "https://www.pravda.com.ua/eng/rss/view_news/",
  "https://spectator.sme.sk/rss", "https://news.err.ee/rss",
  "https://eng.lsm.lv/rss/?lang=en&catid=315", "https://www.lrt.lt/en/news-in-english?rss", nullptr, nullptr};
constexpr int WEB_COUNT = sizeof(webChoices) / sizeof(webChoices[0]);
static_assert(WEB_COUNT == sizeof(webLinks) / sizeof(webLinks[0]), "Browser menu mismatch");
String searchQuery;
bool editingSearch = false;
String bookmarkUrl, lastLoadedUrl;
bool bookmarkNews = false, lastLoadedNews = false;
static bool webPicture = false;
static int cursorX = 64, cursorY = 32;
static bool cursorVertical = false;
static uint8_t webBitmap[1024];
static String webImageUrl;
static int webImageScale, webImageStep, webImageX, webImageY;
static int drawWebJPEG(JPEGDRAW *b) {
  for (int row = 0; row < b->iHeight; ++row) {
    int sy = b->y + row;
    if (sy % webImageStep) continue;
    int y = webImageY + sy / webImageStep;
    if (y >= 64) continue;
    for (int col = 0; col < b->iWidthUsed; ++col) {
      int sx = b->x + col;
      if (sx % webImageStep) continue;
      int x = webImageX + sx / webImageStep;
      if (x >= 128) continue;
      uint16_t c = b->pPixels[row * b->iWidth + col];
      int light = 77 * (c >> 11) * 255 / 31 + 150 * ((c >> 5) & 63) * 255 / 63 + 29 * (c & 31) * 255 / 31;
      static const uint8_t threshold[] = {64, 160, 192, 96};
      if (light >= 256 * threshold[(y & 1) * 2 + (x & 1)])
        webBitmap[y / 8 * 128 + x] |= 1U << (y & 7);
    }
  }
  return 1;
}

static bool decodeWebJPEG(uint8_t *bytes, int size) {
  JPEGDEC *decoder = new (std::nothrow) JPEGDEC;
  if (!decoder) return false;
  bool ok = false;
  if (decoder->openRAM(bytes, size, drawWebJPEG)) {
    int w = decoder->getWidth(), h = decoder->getHeight();
    if (w > 0 && h > 0 && w <= 2048 && h <= 2048 && decoder->getJPEGType() == JPEG_MODE_BASELINE) {
      webImageScale = w > 128 || h > 64 ? JPEG_SCALE_EIGHTH : 0;
      int div = webImageScale ? 8 : 1;
      w = (w + div - 1) / div; h = (h + div - 1) / div;
      webImageStep = max((w + 127) / 128, (h + 63) / 64);
      webImageX = (128 - (w + webImageStep - 1) / webImageStep) / 2;
      webImageY = (64 - (h + webImageStep - 1) / webImageStep) / 2;
      memset(webBitmap, 0, sizeof(webBitmap));
      ok = decoder->decode(0, 0, webImageScale);
    }
    decoder->close();
  }
  delete decoder;
  return ok;
}

void fetchPage();
String urlEncode(const String &text) {
  String out;
  for (unsigned i = 0; i < text.length(); ++i) {
    unsigned char c = text[i];
    if (isalnum(c) || c == '-' || c == '_' || c == '.') out += (char)c;
    else { char hex[4]; snprintf(hex, sizeof(hex), "%%%02X", (unsigned)c); out += hex; }
  }
  return out;
}
String noteText, browserAddress = "https://example.com";
String browserText = "Enter a URL, then load it.";
String securityText = "Press OK to scan nearby WiFi networks.";
bool editingUrl = false;
String weatherText = "Press OK to update.";
String btStatus = "Bluetooth is off";
static void toggleBluetoothReceive() {
  if (bluetoothStarted) {
    SerialBT.end();
    bluetoothStarted = false;
    btStatus = "Bluetooth is off";
  } else {
    stopFiles();
    // Classic SPP without a configured fixed PIN.
    SerialBT.disableSSP();
    bluetoothStarted = SerialBT.begin("NOVA-ESP32");
    btStatus = bluetoothStarted ? "NOVA-ESP32\nNo PIN. OK: stop" : "Start failed. OK: retry";
  }
}

String appMessage;
String editorBuffer;
bool editorActive = false;
int editorCursor = 0;
const char editorChars[] = "qwertyuiopasdfghjklzxcvbnm0123456789-._/:?&= ";
int editorChar = 0;
bool browserReading = false;
bool backPending = false;

int highScores[GAME_COUNT] = {0};
int gameScore = 0, gameLives = 3, gameLevel = 1;
bool gameRunning = false, gameEnded = false;
unsigned long gameStarted = 0, gameTimer = 0, reactionStart = 0;
int playerX = 60, playerY = 48, enemyX = 10, enemyY = 15;
int ballX = 64, ballY = 32, ballDX = 1, ballDY = 1;
int paddleX = 54, paddleW = 24;
int blocks[4][10];
int invaderX[5], invaderY[5], invaderAlive[5];
int flappyY = 30, flappyV = 0, obstacleX = 128, obstacleGap = 30;
int dinoY = 48, dinoV = 0, cactusX = 128;
int memoryCards[8], memoryShown[8], memoryFirst = -1, memoryMoves = 0;
int ttt[9], tttTurn = 1, tttWinner = 0;
int grid2048[4][4];
int clickCount = 0, clickBest = 0;
int carLane = 1, roadY = 0, trafficLane = 0, trafficY = -20;
int asteroidX[4], asteroidY[4], asteroidDX[4], asteroidDY[4];
int shipX = 64, shipY = 48;
int snakeX[40], snakeY[40], snakeLen = 4, snakeDir = 0, snakeFoodX = 80, snakeFoodY = 30;
unsigned long snakeTick = 0;
int dodgeX = 64, dodgeY = 15, dodgeSpeed = 2;
int targetX = 64, targetY = 25, targetCursorX = 64;
int catchX = 64, catchY = 15;
int musicNote = 0;
bool musicPlaying = false;
String calcInput = "0";
double calcLeft = 0;
char calcOp = 0;
int calcKey = 0;
bool calcFresh = true;
const char calcKeys[] = "789/456*123-0.=+C";
void calcPress() {
  char k = calcKeys[calcKey];
  if (k == 'C') { calcInput = "0"; calcOp = 0; calcFresh = true; return; }
  if ((k >= '0' && k <= '9') || k == '.') {
    if (calcFresh) { calcInput = "0"; calcFresh = false; }
    if (k == '.') { if (calcInput.indexOf('.') < 0) calcInput += k; }
    else if (calcInput == "0") calcInput = String(k);
    else if (calcInput.length() < 12) calcInput += k;
    return;
  }
  double v = atof(calcInput.c_str());
  if (calcOp && !calcFresh) {
    if (calcOp == '/' && v == 0) { calcInput = "DIV BY ZERO"; calcOp = 0; calcFresh = true; return; }
    v = calcOp == '+' ? calcLeft+v : calcOp == '-' ? calcLeft-v : calcOp == '*' ? calcLeft*v : calcLeft/v;
    char out[24]; snprintf(out, sizeof(out), "%.9g", v); calcInput = out;
  }
  calcLeft = v; calcOp = k == '=' ? 0 : k; calcFresh = true;
}
String calendarText = "No events saved.";

void sendFrame() {
  static uint8_t last[1024];
  static bool valid = false;
  const uint8_t *buf = oled.getBufferPtr();
  if (valid && memcmp(last, buf, sizeof(last)) == 0) return;
  memcpy(last, buf, sizeof(last));
  valid = true;
  oled.sendBuffer();
  ++sentFrames;
}

// NOV1: magic, FPS, reserved zero, then 1024 bytes per OLED frame.
File videoFile;
static bool webVideo = false;
static const char *webClip = "/webvideo.tmp";
uint8_t videoFps;
uint32_t videoStart, videoNext, videoFrames;
static bool jpegVideo;
static JPEGDEC *clipDecoder = nullptr;
static uint8_t *jpegBytes = nullptr;
constexpr size_t jpegLimit = 8192;
void stopVideo() {
  if (videoFile) videoFile.close();
  delete clipDecoder; clipDecoder = nullptr;
  delete[] jpegBytes; jpegBytes = nullptr;
}
static int drawClipJPEG(JPEGDRAW *block) {
  auto dst = oled.getBufferPtr();
  for (int row = 0; row < block->iHeight; ++row) {
    int y = block->y + row;
    if (y < 0 || y >= 64) continue;
    for (int col = 0; col < block->iWidthUsed; ++col) {
      int x = block->x + col;
      if (x < 0 || x >= 128) continue;
      uint16_t c = block->pPixels[row * block->iWidth + col];
      int luma = 77 * ((c >> 11) * 255 / 31) +
                 150 * (((c >> 5) & 63) * 255 / 63) + 29 * ((c & 31) * 255 / 31);
      static const uint8_t threshold[4] = {64, 160, 192, 96};
      if (luma >= 256 * threshold[(y & 1) * 2 + (x & 1)])
        dst[(y / 8) * 128 + x] |= 1U << (y & 7);
    }
  }
  return 1;
}
void startVideo(const char *path = nullptr) {
  videoFile = SPIFFS.open(path ? path : "/clip.mjp", FILE_READ);
  jpegVideo = bool(videoFile);
  if (!videoFile && !path) videoFile = SPIFFS.open("/clip.nov", FILE_READ);
  appMessage = "Upload clip.mjp or clip.nov.\nOK: play";
  if (!videoFile) return;
  uint8_t header[8];
  const size_t size = videoFile.size();
  const size_t headerSize = jpegVideo ? 8 : 6;
  if (size < headerSize || videoFile.read(header, headerSize) != headerSize ||
      memcmp(header, jpegVideo ? "MJP1" : "NOV1", 4) || header[4] < 24 || header[4] > 30 ||
      header[5] || (!jpegVideo && (size - 6) % 1024)) {
    stopVideo(); appMessage = "Invalid clip format."; return;
  }
  videoFps = header[4];
  videoFrames = jpegVideo ? (header[6] | (header[7] << 8)) : (size - 6) / 1024;
  if (videoFrames < 10U * videoFps || videoFrames > 30U * videoFps) {
    stopVideo(); appMessage = "Clip must be 10-30 sec."; return;
  }
  if (jpegVideo) {
    clipDecoder = new (std::nothrow) JPEGDEC;
    jpegBytes = new (std::nothrow) uint8_t[jpegLimit];
    if (!clipDecoder || !jpegBytes) {
      stopVideo(); appMessage = "Not enough RAM for video."; return;
    }
  }
  if (!path && fileServerStarted) { stopFiles(); }
  videoNext = 0;
  videoStart = micros();
}
static bool readJPEGFrame(uint32_t frame) {
  for (; videoNext <= frame; ++videoNext) {
    uint8_t len[2];
    if (videoFile.read(len, 2) != 2) return false;
    size_t n = len[0] | (len[1] << 8);
    size_t pos = videoFile.position();
    if (n < 4 || n > jpegLimit || pos > videoFile.size() || n > videoFile.size() - pos) return false;
    if (videoNext != frame) {
      if (!videoFile.seek(pos + n)) return false;
      continue;
    }
    if (videoFile.read(jpegBytes, n) != n || !clipDecoder->openRAM(jpegBytes, n, drawClipJPEG)) return false;
    memset(oled.getBufferPtr(), 0, 1024);
    bool ok = clipDecoder->getWidth() == 128 && clipDecoder->getHeight() == 64 &&
              clipDecoder->getJPEGType() == JPEG_MODE_BASELINE && clipDecoder->decode(0, 0, 0);
    clipDecoder->close();
    return ok;
  }
  return false;
}
void tickVideo() {
  const uint32_t frame = (micros() - videoStart) * uint64_t(videoFps) / 1000000;
  if (frame >= videoFrames) {
    stopVideo(); appMessage = "Clip finished.\nOK: replay";
  } else if (frame >= videoNext) {
    bool ok = jpegVideo ? readJPEGFrame(frame) :
      ((frame == videoNext || videoFile.seek(6 + frame * 1024)) &&
       videoFile.read(oled.getBufferPtr(), 1024) == 1024);
    if (!ok) {
      stopVideo(); appMessage = "Clip decode/read failed.\nCheck upload and format.";
    } else {
      sendFrame();
      videoNext = frame + 1;
    }
  }
}

void beep(int f = 1700, int d = 35) {
  if (soundEnabled) tone(BUZZER_PIN, f, d);
}
void okBeep() { beep(2300, 55); }
void errorBeep() { beep(420, 150); }

void drawHeader(const char *title) {
  oled.setFont(u8g2_font_5x7_tf);
  oled.drawBox(0, 0, 128, 10);
  oled.setDrawColor(0);
  oled.drawStr(3, 8, title);
  oled.drawStr(WiFi.status() == WL_CONNECTED ? 101 : 105, 8,
               WiFi.status() == WL_CONNECTED ? "NET" : "--");
  oled.setDrawColor(1);
}

void showSplash() {
  if (bootStyle == 2) return;
  oled.clearBuffer();
  // Solid and dotted regions stand in for red and yellow on the OLED.
  for (int y = -18; y <= 18; ++y) {
    for (int x = -23; x <= 23; ++x) {
      if (324 * x * x + 529 * y * y > 171396) continue;
      if (x >= 0 || y >= -3 || ((x + y) & 1) == 0 ||
          324 * (x - 1) * (x - 1) + 529 * (y - 1) * (y - 1) > 171396) {
        oled.drawPixel(64 + x, 22 + y);
      }
    }
  }
  oled.setFont(u8g2_font_ncenB12_tr);
  const char *wordmark = "freertnb32";
  oled.drawStr((128 - oled.getStrWidth(wordmark)) / 2, 59, wordmark);
  sendFrame();
  delay(900);
  for (int i = 0; i < 16; ++i) {
    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(34, 16, "NOVA BOOT");
    if (bootStyle == 0) {
      oled.drawFrame(15, 34, 98, 12);
      oled.drawBox(16, 35, 6 * (i + 1), 10);
    } else {
      float angle = i * 0.392699f;
      oled.drawEllipse(64, 41, 29, 14);
      oled.drawDisc(64, 41, 5);
      oled.drawDisc(64 + 29*cosf(angle), 41 + 14*sinf(angle), 3);
    }
    sendFrame();
    delay(45);
  }
}

void readKeys() {
  key.pl = key.l; key.pr = key.r; key.pb = key.b; key.po = key.o;
  key.l = digitalRead(BTN_LEFT) == LOW;
  key.r = digitalRead(BTN_RIGHT) == LOW;
  key.b = digitalRead(BTN_BACK) == LOW;
  key.o = digitalRead(BTN_OK) == LOW;
  key.longBack = false;
  if (!key.b) backLongSent = false;
  if (key.b && !key.pb) key.backAt = millis();
  if (key.b && !backLongSent && millis() - key.backAt > 700) {
    key.longBack = true;
    backLongSent = true;
  }
}
bool justL() { return key.l && !key.pl; }
bool justR() { return key.r && !key.pr; }
bool justB() { return key.b && !key.pb; }
bool justO() { return key.o && !key.po; }

void saveData() {
  prefs.begin("nova", false);
  prefs.putString("notes", noteText);
  prefs.putString("cal", calendarText);
  for (int i = 0; i < GAME_COUNT; i++) {
    char k[8]; snprintf(k, sizeof(k), "hs%d", i);
    prefs.putInt(k, highScores[i]);
  }
  prefs.end();
}
void loadData() {
  prefs.begin("nova", true);
  bookmarkUrl = prefs.getString("webmark", "");
  bookmarkNews = bookmarkUrl.startsWith("1");
  bookmarkUrl.remove(0, 1);
  noteText = prefs.getString("notes", "");
  calendarText = prefs.getString("cal", "No events saved.");
  aodEnabled = prefs.getBool("aod", true);
  bootStyle = min(2, (int)prefs.getUChar("boot", 0));
  homeStyle = prefs.getBool("listHome", false);
  autoWeather = prefs.getBool("autoWeather", false);
  brightDisplay = prefs.getBool("bright", true);
  soundEnabled = prefs.getBool("sound", true);
  ledEnabled = prefs.getBool("led", true);
  oled.setContrast(brightDisplay ? 210 : 55);
  clickBest = prefs.getInt("clickbest", 0);
  for (int i = 0; i < GAME_COUNT; i++) {
    char k[8]; snprintf(k, sizeof(k), "hs%d", i);
    highScores[i] = prefs.getInt(k, 0);
  }
  prefs.end();
}

// Small procedural sprites: no image assets or heap allocations.
void drawHomeMascot() {
  const unsigned long tick = millis() / 140;
  const int f = tick % 32;
  const int hop = f % 8 < 4 ? f % 8 : 8 - f % 8;
  switch ((tick / 32) % 3) {
    case 0: { // A cat that wiggles its whiskers and blinks.
      const int y = 39 - hop;
      oled.drawRFrame(54, y, 21, 12, 3);
      oled.drawTriangle(54, y + 2, 55, y - 4, 61, y);
      oled.drawTriangle(68, y, 73, y - 4, 74, y + 2);
      for (int x = 59; x <= 69; x += 10) {
        if (f == 15) oled.drawHLine(x - 1, y + 5, 3);
        else oled.drawDisc(x, y + 5, 1);
      }
      oled.drawPixel(64, y + 8);
      oled.drawLine(53, y + 7, 47, y + 6 + f % 2);
      oled.drawLine(75, y + 7, 81, y + 6 + f % 2);
      break;
    }
    case 1: { // A waddling duck with an opening beak.
      const int x = 30 + f * 2;
      oled.drawEllipse(x, 44, 9, 5);
      oled.drawCircle(x + 6, 37, 5);
      oled.drawPixel(x + 7, 36);
      oled.drawLine(x + 10, 37, x + 16, 37 + f % 2);
      oled.drawLine(x + 10, 39, x + 16, 39 + f % 2);
      oled.drawHLine(x - 4 + f % 2 * 5, 51, 5);
      break;
    }
    default: { // A tiny UFO with a sweeping tractor beam.
      const int x = 44 + ((f < 16) ? f : 31 - f) * 2;
      oled.drawCircle(x, 35, 5);
      oled.drawFilledEllipse(x, 39, 12, 4);
      oled.drawLine(x - 4, 44, x - 10 - hop, 51);
      oled.drawLine(x + 4, 44, x + 10 + hop, 51);
      oled.drawPixel(x + hop - 2, 47 + f % 4);
      break;
    }
  }
}

void drawHome() {
  if (homeStyle == 1) { drawList("NOVA MENU", menuItems, MENU_COUNT, menuIndex); return; }
  oled.clearBuffer();
  drawHeader(NOVA_VERSION);
  oled.drawRFrame(1, 14, 126, 41, 5);
  oled.setFont(u8g2_font_6x10_tf);
  const char *label = menuItems[menuIndex];
  oled.drawStr((128-oled.getStrWidth(label))/2, 25, label);
  oled.drawStr(6, 25, "<"); oled.drawStr(116,25,">");
  drawHomeMascot();
  oled.setFont(u8g2_font_4x6_tf);
  oled.drawStr(16, 61, "LEFT/RIGHT  |  OK OPEN");
  sendFrame();
}

void drawAod() {
  oled.setFont(u8g2_font_6x10_tf);
  time_t now = time(nullptr);
  struct tm t;
  char text[20];
  if (now > 1700000000 && localtime_r(&now, &t))
    strftime(text, sizeof(text), "%H:%M", &t);
  else snprintf(text, sizeof(text), "NOVA IDLE");
  unsigned slot = (millis() / 60000UL) % 4;
  static char previous[20];
  static unsigned previousSlot;
  if (lastAodDraw && strcmp(previous, text) == 0 && previousSlot == slot) return;
  strcpy(previous, text);
  previousSlot = slot;
  oled.clearBuffer();
  oled.drawStr(18 + 12 * slot, 23 + 6 * slot, text);
  sendFrame();
}

void drawPerformance() {
  oled.clearBuffer(); drawHeader("PERFORMANCE");
  char line[32];
  if (benchModes[benchMode].interval == 1000) {
    oled.drawStr(3, 20, "silhueta of an extreme");
    oled.drawStr(3, 29, "stress test");
  } else {
    snprintf(line, sizeof(line), "< %s >", benchModes[benchMode].name);
    oled.drawStr(3, 21, line);
  }
  if (benchModes[benchMode].interval == 1000) {
    snprintf(line, sizeof(line), "No stress workload");
  } else if (benchMs && benchResultMode == benchMode) {
    snprintf(line, sizeof(line), "%s %.1f FPS", benchCanceled ? "Stopped" : "Done", 1000.0 * benchFrames / benchMs);
    oled.drawStr(3, 34, line);
    snprintf(line, sizeof(line), "Min free RAM: %u KiB", (unsigned)(benchMinHeap / 1024));
  } else {
    snprintf(line, sizeof(line), "CPU %u MHz", (unsigned)ESP.getCpuFreqMHz());
    oled.drawStr(3, 34, line);
    snprintf(line, sizeof(line), "Free RAM: %u KiB", (unsigned)(ESP.getFreeHeap() / 1024));
  }
  oled.drawStr(3, 46, line);
  if (benchMs && benchResultMode == benchMode && benchModes[benchMode].work) {
    snprintf(line, sizeof(line), "%.0f k iterations/s", double(benchOps) / benchMs);
    oled.drawStr(3, 55, line);
  }
  oled.drawStr(3, 60, "L/R mode  OK run");
  sendFrame();
}

void finishBenchmark(bool canceled) {
  benchRunning = false;
  benchCanceled = canceled;
  benchResultMode = benchMode;
  benchMs = max(1U, (unsigned)(millis() - benchAt));
  benchFrames = sentFrames - benchFirst;
  drawPerformance();
}

// Project a rotating mesh onto the lower half of the monochrome OLED.
void drawBenchCube(int cx, int cy, float size, float angle) {
  const float sa = sinf(angle), ca = cosf(angle);
  const float sb = sinf(angle * 0.73f), cb = cosf(angle * 0.73f);
  int px[8], py[8];
  for (int i = 0; i < 8; ++i) {
    float x = (i & 1) ? 1 : -1;
    float y = (i & 2) ? 1 : -1;
    float z = (i & 4) ? 1 : -1;
    float rx = x * ca - z * sa, rz = x * sa + z * ca;
    float ry = y * cb - rz * sb;
    float scale = size / (4.0f + y * sb + rz * cb);
    px[i] = cx + lroundf(rx * scale);
    py[i] = cy + lroundf(ry * scale);
  }
  for (int i = 0; i < 8; ++i)
    for (int bit = 1; bit <= 4; bit <<= 1)
      if (!(i & bit)) oled.drawLine(px[i], py[i], px[i | bit], py[i | bit]);
}

void tickBenchmark() {
  const BenchMode &mode = benchModes[benchMode];
  uint32_t now = millis(), ms = now - benchAt;
  benchMinHeap = min(benchMinHeap, ESP.getFreeHeap());
  if (ms >= mode.duration) { finishBenchmark(false); return; }
  if (mode.work) {
    uint32_t x = benchMix;
    for (uint16_t i = 0; i < mode.work; ++i) {
      x = x * 1664525u + 1013904223u;
      x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    }
    benchMix = x;
    benchOps += mode.work;
  }
  if (now - benchLastFrame < mode.interval) return;
  benchLastFrame = now;
  oled.clearBuffer(); drawHeader(mode.interval == 1000 ? "silhueta" : mode.name);
  uint32_t frames = sentFrames - benchFirst;
  uint32_t left = (mode.duration - ms + 999) / 1000;
  char text[28];
  if (mode.interval == 1000)
    snprintf(text, sizeof(text), "%02u:%02u left", (unsigned)(left / 60), (unsigned)(left % 60));
  else snprintf(text, sizeof(text), "%02u:%02u left  %4.1f FPS", (unsigned)(left / 60), (unsigned)(left % 60), ms ? 1000.0 * frames / ms : 0.0);
  oled.drawStr(3, 23, text);
  oled.drawFrame(2, 28, 124, 8);
  oled.drawBox(4, 30, 120 * ms / mode.duration, 4);
  if (mode.interval == 1000) {
    oled.drawStr(3, 49, "Visual only");
    oled.drawStr(3, 60, "BACK: stop");
  } else {
    const float angle = ms * 0.002f;
    oled.drawStr(3, 48, "3D");
    oled.drawStr(3, 60, "BACK");
    drawBenchCube(68, 50, 29, angle);
    if (mode.work) {
      drawBenchCube(43, 50, 22, -angle);
      drawBenchCube(96, 50, 24, angle + 1.4f);
    }
  }
  sendFrame();
}

void drawList(const char *title, const char **items, int count, int selected) {
  oled.clearBuffer(); drawHeader(title);
  int first = constrain(selected - 2, 0, max(0, count - 4));
  for (int i = 0; i < 4 && first + i < count; i++) {
    int n = first + i, y = 22 + i * 10;
    if (n == selected) {
      oled.drawRBox(2, y - 8, 124, 9, 2);
      oled.setDrawColor(0); oled.drawStr(6, y, ">");
      oled.drawStr(16, y, items[n]); oled.setDrawColor(1);
    } else oled.drawStr(16, y, items[n]);
  }
  oled.setFont(u8g2_font_4x6_tf);
  oled.drawStr(2, 63, "OK SELECT   BACK RETURN");
  sendFrame();
}

void drawText(const char *title, const String &txt, int offset = 0) {
  oled.clearBuffer(); drawHeader(title);
  oled.drawFrame(1, 12, 126, 51);
  oled.setFont(u8g2_font_5x7_tf);
  String s = txt.substring(constrain(offset, 0, max(0, (int)txt.length() - 1)));
  int y = 22;
  while (s.length() && y < 59) {
    int p = s.indexOf('\n');
    String line = p < 0 ? s : s.substring(0, p);
    s = p < 0 ? "" : s.substring(p + 1);
    while (line.length() > 21 && y < 59) {
      oled.drawStr(4, y, line.substring(0, 21).c_str());
      line.remove(0, 21); y += 8;
    }
    if (y < 59) oled.drawStr(4, y, line.c_str());
    y += 8;
  }
  sendFrame();
}


void startEditor(const String &initial, bool calendar = false, bool url = false) {
  editingCalendar = calendar;
  editingUrl = url;
  editorBuffer = initial;
  editorCursor = editorBuffer.length();
  editorChar = 0;
  editorActive = true;
  backPending = false;
}
void editorTick() {
  const int keyCount = sizeof(editorChars) - 1;
  if (justL()) editorChar = (editorChar + keyCount - 1) % keyCount;
  if (justR()) editorChar = (editorChar + 1) % keyCount;
  if (justO()) {
    if (editorBuffer.length() < 150) editorBuffer += editorChars[editorChar];
    okBeep();
  }
  if (justB()) backPending = true;
  if (key.longBack) {
    backPending = false;
    editorActive = false;
    if (editingUrl) {
      if (editingSearch) {
        searchQuery = editorBuffer;
        browserAddress = "https://en.m.wikipedia.org/wiki/Special:Search?search=" + urlEncode(searchQuery);
      } else browserAddress = editorBuffer;
      readingNews = false;
      editingSearch = false;
      browserText = "Loading address...";
      browserReading = true;
      listOffset = 0;
      fetchPage();
      page = BROWSER_PAGE;
    } else {
      if (editingCalendar) calendarText = editorBuffer;
      else noteText = editorBuffer;
      saveData();
      page = editingCalendar ? APP_PAGE : NOTES;
    }
    okBeep();
  } else if (backPending && !key.b) {
    backPending = false;
    if (editorBuffer.length()) editorBuffer.remove(editorBuffer.length() - 1);
    else {
      editorActive = false;
      page = editingUrl ? BROWSER_PAGE : (editingCalendar ? APP_PAGE : NOTES);
    }
  }
  oled.clearBuffer();
  drawHeader(editingUrl ? "ENTER WEBSITE URL" : "FREERTNB32 KEYBOARD");
  oled.drawFrame(1, 12, 126, 16);
  oled.setFont(u8g2_font_5x7_tf);
  String shown = editorBuffer;
  if (shown.length() > 21) shown = shown.substring(shown.length() - 21);
  oled.drawStr(4, 23, shown.c_str());
  const int rowStart[] = {0, 15, 30};
  const int rowY[] = {39, 49, 59};
  for (int row = 0; row < 3; row++) {
    for (int col = 0; col < 15; col++) {
      int idx = rowStart[row] + col;
      if (idx >= keyCount) continue;
      char c[2] = {editorChars[idx] == ' ' ? '_' : editorChars[idx], 0};
      int x = 3 + col * 8;
      if (idx == editorChar) {
        oled.drawBox(x - 1, rowY[row] - 8, 8, 9);
        oled.setDrawColor(0); oled.drawStr(x, rowY[row], c); oled.setDrawColor(1);
      } else oled.drawStr(x, rowY[row], c);
    }
  }
  sendFrame();
}

int alarmMinute;
bool alarmEnabled, alarmEdit, alarmRinging;
uint32_t alarmStart, alarmBeep;
int alarmDay = -1;

void drawAlarm() {
  char text[64];
  snprintf(text, sizeof(text), "%02d:%02d  %s\nL/R: change time\nOK: toggle   BACK: save", alarmMinute / 60, alarmMinute % 60, alarmEnabled ? "ON" : "OFF");
  drawText("DAILY ALARM", text);
}

void drawClock() {
  if (alarmEdit) { drawAlarm(); return; }
  oled.clearBuffer(); drawHeader("CLOCK");
  struct tm t;
  if (getLocalTime(&t, 5)) {
    char tb[16], db[20];
    strftime(tb, sizeof(tb), "%H:%M:%S", &t);
    strftime(db, sizeof(db), "%d-%m-%Y", &t);
    oled.setFont(u8g2_font_helvB14_tf); oled.drawStr(15, 34, tb);
    oled.setFont(u8g2_font_6x10_tf); oled.drawStr(25, 48, db);
  } else {
    oled.setFont(u8g2_font_6x10_tf); oled.drawStr(17, 35, "Waiting for WiFi");
    oled.drawStr(23, 49, "time sync...");
  }
  oled.drawStr(2, 63, "OK: daily alarm");
  sendFrame();
}

void connectWiFi() {
  drawText("WIFI", "Starting WiFi setup.\nConnect to the NOVA setup\naccess point if shown.\nThen open 192.168.4.1");
  WiFi.mode(WIFI_STA);
  WiFi.begin();
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 12000) {
    delay(150);
    if (millis() % 600 < 150) { oled.drawBox(8, 56, (millis() / 150) % 100, 3); sendFrame(); }
  }
  if (WiFi.status() == WL_CONNECTED) {
    configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.google.com");
    appMessage = "Connected\n" + WiFi.localIP().toString();
    okBeep();
  } else {
    appMessage = "Not connected.\nUse saved WiFi or configure\ncredentials in your board.";
    errorBeep();
  }
  page = WIFI_PAGE;
}

// Embedded web_unicode.h so this source can be exported on its own.
// Read one UTF-8 scalar; never start drawing in the middle of a character.
static uint32_t webScalar(const String &s, unsigned &i) {
  uint8_t lead = s[i++];
  if (lead < 128) return lead;
  unsigned n = lead >= 0xF0 ? 3 : lead >= 0xE0 ? 2 : 1;
  if (lead < 0xC2 || lead > 0xF4 || i + n > s.length()) return 0xFFFD;
  uint32_t cp = lead & (0x7F >> (n + 1));
  for (unsigned j = 0; j < n; ++j) {
    uint8_t c = s[i+j];
    if ((c & 0xC0) != 0x80) return 0xFFFD;
    cp = (cp << 6) | (c & 63);
  }
  i += n;
  if (cp < (n == 1 ? 0x80u : n == 2 ? 0x800u : 0x10000u) ||
      cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return 0xFFFD;
  return cp;
}

static void webAppend(String &s, uint32_t cp) {
  char bytes[5] = {};
  if (cp < 128) bytes[0] = cp;
  else {
    unsigned n = cp < 0x800 ? 2 : cp < 0x10000 ? 3 : 4;
    for (unsigned i = n-1; i; --i) { bytes[i] = 0x80 | (cp & 63); cp >>= 6; }
    bytes[0] = (0xFF << (8-n)) | cp;
  }
  s += bytes;
}

static void webEntities(String &s) {
  static const struct { const char *name; uint16_t cp; } names[] = {
    {"AElig", 198},
    {"Aacute", 193},
    {"Acirc", 194},
    {"Agrave", 192},
    {"Alpha", 913},
    {"Aring", 197},
    {"Atilde", 195},
    {"Auml", 196},
    {"Beta", 914},
    {"Ccedil", 199},
    {"Chi", 935},
    {"Dagger", 8225},
    {"Delta", 916},
    {"ETH", 208},
    {"Eacute", 201},
    {"Ecirc", 202},
    {"Egrave", 200},
    {"Epsilon", 917},
    {"Eta", 919},
    {"Euml", 203},
    {"Gamma", 915},
    {"Iacute", 205},
    {"Icirc", 206},
    {"Igrave", 204},
    {"Iota", 921},
    {"Iuml", 207},
    {"Kappa", 922},
    {"Lambda", 923},
    {"Mu", 924},
    {"Ntilde", 209},
    {"Nu", 925},
    {"OElig", 338},
    {"Oacute", 211},
    {"Ocirc", 212},
    {"Ograve", 210},
    {"Omega", 937},
    {"Omicron", 927},
    {"Oslash", 216},
    {"Otilde", 213},
    {"Ouml", 214},
    {"Phi", 934},
    {"Pi", 928},
    {"Prime", 8243},
    {"Psi", 936},
    {"Rho", 929},
    {"Scaron", 352},
    {"Sigma", 931},
    {"THORN", 222},
    {"Tau", 932},
    {"Theta", 920},
    {"Uacute", 218},
    {"Ucirc", 219},
    {"Ugrave", 217},
    {"Upsilon", 933},
    {"Uuml", 220},
    {"Xi", 926},
    {"Yacute", 221},
    {"Yuml", 376},
    {"Zeta", 918},
    {"aacute", 225},
    {"acirc", 226},
    {"acute", 180},
    {"aelig", 230},
    {"agrave", 224},
    {"alefsym", 8501},
    {"alpha", 945},
    {"amp", 38},
    {"and", 8743},
    {"ang", 8736},
    {"apos", 39},
    {"aring", 229},
    {"asymp", 8776},
    {"atilde", 227},
    {"auml", 228},
    {"bdquo", 8222},
    {"beta", 946},
    {"brvbar", 166},
    {"bull", 8226},
    {"cap", 8745},
    {"ccedil", 231},
    {"cedil", 184},
    {"cent", 162},
    {"chi", 967},
    {"circ", 710},
    {"clubs", 9827},
    {"cong", 8773},
    {"copy", 169},
    {"crarr", 8629},
    {"cup", 8746},
    {"curren", 164},
    {"dArr", 8659},
    {"dagger", 8224},
    {"darr", 8595},
    {"deg", 176},
    {"delta", 948},
    {"diams", 9830},
    {"divide", 247},
    {"eacute", 233},
    {"ecirc", 234},
    {"egrave", 232},
    {"empty", 8709},
    {"emsp", 8195},
    {"ensp", 8194},
    {"epsilon", 949},
    {"equiv", 8801},
    {"eta", 951},
    {"eth", 240},
    {"euml", 235},
    {"euro", 8364},
    {"exist", 8707},
    {"fnof", 402},
    {"forall", 8704},
    {"frac12", 189},
    {"frac14", 188},
    {"frac34", 190},
    {"frasl", 8260},
    {"gamma", 947},
    {"ge", 8805},
    {"gt", 62},
    {"hArr", 8660},
    {"harr", 8596},
    {"hearts", 9829},
    {"hellip", 8230},
    {"iacute", 237},
    {"icirc", 238},
    {"iexcl", 161},
    {"igrave", 236},
    {"image", 8465},
    {"infin", 8734},
    {"int", 8747},
    {"iota", 953},
    {"iquest", 191},
    {"isin", 8712},
    {"iuml", 239},
    {"kappa", 954},
    {"lArr", 8656},
    {"lambda", 955},
    {"lang", 9001},
    {"laquo", 171},
    {"larr", 8592},
    {"lceil", 8968},
    {"ldquo", 8220},
    {"le", 8804},
    {"lfloor", 8970},
    {"lowast", 8727},
    {"loz", 9674},
    {"lrm", 8206},
    {"lsaquo", 8249},
    {"lsquo", 8216},
    {"lt", 60},
    {"macr", 175},
    {"mdash", 8212},
    {"micro", 181},
    {"middot", 183},
    {"minus", 8722},
    {"mu", 956},
    {"nabla", 8711},
    {"nbsp", 160},
    {"ndash", 8211},
    {"ne", 8800},
    {"ni", 8715},
    {"not", 172},
    {"notin", 8713},
    {"nsub", 8836},
    {"ntilde", 241},
    {"nu", 957},
    {"oacute", 243},
    {"ocirc", 244},
    {"oelig", 339},
    {"ograve", 242},
    {"oline", 8254},
    {"omega", 969},
    {"omicron", 959},
    {"oplus", 8853},
    {"or", 8744},
    {"ordf", 170},
    {"ordm", 186},
    {"oslash", 248},
    {"otilde", 245},
    {"otimes", 8855},
    {"ouml", 246},
    {"para", 182},
    {"part", 8706},
    {"permil", 8240},
    {"perp", 8869},
    {"phi", 966},
    {"pi", 960},
    {"piv", 982},
    {"plusmn", 177},
    {"pound", 163},
    {"prime", 8242},
    {"prod", 8719},
    {"prop", 8733},
    {"psi", 968},
    {"quot", 34},
    {"rArr", 8658},
    {"radic", 8730},
    {"rang", 9002},
    {"raquo", 187},
    {"rarr", 8594},
    {"rceil", 8969},
    {"rdquo", 8221},
    {"real", 8476},
    {"reg", 174},
    {"rfloor", 8971},
    {"rho", 961},
    {"rlm", 8207},
    {"rsaquo", 8250},
    {"rsquo", 8217},
    {"sbquo", 8218},
    {"scaron", 353},
    {"sdot", 8901},
    {"sect", 167},
    {"shy", 173},
    {"sigma", 963},
    {"sigmaf", 962},
    {"sim", 8764},
    {"spades", 9824},
    {"sub", 8834},
    {"sube", 8838},
    {"sum", 8721},
    {"sup", 8835},
    {"sup1", 185},
    {"sup2", 178},
    {"sup3", 179},
    {"supe", 8839},
    {"szlig", 223},
    {"tau", 964},
    {"there4", 8756},
    {"theta", 952},
    {"thetasym", 977},
    {"thinsp", 8201},
    {"thorn", 254},
    {"tilde", 732},
    {"times", 215},
    {"trade", 8482},
    {"uArr", 8657},
    {"uacute", 250},
    {"uarr", 8593},
    {"ucirc", 251},
    {"ugrave", 249},
    {"uml", 168},
    {"upsih", 978},
    {"upsilon", 965},
    {"uuml", 252},
    {"weierp", 8472},
    {"xi", 958},
    {"yacute", 253},
    {"yen", 165},
    {"yuml", 255},
    {"zeta", 950},
    {"zwj", 8205},
    {"zwnj", 8204},
  };
  String out;
  if (!out.reserve(s.length()+1)) return;
  for (unsigned i = 0; i < s.length();) {
    if (s[i] == '&') {
      char name[12] = {};
      unsigned n = 0;
      while (n < sizeof(name)-1 && i+n+1 < s.length() && s[i+n+1] != ';') {
        char c = s[i+n+1];
        if (!isalnum((unsigned char)c) && c != '#') break;
        name[n++] = c;
      }
      if (n && i+n+1 < s.length() && s[i+n+1] == ';') {
        uint32_t cp = 0;
        if (name[0] == '#') {
          bool hex = name[1] == 'x' || name[1] == 'X';
          const char *start = name+1+hex;
          char *end;
          unsigned long value = strtoul(start, &end, hex ? 16 : 10);
          if (end != start && !*end && value <= 0x10FFFF) cp = value;
        } else {
          for (const auto &e : names) if (!strcmp(name, e.name)) { cp = e.cp; break; }
        }
        if (cp && !(cp >= 0xD800 && cp <= 0xDFFF)) {
          webAppend(out, cp == 160 ? ' ' : cp);
          i += n+2;
          continue;
        }
      }
    }
    out += s[i++];
  }
  s = std::move(out);
}

// Fixed half/full-width cells keep wrapping and scrolling on glyph boundaries.
static unsigned webRows(bool render) {
  unsigned row = 0, x = 0;
  for (unsigned i = 0; i < browserText.length();) {
    uint32_t cp = webScalar(browserText, i);
    if (cp == '\n') { ++row; x = 0; continue; }
    if (cp < 32 || cp == 0x200B || cp == 0xFEFF || cp == 0xFE0F) continue;
    unsigned width = (cp >= 0x2E80 && cp <= 0xFFEF &&
                      !(cp >= 0xA000 && cp < 0xAC00)) ? 16 : 8;
    if (x + width > 120) { ++row; x = 0; }
    if (render && row >= (unsigned)listOffset && row < (unsigned)listOffset + 3) {
      const uint8_t *fonts[] = {
        u8g2_font_unifont_t_latin, u8g2_font_unifont_t_extended,
        u8g2_font_unifont_t_greek, u8g2_font_unifont_t_cyrillic,
        u8g2_font_unifont_t_symbols, u8g2_font_unifont_t_vietnamese1,
        u8g2_font_unifont_t_vietnamese2, u8g2_font_unifont_t_japanese1,
        u8g2_font_unifont_t_chinese1, u8g2_font_unifont_t_korean1
      };
      bool found = false;
      if (cp <= 0xFFFF && cp != 0xFFFD) for (auto font : fonts) {
        oled.setFont(font);
        int w = u8g2_GetGlyphWidth(oled.getU8g2(), cp);
        if (w > 0 && w <= (int)width) { found = true; break; }
      }
      int y = 26 + 16 * (row - listOffset);
      if (found) oled.drawGlyph(4 + x, y, cp);
      else oled.drawFrame(5 + x, y - 8, 6, 8);
    }
    x += width;
  }
  return row + 1;
}

static void drawWebText(const char *title) {
  oled.clearBuffer(); drawHeader(title);
  oled.drawFrame(1, 12, 126, 51);
  webRows(true);
  sendFrame();
}

// Only inline display:none is supported; no stylesheet loading or script execution.
static bool webHiddenStyle(const String &tag, unsigned pos) {
  while (pos < tag.length()) {
    while (isspace(tag[pos]) || tag[pos] == '/') ++pos;
    unsigned start = pos;
    while (tag[pos] && !isspace(tag[pos]) && tag[pos] != '=') ++pos;
    String key = tag.substring(start, pos);
    while (isspace(tag[pos])) ++pos;
    if (tag[pos] != '=') continue;
    ++pos;
    while (isspace(tag[pos])) ++pos;
    char quote = tag[pos] == '\'' || tag[pos] == '"' ? tag[pos++] : 0;
    start = pos;
    while (tag[pos] && (quote ? tag[pos] != quote : !isspace(tag[pos]))) ++pos;
    if (key == "style") {
      bool hidden = false;
      unsigned k = start;
      while (k < pos) {
        unsigned end = k;
        while (end < pos && tag[end] != ';') ++end;
        String decl = tag.substring(k, end);
        int colon = decl.indexOf(':');
        if (colon >= 0) {
          String property = decl.substring(0, colon), value = decl.substring(colon + 1);
          property.trim(); value.trim();
          if (property == "display") hidden = value == "none" || value == "none !important" || value == "none!important";
        }
        k = end + 1;
      }
      return hidden;
    }
    if (quote && tag[pos] == quote) ++pos;
  }
  return false;
}

String htmlToText(const String &html) {
  String out, tag, hidden, raw;
  if (!out.reserve(1400) || !tag.reserve(512)) return "Not enough RAM.";
  unsigned depth = 0;
  bool head = false;
  for (unsigned i = 0; i < html.length() && out.length() < 1400; ++i) {
    char c = html[i];
    if (c == '<') {
      if (html[i + 1] == '!' && html[i + 2] == '-' && html[i + 3] == '-' && !raw.length()) {
        int end = html.indexOf("-->", i + 4);
        if (end < 0) break;
        i = end + 2;
        continue;
      }
      tag = "";
      char quote = 0;
      while (++i < html.length()) {
        c = html[i];
        if (c == '>' && !quote) break;
        if (quote && c == quote) quote = 0;
        else if (!quote && (c == '\'' || c == '"')) quote = c;
        if (tag.length() < 512) tag += c;
      }
      tag.toLowerCase();
      bool closing = tag.startsWith("/");
      unsigned pos = closing ? 1 : 0;
      while (isalnum(tag[pos]) || tag[pos] == '-') ++pos;
      String name = tag.substring(closing ? 1 : 0, pos);
      if (raw.length()) {
        if (closing && name == raw) raw = "";
        continue;
      }
      if (!closing && (name == "script" || name == "style")) { raw = name; continue; }
      if (name == "head") head = !closing;
      if (name == "body") head = false;
      if (head) continue;
      bool empty = name == "br" || name == "img" || name == "input" || name == "hr" ||
                   name == "meta" || name == "link" || name == "source" || name == "area" ||
                   name == "base" || name == "embed" || name == "col" || name == "param" ||
                   name == "track" || name == "wbr";
      if (depth) {
        if (name == hidden) { if (closing) --depth; else ++depth; }
        continue;
      }
      if (!closing && webHiddenStyle(tag, pos)) {
        if (!empty && name.length()) { hidden = name; depth = 1; }
        continue;
      }
      bool heading = name.length() == 2 && name[0] == 'h' && name[1] >= '1' && name[1] <= '6';
      if (heading || name == "p" || name == "br" || name == "div" || name == "li" ||
          name == "title" || name == "section" || name == "article") {
        if (out.endsWith(" ")) out.remove(out.length() - 1);
        if (out.length() && !out.endsWith("\n")) out += '\n';
        if (name == "li" && !closing && out.length() < 1398) out += "- ";
      }
    } else if (!head && !depth && !raw.length()) {
      if (isspace((unsigned char)c)) c = ' ';
      if (c != ' ' || (out.length() && !out.endsWith(" ") && !out.endsWith("\n"))) out += c;
    }
  }
  webEntities(out);
  out.trim();
  return out;
}

// Keep only item titles, not the feed header, images or article markup.
String newsHeadlines(WiFiClient &stream, int remaining) {
  String result, title;
  if (!result.reserve(1400) || !title.reserve(512)) return "Not enough RAM for news.";
  bool item = false, capturing = false;
  char tag[24] = {};
  unsigned n = 0, bytes = 0, count = 0;
  const uint32_t started = millis();
  uint32_t last = started;
  while (remaining != 0 && bytes < 262144 && count < 8 &&
         millis() - started < 6500 && millis() - last < 1800) {
    int v = stream.read();
    if (v < 0) {
      if (!stream.connected()) break;
      delay(2);
      continue;
    }
    last = millis(); ++bytes;
    if (remaining > 0) --remaining;
    char c = (char)v;
    if (capturing) {
      if (title.length() < 512) title += c;
      else if (title.length() == 512) title += ' ';
      // Keep recognizing the closing tag even after an oversized title.
      if (title.length() > 512) {
        if (n == 0 && c == '<') tag[n++] = c;
        else if (n && n < sizeof(tag)-1) tag[n++] = c;
        if (c == '>') { tag[n] = 0; n = 0; if (!strcmp(tag, "</title>")) capturing = false; }
      } else if (c == '>' && title.endsWith("</title>")) {
        title.remove(title.length() - 8);
        title.replace("<![CDATA[", ""); title.replace("]]>", "");
        title = htmlToText(title);
        if (title.length()) {
          if (count) result += "\n\n";
          result += String(++count) + ". " + title;
        }
        capturing = false;
      }
    } else if (c == '<') {
      n = 0; tag[n++] = c;
    } else if (n) {
      if (n < sizeof(tag)-1) tag[n++] = c;
      if (c == '>') {
        tag[n] = 0; n = 0;
        if (!strcmp(tag, "<item>") || !strncmp(tag, "<item ", 6)) item = true;
        else if (!strcmp(tag, "</item>")) item = false;
        else if (item && (!strcmp(tag, "<title>") || !strncmp(tag, "<title ", 7))) {
          title = ""; capturing = true;
        }
      }
    }
  }
  if (!count) return "No headlines received.\nOK: retry  BACK: sources";
  return result;
}

void fetchPage() {
  webPicture = false;
  webImageUrl = "";
  if (ESP.getFreeHeap() < tlsFloor) {
    browserText = "Not enough RAM for web.\nClose services in Task Manager.";
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    browserText = "WiFi offline. Open WiFi and connect first.";
    errorBeep();
    return;
  }

  String url = browserAddress;
  url.trim();
  if (!url.length()) {
    browserText = "URL is empty. Press OK to enter an address.";
    return;
  }
  String urlLower = url;
  urlLower.toLowerCase();
  if (!urlLower.startsWith("http://") && !urlLower.startsWith("https://")) {
    url = "https://" + url;
  }
  urlLower = url;
  urlLower.toLowerCase();
  if (url.indexOf(' ') >= 0) {
    browserText = "Invalid URL. Example: https://example.com";
    errorBeep();
    return;
  }

  // Prefer mobile Wikipedia for article URLs, without guessing mobile hosts for other sites.
  int hostStart = url.indexOf("://") + 3;
  int hostEnd = hostStart;
  while (hostEnd < (int)url.length() && url[hostEnd] != '/' &&
         url[hostEnd] != '?' && url[hostEnd] != '#') ++hostEnd;
  String host = urlLower.substring(hostStart, hostEnd);
  bool wikipedia = host.endsWith(".wikipedia.org");
  if (!readingNews && wikipedia && url.substring(hostEnd).startsWith("/wiki/")) {
    String language = host.substring(0, host.length() - 14);
    bool languageHost = language.length() && language != "www";
    for (unsigned i = 0; i < language.length(); ++i) {
      char c = language[i];
      if (!((c >= 'a' && c <= 'z') || c == '-')) languageHost = false;
    }
    if (languageHost) {
      url = "https://" + language + ".m.wikipedia.org" + url.substring(hostEnd);
      urlLower = url;
      urlLower.toLowerCase();
    }
  }

  browserText = "Loading...";
  HTTPClient http;
  WiFiClient plain;
  WiFiClientSecure secure;
  secure.setInsecure();
  http.setTimeout(12000);
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  http.setRedirectLimit(5);
  http.setReuse(false);
  http.setUserAgent(readingNews ? "FREERTNB32/1.0 (ESP32 OLED browser)" :
      "Mozilla/5.0 (Linux; Android 13) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/131.0.0.0 Mobile Safari/537.36");
  http.useHTTP10(true);  // Avoid chunk framing on the raw response stream.

  bool started = urlLower.startsWith("https://")
      ? http.begin(secure, url)
      : http.begin(plain, url);
  if (!started) {
    browserText = "Could not start request. Check URL.";
    errorBeep();
    return;
  }

  http.addHeader("Accept", readingNews ? "application/rss+xml,application/xml,text/xml,*/*" : "text/html,text/plain,image/jpeg,application/octet-stream");
  const char *keys[] = {"Content-Type"};
  http.collectHeaders(keys, 1);
  http.addHeader("Accept-Encoding", "identity");
  drawText("WEB READER", "Loading...");
  int status = http.GET();
  if (status <= 0) {
    browserText = "Connection error: " + http.errorToString(status) +
                  "\nCheck WiFi / URL.";
    http.end();
    errorBeep();
    return;
  }

  if (status < 200 || status >= 400) {
    browserText = "HTTP status: " + String(status) +
                  "\nServer did not return a page.";
    http.end();
    errorBeep();
    return;
  }

  // Read only a small part of the response to protect ESP32 RAM.
  WiFiClient *stream = http.getStreamPtr();
  String clipPath = urlLower.substring(hostEnd);
  int suffix = clipPath.indexOf('?');
  if (suffix >= 0) clipPath.remove(suffix);
  suffix = clipPath.indexOf('#');
  if (suffix >= 0) clipPath.remove(suffix);
  if (!readingNews && clipPath.endsWith(".mjp")) {
    drawText("WEB VIDEO", "Downloading clip...");
    SPIFFS.remove(webClip);
    const int length = http.getSize();
    const size_t total = SPIFFS.totalBytes(), used = SPIFFS.usedBytes();
    if (status != 200 || length < 8 || length > 1000000 ||
        used > total || total - used < size_t(length) + 16384) {
      browserText = "Need a direct .mjp link with known size (max 1 MB) and free storage.";
      http.end();
      return;
    }
    File out = SPIFFS.open(webClip, FILE_WRITE);
    uint8_t chunk[512];
    int remaining = length;
    const uint32_t startedAt = millis();
    while (out && remaining && millis() - startedAt < 30000) {
      int available = stream->available();
      if (available <= 0) {
        if (!http.connected()) break;
        delay(2);
        continue;
      }
      int n = stream->read(chunk, min(min(remaining, available), int(sizeof(chunk))));
      if (n <= 0 || out.write(chunk, n) != size_t(n)) break;
      remaining -= n;
    }
    out.close();
    http.end();
    if (remaining == 0) startVideo(webClip);
    webVideo = bool(videoFile);
    if (!webVideo) {
      SPIFFS.remove(webClip);
      browserText = remaining ? "Video download failed." : appMessage;
    }
    return;
  }
  if (readingNews) {
    browserText = newsHeadlines(*stream, http.getSize());
    lastLoadedUrl = url;
    lastLoadedNews = true;
    http.end();
    return;
  }
  if (http.header("Content-Type").startsWith("image/jpeg")) {
    constexpr int cap = 24576;
    const int expected = http.getSize();
    int n = 0;
    uint8_t *bytes = expected <= cap ? new (std::nothrow) uint8_t[expected > 0 ? expected : cap] : nullptr;
    unsigned long since = millis();
    while (bytes && n < (expected > 0 ? expected : cap) && millis() - since < 5000) {
      if (stream->available()) {
        int byte = stream->read();
        if (byte >= 0) bytes[n++] = byte;
      } else if (!http.connected()) break;
      else delay(2);
    }
    http.end();
    webPicture = n >= 4 && (expected < 0 || expected == n) && bytes[0] == 255 && bytes[1] == 216 &&
                 bytes[n-2] == 255 && bytes[n-1] == 217 && decodeWebJPEG(bytes, n);
    delete[] bytes;
    if (webPicture) { cursorX = 64; cursorY = 32; cursorVertical = false; }
    browserText = webPicture ? "JPEG preview" : "Cannot show JPEG. Max 24 KiB, baseline only.";
    if (webPicture) { lastLoadedUrl = url; lastLoadedNews = false; }
    return;
  }
  // Search image tags independently of the text preview, including on Wikipedia.
  char imageTag[1024];
  size_t imageLen = 0;
  bool collectingImageTag = false;
  char imageQuote = 0;
  auto findPicture = [&](char c) {
    if (webImageUrl.length()) return;
    if (c == '<' && !imageQuote) { imageLen = 0; collectingImageTag = true; return; }
    if (!collectingImageTag) return;
    if (c != '>' || imageQuote) {
      if (imageLen == sizeof(imageTag) - 1) { collectingImageTag = false; imageQuote = 0; return; }
      imageTag[imageLen++] = c;
      if (imageQuote == c) imageQuote = 0;
      else if (!imageQuote && (c == '\'' || c == '"')) imageQuote = c;
      return;
    }
    collectingImageTag = false;
    imageTag[imageLen] = 0;
    if (imageLen < 4 || strncasecmp(imageTag, "img", 3) || !isspace((unsigned char)imageTag[3])) return;
    for (size_t i = 3; i < imageLen;) {
      if (isspace((unsigned char)imageTag[i])) { ++i; continue; }
      size_t key = i;
      while (i < imageLen && imageTag[i] != '=' && !isspace((unsigned char)imageTag[i])) ++i;
      size_t len = i - key;
      while (i < imageLen && isspace((unsigned char)imageTag[i])) ++i;
      if (i == imageLen || imageTag[i] != '=') continue;
      ++i;
      while (i < imageLen && isspace((unsigned char)imageTag[i])) ++i;
      char quote = imageTag[i];
      if (quote == '\'' || quote == '"') ++i; else quote = 0;
      size_t start = i;
      while (i < imageLen && (quote ? imageTag[i] != quote : !isspace((unsigned char)imageTag[i]))) ++i;
      size_t stop = i;
      if (quote && i < imageLen) ++i;
      if (!((len == 3 && !strncasecmp(imageTag + key, "src", 3)) ||
            (len == 8 && !strncasecmp(imageTag + key, "data-src", 8))) || stop - start > 512) continue;
      imageTag[stop] = 0;
      String candidate(imageTag + start);
      imageTag[stop] = quote;
      candidate.replace("&amp;", "&");
      String path = candidate;
      int suffix = path.indexOf('?');
      if (suffix >= 0) path.remove(suffix);
      path.toLowerCase();
      if (!path.endsWith(".jpg") && !path.endsWith(".jpeg")) continue;
      int originEnd = url.indexOf('/', url.indexOf("://") + 3);
      if (candidate.startsWith("//")) candidate = url.substring(0, url.indexOf(':') + 1) + candidate;
      else if (candidate.startsWith("/")) candidate = url.substring(0, originEnd < 0 ? url.length() : originEnd) + candidate;
      else if (candidate.indexOf(':') < 0) {
        String base = url;
        int query = base.indexOf('?');
        if (query >= 0) base.remove(query);
        candidate = (originEnd < 0 ? base + "/" : base.substring(0, base.lastIndexOf('/') + 1)) + candidate;
      }
      if (candidate.startsWith("http://") || candidate.startsWith("https://")) webImageUrl = candidate;
      return;
    }
  };
  String body;
  // Wikipedia's metadata can fill the entire preview before the article starts.
  const unsigned limit = 4096;
  if (!body.reserve(limit)) { http.end(); browserText = "Not enough RAM for page."; return; }
  // For Wikipedia, keep paragraphs only, not the navigation or page metadata.
  bool paragraph = false;
  unsigned bytesRead = 0;
  char tag[5] = {};
  unsigned tagLen = 0;
  bool inTag = false;
  int remaining = http.getSize();
  unsigned long startedRead = millis(), lastData = startedRead;
  while ((http.connected() || stream->available()) && remaining != 0 && (body.length() < limit || !webImageUrl.length()) &&
         millis() - startedRead < 5000 &&
         millis() - lastData < 2500) {
    while (stream->available() && remaining != 0 && (body.length() < limit || !webImageUrl.length()) && bytesRead < 524288 && millis() - startedRead < 5000) {
      if (remaining > 0) --remaining;
      int value = stream->read();
      if (value < 0) break;
      ++bytesRead;
      char c = (char)value;
      findPicture(c);
      lastData = millis();
      if (body.length() >= limit) continue;
      if (!wikipedia) body += c;
      else {
        if (c == '<') { tagLen = 0; inTag = true; }
        else if (inTag && c == '>') {
          if ((tagLen == 1 && tag[0] == 'p') ||
              (tagLen >= 2 && tag[0] == 'p' && isspace((unsigned char)tag[1]))) {
            if (!paragraph) body += "<p>";
            paragraph = true;
          } else if (tagLen == 2 && tag[0] == '/' && tag[1] == 'p') {
            paragraph = false;
          } else if (paragraph && tagLen >= 2 && tag[0] == 'b' && tag[1] == 'r') body += ' ';
          inTag = false;
        } else if (inTag) {
          if (tagLen < sizeof(tag)) tag[tagLen++] = tolower((unsigned char)c);
        } else if (paragraph) body += c;
      }
      lastData = millis();
    }
    if (bytesRead >= 524288) break;
    delay(2);
  }
  http.end();

  browserText = htmlToText(body);
  if (webImageUrl.length()) browserText = "OK: show picture\n" + browserText;
  if (!browserText.length()) {
    browserText = "No text or JPEG found\nin page preview.\nJS pages unsupported.";
    errorBeep();
    return;
  }
  lastLoadedUrl = url;
  lastLoadedNews = false;
  if (body.length() >= limit) browserText += "\n[Preview shortened]";
  okBeep();
}

void runSecurityTools() {
  if (WiFi.status() != WL_CONNECTED) {
    securityText = "Connect to your WiFi first.\nThen press OK to scan.";
    errorBeep();
    return;
  }

  securityText = "DEVICE NETWORK INFO\nIP: " + WiFi.localIP().toString() +
                 "\nGateway: " + WiFi.gatewayIP().toString() +
                 "\nRSSI: " + String(WiFi.RSSI()) + " dBm";
  int count = WiFi.scanNetworks(false, true);
  if (count < 0) {
    securityText += "\nWiFi scan failed.";
    return;
  }
  securityText += "\n\nNEARBY WIFI (read-only):";
  int shown = min(count, 4);
  for (int i = 0; i < shown; i++) {
    String name = WiFi.SSID(i);
    if (!name.length()) name = "(hidden)";
    if (name.length() > 13) name = name.substring(0, 13);
    securityText += "\n" + name + " " + String(WiFi.RSSI(i)) + "dBm CH" + String(WiFi.channel(i));
  }
  if (count == 0) securityText += "\nNo networks found.";
  securityText += "\n\nRead-only diagnostics only.";
  WiFi.scanDelete();
  okBeep();
}

// Read a bounded JSON response, not a partial weather headline.
String weatherRequest(const String &url, cJSON *&doc) {
  if (ESP.getFreeHeap() < tlsFloor) return "Low RAM. Close services.";
  WiFiClientSecure client;
  client.setInsecure(); // Public data only; server identity is not verified.
  client.setHandshakeTimeout(6);
  HTTPClient http;
  http.setConnectTimeout(4000);
  http.setTimeout(4500);
  http.useHTTP10(true);
  if (!http.begin(client, url)) return "Cannot start request.";
  http.addHeader("Accept-Encoding", "identity");
  int code = http.GET();
  String error;
  if (code != 200) {
    error = code < 0 ? "Connection error " : "HTTP ";
    error += String(code);
  } else {
    int size = http.getSize();
    if (size > 1536) error = "Response too large.";
    else {
      auto *stream = http.getStreamPtr();
      stream->setTimeout(2200);
      char body[1537];
      size_t n = stream->readBytes(body, size < 0 ? 1536 : size);
      body[n] = 0;
      if ((size >= 0 && n != size_t(size)) || (size < 0 && n == 1536) ||
          !(doc = cJSON_ParseWithOpts(body, nullptr, true)))
        error = "Invalid weather data.";
    }
  }
  http.end();
  return error;
}

void fetchWeather() {
  if (WiFi.status() != WL_CONNECTED) { weatherText = "WiFi offline."; return; }
  float lat = 50.87f, lon = 20.63f;
  String label = "Kielce";
  if (autoWeather) {
    cJSON *geo = nullptr;
    String error = weatherRequest("https://ipwho.is/?fields=success,latitude,longitude,country_code", geo);
    auto *latitude = cJSON_GetObjectItemCaseSensitive(geo, "latitude");
    auto *longitude = cJSON_GetObjectItemCaseSensitive(geo, "longitude");
    if (error.isEmpty() && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(geo, "success")) &&
        cJSON_IsNumber(latitude) && cJSON_IsNumber(longitude) &&
        fabs(latitude->valuedouble) <= 90 && fabs(longitude->valuedouble) <= 180) {
      lat = latitude->valuedouble;
      lon = longitude->valuedouble;
      auto *country = cJSON_GetObjectItemCaseSensitive(geo, "country_code");
      label = "Near IP: ";
      label += cJSON_IsString(country) ? country->valuestring : "?";
    } else label = "Kielce (IP unavailable)";
    cJSON_Delete(geo);
  }
  cJSON *forecast = nullptr;
  String url = "https://api.open-meteo.com/v1/forecast?latitude=" + String(lat, 3) +
               "&longitude=" + String(lon, 3) + "&current=temperature_2m,weather_code";
  String error = weatherRequest(url, forecast);
  if (!error.isEmpty()) { weatherText = error; return; }
  auto *current = cJSON_GetObjectItemCaseSensitive(forecast, "current");
  auto *temp = cJSON_GetObjectItemCaseSensitive(current, "temperature_2m");
  auto *code = cJSON_GetObjectItemCaseSensitive(current, "weather_code");
  if (!cJSON_IsNumber(temp) || !cJSON_IsNumber(code) ||
      !(code->valuedouble >= 0 && code->valuedouble <= 99) ||
      code->valuedouble != code->valueint) {
    cJSON_Delete(forecast);
    weatherText = "No current conditions."; return;
  }
  float temperature = temp->valuedouble;
  int w = code->valueint;
  cJSON_Delete(forecast);
  const char *conditions = w == 0 ? "Clear" : w <= 3 ? "Clouds" :
    w <= 48 ? "Fog" : w <= 57 ? "Drizzle" : w <= 67 ? "Rain" :
    w <= 77 ? "Snow" : w <= 82 ? "Rain showers" : w <= 86 ? "Snow showers" :
    w >= 95 ? "Thunderstorm" : "Unknown";
  weatherText = label + "\n" + String(temperature, 1) +
                " C  " + conditions + "\nOpen-Meteo";
}

void drawGameBase(const char *name) {
  if (gameIndex != 1 && gameIndex != 2 && gameIndex != 21) gameLevel = 1 + gameScore / (gameIndex == 0 ? 5 : 50);
  oled.clearBuffer(); drawHeader(name);
  oled.drawFrame(0, 11, 128, 52);
  oled.setFont(u8g2_font_4x6_tf);
  char hud[24]; snprintf(hud, sizeof(hud), "L%d S%d", gameLevel, gameScore);
  oled.drawBox(83, 0, 45, 10); oled.setDrawColor(0);
  oled.drawStr(84, 8, hud); oled.setDrawColor(1);
  oled.setFont(u8g2_font_5x7_tf);
}
void endGame() {
  gameRunning = false; gameEnded = true;
  if (gameScore > highScores[gameIndex]) {
    highScores[gameIndex] = gameScore;
    prefs.begin("nova", false);
    char k[8]; snprintf(k, sizeof(k), "hs%d", gameIndex);
    prefs.putInt(k, gameScore); prefs.end();
  }
  beep(500, 220);
}
void resetGame() {
  selected = 0;
  gameScore = 0; gameLives = 3; gameLevel = 1;
  gameRunning = true; gameEnded = false; gameStarted = millis();
  lastFrame = millis(); gameTimer = millis();
  playerX = 60; playerY = 48; paddleX = 52; paddleW = 24;
  ballX = 64; ballY = 32; ballDX = 1; ballDY = 1;
  flappyY = 30; flappyV = 0; obstacleX = 128; obstacleGap = random(18, 45);
  dinoY = 48; dinoV = 0; cactusX = 128;
  memoryFirst = -1; memoryMoves = 0;
  clickCount = 0; carLane = 1; roadY = 0; trafficY = -20;
  shipX = 64; shipY = 48;
  snakeLen = 4; snakeDir = 0; snakeTick = millis();
  for (int i = 0; i < snakeLen; i++) { snakeX[i] = 50 - i * 5; snakeY[i] = 32; }
  snakeFoodX = random(10, 118); snakeFoodY = random(15, 55);
  dodgeX = 64; dodgeY = 15; dodgeSpeed = 2;
  targetX = random(10, 118); targetY = random(18, 45); targetCursorX = 64;
  catchX = 64; catchY = 15;
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 10; j++) blocks[i][j] = (gameIndex == 1) ? 1 : 0;
    asteroidX[i] = random(5, 120); asteroidY[i] = random(12, 45);
    asteroidDX[i] = random(-1, 2); asteroidDY[i] = random(1, 3);
  }
  for (int i = 0; i < 5; i++) { invaderX[i] = 15 + i * 22; invaderY[i] = 18; invaderAlive[i] = 1; }
  for (int i = 0; i < 8; i++) { memoryCards[i] = i / 2; memoryShown[i] = 0; }
  for (int i = 7; i > 0; i--) { int j = random(i + 1); int t = memoryCards[i]; memoryCards[i] = memoryCards[j]; memoryCards[j] = t; }
  for (int i = 0; i < 9; i++) ttt[i] = 0;
  tttTurn = 1; tttWinner = 0;
  for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) grid2048[y][x] = 0;
  grid2048[random(4)][random(4)] = 2;
  grid2048[random(4)][random(4)] = 2;
  if (gameIndex == 25) { playerX = 20; jumpY = 55; jumpV = 0; platformCoins = 0; platformGrounded = true; }
  if (gameIndex == 18) playerX = 5;
  if (gameIndex == 19) { playerX = random(10); playerY = random(10); }
  if (gameIndex == 8) { reactionReady = false; reactionStart = millis() + random(1500, 4500); }
  if (gameIndex == 9) { gameTimer = millis() + 10000; }
}

void drawGameOver() {
  oled.clearBuffer(); drawHeader("GAME OVER");
  oled.setFont(u8g2_font_helvB14_tf);
  char b[20]; snprintf(b, sizeof(b), "SCORE %d", gameScore);
  oled.drawStr(17, 34, b);
  oled.setFont(u8g2_font_5x7_tf);
  oled.drawStr(8, 49, "OK: PLAY AGAIN");
  oled.drawStr(8, 59, "BACK: GAME LIST");
  sendFrame();
}

void drawPong() {
  drawGameBase("PONG");
  oled.drawBox(paddleX, 55, 24, 3);
  oled.drawDisc(ballX, ballY, 2);
  oled.setFont(u8g2_font_4x6_tf);
  char s[20]; snprintf(s, sizeof(s), "%d", gameScore); oled.drawStr(4, 9, s);
  sendFrame();
}
void updatePong() {
  if (key.l) paddleX -= 2; if (key.r) paddleX += 2;
  paddleX = constrain(paddleX, 2, 102);
  ballX += ballDX; ballY += ballDY;
  if (ballX < 3 || ballX > 124) ballDX = -ballDX;
  if (ballY < 13) ballDY = 1;
  if (ballDY > 0 && ballY >= 52 && ballX >= paddleX && ballX <= paddleX + 24) { ballDY = -1; gameScore++; beep(2000, 15); }
  if (ballY > 62) endGame();
  drawPong();
}
void drawBreakout() {
  drawGameBase("BREAKOUT");
  for (int y = 0; y < 4; y++) for (int x = 0; x < 10; x++) if (blocks[y][x]) oled.drawBox(3 + x * 12, 14 + y * 6, 10, 4);
  oled.drawBox(paddleX, 57, 25, 3); oled.drawDisc(ballX, ballY, 2);
  sendFrame();
}
void updateBreakout() {
  if (key.l) paddleX -= 2; if (key.r) paddleX += 2;
  paddleX = constrain(paddleX, 1, 102);
  ballX += ballDX; ballY += ballDY;
  if (ballX < 2 || ballX > 125) ballDX = -ballDX;
  if (ballY < 12) ballDY = 1;
  int bx = (ballX - 3) / 12, by = (ballY - 14) / 6;
  if (bx >= 0 && bx < 10 && by >= 0 && by < 4 && blocks[by][bx]) {
    blocks[by][bx] = 0; ballDY = -ballDY; gameScore += 10;
  }
  if (ballY > 54 && ballX >= paddleX && ballX <= paddleX + 25) ballDY = -1;
  if (ballY > 63) endGame();
  bool any = false; for (int y = 0; y < 4; y++) for (int x = 0; x < 10; x++) if (blocks[y][x]) any = true;
  if (!any) { gameLevel++; for (int y = 0; y < 4; y++) for (int x = 0; x < 10; x++) blocks[y][x] = 1; ballDX = ballDX > 0 ? 2 : -2; }
  drawBreakout();
}
void drawInvaders() {
  drawGameBase("SPACE INVADERS");
  oled.drawTriangle(playerX, 57, playerX - 5, 62, playerX + 5, 62);
  for (int i = 0; i < 5; i++) if (invaderAlive[i]) oled.drawFrame(invaderX[i], invaderY[i], 9, 6);
  oled.drawVLine(playerX, 45, 8);
  sendFrame();
}
void updateInvaders() {
  if (key.l) playerX -= 2; if (key.r) playerX += 2; playerX = constrain(playerX, 5, 123);
  if (millis() - gameTimer > 450) {
    gameTimer = millis();
    for (int i = 0; i < 5; i++) if (invaderAlive[i]) {
      invaderX[i] += (gameScore / 30 + 1);
      if (invaderX[i] > 116) { invaderX[i] = 4; invaderY[i] += 5; }
      if (invaderY[i] > 48) endGame();
    }
  }
  if (justO()) {
    for (int i = 0; i < 5; i++) if (invaderAlive[i] && abs(invaderX[i] - playerX) < 9) {
      invaderAlive[i] = 0; gameScore += 10; beep(2100, 20); break;
    }
  }
  bool alive = false; for (int i = 0; i < 5; i++) if (invaderAlive[i]) alive = true;
  if (!alive) { gameLevel++; for (int i = 0; i < 5; i++) { invaderAlive[i] = 1; invaderX[i] = 10 + i * 22; invaderY[i] = 15; } }
  drawInvaders();
}
void drawFlappy() {
  drawGameBase("FLAPPY BIRD");
  oled.drawDisc(25, flappyY, 3);
  oled.drawBox(obstacleX, 12, 8, max(0, obstacleGap - 12));
  oled.drawBox(obstacleX, obstacleGap + 15, 8, 49 - obstacleGap);
  sendFrame();
}
void updateFlappy() {
  if (justO()) flappyV = -4;
  flappyV++; flappyY += flappyV; obstacleX -= 2;
  if (obstacleX < -8) { obstacleX = 128; obstacleGap = random(22, 43); gameScore++; }
  if (flappyY < 13 || flappyY > 60 || (obstacleX < 29 && obstacleX > 17 && (flappyY < obstacleGap - 2 || flappyY > obstacleGap + 17))) endGame();
  drawFlappy();
}
void drawDino() {
  drawGameBase("DINO RUN");
  oled.drawBox(12, dinoY, 8, 10); oled.drawBox(17, dinoY + 6, 5, 4);
  oled.drawBox(cactusX, 48, 5, 14); oled.drawHLine(2, 59, 124);
  sendFrame();
}
void updateDino() {
  if (justO() && dinoY >= 48) dinoV = -6;
  dinoV++; dinoY += dinoV; if (dinoY > 48) { dinoY = 48; dinoV = 0; }
  cactusX -= 2; if (cactusX < -5) { cactusX = 128; gameScore++; }
  if (cactusX < 22 && cactusX > 8 && dinoY > 40) endGame();
  drawDino();
}
void drawMemory() {
  drawGameBase("MEMORY");
  for (int i = 0; i < 8; i++) {
    int x = 5 + (i % 4) * 31, y = 17 + (i / 4) * 20;
    oled.drawRFrame(x, y, 26, 16, 2);
    if (i == selected) oled.drawHLine(x+2, y+13, 22);
    if (memoryShown[i]) { char c[2] = {(char)('A' + memoryCards[i]), 0}; oled.drawStr(x + 10, y + 11, c); }
    else oled.drawStr(x + 10, y + 11, "?");
  }
  oled.setFont(u8g2_font_4x6_tf); char b[20]; snprintf(b, sizeof(b), "MOVES %d", memoryMoves); oled.drawStr(3, 62, b);
  sendFrame();
}
void updateMemory() {
  if (justL()) selected = (selected + 7) % 8;
  if (justR()) selected = (selected + 1) % 8;
  if (justO() && !memoryShown[selected]) {
    memoryShown[selected] = 1; memoryMoves++;
    if (memoryFirst < 0) memoryFirst = selected;
    else {
      int first = memoryFirst, second = selected;
      if (memoryCards[first] == memoryCards[second]) { gameScore += 10; memoryFirst = -1; }
      else { drawMemory(); delay(450); memoryShown[first] = 0; memoryShown[second] = 0; memoryFirst = -1; }
    }
  }
  bool all = true; for (int i = 0; i < 8; i++) if (!memoryShown[i]) all = false;
  if (all) endGame();
  drawMemory();
}
void drawTTT() {
  drawGameBase("TIC TAC TOE");
  for (int i = 1; i < 3; i++) { oled.drawVLine(24 + i * 26, 16, 42); oled.drawHLine(28, 12 + i * 15, 72); }
  for (int i = 0; i < 9; i++) {
    int x = 31 + (i % 3) * 26, y = 24 + (i / 3) * 15;
    if (ttt[i] == 1) oled.drawStr(x, y, "X");
    if (ttt[i] == 2) oled.drawCircle(x, y - 3, 4);
    if (i == selected) oled.drawFrame(x - 7, y - 10, 15, 14);
  }
  sendFrame();
}
int checkTTT() {
  int lines[8][3] = {{0,1,2},{3,4,5},{6,7,8},{0,3,6},{1,4,7},{2,5,8},{0,4,8},{2,4,6}};
  for (int i = 0; i < 8; i++) if (ttt[lines[i][0]] && ttt[lines[i][0]] == ttt[lines[i][1]] && ttt[lines[i][1]] == ttt[lines[i][2]]) return ttt[lines[i][0]];
  return 0;
}
void updateTTT() {
  if (justL()) selected = (selected + 8) % 9;
  if (justR()) selected = (selected + 1) % 9;
  if (justO() && !ttt[selected] && !tttWinner) {
    ttt[selected] = 1; tttWinner = checkTTT();
    if (!tttWinner) {
      int empty[9], n = 0; for (int i = 0; i < 9; i++) if (!ttt[i]) empty[n++] = i;
      if (n) ttt[empty[random(n)]] = 2;
      tttWinner = checkTTT();
    }
    if (tttWinner == 1) { gameScore += 20; endGame(); }
    else if (tttWinner == 2) endGame();
    else { bool full = true; for (int i = 0; i < 9; i++) if (!ttt[i]) full = false; if (full) endGame(); }
  }
  drawTTT();
}
void add2048() {
  int empty[16], n = 0;
  for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) if (!grid2048[y][x]) empty[n++] = y * 4 + x;
  if (n) { int p = empty[random(n)]; grid2048[p / 4][p % 4] = random(10) == 0 ? 4 : 2; }
}
void move2048(int dir) {
  bool changed = false;
  for (int line = 0; line < 4; line++) {
    int a[4], n = 0;
    for (int j = 0; j < 4; j++) {
      int x = dir == 0 ? j : dir == 1 ? 3 - j : line;
      int y = dir == 2 ? j : dir == 3 ? 3 - j : line;
      int v = grid2048[y][x];
      if (dir < 2) v = grid2048[line][x];
      else v = grid2048[y][line];
      if (v) a[n++] = v;
    }
    for (int j = 0; j < n - 1; j++) if (a[j] == a[j + 1]) { a[j] *= 2; gameScore += a[j]; for (int k = j + 1; k < n - 1; k++) a[k] = a[k + 1]; n--; }
    for (int j = 0; j < 4; j++) {
      int x = dir == 0 ? j : dir == 1 ? 3 - j : line;
      int y = dir == 2 ? j : dir == 3 ? 3 - j : line;
      int v = j < n ? a[j] : 0;
      if (dir < 2) { if (grid2048[line][x] != v) changed = true; grid2048[line][x] = v; }
      else { if (grid2048[y][line] != v) changed = true; grid2048[y][line] = v; }
    }
  }
  if (changed) add2048();
}
void draw2048() {
  drawGameBase("2048");
  for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) {
    int px = 4 + x * 30, py = 14 + y * 11;
    oled.drawFrame(px, py, 27, 9);
    if (grid2048[y][x]) { char b[6]; snprintf(b, sizeof(b), "%d", grid2048[y][x]); oled.setFont(u8g2_font_4x6_tf); oled.drawStr(px + 7, py + 7, b); }
  }
  sendFrame();
}
void update2048() {
  if (justL()) move2048(0); if (justR()) move2048(1);
  if (justO()) move2048(2); if (justB()) move2048(3);
  draw2048();
}
void drawReaction() {
  drawGameBase("REACTION");
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(18, 34, reactionReady ? "PRESS NOW!" : "WAIT...");
  sendFrame();
}
void updateReaction() {
  if (!reactionReady && millis() >= reactionStart) { reactionReady = true; reactionStart = millis(); beep(1800, 50); }
  if (justO()) {
    if (!reactionReady) { gameScore = 0; endGame(); }
    else { gameScore = 10000 / max(1UL, millis() - reactionStart); endGame(); }
  }
  drawReaction();
}
void drawClicker() {
  drawGameBase("CLICKER");
  oled.setFont(u8g2_font_helvB14_tf);
  char b[20]; snprintf(b, sizeof(b), "%d", clickCount); oled.drawStr(48, 38, b);
  oled.setFont(u8g2_font_5x7_tf); oled.drawStr(25, 52, "PRESS OK!");
  sendFrame();
}
void updateClicker() {
  if (justO()) { clickCount++; gameScore = clickCount; }
  if (millis() >= gameTimer) { gameScore = clickCount; if (clickCount > clickBest) { clickBest = clickCount; prefs.begin("nova", false); prefs.putInt("clickbest", clickBest); prefs.end(); } endGame(); }
  drawClicker();
}
void drawRacer() {
  drawGameBase("CAR RACING");
  oled.drawVLine(43, 12, 50); oled.drawVLine(85, 12, 50);
  oled.drawBox(49 + carLane * 18, 49, 9, 11);
  oled.drawBox(49 + trafficLane * 18, trafficY, 9, 11);
  sendFrame();
}
void updateRacer() {
  if (justL()) carLane = max(0, carLane - 1);
  if (justR()) carLane = min(2, carLane + 1);
  trafficY += 2 + gameLevel;
  if (trafficY > 63) { trafficY = 12; trafficLane = random(3); gameScore++; }
  if (trafficY > 42 && trafficY < 61 && trafficLane == carLane) endGame();
  drawRacer();
}
void drawAsteroids() {
  drawGameBase("ASTEROIDS");
  oled.drawTriangle(shipX, shipY - 5, shipX - 5, shipY + 5, shipX + 5, shipY + 5);
  for (int i = 0; i < 4; i++) oled.drawCircle(asteroidX[i], asteroidY[i], 4);
  sendFrame();
}
void updateAsteroids() {
  if (key.l) shipX -= 2; if (key.r) shipX += 2; shipX = constrain(shipX, 6, 122);
  if (justO()) {
    for (int i = 0; i < 4; i++) if (asteroidY[i] < shipY && abs(asteroidX[i] - shipX) < 8) { asteroidY[i] = 70; gameScore += 5; }
  }
  for (int i = 0; i < 4; i++) {
    asteroidX[i] += asteroidDX[i]; asteroidY[i] += asteroidDY[i];
    if (asteroidX[i] < 4 || asteroidX[i] > 124) asteroidDX[i] = -asteroidDX[i];
    if (asteroidY[i] > 63) { asteroidY[i] = 12; asteroidX[i] = random(5, 123); }
    if (abs(asteroidX[i] - shipX) < 7 && abs(asteroidY[i] - shipY) < 7) endGame();
  }
  drawAsteroids();
}


void drawSnake() {
  drawGameBase("SNAKE");
  for (int i = 0; i < snakeLen; i++) oled.drawBox(snakeX[i], snakeY[i], 4, 4);
  oled.drawDisc(snakeFoodX, snakeFoodY, 2);
  oled.setFont(u8g2_font_4x6_tf);
  char b[16]; snprintf(b, sizeof(b), "SCORE %d", gameScore); oled.drawStr(2, 9, b);
  sendFrame();
}
void updateSnake() {
  if (justL()) snakeDir = (snakeDir + 3) % 4;
  if (justR()) snakeDir = (snakeDir + 1) % 4;
  if (millis() - snakeTick > (key.o ? 100 : 220)) {
    snakeTick = millis();
    for (int i = snakeLen - 1; i > 0; i--) { snakeX[i] = snakeX[i-1]; snakeY[i] = snakeY[i-1]; }
    if (snakeDir == 0) snakeX[0] += 5;
    if (snakeDir == 1) snakeY[0] += 5;
    if (snakeDir == 2) snakeX[0] -= 5;
    if (snakeDir == 3) snakeY[0] -= 5;
    if (snakeX[0] < 2 || snakeX[0] > 122 || snakeY[0] < 13 || snakeY[0] > 58) endGame();
    for (int i = 1; i < snakeLen; i++) if (snakeX[0] == snakeX[i] && snakeY[0] == snakeY[i]) endGame();
    if (abs(snakeX[0] - snakeFoodX) < 6 && abs(snakeY[0] - snakeFoodY) < 6) {
      if (snakeLen < 39) { snakeX[snakeLen] = snakeX[snakeLen-1]; snakeY[snakeLen] = snakeY[snakeLen-1]; snakeLen++; }
      gameScore += 10; snakeFoodX = random(8, 118); snakeFoodY = random(15, 55);
    }
  }
  drawSnake();
}
void drawDodge() {
  drawGameBase("DODGE"); oled.drawBox(dodgeX, 54, 9, 7); oled.drawDisc(targetX, dodgeY, 4); sendFrame();
}
void updateDodge() {
  if (key.l) dodgeX -= 2; if (key.r) dodgeX += 2;
  dodgeX = constrain(dodgeX, 4, 115); dodgeY += dodgeSpeed;
  if (dodgeY > 62) { dodgeY = 14; targetX = random(5, 123); gameScore++; if (gameScore % 5 == 0) dodgeSpeed++; }
  if (dodgeY > 49 && abs(targetX - dodgeX) < 10) endGame();
  drawDodge();
}
void drawTarget() {
  drawGameBase("TARGET"); oled.drawVLine(targetCursorX, 14, 46); oled.drawCircle(targetX, targetY, 7); oled.drawDisc(targetX, targetY, 2);
  oled.setFont(u8g2_font_4x6_tf); char b[16]; snprintf(b, sizeof(b), "HITS %d", gameScore); oled.drawStr(2, 9, b); sendFrame();
}
void updateTarget() {
  if (key.l) targetCursorX -= 2; if (key.r) targetCursorX += 2;
  targetCursorX = constrain(targetCursorX, 4, 124);
  if (justO()) { if (abs(targetCursorX - targetX) < 9) { gameScore++; targetX = random(8, 120); targetY = random(20, 52); beep(2200, 30); } else errorBeep(); }
  drawTarget();
}
void drawCatch() {
  drawGameBase("CATCH"); oled.drawBox(catchX, 55, 16, 4); oled.drawDisc(targetX, catchY, 3); sendFrame();
}
void updateCatch() {
  if (key.l) catchX -= 2; if (key.r) catchX += 2;
  catchX = constrain(catchX, 2, 110); catchY += 2;
  if (catchY > 53) {
    if (targetX >= catchX - 2 && targetX <= catchX + 18) { gameScore += 10; beep(1900, 25); } else gameLives--;
    catchY = 14; targetX = random(5, 122); if (gameLives <= 0) endGame();
  }
  drawCatch();
}

void updateGame() {
  if (!gameRunning) { drawGameOver(); if (justO()) resetGame(); return; }
  if (millis() - lastFrame < 45 && !(justL() || justR() || justO() || justB())) return;
  lastFrame = millis();
  switch (gameIndex) {
    case 0: updatePong(); break;
    case 1: updateBreakout(); break;
    case 2: updateInvaders(); break;
    case 3: updateFlappy(); break;
    case 4: updateDino(); break;
    case 5: updateMemory(); break;
    case 6: updateTTT(); break;
    case 7: update2048(); break;
    case 8: updateReaction(); break;
    case 9: updateClicker(); break;
    case 10: updateRacer(); break;
    case 11: updateAsteroids(); break;
    case 12: updateSnake(); break;
    case 13: updateDodge(); break;
    case 14: updateTarget(); break;
    case 15: updateCatch(); break;
    case 16: {
      long delta = (long)(millis() - gameStarted) - 5000;
      if (justO()) { gameScore = max(0L, 1000L - labs(delta)); endGame(); }
      drawText("STOPWATCH", "Count to 5 seconds.\nPress OK at five!\nCloser means more points.");
      break;
    }
    case 17:
      if (justL()) selected = 0;
      if (justR()) selected = 1;
      if (justO()) { if (random(2) == selected) { ++gameScore; okBeep(); } else endGame(); }
      drawText("COIN TOSS", String("Guess: ") + (selected ? "TAILS" : "HEADS") + "\nL/R: choose   OK: toss\nStreak: " + String(gameScore));
      break;
    case 18:
      if (justL()) selected = 0;
      if (justR()) selected = 1;
      if (justO()) {
        int next = random(1, 10);
        if (next == playerX) break;
        if ((next > playerX) == (selected == 1)) ++gameScore;
        else endGame();
        playerX = next;
      }
      drawText("HIGHER LOWER", String("Card: ") + playerX + "  Score: " + gameScore +
               "\nL: lower  R: higher\nOK bets: " + (selected ? "higher" : "lower"));
      break;
    case 19:
      if (justL()) selected = (selected + 18) % 19;
      if (justR()) selected = (selected + 1) % 19;
      if (millis() - gameStarted >= 30000) endGame();
      else if (justO()) {
        if (selected == playerX + playerY) { ++gameScore; playerX = random(10); playerY = random(10); }
        else errorBeep();
      }
      drawText("MATH SPRINT", String(playerX) + " + " + playerY + " = " + selected +
               "\nL/R: answer  OK: check\nScore: " + gameScore + "  Time: " +
               (30 - min(30UL, (millis() - gameStarted) / 1000)));
      break;
    case 20:
      if (gameScore == 0 && gameLives == 3 && selected == 0) { playerX = random(1, 10); selected = 5; playerY = 0; }
      if (justL()) selected = max(1, selected - 1);
      if (justR()) selected = min(9, selected + 1);
      if (justO()) {
        if (selected == playerX) { gameScore += 10; playerX = random(1, 10); playerY = 0; gameLives = 3; }
        else { playerY = selected < playerX ? 1 : -1; if (--gameLives == 0) endGame(); }
      }
      drawText("NUMBER HUNT", String("Guess 1-9: ") + selected + "\n" + (playerY > 0 ? "Try higher" : playerY < 0 ? "Try lower" : "OK: guess") + "\nLives: " + gameLives + "  Score: " + gameScore + "\nLevel: " + (1 + gameScore / 30));
      break;
    case 22: {
      const char *moves[] = {"Rock", "Paper", "Scissors"};
      if (justL()) selected = (selected + 2) % 3;
      if (justR()) selected = (selected + 1) % 3;
      if (justO()) {
        playerX = random(3);
        int result = (selected + 3 - playerX) % 3;
        if (result == 1) ++gameScore;
        if (result == 2 && --gameLives == 0) endGame();
      }
      drawText("ROCK PAPER SCISSORS", String("Pick: ") + moves[selected] + "\nCPU: " + (playerX < 3 ? moves[playerX] : "-") + "\nWins: " + gameScore + " Lives: " + gameLives);
      break;
    }
    case 23:
      if (justL()) selected = 0;
      if (justR()) selected = 1;
      if (justO()) {
        if (random(2) == selected) ++gameScore; else endGame();
      }
      drawText("EVEN OR ODD", String(selected ? "Odd" : "Even") + "\nL/R: choose  OK: roll\nStreak: " + gameScore);
      break;
    case 25: {
      // World coordinates: gaps in the floor, one-way brick platforms and a flag.
      static const int floor[][2] = {{0,100},{130,233},{269,368},{403,520}};
      static const int bricks[][3] = {{46,80,40},{153,193,38},{287,327,39},{421,459,38}};
      if (key.l) playerX = max(2, playerX - 3);
      if (key.r) playerX = min(509, playerX + 3);
      if (justO() && platformGrounded) jumpV = -8;
      int previousY = jumpY;
      jumpY += jumpV;
      platformGrounded = false;
      if (jumpV >= 0) {
        auto land = [&](int left, int right, int top) {
          if (playerX + 6 > left && playerX < right && previousY <= top && jumpY >= top) {
            jumpY = top;
            platformGrounded = true;
          }
        };
        for (auto &brick : bricks) land(brick[0], brick[1], brick[2]);
        for (auto &ground : floor) land(ground[0], ground[1], 55);
      }
      jumpV = platformGrounded ? 0 : min(8, jumpV + 1);
      for (unsigned i = 0; i < 4; ++i) {
        int x = bricks[i][0] + 16, y = bricks[i][2] - 7;
        if (!(platformCoins & (1 << i)) && abs(playerX + 3 - x) <= 5 && abs(jumpY - 4 - y) <= 5) {
          platformCoins |= 1 << i;
          gameScore += 10;
        }
      }
      if (jumpY >= 63) { endGame(); break; }
      if (playerX >= 495 && platformGrounded) { gameScore += 50; endGame(); break; }
      int camera = constrain(playerX - 42, 0, 394);
      drawGameBase("COIN KINGDOM");
      auto strip = [&](int left, int right, int y, int height) {
        int l = max(1, left - camera), r = min(127, right - camera);
        if (r > l) oled.drawBox(l, y, r - l, height);
      };
      for (auto &ground : floor) strip(ground[0], ground[1], 55, 5);
      for (unsigned i = 0; i < 4; ++i) {
        const auto &brick = bricks[i];
        strip(brick[0], brick[1], brick[2], 3);
        int x = brick[0] + 16 - camera;
        if (!(platformCoins & (1 << i)) && x > 3 && x < 124) oled.drawCircle(x, brick[2] - 7, 2);
      }
      int flag = 499 - camera;
      if (flag > 1 && flag < 117) {
        oled.drawVLine(flag, 28, 27);
        oled.drawTriangle(flag, 28, flag + 10, 32, flag, 36);
      }
      int x = playerX - camera;
      oled.drawBox(x + 1, jumpY - 8, 5, 2);
      oled.drawBox(x, jumpY - 5, 6, 3);
      oled.drawVLine(x + 1, jumpY - 2, 2);
      oled.drawVLine(x + 4, jumpY - 2, 2);
      sendFrame(); break;
    }
    case 24: {
      unsigned sec = (millis() - gameStarted) / 1000;
      if (sec >= 5) endGame();
      else if (justL() || justR()) {
        if ((justR() && selected) || (justL() && !selected)) { ++gameScore; selected ^= 1; }
      }
      drawText("QUICK TAP", String(selected ? "Press RIGHT" : "Press LEFT") + "\nAlternate for 5 seconds!\nScore: " + gameScore);
      break;
    }
    case 21:
      if (justL()) carLane = max(0, carLane - 1);
      if (justR()) carLane = min(2, carLane + 1);
      gameLevel = 1 + gameScore / 5;
      trafficY += min(8, 1 + gameLevel);
      if (trafficY >= 48 && trafficY <= 60 && trafficLane == carLane) endGame();
      if (trafficY > 62) { trafficY = 12; trafficLane = random(3); ++gameScore; }
      drawGameBase("LANE SURVIVAL");
      oled.drawVLine(43,12,49); oled.drawVLine(85,12,49);
      oled.drawBox(15 + 42 * carLane,52,12,8);
      if (trafficY >= 12) oled.drawFrame(15 + 42 * trafficLane,trafficY,12,6);
      sendFrame(); break;
  }
}

void enterMenuItem() {
  switch (menuIndex) {
    case 0: page = BROWSER_PAGE; break;
    case 1: page = NOTES; break;
    case 2: page = CLOCK_PAGE; break;
    case 3: page = BLUETOOTH_PAGE; break;
    case 4: page = WEATHER_PAGE; break;
    case 5: page = WIFI_PAGE; break;
    case 6: page = NETWORK_PAGE; break;
    case 7: page = SECURITY_PAGE; break;
    case 8: page = GAMES_PAGE; break;
    case 9: page = APPS_PAGE; break;
    case 10: page = FILES_PAGE; break;
    case 11: page = SETTINGS_PAGE; break;
    case 12: page = HELP_PAGE; break;
    case 13: page = PERF_PAGE; break;
  }
  listOffset = 0;
}
static constexpr size_t REKM_MAX = 1000000;
static const char *REKM_PATH = "/quiz.rekm";
static int fileRow = 0; // Row zero keeps the Wi-Fi transfer controls.
static bool mediaPhoto(const String &name) {
  return name.endsWith(".jpg") || name.endsWith(".jpeg");
}
static constexpr size_t PHOTO_MAX = 24 * 1024;
static bool openPhoto(const String &name) {
  File f = SPIFFS.open("/" + name, FILE_READ);
  if (!f || f.size() < 4 || f.size() > PHOTO_MAX) return false;
  size_t n = f.size();
  uint8_t *bytes = new (std::nothrow) uint8_t[n];
  if (!bytes) return false;
  bool ok = f.read(bytes, n) == n && bytes[0] == 255 && bytes[1] == 216 &&
            bytes[n-2] == 255 && bytes[n-1] == 217 && decodeWebJPEG(bytes, n);
  delete[] bytes;
  return ok;
}
static bool photoOK;

static String selectedFile(int &count) {
  count = 0;
  String name;
  File root = SPIFFS.open("/");
  if (root) {
    for (File f = root.openNextFile(); f; f = root.openNextFile()) {
      String label = f.name();
      if (label.startsWith("/")) label.remove(0, 1);
      if (++count == fileRow) name = label;
    }
  }
  if (fileRow > count) fileRow = 0;
  return name;
}
static size_t quizOffset;
static int quizChoice, quizAnswer;
static bool quizReady, quizScored;
static String quizPrompt;

// Read one bounded printable ASCII line. No code is executed from the file.
static bool rekmLine(File &f, String &line, size_t limit) {
  line = "";
  while (f.available()) {
    int c = f.read();
    if (c == '\n') return line.length() != 0;
    if (c < 32 || c > 126 || line.length() >= limit || !line.concat(char(c))) return false;
  }
  return false;
}
static void quizNext() {
  quizReady = quizScored = false;
  File f = SPIFFS.open(REKM_PATH, FILE_READ);
  String line, a, b, answer;
  if (!f) { appMessage = "Install quiz.rekm\nvia Bluetooth.\nSee README."; return; }
  if (f.size() > REKM_MAX || !rekmLine(f, line, 8) || line != "REKM1" ||
      (quizOffset && !f.seek(quizOffset))) {
    appMessage = "Invalid REKM1 file"; return;
  }
  if (!f.available()) { quizOffset = 0; appMessage = "Quiz finished\nOK: start again"; return; }
  if (!rekmLine(f, line, 20) || !rekmLine(f, a, 16) || !rekmLine(f, b, 16) ||
      !rekmLine(f, answer, 1) || (answer != "1" && answer != "2")) {
    appMessage = "Invalid quiz question"; return;
  }
  quizOffset = f.position();
  quizPrompt = line + "\n1: " + a + "\n2: " + b;
  quizAnswer = answer[0] - '1';
  quizChoice = 0;
  quizReady = true;
}
static void quizUpdateText() {
  if (!quizReady) return;
  appMessage = quizPrompt + (quizScored ? (quizChoice == quizAnswer ? "\nCorrect! OK: next" : "\nWrong. OK: next") :
      (quizChoice ? "\nPick 2 / OK" : "\nPick 1 / OK"));
}

void enterApp() {
  listOffset = 0;
  appMessage = "";
  switch (appIndex) {
    case 0: appMessage = "WORD\n\nA small text editor.\nUse Notes to write and save.\n"; break;
    case 1: break;
    case 2: appMessage = "CALENDAR\n" + calendarText + "\nPress OK to edit event."; break;
    case 3: appMessage = "MUSIC MAKER\nUse LEFT/RIGHT to choose\nnotes. OK plays a tone."; break;
    case 4: {
      const char *jokes[] = {"Why did the byte cross?\nTo get to the other site.", "There are 10 types:\nthose who know binary.", "ESP32 walked into a bar.\nIt connected automatically."};
      appMessage = jokes[random(3)]; break;
    }
    case 5: appMessage = "OLED VIDEO\nUpload clip.mjp via Files.\nOK: play  BACK: exit"; break;
    case 14: appMessage = String("CPU: ") + ESP.getCpuFreqMHz() + " MHz\nFlash: " + ESP.getFlashChipSize() / 1024 + " KiB\nFree RAM: " + ESP.getFreeHeap() / 1024 + " KiB"; break;
    case 15: appMessage = String("Used: ") + SPIFFS.usedBytes() / 1024 + " KiB\nTotal: " + SPIFFS.totalBytes() / 1024 + " KiB"; break;
    case 16: appMessage = WiFi.status() == WL_CONNECTED ? String("IP: ") + WiFi.localIP().toString() + "\nGateway: " + WiFi.gatewayIP().toString() + "\nDNS: " + WiFi.dnsIP().toString() : String("WiFi offline"); break;
    case 17: appMessage = "YouTube not supported.\nFor local videos, open Files on your phone. Convert, upload, then open Player."; break;
    case 6: appMessage = "WELCOME TO FREERTNB32\nLEFT/RIGHT: move\nOK: select\nBACK: return/save"; break;
  }
  page = APP_PAGE;
}

void stopOptionalServices() {
  if (fileServerStarted) { stopFiles(); }
  if (bluetoothStarted) {
    SerialBT.end(); bluetoothStarted = false; btStatus = "Bluetooth is off";
  }
}
void drawTaskManager() {
  oled.clearBuffer(); drawHeader("TASKS OK:STOP");
  const uint32_t free = ESP.getFreeHeap(), total = ESP.getHeapSize();
  const uint32_t used = total > free ? total - free : 0;
  oled.drawStr(4, 22, (String("Free RAM: ") + free / 1024 + " KiB").c_str());
  oled.drawFrame(4, 25, 120, 8);
  oled.drawBox(5, 26, total ? 118 * used / total : 0, 6);
  oled.drawHLine(0, 44, 128);
  oled.drawStr(12, 42, "SERVICE        STATE");
  oled.drawStr(2, taskRow ? 62 : 52, ">");
  oled.drawStr(12, 52, bluetoothStarted ? "Bluetooth      RUN" : "Bluetooth      OFF");
  oled.drawStr(12, 62, fileServerStarted ? "File server    RUN" : "File server    OFF");
  sendFrame();
}
void drawDeadScreen() {
  oled.clearBuffer();
  oled.drawBox(0, 0, 128, 64);
  oled.setDrawColor(0);
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(3, 12, "WHITE SCREEN OF DEATH");
  oled.drawStr(3, 27, "CRITICAL LOW MEMORY");
  oled.drawStr(3, 41, "Blue light is off.");
  oled.drawStr(3, 56, "OK: restart ESP32");
  oled.setDrawColor(1);
  sendFrame();
}

static constexpr uint32_t homeDoubleClickMs = 450;
static uint32_t homeTap = 0;
static bool homeTapPending = false;

// Explicit declaration prevents .ino preprocessing from placing it before Page.
static bool cycleStep(bool held, bool edge, Page current, uint32_t now,
                      uint32_t &last, uint32_t &interval, Page &origin);

// Repeat only on selection screens, never during games or app actions.
static bool cycleStep(bool held, bool edge, Page current, uint32_t now,
                      uint32_t &last, uint32_t &interval, Page &origin) {
  if (edge) {
    origin = current;
    last = now;
    interval = 400;
    return true;
  }
  if (!held) interval = 0;
  if (!held || !interval || current != origin || now - last < interval) return false;
  last = now;
  interval = 140;
  return true;
}

bool handleNavigation() {
  static uint32_t leftAt = 0, rightAt = 0, leftWait = 0, rightWait = 0;
  static Page leftPage = HOME, rightPage = HOME;
  static uint32_t okDownAt = 0;
  static bool okArmed = false, secondTap = false;
  const uint32_t now = millis();
  const bool cycle = page == HOME || page == MENU_PAGE || page == APPS_PAGE || page == GAMES_PAGE;
  const bool leftStep = cycleStep(key.l && cycle, justL() && cycle, page, now, leftAt, leftWait, leftPage);
  const bool rightStep = cycleStep(key.r && cycle, justR() && cycle, page, now, rightAt, rightWait, rightPage);
  if (page == HOME) {
    if (leftStep) menuIndex = (menuIndex + MENU_COUNT - 1) % MENU_COUNT;
    if (rightStep) menuIndex = (menuIndex + 1) % MENU_COUNT;
    if (key.l || key.r || key.b) {
      homeTapPending = okArmed = false;
    } else if (justO()) {
      secondTap = homeTapPending && now - homeTap <= homeDoubleClickMs;
      homeTapPending = false;
      okDownAt = now;
      okArmed = true;
    } else if (okArmed && key.o && now - okDownAt >= 700) {
      okArmed = false;
      page = GAMES_PAGE;
    } else if (okArmed && !key.o) {
      okArmed = false;
      if (secondTap) page = APPS_PAGE;
      else { homeTap = now; homeTapPending = true; }
    } else if (homeTapPending && !key.o && now - homeTap >= homeDoubleClickMs) {
      homeTapPending = false;
      enterMenuItem();
    }
  } else if (page == PERF_PAGE) {
    const uint8_t count = sizeof(benchModes) / sizeof(benchModes[0]);
    if (justL()) benchMode = (benchMode + count - 1) % count;
    if (justR()) benchMode = (benchMode + 1) % count;
    if (justO()) {
      benchAt = millis(); benchFirst = sentFrames;
      benchLastFrame = benchAt - benchModes[benchMode].interval;
      benchOps = 0; benchMinHeap = ESP.getFreeHeap(); benchRunning = true;
    }
  } else if (page == MENU_PAGE) {
    if (leftStep) menuIndex = (menuIndex + MENU_COUNT - 1) % MENU_COUNT;
    if (rightStep) menuIndex = (menuIndex + 1) % MENU_COUNT;
    if (justO()) enterMenuItem();
  } else if (page == GAMES_PAGE) {
    if (leftStep) gameIndex = (gameIndex + GAME_COUNT - 1) % GAME_COUNT;
    if (rightStep) gameIndex = (gameIndex + 1) % GAME_COUNT;
    if (justO()) { resetGame(); page = GAME_PAGE; }
  } else if (page == APPS_PAGE) {
    if (leftStep) appIndex = (appIndex + APP_COUNT - 1) % APP_COUNT;
    if (rightStep) appIndex = (appIndex + 1) % APP_COUNT;
    if (justO()) enterApp();
  } else if (page == NOTES) {
    if (justO()) { startEditor(noteText); }
    if (justL()) listOffset = max(0, listOffset - 10);
    if (justR()) listOffset = min(max(0, (int)noteText.length() - 1), listOffset + 10);
  } else if (page == WIFI_PAGE) {
    if (justO()) connectWiFi();
  } else if (page == WEATHER_PAGE) {
    if (justO()) { drawText("WEATHER", "Fetching weather..."); fetchWeather(); }
  } else if (page == BROWSER_PAGE) {
    if (!browserReading && justL()) webChoice = (webChoice + WEB_COUNT - 1) % WEB_COUNT;
    if (!browserReading && justR()) webChoice = (webChoice + 1) % WEB_COUNT;
    if (!browserReading && justO()) {
      editingSearch = webChoice == 4;
      if (webChoice == 0 || editingSearch) startEditor(editingSearch ? searchQuery : browserAddress, false, true);
      else if (webChoice >= WEB_COUNT - 2) {
        readingNews = false;
        webPicture = false; webImageUrl = "";
        browserReading = true;
        listOffset = 0;
        if (webChoice == WEB_COUNT - 2 && bookmarkUrl.length()) {
          browserAddress = bookmarkUrl;
          readingNews = bookmarkNews;
          fetchPage();
        } else {
          if (webChoice == WEB_COUNT - 2) browserText = "No bookmark yet.";
          else if (!lastLoadedUrl.length()) browserText = "Load a page first.";
          else if (prefs.begin("nova", false)) {
            bool saved = prefs.putString("webmark", String(lastLoadedNews ? "1" : "0") + lastLoadedUrl) != 0;
            prefs.end();
            if (saved) { bookmarkUrl = lastLoadedUrl; bookmarkNews = lastLoadedNews; }
            browserText = saved ? "Bookmark saved." : "Could not save bookmark.";
          } else browserText = "Storage unavailable.";
          browserText += "\nBACK: browser menu";
        }
      } else { readingNews = webChoice >= 5; browserAddress = webLinks[webChoice]; fetchPage(); browserReading = true; listOffset = 0; }
    } else if (browserReading && webPicture) {
      if (justB()) { browserReading = false; return false; }
      if (justO()) cursorVertical = !cursorVertical;
      int step = 4 * (int(justR()) - int(justL()));
      if (cursorVertical) cursorY = constrain(cursorY + step, 0, 63);
      else cursorX = constrain(cursorX + step, 0, 127);
    } else if (browserReading && justO() && webImageUrl.length()) {
      String previous = browserAddress, savedPage = lastLoadedUrl;
      browserAddress = webImageUrl;
      fetchPage();
      browserAddress = previous;
      lastLoadedUrl = savedPage;
      listOffset = 0;
    } else if (browserReading && justO() && (webChoice < WEB_COUNT - 2 ||
        (webChoice == WEB_COUNT - 2 && bookmarkUrl.length()))) { fetchPage(); listOffset = 0; }
    else if (browserReading && justR()) listOffset = min(max(0, (int)webRows(false)-3), listOffset + 3);
    if (browserReading && justL()) listOffset = max(0, listOffset - 3);
    if (browserReading && justB()) { browserReading = false; return false; }
  } else if (page == SECURITY_PAGE) {
    if (justO()) runSecurityTools();
  } else if (page == REKM_PAGE) {
      if (quizReady && !quizScored) {
        if (justL()) quizChoice = 0;
        if (justR()) quizChoice = 1;
      }
      if (justO()) {
        if (quizReady && !quizScored) quizScored = true;
        else quizNext();
      }
      if (justL() || justR() || justO()) quizUpdateText();
  } else if (page == FILES_PAGE) {
    int count;
    String name = selectedFile(count);
    if (leftStep || rightStep) {
      fileRow = (fileRow + (rightStep ? 1 : count)) % (count + 1);
      name = selectedFile(count);
    }
    if (justO()) {
      if (name == "quiz.rekm") {
        quizOffset = 0; quizNext(); quizUpdateText(); page = REKM_PAGE;
      } else if (mediaPhoto(name)) {
        photoOK = openPhoto(name); appMessage = "Cannot show JPEG.\nBaseline, max 24 KiB."; page = PHOTO_PAGE;
      } else if (name.endsWith(".mjp")) {
        startVideo(("/" + name).c_str());
        page = PHOTO_PAGE; photoOK = false;
      } else if (fileRow == 0) {
        toggleBluetoothReceive();
      }
    }
  } else if (page == BLUETOOTH_PAGE) {
    if (justO()) toggleBluetoothReceive();
  } else if (page == SETTINGS_PAGE) {
    if (justL()) settingsRow = (settingsRow + settingsCount - 1) % settingsCount;
    if (justR()) settingsRow = (settingsRow + 1) % settingsCount;
    if (justO()) {
      switch (settingsRow) {
        case 0: homeStyle = !homeStyle; break;
        case 1: brightDisplay = !brightDisplay; oled.setContrast(brightDisplay ? 210 : 55); break;
        case 2: soundEnabled = !soundEnabled; break;
        case 3: ledEnabled = !ledEnabled; break;
        case 4: autoWeather = !autoWeather; weatherText = "Press OK to update."; break;
        case 5: aodEnabled = !aodEnabled; break;
        case 6: bootStyle = (bootStyle + 1) % 3; break;
      }
      prefs.begin("nova", false);
      prefs.putBool("listHome", homeStyle); prefs.putBool("bright", brightDisplay);
      prefs.putBool("sound", soundEnabled); prefs.putBool("led", ledEnabled);
      prefs.putBool("autoWeather", autoWeather);
      prefs.putBool("aod", aodEnabled); prefs.putUChar("boot", bootStyle); prefs.end();
    }
  } else if (page == APP_PAGE) {
    if (appIndex == 5 && justO()) startVideo();
    if (appIndex == 7) {
      if (justL() || justR()) taskRow = !taskRow;
      if (justO() && taskRow == 0 && bluetoothStarted) {
        SerialBT.end(); bluetoothStarted = false; btStatus = "Bluetooth is off";
      }
      if (justO() && taskRow == 1 && fileServerStarted) { stopFiles(); }
    }
    if (appIndex == 12) {
      if (justL()) scoreRow = (scoreRow + GAME_COUNT - 1) % GAME_COUNT;
      if (justR()) scoreRow = (scoreRow + 1) % GAME_COUNT;
    }
    if (appIndex == 10 && justO()) dice = random(1, 7);
    if (appIndex == 1) {
      if (justL()) calcKey = (calcKey + 16) % 17;
      if (justR()) calcKey = (calcKey + 1) % 17;
      if (justO()) calcPress();
    } else if (appIndex == 3) {
      if (justL()) musicNote = (musicNote + 6) % 7;
      if (justR()) musicNote = (musicNote + 1) % 7;
      if (justO()) { const int notes[] = {262,294,330,349,392,440,494}; beep(notes[musicNote], 220); }
    } else if (appIndex == 2 && justO()) {
      startEditor(calendarText, true);
    }
  }
  if (page != HOME && justB()) {
    if (page == MENU_PAGE) page = HOME;
    else if (page == PERF_PAGE) page = HOME;
    else if (page == GAME_PAGE) { page = GAMES_PAGE; gameRunning = false; }
    else if ((page == REKM_PAGE || page == PHOTO_PAGE)) page = FILES_PAGE;
    else if (page == APP_PAGE) page = APPS_PAGE;
    else if (page == NOTES || page == CLOCK_PAGE || page == WIFI_PAGE ||
             page == NETWORK_PAGE || page == WEATHER_PAGE || page == BLUETOOTH_PAGE ||
             page == BROWSER_PAGE || page == FILES_PAGE || page == SETTINGS_PAGE || page == HELP_PAGE || page == SECURITY_PAGE) {
      page = HOME;
    } else if (page == GAMES_PAGE || page == APPS_PAGE) page = HOME;
  }
  return leftStep || rightStep;
}

void drawCalculator() {
  oled.clearBuffer(); drawHeader("CALCULATOR");
  oled.drawFrame(1,11,126,13);
  oled.drawStr(5,21,calcInput.c_str());
  if (calcOp) { char op[] = {calcOp,0}; oled.drawStr(119,21,op); }
  for (int i=0;i<17;++i) {
    int x=3+25*(i%5), y=32+10*(i/5);
    char c[] = {calcKeys[i],0};
    if(i==calcKey) { oled.drawBox(x,y-7,23,9); oled.setDrawColor(0); }
    oled.drawStr(x+9,y,c); oled.setDrawColor(1);
  }
  sendFrame();
}
void drawCurrentPage() {
  switch (page) {
    case HOME: drawHome(); break;
    case MENU_PAGE: drawList("NOVA MENU", menuItems, MENU_COUNT, menuIndex); break;
    case PERF_PAGE: if (!benchRunning) drawPerformance(); break;
    case NOTES:
      if (!editorActive) drawText("NOTES", noteText.length() ? noteText : "No notes yet.\nPress OK to write.\nHold BACK in editor to save.", listOffset);
      break;
    case CLOCK_PAGE: drawClock(); break;
    case WIFI_PAGE:
      drawText("WIFI", WiFi.status() == WL_CONNECTED ? "Connected\nIP: " + WiFi.localIP().toString() + "\nRSSI: " + String(WiFi.RSSI()) + " dBm\nPress OK to reconnect." : "Not connected.\nPress OK to connect using saved\nWiFi credentials.");
      break;
    case NETWORK_PAGE:
      drawText("NETWORK", "WiFi: " + String(WiFi.status() == WL_CONNECTED ? "connected" : "offline") +
        "\nIP: " + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-")) +
        "\nRSSI: " + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0) + " dBm\nMAC: " + WiFi.macAddress());
      break;
    case WEATHER_PAGE: drawText("WEATHER", weatherText + "\n\nOK refreshes weather."); break;
    case SECURITY_PAGE: drawText("SECURITY TOOLS", securityText + "\n\nOK: run diagnostics"); break;
    case BLUETOOTH_PAGE: drawText("BLUETOOTH", btStatus + "\n\nOK: toggle Bluetooth\nNOVA-ESP32\nSerial file receive"); break;
    case BROWSER_PAGE: if (browserReading && webPicture) { memcpy(oled.getBufferPtr(), webBitmap, sizeof(webBitmap)); oled.setDrawColor(2); oled.drawHLine(cursorX - 4, cursorY, 9); oled.drawVLine(cursorX, cursorY - 4, 9); if (cursorVertical) oled.drawVLine(cursorX + 2, cursorY - 4, 9); else oled.drawHLine(cursorX - 4, cursorY + 2, 9); oled.setDrawColor(1); sendFrame(); } else if (browserReading) drawWebText(readingNews ? webChoices[webChoice] : "WEB READER"); else drawList("EDGE | WEB READER", webChoices, WEB_COUNT, webChoice); break;
    case GAMES_PAGE: drawList("GAMES", gameNames, GAME_COUNT, gameIndex); break;
    case GAME_PAGE: updateGame(); break;
    case APPS_PAGE: drawList("APPLICATIONS", appNames, APP_COUNT, appIndex); break;
    case APP_PAGE:
      if (appIndex == 5 && videoFile) break;
      if (appIndex == 7) { drawTaskManager(); break; }
      if (appIndex == 12) { drawText("SCOREBOARD", String(gameNames[scoreRow]) + "\nBest: " + highScores[scoreRow] + "\nL/R: choose game"); break; }
      if (appIndex == 13) { drawText("WIFI SIGNAL", WiFi.status() == WL_CONNECTED ? WiFi.SSID() + "\nRSSI: " + WiFi.RSSI() + " dBm\nIP: " + WiFi.localIP().toString() : String("WiFi offline")); break; }
      if (appIndex == 8) {
        uint32_t ms = stopwatchElapsed + (stopwatchRunning ? millis() - stopwatchAt : 0);
        drawText("STOPWATCH", String(ms / 1000) + " s\nOK: start / stop\nLEFT: reset"); break;
      }
      if (appIndex == 10) { drawText("DICE ROLLER", String("Roll: ") + dice + "\nOK: roll again"); break; }
      if (appIndex == 11) { drawText("UPTIME", String(millis() / 1000) + " s since boot\nFree RAM: " + ESP.getFreeHeap() / 1024 + " KiB"); break; }
      if (appIndex == 9) { oled.clearBuffer(); oled.drawBox(0, 0, 128, 64); sendFrame(); break; }
      if (appIndex == 1) { drawCalculator(); break; } drawText(appNames[appIndex], appMessage + (appIndex == 3 ? "\n\nSelected note: " + String(musicNote + 1) : "")); break;
    case PHOTO_PAGE:
      if (photoOK) { memcpy(oled.getBufferPtr(), webBitmap, sizeof(webBitmap)); sendFrame(); }
      else drawText("MEDIA", appMessage + "\nBACK: files");
      break;
    case REKM_PAGE: drawText("quiz.rekm", appMessage); break;
    case FILES_PAGE: {
      int count;
      String name = selectedFile(count);
      String body = String(fileRow) + "/" + count + "  L/R: browse\n";
      if (fileRow == 0) {
        body += "Bluetooth receive\n";
        body += bluetoothStarted ? btStatus : "OK: start receiver";
      } else body += name + (name == "quiz.rekm" ? "\nOK: open quiz" : (mediaPhoto(name) || name.endsWith(".mjp")) ? "\nOK: open" : "\nNo viewer here");
      drawText("FILES", body); break;
    }
    case SETTINGS_PAGE:
      drawText("SETTINGS", String(settingsItems[settingsRow]) + "\nValue: " +
        (settingsRow == 0 ? (homeStyle ? "List" : "Cards") : settingsRow == 1 ? (brightDisplay ? "High" : "Low") :
         settingsRow == 2 ? (soundEnabled ? "On" : "Off") : settingsRow == 3 ? (ledEnabled ? "On" : "Off") :
         settingsRow == 4 ? (autoWeather ? "Public IP" : "Kielce") :
         settingsRow == 5 ? (aodEnabled ? "After 50 seconds" : "Off") : bootNames[bootStyle]) + "\nL/R: section  OK: change");
      break;
    case HELP_PAGE:
      drawText("HELP", "FREERTNB32\n\nLEFT/RIGHT: navigate\nOK: select / action\nBACK: previous screen\n\nURL editor + Bluetooth file transfer\nRead-only WiFi diagnostics.\nHome double OK: Apps\nHold OK: Games\nHold LEFT/RIGHT: cycle");
      break;
  }
}


String cleanUploadName(String name) {
  name.replace("\\", "_"); name.replace("/", "_"); name.replace("..", "_"); name.replace(" ", "_");
  if (name.length() > 32) name = name.substring(name.length() - 32);
  if (!name.length()) name = "upload.bin";
  return "/" + name;
}
void handleFileUpload() {
  HTTPUpload &upload = fileServer.upload();
  if (upload.status == UPLOAD_FILE_START) {
    uploadFileName = cleanUploadName(upload.filename);
    uploadFile = SPIFFS.open(uploadFileName, FILE_WRITE);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (uploadFile) uploadFile.write(upload.buf, upload.currentSize);
  } else if (upload.status == UPLOAD_FILE_END || upload.status == UPLOAD_FILE_ABORTED) {
    if (uploadFile) uploadFile.close();
  }
}
// Embedded clip_web.h so this source can be exported on its own.
static const char clipPage[] PROGMEM = R"NOVA(<!doctype html><html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>NOVA Video</title>
<h2>Send media to NOVA</h2><p>Choose a local video at least 10 seconds long. Your browser converts the start of the video to a silent OLED clip. Only the converted clip goes to NOVA.</p>
<p><label>Photo <input id="photo" type="file" accept="image/*"></label> <button id="sendPhoto">Send photo</button></p><label>Video <input id="source" type="file" accept="video/*"></label><p><label>Seconds <input id="seconds" type="number" min="10" max="30" value="10"></label> <label>FPS <input id="fps" type="number" min="24" max="30" value="24"></label></p>
<button id="go">Convert and upload</button> <a href="/">Back to Files</a><p id="status" role="status"></p>
<script>
const $ = id => document.getElementById(id);
async function sendMedia(path, form) {
  let response;
  try { response = await fetch(path, {method:'POST', body:form}); }
  catch (_) { throw Error('Lost connection to NOVA. Stay on its Wi-Fi (even without internet), reopen the HTTP address shown in Files, then retry.'); }
  return await response.text();
}
$('sendPhoto').onclick = async () => {
  const file=$('photo').files[0], status=$('status'), button=$('sendPhoto');
  if (!file) {status.textContent='Choose a photo first.';return;}
  const url=URL.createObjectURL(file);button.disabled=true;
  try {
    const img=new Image();img.src=url;await img.decode();
    const c=document.createElement('canvas');c.width=128;c.height=64;
    const ctx=c.getContext('2d'), scale=Math.min(128/img.width,64/img.height);
    const w=img.width*scale,h=img.height*scale;
    ctx.fillStyle='black';ctx.fillRect(0,0,128,64);ctx.drawImage(img,(128-w)/2,(64-h)/2,w,h);
    const jpg=await new Promise(resolve=>c.toBlob(resolve,'image/jpeg',0.8));
    if (!jpg || jpg.type!=='image/jpeg') throw Error('Could not convert photo.');
    const form=new FormData();form.append('file',jpg,'phone.jpg');
    status.textContent=await sendMedia('/photo-upload',form);
  } catch(e) {status.textContent=e.message||'Photo transfer failed.';}
  finally {URL.revokeObjectURL(url);button.disabled=false;}
};
function mediaStep(v,event,action) {
  return new Promise((resolve,reject) => {
    const finish = error => {clearTimeout(timer);v.removeEventListener(event,ok);v.removeEventListener('error',bad);error?reject(new Error(error)):resolve();};
    const ok = () => finish(), bad = () => finish('This browser could not decode the video.');
    const timer = setTimeout(() => finish('Video decoding timed out.'),15000);
    v.addEventListener(event,ok);v.addEventListener('error',bad);
    try {action();} catch(e) {finish(e.message);}
  });
}
$('go').onclick = async () => {
  const file=$('source').files[0], sec=+$('seconds').value, fps=+$('fps').value;
  const status=$('status');
  if (!file || !Number.isInteger(sec) || sec<10 || sec>30 || !Number.isInteger(fps) || fps<24 || fps>30) {status.textContent='Choose a video, 10–30 seconds and 24–30 FPS.';return;}
  $('go').disabled=true;
  const v=document.createElement('video'), url=URL.createObjectURL(file);
  v.muted=true;v.playsInline=true;v.preload='auto';
  try {
    status.textContent='Opening video…';
    await mediaStep(v,'loadeddata',()=>{v.src=url;});
    if (!Number.isFinite(v.duration) || v.duration+0.001<sec || !v.videoWidth) throw Error('Choose a video at least as long as the selected clip.');
    const c=document.createElement('canvas');c.width=128;c.height=64;
    const ctx=c.getContext('2d'), scale=Math.min(128/v.videoWidth,64/v.videoHeight);
    const w=v.videoWidth*scale,h=v.videoHeight*scale,n=sec*fps;
    const chunks=[new Uint8Array([77,74,80,49,fps,0,n&255,n>>8])];
    for(let i=0;i<n;i++) {
      if(i) await mediaStep(v,'seeked',()=>{v.currentTime=i/fps;});
      ctx.fillStyle='black';ctx.fillRect(0,0,128,64);ctx.drawImage(v,(128-w)/2,(64-h)/2,w,h);
      const jpg=await new Promise(resolve=>c.toBlob(resolve,'image/jpeg',0.35));
      if(!jpg || jpg.type!=='image/jpeg' || jpg.size<4 || jpg.size>8192) throw Error('Could not make a compatible JPEG frame.');
      chunks.push(new Uint8Array([jpg.size&255,jpg.size>>8]),jpg);
      if(i%8===0) status.textContent=`Converting frame ${i+1} of ${n}… Keep this page open.`;
    }
    const clip=new Blob(chunks), form=new FormData();form.append('file',clip,'clip.mjp');
    status.textContent=`Uploading ${Math.ceil(clip.size/1024)} KB…`;
    status.textContent=await sendMedia('/video-upload',form);
  } catch(e) {status.textContent=e.message||'Conversion or upload failed.';}
  finally {v.removeAttribute('src');v.load();URL.revokeObjectURL(url);$('go').disabled=false;}
};
</script></html>)NOVA";

static File pendingClip;
static bool clipStored = false;
static void receiveBrowserClip() {
  const char *temp = "/.nova-video.tmp";
  HTTPUpload &u = fileServer.upload();
  if (u.status == UPLOAD_FILE_START) {
    pendingClip.close();
    SPIFFS.remove(temp);
    pendingClip = SPIFFS.open(temp, FILE_WRITE);
    clipStored = bool(pendingClip);
  } else if (u.status == UPLOAD_FILE_WRITE && clipStored) {
    const size_t limit = fileServer.uri() == "/photo-upload" ? PHOTO_MAX : 1024 * 1024;
    clipStored = u.totalSize + u.currentSize <= limit &&
                 pendingClip.write(u.buf, u.currentSize) == u.currentSize;
  } else if (u.status == UPLOAD_FILE_END || u.status == UPLOAD_FILE_ABORTED) {
    pendingClip.close();
    clipStored = clipStored && u.status == UPLOAD_FILE_END && u.totalSize > 8;
    if (!clipStored) SPIFFS.remove(temp);
  }
}
void setupFileServer() {
  fileServer.on("/video", HTTP_GET, []() { fileServer.send_P(200, "text/html; charset=utf-8", clipPage); });
  auto finishMedia = []() {
    const bool photo = fileServer.uri() == "/photo-upload";
    const char *path = photo ? "/phone.jpg" : "/clip.mjp";
    const char *temp = "/.nova-video.tmp";
    const char *old = photo ? "/.nova-photo.bak" : "/.nova-video.bak";
    bool saved = false;
    if (clipStored) {
      SPIFFS.remove(old);
      const bool hadClip = SPIFFS.exists(path);
      if (!hadClip || SPIFFS.rename(path, old)) {
        saved = SPIFFS.rename(temp, path);
        if (hadClip) {
          if (saved) SPIFFS.remove(old);
          else SPIFFS.rename(old, path);
        }
      }
    }
    clipStored = false;
    SPIFFS.remove(temp);
    fileServer.send(saved ? 200 : 507, "text/plain", saved ?
      (photo ? "Photo saved. On NOVA, open Files > phone.jpg." :
      "Clip saved. On NOVA, open Files > clip.mjp.") :
      "Could not save media. Free flash space or try a shorter clip.");
  };
  fileServer.on("/video-upload", HTTP_POST, finishMedia, receiveBrowserClip);
  fileServer.on("/photo-upload", HTTP_POST, finishMedia, receiveBrowserClip);
  fileServer.on("/", HTTP_GET, []() {
    String html = "<!doctype html><html><meta name='viewport' content='width=device-width,initial-scale=1'>";
    html += "<title>FREERTNB32 files</title><h2>FREERTNB32 file transfer</h2><p><a href='/video'>Send a photo or video from your phone</a></p>";
    html += "<form method='POST' action='/upload' enctype='multipart/form-data'>";
    html += "<input type='file' name='file' required><button>Upload</button></form><hr><h3>Stored files</h3><ul>";
    File root = SPIFFS.open("/"); File f = root.openNextFile();
    while (f) { String name = String(f.name()); String label = name; label.replace("/", "");
      html += "<li><a href='/file?name=" + label + "'>" + label + "</a> (" + String(f.size()) + " bytes)</li>"; f = root.openNextFile(); }
    html += "</ul></html>"; fileServer.send(200, "text/html", html);
  });
  fileServer.on("/upload", HTTP_POST, []() { fileServer.send(200, "text/html", "<p>Upload finished. <a href='/'>Back to files</a></p>"); }, handleFileUpload);
  fileServer.on("/file", HTTP_GET, []() {
    if (!fileServer.hasArg("name")) { fileServer.send(400, "text/plain", "Missing filename"); return; }
    String path = cleanUploadName(fileServer.arg("name")); File f = SPIFFS.open(path, FILE_READ);
    if (!f) { fileServer.send(404, "text/plain", "File not found"); return; }
    String name = path.substring(1); fileServer.sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
    fileServer.streamFile(f, "application/octet-stream"); f.close();
  });
}

void setup() {
  pinMode(BTN_LEFT, INPUT_PULLUP);
  pinMode(BTN_RIGHT, INPUT_PULLUP);
  pinMode(BTN_BACK, INPUT_PULLUP);
  pinMode(BTN_OK, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(115200);
  Wire.begin(OLED_SDA, OLED_SCL);
  oled.begin();
  oled.setContrast(210);
  randomSeed(esp_random());
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed");
  }
  setupFileServer();
  loadData();
  showSplash();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin();
  configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.google.com");
  drawHome();
  lastInput = millis();
}

// Classic Bluetooth serial protocol: PUT <basename> <bytes>\n,
// wait for READY, send exactly that many raw bytes, then wait for SAVED.
static void tickBluetoothFiles() {
  static File output;
  static String target, line;
  static bool overflow = false, rawMedia = false;
  static size_t remaining = 0, chunk = 0;
  static uint32_t lastByte = 0;
  const char *temp = "/.bt-transfer";
  if (!bluetoothStarted || !SerialBT.hasClient() ||
      (output && millis() - lastByte > 10000)) {
    if (output) { output.close(); SPIFFS.remove(temp); }
    line = "";
    overflow = false;
    remaining = 0;
    if (bluetoothStarted && SerialBT.hasClient()) { SerialBT.println("ERR timeout"); SerialBT.disconnect(); }
    return;
  }
  if (output) {
    uint8_t buffer[512];
    size_t n = 0;
    while (n < sizeof(buffer) && n < remaining && SerialBT.available())
      buffer[n++] = SerialBT.read();
    if (!n) return;
    lastByte = millis();
    if (output.write(buffer, n) != n) {
      output.close(); SPIFFS.remove(temp);
      SerialBT.println("ERR storage; reconnect");
      SerialBT.disconnect();
    } else if (!(remaining -= n)) {
      output.close();
      bool valid = true;
      if (target == REKM_PATH) {
        File check = SPIFFS.open(temp, FILE_READ);
        String header;
        valid = check && rekmLine(check, header, 8) && header == "REKM1" && check.available();
      }
      if (!valid) { SPIFFS.remove(temp); SerialBT.println("ERR invalid REKM1"); }
      else if (!SPIFFS.exists(target) && SPIFFS.rename(temp, target)) SerialBT.println("SAVED");
      else { SPIFFS.remove(temp); SerialBT.println("ERR cannot save"); }
    } else if (!rawMedia && (target == REKM_PATH || mediaPhoto(target) || target.endsWith(".mjp"))) {
      chunk += n;
      if (chunk >= 128) { chunk = 0; SerialBT.println("MORE"); }
    }
    return;
  }
  for (int budget = 128; budget && SerialBT.available(); --budget) {
    char c = SerialBT.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (line.length() < 128) line += c;
      else overflow = true;
      continue;
    }
    if (overflow) SerialBT.println("ERR line too long");
    else if (line == "PING") SerialBT.println("PONG FREERTNB32");
    else if (line == "DELETE QUIZ") {
      SerialBT.println(SPIFFS.remove(REKM_PATH) ? "DELETED" : "ERR no quiz");
    } else if (line == "DELETE MEDIA") {
      if (videoFile) SerialBT.println("ERR stop video first");
      else {
        bool ok = true;
        for (const char *path : {"/bt-photo.jpg", "/bt-clip.mjp"})
          if (SPIFFS.exists(path) && !SPIFFS.remove(path)) ok = false;
        SerialBT.println(ok ? "DELETED" : "ERR cannot delete media");
      }
    } else if (line.startsWith("NOTE:")) {
      noteText = line.substring(5); saveData(); SerialBT.println("OK NOTE SAVED");
    } else if (line.startsWith("PUT ") || line.startsWith("PUTRAW ")) {
      rawMedia = line.startsWith("PUTRAW ");
      int start = rawMedia ? 7 : 4;
      int split = line.indexOf(' ', start);
      String name = split > start ? line.substring(start, split) : "";
      String count = split > 4 ? line.substring(split + 1) : "";
      bool valid = name.length() && name.length() <= 30 && name[0] != '.' && count.length() && count.length() <= 7;
      for (char ch : name) if (!isalnum((unsigned char)ch) && ch != '.' && ch != '_' && ch != '-') valid = false;
      for (char ch : count) if (ch < '0' || ch > '9') valid = false;
      size_t bytes = count.toInt();
      target = "/" + name;
      size_t total = SPIFFS.totalBytes(), used = SPIFFS.usedBytes();
      if (!valid || !bytes) SerialBT.println("ERR use PUT name bytes");
      else if (rawMedia && !mediaPhoto(name) && !name.endsWith(".mjp")) SerialBT.println("ERR use JPG or MJP");
      else if (name.endsWith(".rekm") && (target != REKM_PATH || bytes > REKM_MAX)) SerialBT.println("ERR use quiz.rekm, max 1000000 bytes");
      else if (mediaPhoto(name) && bytes > PHOTO_MAX) SerialBT.println("ERR JPEG max 24 KiB");
      else if (name.endsWith(".mjp") && bytes > 1000000) SerialBT.println("ERR MJP max 1000000 bytes");
      else if (SPIFFS.exists(target)) SerialBT.println("ERR file already exists");
      else if (used >= total || bytes > total - used) SerialBT.println("ERR not enough space");
      else {
        SPIFFS.remove(temp);
        output = SPIFFS.open(temp, FILE_WRITE);
        if (!output) SerialBT.println("ERR cannot open storage");
        else { remaining = bytes; chunk = 0; lastByte = millis(); SerialBT.println("READY"); }
      }
    } else SerialBT.println("ERR use PUT name bytes");
    line = "";
    overflow = false;
    return;
  }
}

bool tickAlarm() {
  static bool loaded = false;
  if (!loaded) {
    prefs.begin("alarm", true);
    alarmMinute = prefs.getUShort("minute", 420) % 1440;
    alarmEnabled = prefs.getBool("enabled", false);
    prefs.end();
    loaded = true;
  }
  time_t stamp = time(nullptr);
  struct tm t;
  uint32_t now = millis();
  if (!alarmRinging && alarmEnabled && stamp > 1700000000 && localtime_r(&stamp, &t) &&
      t.tm_hour * 60 + t.tm_min == alarmMinute && alarmDay != t.tm_year * 366 + t.tm_yday) {
    alarmDay = t.tm_year * 366 + t.tm_yday;
    alarmRinging = true;
    alarmStart = now;
    alarmBeep = now - 1000;
    stopVideo();
    aodActive = false;
    oled.setContrast(brightDisplay ? 210 : 55);
    drawText("ALARM", "Wake up!\nAny button: dismiss");
  }
  if (!alarmRinging) return false;
  if (key.l || key.r || key.o || key.b || now - alarmStart >= 60000UL) {
    alarmRinging = false;
    noTone(BUZZER_PIN);
    lastInput = now;
    waking = true;
    if (!editorActive) drawCurrentPage();
  } else if (now - alarmBeep >= 1000UL) {
    alarmBeep = now;
    tone(BUZZER_PIN, 1800, 250);
  }
  return true;
}

void loop() {
  static unsigned long lastIdleDraw = 0;
  const Page previousPage = page;
  readKeys();
  if (!deadScreen && ESP.getFreeHeap() < heapFloor) {
    deadScreen = true;
    digitalWrite(LED_PIN, LOW);
    stopVideo();
    noTone(BUZZER_PIN);
    stopOptionalServices();
    aodActive = false;
    oled.setContrast(55);
    drawDeadScreen();
    delay(35);
    return;
  }
  if (deadScreen) {
    if (justO()) ESP.restart();
    delay(35);
    return;
  }
  digitalWrite(LED_PIN, ledEnabled ? HIGH : LOW);
  if (tickAlarm()) { delay(20); return; }
  tickBluetoothFiles();
  if (videoFile) {
    if (justB()) { stopVideo(); if (page == PHOTO_PAGE) page = FILES_PAGE; else if (!webVideo) page = APPS_PAGE; else appMessage = "Stopped."; }
    else if (justO()) { stopVideo(); if (page == PHOTO_PAGE) page = FILES_PAGE; appMessage = "Stopped."; }
    else tickVideo();
    lastInput = millis();
    if (!videoFile) {
      if (webVideo) {
        webVideo = false;
        SPIFFS.remove(webClip);
        browserText = appMessage;
        listOffset = 0;
      }
      drawCurrentPage();
    }
    delay(1);
    return;
  }
  if (fileServerStarted) fileServer.handleClient();
  bool held = key.l || key.r || key.b || key.o;
  uint32_t now = millis();
  if (held) lastInput = now;
  if (aodActive && held) {
    aodActive = false;
    waking = true;
    oled.setContrast(brightDisplay ? 210 : 55);
    if (!editorActive) drawCurrentPage();
  }
  if (waking) {
    if (!held) { waking = false; lastInput = now; }
    delay(15);
    return;
  }
  if (aodEnabled && !aodActive && !benchRunning && now - lastInput >= 50000UL) {
    if (page == GAME_PAGE) { gameRunning = false; page = GAMES_PAGE; }
    homeTapPending = false;
    aodActive = true;
    oled.setContrast(8);
    lastAodDraw = 0;
    drawAod();
    lastAodDraw = now;
  }
  if (aodActive) {
    if (now - lastAodDraw >= 1000) { lastAodDraw = now; drawAod(); }
    delay(25);
    return;
  }
  if (benchRunning) {
    if (justB()) finishBenchmark(true);
    else tickBenchmark();
    lastInput = millis();
    delay(1);
    return;
  }
  if (editorActive) {
    editorTick();
    delay(35);
    return;
  }
  if (page == CLOCK_PAGE && (alarmEdit || justO())) {
    bool changed = true;
    if (!alarmEdit) alarmEdit = true;
    else if (justB()) {
      prefs.begin("alarm", false);
      prefs.putUShort("minute", alarmMinute);
      prefs.putBool("enabled", alarmEnabled);
      prefs.end();
      alarmEdit = false;
    } else if (justO()) alarmEnabled = !alarmEnabled;
    else if (justL()) alarmMinute = (alarmMinute + 1439) % 1440;
    else if (justR()) alarmMinute = (alarmMinute + 1) % 1440;
    else changed = false;
    if (changed) drawClock();
    delay(35);
    return;
  }
  if (page == GAME_PAGE) {
    if (key.longBack || (justB() && gameIndex != 7)) { page = GAMES_PAGE; gameRunning = false; }
    else updateGame();
  } else {
    const bool cycled = handleNavigation();
    if (justL() || justR() || justO() || justB()) lastInput = millis();
    // Animate Cards more frequently; always react to keys immediately.
    if (page != GAME_PAGE && (previousPage != page || cycled || justL() || justR() || justO() || justB() ||
                              millis() - lastIdleDraw >= (page == HOME && !homeStyle ? 100 :
                                page == CLOCK_PAGE || page == PERF_PAGE ? 1000 : 500))) {
      lastIdleDraw = millis();
      drawCurrentPage();
    }
  }
  digitalWrite(LED_PIN, ledEnabled ? HIGH : LOW);
  delay(35);
}
