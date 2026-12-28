/*
  GIANGDZ WIFI EXTENDER V4 OTA RGB + SMART ADBLOCK - ESP32-S3
  Target: Arduino-ESP32 core 3.x (ESP-IDF 5.x)
  Hardware:
    OLED SSD1306 I2C 128x64: SDA=GPIO5, SCL=GPIO4, address 0x3C
    LEFT=GPIO6, RIGHT=GPIO7, OK=GPIO15 (buttons connect to GND)
  Libraries:
    - Adafruit SSD1306
    - Adafruit GFX Library
  Built-in: WiFi, WebServer, Preferences, Update
  NOTE: RGB output is deliberately disabled until the exact onboard RGB GPIO/type is verified.

  Notes:
    * ESP32-S3 has one 2.4 GHz radio. AP+STA share one channel.
    * NAPT is enabled on the AP netif via esp_netif_napt_enable().
    * Traffic counters use ESP-NETIF IP_EVENT_TX_RX when the build enables
      CONFIG_ESP_NETIF_REPORT_DATA_TRAFFIC. Otherwise the UI reports N/A.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <esp_err.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_event.h>
#include <freertos/FreeRTOS.h>
#include <lwip/ip4_addr.h>
#include <Update.h>
#include <Adafruit_NeoPixel.h>
#include <lwip/sockets.h>
#include <lwip/inet.h>
#include <lwip/netdb.h>
#include <errno.h>
#include <sys/time.h>
#if __has_include("sdkconfig.h")
  #include "sdkconfig.h"
#endif

#define OLED_SDA 5
#define OLED_SCL 4
#define BTN_LEFT 6
#define BTN_RIGHT 7
#define BTN_OK 15

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
WebServer server(80);
Preferences prefs;

// On this dual-USB ESP32-S3 N16R8 board design, the onboard addressable
// WS2812 RGB LED is routed to GPIO48 through the PCB RGB solder link.
#define GIANGDZ_RGB_PIN 48
#define GIANGDZ_RGB_COUNT 1
Adafruit_NeoPixel rgbLed(GIANGDZ_RGB_COUNT, GIANGDZ_RGB_PIN, NEO_GRB + NEO_KHZ800);
uint8_t rgbBrightness = 48; // 0..255, persisted in Preferences
uint8_t rgbSpeed = 50;       // 1..100, persisted; 1=slow, 100=fast
uint16_t rgbHue = 0;
uint32_t rgbLastFrameMs = 0;
uint32_t rgbBootUntilMs = 0;
uint32_t rgbLastOtaBlinkMs = 0;
bool rgbOtaBlink = false;
bool rgbReady = false;

// V4 OTA state. The upload handler runs inside WebServer's request processing.
volatile size_t otaWritten = 0;
volatile size_t otaTotal = 0;
volatile bool otaInProgress = false;
volatile bool otaSucceeded = false;
volatile bool otaFailed = false;
String otaMessage = "Chua co cap nhat";
bool otaRestartPending = false;

// Smart AdBlock: DNS proxy on the AP interface. The list is intentionally
// conservative; unknown/new domains are NOT blocked automatically.
volatile uint32_t adblockBlocked = 0;
volatile uint32_t dnsQueries = 0;
bool dnsProxyStarted = false;
TaskHandle_t dnsTaskHandle = nullptr;
const char *ADBLOCK_DOMAINS[] = {
  "doubleclick.net", "googlesyndication.com", "googleadservices.com",
  "adservice.google.com", "adnxs.com", "adform.net", "taboola.com",
  "outbrain.com", "scorecardresearch.com", "connect.facebook.net",
  "tracking.miui.com", "app-measurement.com", "analytics.yahoo.com"
};
const size_t ADBLOCK_DOMAIN_COUNT = sizeof(ADBLOCK_DOMAINS) / sizeof(ADBLOCK_DOMAINS[0]);

// This PCB layout matches the dual-USB ESP32-S3 N16R8 board family whose
// RGB-marked onboard LED is WS2812 on GPIO48. Verify the RGB solder link is
// closed on the actual board; clones/revisions can differ.
#define GIANGDZ_RGB_ENABLED 1

struct Config {
  String staSsid;
  String staPass;
  String apSsid;
  String apPass;
  String channelMode;
  String note;
};

Config cfg;
String statusCode = "BOOT";
String statusText = "Starting";
bool webConfigMode = false;
bool natReady = false;
bool oledReady = false;
bool shouldRestart = false;
unsigned long lastUiMs = 0;
unsigned long lastStatsMs = 0;
unsigned long lastReconnectMs = 0;
unsigned long comboStartMs = 0;
bool comboHandled = false;

int scanCount = 0;
int selectedNetwork = 0;
String networks[25];

// Traffic statistics are real ESP-NETIF IP packet counters. They are available
// only when CONFIG_ESP_NETIF_REPORT_DATA_TRAFFIC is enabled in the IDF build.
#if defined(CONFIG_ESP_NETIF_REPORT_DATA_TRAFFIC) && CONFIG_ESP_NETIF_REPORT_DATA_TRAFFIC
  #define GIANGDZ_TRAFFIC_API 1
#else
  #define GIANGDZ_TRAFFIC_API 0
#endif

static portMUX_TYPE trafficMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint64_t staRxBytes = 0;
volatile uint64_t staTxBytes = 0;
volatile uint64_t apTxBytes = 0;
uint64_t totalUpload = 0;
float rxRate = -1.0f;
float upRate = -1.0f;
float apOutRate = -1.0f;
bool trafficReady = false;
bool trafficHandlerRegistered = false;
esp_netif_t *trafficStaNetif = nullptr;
esp_netif_t *trafficApNetif = nullptr;
uint64_t lastStaRxSample = 0;
uint64_t lastStaTxSample = 0;
uint64_t lastApTxSample = 0;
unsigned long lastTrafficSampleMs = 0;
bool previousStaConnected = false;
uint8_t oledPage = 0;
unsigned long lastOledPageMs = 0;

const char *DEFAULT_AP_SSID = "GIANGDZ-EXT";
const char *DEFAULT_AP_PASS = "12345678";
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_GW(192, 168, 4, 1);
const IPAddress AP_MASK(255, 255, 255, 0);

bool configureApDns();

bool pressed(int pin) { return digitalRead(pin) == LOW; }

void setStatus(const String &code, const String &message) {
  statusCode = code;
  statusText = message;
  Serial.printf("[%s] %s\n", code.c_str(), message.c_str());
}

void drawLines(const String &a, const String &b = "", const String &c = "", const String &d = "") {
  if (!oledReady) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);  display.println(a);
  display.setCursor(0, 16); display.println(b);
  display.setCursor(0, 32); display.println(c);
  display.setCursor(0, 48); display.println(d);
  display.display();
}

void loadConfig() {
  prefs.begin("giangdz-ext", true);
  cfg.staSsid = prefs.getString("staSsid", "");
  cfg.staPass = prefs.getString("staPass", "");
  cfg.apSsid = prefs.getString("apSsid", DEFAULT_AP_SSID);
  cfg.apPass = prefs.getString("apPass", DEFAULT_AP_PASS);
  cfg.channelMode = prefs.getString("channel", "auto");
  cfg.note = prefs.getString("note", "");
  rgbBrightness = (uint8_t)constrain(prefs.getUChar("rgbBright", 48), 0, 255);
  rgbSpeed = (uint8_t)constrain(prefs.getUChar("rgbSpeed", 50), 1, 100);
  prefs.end();
}

void saveConfig() {
  prefs.begin("giangdz-ext", false);
  prefs.putString("staSsid", cfg.staSsid);
  prefs.putString("staPass", cfg.staPass);
  prefs.putString("apSsid", cfg.apSsid);
  prefs.putString("apPass", cfg.apPass);
  prefs.putString("channel", cfg.channelMode);
  prefs.putString("note", cfg.note);
  prefs.putUChar("rgbBright", rgbBrightness);
  prefs.putUChar("rgbSpeed", rgbSpeed);
  prefs.end();
}

String htmlEscape(const String &s) {
  String o;
  o.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += F("&amp;");
    else if (c == '<') o += F("&lt;");
    else if (c == '>') o += F("&gt;");
    else if (c == '"') o += F("&quot;");
    else if (c == '\'') o += F("&#39;");
    else o += c;
  }
  return o;
}

String jsonEscape(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += F("\\n");
    else if (c == '\r') {}
    else if ((uint8_t)c >= 32) o += c;
  }
  return o;
}

String ipString(const IPAddress &ip) { return ip.toString(); }

String statsJson() {
  String j = "{";
  j += "\"status\":\"" + jsonEscape(statusCode) + "\",";
  j += "\"message\":\"" + jsonEscape(statusText) + "\",";
  j += "\"staConnected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  j += "\"staIp\":\"" + ipString(WiFi.localIP()) + "\",";
  j += "\"apIp\":\"" + ipString(WiFi.softAPIP()) + "\",";
  j += "\"stations\":" + String(WiFi.softAPgetStationNum()) + ",";
  j += "\"dnsQueries\":" + String((uint32_t)dnsQueries) + ",";
  j += "\"adblockBlocked\":" + String((uint32_t)adblockBlocked) + ",";
  j += "\"rgbBrightness\":" + String(rgbBrightness) + ",";
  j += "\"rgbSpeed\":" + String(rgbSpeed) + ",";
  j += "\"cpuC\":" + String(temperatureRead(), 1) + ",";
  if (trafficReady) {
    j += "\"rxRate\":" + String(rxRate, 1) + ",";
    j += "\"upRate\":" + String(upRate, 1) + ",";
    j += "\"apOutRate\":" + String(apOutRate, 1) + ",";
    j += "\"totalUpload\":" + String((double)totalUpload, 0) + ",";
  } else {
    j += "\"rxRate\":null,\"upRate\":null,\"apOutRate\":null,\"totalUpload\":null,";
  }
  j += "\"trafficReady\":" + String(trafficReady ? "true" : "false") + ",";
  j += "\"trafficStatus\":\"" + String(trafficReady ? "STATS_OK" : "STATS_DISABLED") + "\",";
  j += "\"nat\":" + String(natReady ? "true" : "false") + ",";
  j += "\"note\":\"" + jsonEscape(cfg.note) + "\"";
  j += "}";
  return j;
}

String makePage() {
  String p;
  p.reserve(8000);
  p += F("<!doctype html><html lang='vi'><head><meta charset='utf-8'>");
  p += F("<meta name='viewport' content='width=device-width,initial-scale=1'>");
  p += F("<title>Kích sóng wifi code bởi Giang</title><style>");
  p += F("*{box-sizing:border-box}body{margin:0;background:#0b1020;color:#e8eefc;font:15px system-ui,Arial}");
  p += F(".wrap{max-width:900px;margin:auto;padding:22px}.hero{padding:22px;border:1px solid #263452;border-radius:18px;background:linear-gradient(135deg,#172544,#10182c)}");
  p += F("h1{font-size:24px;margin:0 0 8px}.muted{color:#9eacc8}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:12px;margin:16px 0}");
  p += F(".tile,.panel{background:#121b30;border:1px solid #263452;border-radius:14px;padding:16px}.value{font-size:22px;font-weight:700;margin-top:5px}");
  p += F("label{display:block;margin:14px 0 6px;color:#b9c7e3}input,select,textarea{width:100%;padding:12px;border-radius:10px;border:1px solid #344563;background:#0b1325;color:#fff;font:inherit}");
  p += F("button{margin-top:18px;background:#5b8cff;color:white;border:0;border-radius:10px;padding:12px 18px;font-weight:700;font-size:15px;cursor:pointer}.hint{font-size:12px;color:#9eacc8}");
  p += F("@media(max-width:520px){.wrap{padding:12px}h1{font-size:21px}}</style></head><body><div class='wrap'>");
  p += F("<section class='hero'><h1>Kích sóng wifi code bởi Giang</h1><div class='muted'>ESP32-S3 • Wi-Fi AP + STA • NAT/NAPT</div><p id='state'>Đang tải trạng thái...</p></section>");
  p += F("<div class='grid'><div class='tile'>Thiết bị AP<div class='value' id='stations'>0</div></div>");
  p += F("<div class='tile'>Nhiệt độ CPU<div class='value' id='temp'>-- °C</div></div>");
  p += F("<div class='tile'>NAPT<div class='value' id='nat'>--</div></div>");
  p += F("<div class='tile'>IP Wi-Fi gốc<div class='value' id='staip'>--</div></div>");
  p += F("<div class='tile'>RX tải về<div class='value' id='rx'>N/A</div></div>");
  p += F("<div class='tile'>UP tải lên<div class='value' id='up'>N/A</div></div>");
  p += F("<div class='tile'>AP Out<div class='value' id='apout'>N/A</div></div>");
  p += F("<div class='tile'>Tổng upload<div class='value' id='totalup'>N/A</div></div></div>");
  p += F("<section class='panel'><h2>Quét Wi-Fi xung quanh</h2><p class='hint'>Quét các mạng 2.4 GHz mà ESP32-S3 nhìn thấy. Chọn một mạng để điền SSID vào cấu hình bên dưới.</p><button type='button' id='scanBtn' onclick='scanWifiWeb()'>Quét Wi-Fi</button><p id='scanState' class='hint'>Chưa quét mạng.</p><div id='wifiResults'></div></section>");
  p += F("<section class='panel'><h2>Cấu hình mạng</h2><form method='POST' action='/save'>");
  p += F("<label>SSID Wi-Fi gốc</label><input name='staSsid' maxlength='32' required value='"); p += htmlEscape(cfg.staSsid); p += F("'>");
  p += F("<label>Mật khẩu Wi-Fi gốc</label><input name='staPass' type='password' maxlength='64' value='"); p += htmlEscape(cfg.staPass); p += F("'>");
  p += F("<label>Tên Wi-Fi phát lại</label><input name='apSsid' maxlength='32' required value='"); p += htmlEscape(cfg.apSsid); p += F("'>");
  p += F("<label>Mật khẩu Wi-Fi phát lại (ít nhất 8 ký tự)</label><input name='apPass' type='password' minlength='8' maxlength='63' required value='"); p += htmlEscape(cfg.apPass); p += F("'>");
  p += F("<label>Chế độ kênh</label><select name='channel'>");
  p += F("<option value='auto'"); if (cfg.channelMode == "auto") p += F(" selected"); p += F(">Tự động / theo router gốc</option>");
  p += F("<option value='1'"); if (cfg.channelMode == "1") p += F(" selected"); p += F(">Kênh 1</option>");
  p += F("<option value='6'"); if (cfg.channelMode == "6") p += F(" selected"); p += F(">Kênh 6</option>");
  p += F("<option value='11'"); if (cfg.channelMode == "11") p += F(" selected"); p += F(">Kênh 11</option></select>");
  p += F("<label>Ghi chú</label><textarea name='note' rows='2' maxlength='100'>"); p += htmlEscape(cfg.note); p += F("</textarea>");
  p += F("<button type='submit'>Lưu và khởi động lại</button></form><p class='hint'>Lưu ý: AP và STA dùng chung một radio, vì vậy kênh AP thực tế sẽ theo kênh router gốc khi đã kết nối.</p></section>");
  p += F("<p class='hint'>RX = STA nhận; UP = STA gửi; AP Out = AP phát ra client. Tổng upload là tổng byte TX của STA.</p>");
  p += F("<p class='hint' id='trafficState'>Đang kiểm tra bộ đếm traffic...</p>");
  p += F("<section class='panel'><h2>LED RGB</h2><label>Độ sáng <span id='brightVal'>"); p += String(rgbBrightness); p += F("</span>/255</label><input id='rgbBright' type='range' min='0' max='255' value='"); p += String(rgbBrightness); p += F("'>");
  p += F("<label>Tốc độ hiệu ứng <span id='speedVal'>"); p += String(rgbSpeed); p += F("</span>/100</label><input id='rgbSpeed' type='range' min='1' max='100' value='"); p += String(rgbSpeed); p += F("'>");
  p += F("<p class='hint'>Mức 1: chậm nhất · 50: trung bình · 100: nhanh nhất. Tốc độ áp dụng cho cầu vồng và nháy đỏ/xanh khi OTA. Cài đặt được lưu sau khi khởi động lại.</p></section>");
  p += F("<section class='panel'><h2>GIANGDZ Smart AdBlock</h2><p>DNS lọc quảng cáo, tracker và một số tên miền độc hại đã biết.</p><div class='grid'><div class='tile'>DNS truy vấn<div class='value' id='dnsq'>0</div></div><div class='tile'>Đã chặn<div class='value' id='dnsb'>0</div></div></div><p class='hint'>Danh sách chặn tích hợp ở mức thận trọng; tên miền mới/chưa xác minh không tự động bị chặn. Thiết bị dùng VPN hoặc DNS-over-HTTPS có thể bỏ qua bộ lọc.</p></section>");
  p += F("<section class='panel'><h2>Cập nhật firmware OTA V6</h2><p class='hint'>Chọn file .bin tương thích ESP32-S3. Không ngắt nguồn trong khi cập nhật.</p><form id='otaForm'><input type='file' id='firmware' name='firmware' accept='.bin,application/octet-stream' required><button type='submit'>Tải firmware lên</button></form><progress id='otaProgress' value='0' max='100' style='width:100%;margin-top:14px'></progress><p id='otaState'>Chưa cập nhật</p></section>");
  p += F("</div><script>");
  p += F("function rate(v){return v===null||v===undefined?'N/A':(v/1024).toFixed(1)+' KB/s';}");
  p += F("function bytes(v){if(v===null||v===undefined)return 'N/A';let u=['B','KB','MB','GB','TB'],i=0,n=Number(v);while(n>=1024&&i<u.length-1){n/=1024;i++;}return n.toFixed(1)+' '+u[i];}");
  p += F("async function scanWifiWeb(){let b=document.getElementById('scanBtn'),st=document.getElementById('scanState'),out=document.getElementById('wifiResults');b.disabled=true;b.textContent='Đang quét...';st.textContent='Đang quét mạng Wi-Fi 2.4 GHz...';out.innerHTML='';try{let r=await fetch('/api/wifi-scan',{cache:'no-store'});let j=await r.json();if(!r.ok)throw new Error(j.error||'Lỗi quét');if(!j.networks.length){st.textContent='Không tìm thấy mạng Wi-Fi.';return;}st.textContent='Tìm thấy '+j.networks.length+' mạng.';j.networks.forEach(n=>{let d=document.createElement('div');d.style.cssText='padding:12px;margin-top:8px;border:1px solid #344563;border-radius:10px;background:#0b1325;display:flex;gap:10px;align-items:center;justify-content:space-between;flex-wrap:wrap';let info=document.createElement('div');let name=document.createElement('b');name.textContent=n.ssid||'(SSID ẩn)';let meta=document.createElement('div');meta.className='hint';meta.textContent='Tín hiệu '+n.rssi+' dBm · Kênh '+n.channel+' · '+n.security;info.append(name,document.createElement('br'),meta);let pick=document.createElement('button');pick.type='button';pick.textContent='Chọn mạng';pick.style.marginTop='0';pick.onclick=()=>{document.querySelector('[name=staSsid]').value=n.ssid;document.querySelector('[name=staPass]').focus();};d.append(info,pick);out.append(d);});}catch(e){st.textContent='Không thể quét: '+e.message;}finally{b.disabled=false;b.textContent='Quét lại Wi-Fi';}}");
  p += F("async function tick(){try{let r=await fetch('/api/stats',{cache:'no-store'});let s=await r.json();");
  p += F("document.getElementById('state').textContent=s.status+' · '+s.message;");
  p += F("document.getElementById('stations').textContent=s.stations;");
  p += F("document.getElementById('temp').textContent=Number(s.cpuC).toFixed(1)+' °C';");
  p += F("document.getElementById('nat').textContent=s.nat?'NAT_OK':'OFF';");
  p += F("document.getElementById('staip').textContent=s.staIp;");
  p += F("document.getElementById('rx').textContent=rate(s.rxRate);document.getElementById('up').textContent=rate(s.upRate);");
  p += F("document.getElementById('apout').textContent=rate(s.apOutRate);document.getElementById('totalup').textContent=bytes(s.totalUpload);");
  p += F("document.getElementById('trafficState').textContent=s.trafficReady?'Thống kê traffic: STATS_OK':'Thống kê traffic: STATS_DISABLED (build này không bật CONFIG_ESP_NETIF_REPORT_DATA_TRAFFIC)';");
  p += F("document.getElementById('dnsq').textContent=s.dnsQueries;document.getElementById('dnsb').textContent=s.adblockBlocked;");
  p += F("let rb=document.getElementById('rgbBright');if(document.activeElement!==rb){rb.value=s.rgbBrightness;document.getElementById('brightVal').textContent=s.rgbBrightness;}let rs=document.getElementById('rgbSpeed');if(document.activeElement!==rs){rs.value=s.rgbSpeed;document.getElementById('speedVal').textContent=s.rgbSpeed;}");
  p += F("}catch(e){document.getElementById('state').textContent='Mất kết nối với ESP32';}}");
  p += F("async function otaPoll(){try{let r=await fetch('/api/ota');let o=await r.json();document.getElementById('otaProgress').value=o.percent;document.getElementById('otaState').textContent=o.message+(o.inProgress?' · '+o.percent+'%':'');}catch(e){}}setInterval(otaPoll,700);");
  p += F("document.getElementById('rgbBright').addEventListener('input',e=>{document.getElementById('brightVal').textContent=e.target.value;});document.getElementById('rgbBright').addEventListener('change',e=>fetch('/rgb?brightness='+e.target.value).catch(()=>{}));");
  p += F("document.getElementById('rgbSpeed').addEventListener('input',e=>{document.getElementById('speedVal').textContent=e.target.value;});document.getElementById('rgbSpeed').addEventListener('change',e=>fetch('/rgb?speed='+e.target.value).catch(()=>{}));");
  p += F("document.getElementById('otaForm').addEventListener('submit',async e=>{e.preventDefault();let f=document.getElementById('firmware').files[0];if(!f)return; if(!confirm('Không ngắt nguồn ESP32 trong khi cập nhật. Tiếp tục?'))return;let x=new XMLHttpRequest();x.open('POST','/update');x.upload.onprogress=e=>{if(e.lengthComputable)document.getElementById('otaProgress').value=Math.round(e.loaded/e.total*100)};x.onload=()=>{document.getElementById('otaState').textContent=x.responseText;otaPoll()};x.onerror=()=>document.getElementById('otaState').textContent='Mất kết nối khi tải lên';let d=new FormData();d.append('firmware',f);x.send(d);document.getElementById('otaState').textContent='Đang tải lên...';});");
  p += F("tick();otaPoll();setInterval(tick,1000);</script></body></html>");
  return p;
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8", makePage());
}

void handleStats() {
  server.send(200, "application/json; charset=utf-8", statsJson());
}

void handleWifiScan() {
  // Keep the current AP/STA mode intact; scanning uses the ESP32-S3's single 2.4 GHz radio.
  int count = WiFi.scanNetworks(false, true);
  if (count < 0) {
    server.send(503, "application/json; charset=utf-8", "{\"error\":\"Wi-Fi scan failed\",\"networks\":[]}");
    return;
  }
  String json = "{\"networks\":[";
  int shown = count > 30 ? 30 : count;
  for (int i = 0; i < shown; ++i) {
    if (i) json += ",";
    wifi_auth_mode_t auth = WiFi.encryptionType(i);
    String security = (auth == WIFI_AUTH_OPEN) ? "Open" : "Secured";
    json += "{\"ssid\":\"" + jsonEscape(WiFi.SSID(i)) + "\",\"rssi\":" + String(WiFi.RSSI(i)) +
            ",\"channel\":" + String(WiFi.channel(i)) + ",\"security\":\"" + security + "\"}";
  }
  json += "]}";
  WiFi.scanDelete();
  server.send(200, "application/json; charset=utf-8", json);
}


void handleSave() {
  if (!server.hasArg("staSsid") || !server.hasArg("apSsid") || !server.hasArg("apPass")) {
    server.send(400, "text/plain; charset=utf-8", "Thiếu trường bắt buộc.");
    return;
  }
  String newApPass = server.arg("apPass");
  if (newApPass.length() < 8 || newApPass.length() > 63) {
    server.send(400, "text/plain; charset=utf-8", "Mật khẩu AP phải từ 8 đến 63 ký tự.");
    return;
  }
  cfg.staSsid = server.arg("staSsid");
  cfg.staPass = server.arg("staPass");
  cfg.apSsid = server.arg("apSsid");
  cfg.apPass = newApPass;
  cfg.channelMode = server.arg("channel");
  cfg.note = server.arg("note");
  saveConfig();
  server.send(200, "text/html; charset=utf-8",
    "<meta charset='utf-8'><body style='font:16px Arial;background:#10182c;color:white;padding:30px'>"
    "<h2>Đã lưu cấu hình.</h2><p>ESP32 đang khởi động lại...</p></body>");
  shouldRestart = true;
}

void handleRgbBrightness() {
  bool changed = false;
  if (server.hasArg("brightness")) {
    int value = server.arg("brightness").toInt();
    if (value < 0 || value > 255) { server.send(400, "text/plain", "Brightness must be 0..255"); return; }
    rgbBrightness = (uint8_t)value;
    if (rgbReady) rgbLed.setBrightness(rgbBrightness);
    changed = true;
  }
  if (server.hasArg("speed")) {
    int value = server.arg("speed").toInt();
    if (value < 1 || value > 100) { server.send(400, "text/plain", "Speed must be 1..100"); return; }
    rgbSpeed = (uint8_t)value;
    changed = true;
  }
  if (!changed) { server.send(400, "text/plain", "Missing brightness or speed"); return; }
  prefs.begin("giangdz-ext", false);
  prefs.putUChar("rgbBright", rgbBrightness);
  prefs.putUChar("rgbSpeed", rgbSpeed);
  prefs.end();
  server.send(200, "text/plain", "OK");
}

void handleOtaStatus() {
  uint8_t percent = otaTotal ? (uint8_t)(((otaWritten * 100) / otaTotal) > 100 ? 100 : ((otaWritten * 100) / otaTotal)) : 0;
  String j = "{\"inProgress\":" + String(otaInProgress ? "true" : "false") +
    ",\"success\":" + String(otaSucceeded ? "true" : "false") +
    ",\"failed\":" + String(otaFailed ? "true" : "false") +
    ",\"percent\":" + String(percent) +
    ",\"message\":\"" + jsonEscape(otaMessage) + "\"}";
  server.send(200, "application/json; charset=utf-8", j);
}

void handleOtaUpload() {
  HTTPUpload &upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    otaInProgress = true; otaSucceeded = false; otaFailed = false;
    otaWritten = 0; otaTotal = upload.totalSize; otaMessage = "Dang nhan firmware";
    if (upload.filename.length() < 4 || !upload.filename.endsWith(".bin")) {
      otaFailed = true; otaInProgress = false; otaMessage = "Sai dinh dang: can file .bin";
      return;
    }
    if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
      otaFailed = true; otaInProgress = false; otaMessage = String("Update.begin loi: ") + Update.errorString();
      return;
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (otaFailed) return;
    if (otaWritten == 0) {
      if (upload.currentSize == 0 || upload.buf[0] != 0xE9) {
        Update.abort(); otaFailed = true; otaInProgress = false;
        otaMessage = "Firmware khong hop le (thieu magic ESP image)"; return;
      }
    }
    size_t written = Update.write(upload.buf, upload.currentSize);
    if (written != upload.currentSize) {
      Update.abort(); otaFailed = true; otaInProgress = false;
      otaMessage = String("Loi ghi flash: ") + Update.errorString(); return;
    }
    otaWritten += written;
    otaMessage = "Dang ghi firmware";
  } else if (upload.status == UPLOAD_FILE_END) {
    if (!otaFailed && Update.end(true)) {
      otaSucceeded = true; otaInProgress = false; otaMessage = "Cap nhat thanh cong, ESP32 se khoi dong lai";
      otaRestartPending = true;
    } else if (!otaFailed) {
      Update.abort(); otaFailed = true; otaInProgress = false;
      otaMessage = String("Cap nhat that bai: ") + Update.errorString();
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    if (Update.isRunning()) Update.abort();
    otaFailed = true; otaInProgress = false; otaMessage = "Upload bi huy / mat ket noi";
  }
}

void handleOtaComplete() {
  if (otaFailed) server.send(400, "text/plain; charset=utf-8", otaMessage);
  else if (otaSucceeded) server.send(200, "text/plain; charset=utf-8", otaMessage);
  else server.send(500, "text/plain; charset=utf-8", "Khong hoan tat cap nhat: " + otaMessage);
}

void startWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/stats", HTTP_GET, handleStats);
  server.on("/api/wifi-scan", HTTP_GET, handleWifiScan);
  server.on("/api/ota", HTTP_GET, handleOtaStatus);
  server.on("/rgb", HTTP_GET, handleRgbBrightness);
  server.on("/update", HTTP_POST, handleOtaComplete, handleOtaUpload);
  server.on("/save", HTTP_POST, handleSave);
  server.onNotFound([]() { server.send(404, "text/plain", "404"); });
  server.begin();
}

void rgbBegin() {
#if GIANGDZ_RGB_ENABLED
  rgbLed.begin();
  rgbLed.setBrightness(rgbBrightness);
  rgbLed.clear();
  rgbLed.show();
  rgbReady = true;
  // Distinct startup rainbow sweep, serviced without delay() in loop().
  rgbHue = 0;
  rgbBootUntilMs = millis() + 1800;
#endif
}

void rgbService() {
#if GIANGDZ_RGB_ENABLED
  if (!rgbReady) return;
  const uint32_t now = millis();
  if (otaInProgress) {
    const uint16_t otaBlinkInterval = (uint16_t)map(rgbSpeed, 1, 100, 1100, 160);
    if (now - rgbLastOtaBlinkMs >= otaBlinkInterval) {
      rgbLastOtaBlinkMs = now;
      rgbOtaBlink = !rgbOtaBlink;
      rgbLed.setPixelColor(0, rgbOtaBlink ? rgbLed.Color(255, 0, 0) : rgbLed.Color(0, 0, 255));
      rgbLed.show();
    }
    return;
  }
  if (otaFailed) {
    const uint16_t errorBlinkInterval = (uint16_t)map(rgbSpeed, 1, 100, 1200, 220);
    if (now - rgbLastOtaBlinkMs >= errorBlinkInterval) {
      rgbLastOtaBlinkMs = now;
      rgbOtaBlink = !rgbOtaBlink;
      rgbLed.setPixelColor(0, rgbOtaBlink ? rgbLed.Color(255, 0, 0) : 0);
      rgbLed.show();
    }
    return;
  }
  if (otaSucceeded || otaRestartPending) {
    rgbLed.setPixelColor(0, rgbLed.Color(0, 40, 255));
    rgbLed.show();
    return;
  }
  const uint16_t rainbowFrameInterval = (uint16_t)map(rgbSpeed, 1, 100, 110, 8);
  const uint16_t frameInterval = (now < rgbBootUntilMs) ? max((uint16_t)6, (uint16_t)(rainbowFrameInterval / 2)) : rainbowFrameInterval;
  if (now - rgbLastFrameMs >= frameInterval) {
    rgbLastFrameMs = now;
    // Full hue wheel produces smooth red/orange/yellow/green/blue/purple transitions.
    uint32_t color = rgbLed.gamma32(rgbLed.ColorHSV(rgbHue, 255, 255));
    rgbLed.setPixelColor(0, color);
    rgbLed.show();
    // Higher speed advances the hue farther on each frame.
    rgbHue += (uint16_t)map(rgbSpeed, 1, 100, 60, 900);
  }
#endif
}

#if GIANGDZ_TRAFFIC_API
void trafficEventHandler(void *arg, esp_event_base_t eventBase, int32_t eventId, void *eventData) {
  (void)arg; (void)eventBase; (void)eventId;
  if (!eventData) return;
  ip_event_tx_rx_t *event = static_cast<ip_event_tx_rx_t *>(eventData);
  if (event->len <= 0) return;
  portENTER_CRITICAL(&trafficMux);
  if (event->esp_netif == trafficStaNetif) {
    if (event->dir == ESP_NETIF_RX) staRxBytes += (uint64_t)event->len;
    else if (event->dir == ESP_NETIF_TX) staTxBytes += (uint64_t)event->len;
  } else if (event->esp_netif == trafficApNetif && event->dir == ESP_NETIF_TX) {
    apTxBytes += (uint64_t)event->len;
  }
  portEXIT_CRITICAL(&trafficMux);
}
#endif

void startTrafficMonitor() {
  if (trafficReady) return; // Do not register/enable the same interfaces twice.
#if GIANGDZ_TRAFFIC_API
  trafficStaNetif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  trafficApNetif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
  if (!trafficStaNetif || !trafficApNetif) {
    trafficReady = false;
    setStatus("STATS_NO_NETIF", "Traffic netif unavailable");
    return;
  }
  if (!trafficHandlerRegistered) {
    esp_err_t reg = esp_event_handler_register(IP_EVENT, IP_EVENT_TX_RX, &trafficEventHandler, nullptr);
    if (reg != ESP_OK) {
      trafficReady = false;
      setStatus("STATS_REG_FAIL", String("Traffic handler err ") + String((int)reg));
      return;
    }
    trafficHandlerRegistered = true;
  }
  esp_err_t staErr = esp_netif_tx_rx_event_enable(trafficStaNetif);
  esp_err_t apErr = esp_netif_tx_rx_event_enable(trafficApNetif);
  trafficReady = (staErr == ESP_OK && apErr == ESP_OK);
  if (trafficReady) {
    lastTrafficSampleMs = millis();
    setStatus("STATS_OK", "Traffic counters enabled");
  } else {
    setStatus("STATS_DISABLED", String("Traffic enable STA/AP: ") + String((int)staErr) + "/" + String((int)apErr));
  }
#else
  trafficReady = false;
  setStatus("STATS_DISABLED", "Build lacks CONFIG_ESP_NETIF_REPORT_DATA_TRAFFIC");
#endif
}

void sampleTraffic() {
  if (!trafficReady) return;
  unsigned long now = millis();
  unsigned long elapsed = now - lastTrafficSampleMs;
  if (elapsed < 1000) return;
  uint64_t rxNow, txNow, apNow;
  portENTER_CRITICAL(&trafficMux);
  rxNow = staRxBytes;
  txNow = staTxBytes;
  apNow = apTxBytes;
  portEXIT_CRITICAL(&trafficMux);
  if (lastTrafficSampleMs != 0 && elapsed > 0) {
    rxRate = (float)(rxNow - lastStaRxSample) * 1000.0f / (float)elapsed;
    upRate = (float)(txNow - lastStaTxSample) * 1000.0f / (float)elapsed;
    apOutRate = (float)(apNow - lastApTxSample) * 1000.0f / (float)elapsed;
  }
  lastStaRxSample = rxNow;
  lastStaTxSample = txNow;
  lastApTxSample = apNow;
  totalUpload = txNow;
  lastTrafficSampleMs = now;
}

bool domainIsBlocked(const char *domain) {
  if (!domain || !*domain) return false;
  String d(domain); d.toLowerCase();
  for (size_t i = 0; i < ADBLOCK_DOMAIN_COUNT; ++i) {
    String base(ADBLOCK_DOMAINS[i]);
    if (d == base || (d.length() > base.length() &&
        d.endsWith(String(".") + base))) return true;
  }
  return false;
}

// Decode the first DNS question name. Returns false for malformed packets.
bool dnsReadName(const uint8_t *packet, size_t len, size_t &pos, char *out, size_t outLen) {
  size_t o = 0;
  while (pos < len) {
    uint8_t n = packet[pos++];
    if (n == 0) { if (o == 0) out[o++] = 0; else out[o - 1] = 0; return true; }
    if ((n & 0xC0) != 0 || n > 63 || pos + n > len || o + n + 2 >= outLen) return false;
    for (uint8_t i = 0; i < n; ++i) out[o++] = (char)packet[pos++];
    out[o++] = '.';
  }
  return false;
}

void dnsProxyTask(void *parameter) {
  (void)parameter;
  int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0) { dnsTaskHandle = nullptr; vTaskDelete(nullptr); return; }
  struct sockaddr_in local = {};
  local.sin_family = AF_INET; local.sin_port = htons(53);
  local.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(fd, (struct sockaddr *)&local, sizeof(local)) < 0) {
    close(fd); dnsTaskHandle = nullptr; vTaskDelete(nullptr); return;
  }
  uint8_t packet[1500];
  for (;;) {
    struct sockaddr_in client = {}; socklen_t clen = sizeof(client);
    int n = recvfrom(fd, packet, sizeof(packet), 0, (struct sockaddr *)&client, &clen);
    if (n < 17) { vTaskDelay(1); continue; }
    dnsQueries++;
    uint16_t qd = ((uint16_t)packet[4] << 8) | packet[5];
    size_t qpos = 12; char qname[256] = {0};
    bool parsed = qd > 0 && dnsReadName(packet, (size_t)n, qpos, qname, sizeof(qname)) && qpos + 4 <= (size_t)n;
    if (parsed && domainIsBlocked(qname)) {
      // Return a valid DNS NXDOMAIN response; retain original question.
      packet[2] = 0x81; packet[3] = 0x83;
      packet[6] = packet[7] = packet[8] = packet[9] = packet[10] = packet[11] = 0;
      adblockBlocked++;
      sendto(fd, packet, qpos + 4, 0, (struct sockaddr *)&client, clen);
      continue;
    }
    IPAddress upstream = WiFi.dnsIP();
    if (upstream == IPAddress(0,0,0,0)) upstream = IPAddress(1,1,1,1);
    int uf = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (uf < 0) continue;
    struct timeval tv = {}; tv.tv_sec = 2; tv.tv_usec = 0;
    setsockopt(uf, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct sockaddr_in dns = {}; dns.sin_family = AF_INET; dns.sin_port = htons(53);
    dns.sin_addr.s_addr = inet_addr(upstream.toString().c_str());
    if (sendto(uf, packet, n, 0, (struct sockaddr *)&dns, sizeof(dns)) >= 0) {
      struct sockaddr_in from = {}; socklen_t flen = sizeof(from);
      int rn = recvfrom(uf, packet, sizeof(packet), 0, (struct sockaddr *)&from, &flen);
      if (rn > 0) sendto(fd, packet, rn, 0, (struct sockaddr *)&client, clen);
    }
    close(uf);
  }
}

void startDnsProxy() {
  if (dnsProxyStarted) return;
  BaseType_t ok = xTaskCreatePinnedToCore(dnsProxyTask, "giangdz_dns", 4096, nullptr, 2, &dnsTaskHandle, 0);
  dnsProxyStarted = (ok == pdPASS);
  if (dnsProxyStarted) Serial.println("[ADBLOCK] DNS proxy listening on UDP/53");
  else Serial.println("[ADBLOCK] DNS proxy task creation failed");
}

bool configureApDns() {
  esp_netif_t *apNetif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
  if (!apNetif) {
    setStatus("NO_NETIF", "AP netif not found");
    return false;
  }

  esp_err_t e = esp_netif_dhcps_stop(apNetif);
  (void)e;

  // Advertise the extender itself as DNS so its local Smart AdBlock proxy
  // can filter requests before forwarding allowed queries upstream.
  IPAddress localDns = AP_IP;
  esp_netif_dns_info_t dns = {};
  IP4_ADDR(&dns.ip.u_addr.ip4, localDns[0], localDns[1], localDns[2], localDns[3]);
  dns.ip.type = ESP_IPADDR_TYPE_V4;

  e = esp_netif_set_dns_info(apNetif, ESP_NETIF_DNS_MAIN, &dns);
  if (e != ESP_OK) {
    setStatus("DNS_FAIL", String("set DNS err ") + String((int)e));
    return false;
  }

  uint8_t offerDns = 1;
  e = esp_netif_dhcps_option(apNetif, ESP_NETIF_OP_SET,
                             ESP_NETIF_DOMAIN_NAME_SERVER,
                             &offerDns, sizeof(offerDns));
  if (e != ESP_OK) {
    setStatus("DNS_OFFER_FAIL", String("DHCP DNS err ") + String((int)e));
    return false;
  }

  e = esp_netif_dhcps_start(apNetif);
  if (e != ESP_OK && e != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED) {
    setStatus("DHCP_FAIL", String("DHCP start err ") + String((int)e));
    return false;
  }
  return true;
}

bool enableNat() {
  esp_netif_t *apNetif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
  if (!apNetif) {
    setStatus("NO_NETIF", "WIFI_AP_DEF unavailable");
    return false;
  }
  esp_err_t e = esp_netif_napt_enable(apNetif);
  if (e != ESP_OK) {
    setStatus("NAT_FAIL", String("NAPT err ") + String((int)e));
    return false;
  }
  natReady = true;
  setStatus("NAT_OK", "NAPT enabled on AP");
  return true;
}

void startRepeater() {
  if (cfg.staSsid.isEmpty()) {
    setStatus("NO_STA_CFG", "No upstream SSID saved");
    drawLines("Chua co Wi-Fi goc", "Mo S3-Setup", "192.168.4.1");
    return;
  }

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);

  uint8_t apChannel = 1;
  if (cfg.channelMode == "6") apChannel = 6;
  else if (cfg.channelMode == "11") apChannel = 11;

  bool apStarted = WiFi.softAP(cfg.apSsid.c_str(), cfg.apPass.c_str(), apChannel, false, 8);
  if (!apStarted) {
    setStatus("AP_FAIL", "softAP start failed");
    return;
  }

  startDnsProxy();
  configureApDns();
  startTrafficMonitor();
  drawLines("GIANGDZ EXTENDER", "Connecting STA...", cfg.staSsid, "AP: " + cfg.apSsid);
  WiFi.begin(cfg.staSsid.c_str(), cfg.staPass.c_str());

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 18000) {
    delay(250);
    if (millis() - lastUiMs > 1000) {
      drawLines("GIANGDZ EXTENDER", "Connecting STA...", cfg.staSsid,
                "AP clients: " + String(WiFi.softAPgetStationNum()));
      lastUiMs = millis();
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    setStatus("STA_FAIL", "Upstream Wi-Fi connect timeout");
    drawLines("STA_FAIL", "Khong vao duoc Wi-Fi", "AP van dang phat", "192.168.4.1");
    return;
  }

  setStatus("STA_OK", "STA connected: " + WiFi.localIP().toString());
  configureApDns();
  enableNat();
  previousStaConnected = true;
  drawLines("GIANGDZ EXTENDER", "STA: " + WiFi.localIP().toString(),
            "AP: " + WiFi.softAPIP().toString(), statusCode);
}

void scanWifi() {
  drawLines("Dang quet Wi-Fi...", "Cho mot chut");
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);
  delay(250);
  scanCount = WiFi.scanNetworks(false, true);
  if (scanCount < 0) scanCount = 0;
  if (scanCount > 25) scanCount = 25;
  for (int i = 0; i < scanCount; i++) networks[i] = WiFi.SSID(i);
  WiFi.scanDelete();
  selectedNetwork = 0;
}

bool readCombo(int a, int b, unsigned long holdMs) {
  if (pressed(a) && pressed(b)) {
    unsigned long t = millis();
    while (pressed(a) && pressed(b)) {
      if (millis() - t >= holdMs) {
        while (pressed(a) || pressed(b)) delay(10);
        return true;
      }
      delay(5);
    }
  }
  return false;
}

void startWebConfig() {
  webConfigMode = true;
  natReady = false;
  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
  WiFi.softAP("S3-Setup", "12345678", 1, false, 4);
  startDnsProxy();
  configureApDns();
  setStatus("WEB_CONFIG", "Open http://192.168.4.1");
  startWebServer();
  drawLines("WEB CONFIG", "SSID: S3-Setup", "PASS: 12345678", "192.168.4.1");
}

void keyboardInput(const String &title, String &target, bool isPassword, bool minEight) {
  // Each key is a complete token. This avoids treating spaces inside
  // "SPACE", "DEL" and "DONE" as individual keys.
  const char *keys[] = {
    "a","b","c","d","e","f","g","h","i","j","k","l","m",
    "n","o","p","q","r","s","t","u","v","w","x","y","z",
    "0","1","2","3","4","5","6","7","8","9",
    "-","_","@",".","!","SPACE","DEL","DONE"
  };
  const int keyCount = sizeof(keys) / sizeof(keys[0]);
  int keyPos = 0;
  String value = target;
  unsigned long lastDraw = 0;

  while (true) {
    // The OK+LEFT chord is checked before either individual key.
    if (readCombo(BTN_OK, BTN_LEFT, 30)) {
      target = value;
      return;
    }
    if (readCombo(BTN_LEFT, BTN_RIGHT, 500)) {
      startWebConfig();
      return;
    }

    if (pressed(BTN_LEFT)) {
      keyPos = (keyPos + keyCount - 1) % keyCount;
      while (pressed(BTN_LEFT)) delay(8);
    } else if (pressed(BTN_RIGHT)) {
      keyPos = (keyPos + 1) % keyCount;
      while (pressed(BTN_RIGHT)) delay(8);
    } else if (pressed(BTN_OK)) {
      const char *key = keys[keyPos];
      if (strcmp(key, "SPACE") == 0) {
        value += ' ';
      } else if (strcmp(key, "DEL") == 0) {
        if (value.length() > 0) value.remove(value.length() - 1);
      } else if (strcmp(key, "DONE") == 0) {
        if (!minEight || value.length() >= 8) {
          target = value;
          return;
        }
      } else {
        value += key;
      }
      while (pressed(BTN_OK)) delay(8);
    }

    if (millis() - lastDraw > 180) {
      String shown;
      if (isPassword) {
        for (size_t i = 0; i < value.length(); i++) shown += '*';
      } else {
        shown = value;
      }
      String keyShown = String(keys[keyPos]);
      drawLines(title, shown, "Key: " + keyShown, "OK=chon L/R=doi");
      lastDraw = millis();
    }
    delay(5);
  }
}

void setupWizard() {
  scanWifi();
  if (scanCount == 0) {
    drawLines("Khong tim thay Wi-Fi", "Mo S3-Setup de cai dat", "Nhan L+R 0.5s");
    return;
  }

  while (true) {
    if (readCombo(BTN_LEFT, BTN_RIGHT, 500)) {
      startWebConfig();
      return;
    }
    if (readCombo(BTN_OK, BTN_LEFT, 30)) {
      break;
    } else if (pressed(BTN_LEFT)) {
      selectedNetwork = (selectedNetwork + scanCount - 1) % scanCount;
      while (pressed(BTN_LEFT)) delay(8);
    } else if (pressed(BTN_RIGHT)) {
      selectedNetwork = (selectedNetwork + 1) % scanCount;
      while (pressed(BTN_RIGHT)) delay(8);
    } else if (pressed(BTN_OK)) {
      cfg.staSsid = networks[selectedNetwork];
      while (pressed(BTN_OK)) delay(8);
      break;
    }

    int first = selectedNetwork > 2 ? selectedNetwork - 2 : 0;
    String l1 = String("> ") + networks[selectedNetwork];
    String l2 = scanCount > 1 ? networks[(selectedNetwork + 1) % scanCount] : "";
    String l3 = scanCount > 2 ? networks[(selectedNetwork + 2) % scanCount] : "";
    drawLines("Chon Wi-Fi goc", l1, l2, l3);
    delay(120);
  }

  if (cfg.staSsid.isEmpty()) cfg.staSsid = networks[selectedNetwork];
  keyboardInput("Nhap pass Wi-Fi goc", cfg.staPass, true, false);
  keyboardInput("Ten Wi-Fi phat", cfg.apSsid, false, false);
  keyboardInput("Pass Wi-Fi phat", cfg.apPass, true, true);
  saveConfig();
}

void updateDisplay() {
  if (!oledReady || webConfigMode || millis() - lastUiMs < 1000) return;
  lastUiMs = millis();
  if (millis() - lastOledPageMs >= 3500) {
    oledPage = (oledPage + 1) % 2;
    lastOledPageMs = millis();
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0); display.println("GIANGDZ EXTENDER");
  if (oledPage == 0) {
    display.setCursor(0, 8);  display.printf("RX: %s", trafficReady ? (String(rxRate / 1024.0f, 1) + " KB/s").c_str() : "N/A");
    display.setCursor(0, 16); display.printf("UP: %s", trafficReady ? (String(upRate / 1024.0f, 1) + " KB/s").c_str() : "N/A");
    display.setCursor(0, 24); display.printf("AP Out: %s", trafficReady ? (String(apOutRate / 1024.0f, 1) + " KB/s").c_str() : "N/A");
    display.setCursor(0, 32); display.printf("Clients: %u", (unsigned)WiFi.softAPgetStationNum());
    display.setCursor(0, 40); display.printf("CPU: %.1f C", temperatureRead());
    display.setCursor(0, 48); display.printf("NAT: %s", natReady ? "ACTIVE" : "OFF");
    display.setCursor(0, 56); display.printf("Traffic: %s", trafficReady ? "OK" : "N/A");
  } else {
    String staLine = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "Disconnected";
    display.setCursor(0, 12); display.println("STA: " + staLine);
    display.setCursor(0, 24); display.println("AP: " + WiFi.softAPIP().toString());
    display.setCursor(0, 36); display.println("Clients: " + String(WiFi.softAPgetStationNum()));
    display.setCursor(0, 48); display.println("Status: " + statusCode);
  }
  display.display();
}

// Phone setup mode trigger:
// Wire GPIO11 to GPIO12. GPIO11 is held LOW as an output and GPIO12
// is an INPUT_PULLUP. A jumper between them pulls GPIO12 LOW.
// Remove the jumper to boot into normal repeater mode.
bool phoneSetupJumperDetected() {
  pinMode(11, OUTPUT);
  digitalWrite(11, LOW);
  pinMode(12, INPUT_PULLUP);
  delay(30);
  bool detected = (digitalRead(12) == LOW);
  // Restore GPIO11 to a non-driving input after sampling.
  pinMode(11, INPUT);
  pinMode(12, INPUT);
  return detected;
}

void setup() {
  Serial.begin(115200);
  loadConfig();
  rgbBegin();
  pinMode(BTN_LEFT, INPUT_PULLUP);
  pinMode(BTN_RIGHT, INPUT_PULLUP);
  pinMode(BTN_OK, INPUT_PULLUP);

  Wire.begin(OLED_SDA, OLED_SCL);
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledReady) drawLines("GIANGDZ EXTENDER", "Starting...");

  if (phoneSetupJumperDetected()) {
    startWebConfig();
    return;
  }

  if (readCombo(BTN_LEFT, BTN_RIGHT, 500)) {
    startWebConfig();
    return;
  }

  if (cfg.staSsid.isEmpty()) {
    setupWizard();
    if (webConfigMode) return;
    if (cfg.staSsid.isEmpty()) {
      startWebConfig();
      return;
    }
  }

  startRepeater();
  startWebServer();
}

void loop() {
  if (webConfigMode) {
    server.handleClient();
    if (shouldRestart || otaRestartPending) {
      delay(700);
      ESP.restart();
    }
    updateDisplay();
    rgbService();
    return;
  }

  if (readCombo(BTN_LEFT, BTN_RIGHT, 500)) {
    startWebConfig();
    return;
  }

  bool staConnectedNow = (WiFi.status() == WL_CONNECTED);
  if (!staConnectedNow) {
    natReady = false;
    previousStaConnected = false;
  }
  if (!staConnectedNow && !cfg.staSsid.isEmpty() &&
      millis() - lastReconnectMs > 12000) {
    lastReconnectMs = millis();
    setStatus("STA_RETRY", "Reconnecting upstream");
    WiFi.disconnect();
    WiFi.begin(cfg.staSsid.c_str(), cfg.staPass.c_str());
  }

  if (staConnectedNow && !previousStaConnected) {
    previousStaConnected = true;
    setStatus("STA_OK", "STA connected: " + WiFi.localIP().toString());
    configureApDns();
    if (enableNat()) startTrafficMonitor();
  } else if (staConnectedNow && !natReady) {
    if (configureApDns() && enableNat()) startTrafficMonitor();
  }

  sampleTraffic();
  server.handleClient();
  updateDisplay();
  rgbService();

  if (millis() - lastStatsMs > 1000) {
    lastStatsMs = millis();
    Serial.printf("STA=%d AP_clients=%d CPU=%.1f NAT=%d STATUS=%s\n",
      WiFi.status(), WiFi.softAPgetStationNum(), temperatureRead(),
      natReady ? 1 : 0, statusCode.c_str());
  }

  if (shouldRestart || otaRestartPending) {
    delay(700);
    ESP.restart();
  }
}
