#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "esp_camera.h"

// ============ YOUR NETWORK ============
const char* WIFI_SSID = "x";
const char* WIFI_PASS = "x";
const char* HOSTNAME  = "xiao";        // -> http://xiao.local

// ============ ORIENTATION ============
// Both 1 = full 180 rotation. If the image ends up right-way-up but
// mirrored left-to-right, set HMIRROR to 0.
#define CAM_VFLIP    1
#define CAM_HMIRROR  1

// ============ XIAO ESP32S3 Sense camera pins (OV2640) ============
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

WebServer server(80);
bool cameraOK   = false;
bool streaming  = false;

// ---------------------------------------------------------------- web page
static const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>XIAO S3 Cam</title>
<style>
 body{margin:0;background:#111;color:#eee;font-family:system-ui,sans-serif;text-align:center}
 h2{font-weight:400;padding:12px 0;margin:0;font-size:1.1rem}
 img{max-width:100%;height:auto;border-radius:8px;background:#000;min-height:120px}
 button{margin:14px;padding:10px 18px;font-size:1rem;border:0;border-radius:6px;
        background:#2b6cb0;color:#fff}
 button:disabled{background:#444;color:#888}
 #msg{min-height:1.4em;color:#6cf;font-size:.9rem;padding-bottom:16px}
</style></head><body>
<h2>XIAO ESP32S3 Sense</h2>
<img id="cam" src="/stream" alt="stream">
<div><button id="btn" onclick="grab()">Save a still</button></div>
<div id="msg"></div>
<script>
const cam = document.getElementById('cam');
const msg = document.getElementById('msg');
const btn = document.getElementById('btn');

async function grab(){
  btn.disabled = true;
  msg.textContent = 'Hold the camera still...';

  // Stop the MJPEG stream first. The server is single-threaded, so the
  // capture request cannot be served while the stream loop is running.
  cam.src = '';
  await new Promise(r => setTimeout(r, 300));

  try {
    const res  = await fetch('/capture?t=' + Date.now());
    if (!res.ok) throw new Error('HTTP ' + res.status);
    const blob = await res.blob();
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'capture.jpg';
    a.click();
    URL.revokeObjectURL(a.href);
    msg.textContent = 'Saved.';
  } catch (e) {
    msg.textContent = 'Capture failed: ' + e.message;
  }

  cam.src = '/stream?t=' + Date.now();   // resume
  btn.disabled = false;
  setTimeout(() => msg.textContent = '', 2500);
}
</script>
</body></html>
)rawliteral";

// ---------------------------------------------------------------- camera
bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk  = XCLK_GPIO_NUM;   c.pin_pclk  = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;  c.pin_href  = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn  = PWDN_GPIO_NUM;   c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    Serial.println("PSRAM found -> SVGA 800x600");
    c.frame_size   = FRAMESIZE_SVGA;
    c.jpeg_quality = 12;              // lower number = better quality
    c.fb_count     = 2;
    c.fb_location  = CAMERA_FB_IN_PSRAM;
    c.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("NO PSRAM -> falling back to QVGA 320x240");
    c.frame_size   = FRAMESIZE_QVGA;
    c.jpeg_quality = 15;
    c.fb_count     = 1;
    c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED: 0x%x\n", err);
    Serial.println("0x105 usually = ribbon cable not seated. Reseat it.");
    return false;
  }

  // Orientation is done in the sensor itself — costs no CPU time.
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s,   CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
    Serial.printf("Orientation set: vflip=%d hmirror=%d\n",
                  CAM_VFLIP, CAM_HMIRROR);
  }

  Serial.println("Camera ready.");
  return true;
}

// ---------------------------------------------------------------- wifi scan
void scanNetworks() {
  Serial.println("\n--- Scanning for 2.4GHz networks ---");
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  int n = WiFi.scanNetworks();
  if (n <= 0) {
    Serial.println("NOTHING FOUND. Check the U.FL antenna is clicked on.");
  } else {
    Serial.printf("%d networks found:\n", n);
    for (int i = 0; i < n; i++) {
      Serial.printf("  %2d) %-32s  RSSI %4d  ch%2d  %s\n",
                    i + 1,
                    WiFi.SSID(i).c_str(),
                    WiFi.RSSI(i),
                    WiFi.channel(i),
                    WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "open" : "enc");
    }
  }
  Serial.println("--- end scan ---\n");
  WiFi.scanDelete();
}

// ---------------------------------------------------------------- handlers
void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

void handleCapture() {
  unsigned long t0 = millis();

  Serial.println("\n================================");
  Serial.println(">>> CAPTURE REQUESTED");
  Serial.println(">>> HOLD THE CAMERA STILL - do not move the XIAO");
  Serial.println("================================");

  // Discard stale buffered frames so we get a genuinely fresh image.
  for (int i = 0; i < 2; i++) {
    camera_fb_t* stale = esp_camera_fb_get();
    if (stale) esp_camera_fb_return(stale);
  }
  Serial.printf("  [%4lu ms] buffers flushed\n", millis() - t0);

  delay(300);   // let auto-exposure / white balance settle
  Serial.printf("  [%4lu ms] exposure settled\n", millis() - t0);

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("  !! frame grab FAILED");
    server.send(500, "text/plain", "capture failed");
    return;
  }
  Serial.printf("  [%4lu ms] frame grabbed: %ux%u, %u bytes\n",
                millis() - t0, fb->width, fb->height, fb->len);

  server.sendHeader("Content-Disposition", "inline; filename=capture.jpg");
  server.setContentLength(fb->len);
  server.send(200, "image/jpeg", "");
  server.client().write(fb->buf, fb->len);
  esp_camera_fb_return(fb);

  Serial.printf("  [%4lu ms] sent to browser\n", millis() - t0);
  Serial.println(">>> CAPTURE DONE - safe to move again\n");
}

void handleStream() {
  Serial.println(">>> stream client connected");
  streaming = true;

  WiFiClient client = server.client();
  client.print("HTTP/1.1 200 OK\r\n"
               "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
               "Cache-Control: no-cache\r\n\r\n");

  unsigned long frames = 0;
  while (client.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) break;

    client.printf("--frame\r\nContent-Type: image/jpeg\r\n"
                  "Content-Length: %u\r\n\r\n", fb->len);
    client.write(fb->buf, fb->len);
    client.print("\r\n");

    esp_camera_fb_return(fb);
    frames++;
    delay(1);                  // let the WiFi stack breathe
  }

  streaming = false;
  Serial.printf(">>> stream client disconnected after %lu frames\n", frames);
}

// ---------------------------------------------------------------- setup
void setup() {
  Serial.begin(115200);

  // native USB needs time to enumerate; don't block forever if unplugged
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 4000) delay(50);
  delay(500);
  Serial.println("\n\n=== XIAO ESP32S3 Sense booting ===");

  cameraOK = startCamera();

  scanNetworks();

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to "); Serial.println(WIFI_SSID);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("WiFi FAILED, status=%d\n", WiFi.status());
    Serial.println("status=1 means the SSID was not seen at all - compare");
    Serial.println("your SSID against the scan list above. The ESP32-S3 is");
    Serial.println("2.4GHz only; a 5GHz-only network will never appear.");
  } else {
    Serial.print("Connected.  IP: "); Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");           Serial.println(WiFi.RSSI());

    if (MDNS.begin(HOSTNAME)) {
      MDNS.addService("http", "tcp", 80);
      Serial.printf("mDNS up -> http://%s.local\n", HOSTNAME);
    }
  }

  server.on("/", handleRoot);
  server.on("/stream",  HTTP_GET, handleStream);
  server.on("/capture", HTTP_GET, handleCapture);
  server.begin();
  Serial.println("HTTP server started.");
}

// ---------------------------------------------------------------- loop
void loop() {
  server.handleClient();

  // Reprint the address every 5s so opening the monitor late still works.
  // Suppressed while streaming so it doesn't spam the capture log.
  static unsigned long last = 0;
  if (!streaming && millis() - last > 5000) {
    last = millis();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print(">>> Open:  http://");
      Serial.print(WiFi.localIP());
      Serial.printf("   (or http://%s.local)", HOSTNAME);
      if (!cameraOK) Serial.print("   [CAMERA FAILED]");
      Serial.println();
    } else {
      Serial.printf(">>> WiFi down, status=%d - retrying\n", WiFi.status());
      if (WiFi.status() == WL_NO_SSID_AVAIL) {
        WiFi.begin(WIFI_SSID, WIFI_PASS);   // full restart of the attempt
      } else {
        WiFi.reconnect();
      }
    }
  }
}
