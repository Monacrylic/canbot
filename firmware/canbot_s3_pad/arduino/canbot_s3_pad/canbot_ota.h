// CanBot S3: WiFi + over-the-air firmware upload (ArduinoOTA), so new firmware goes in without the USB cable.
//
// WiFi name and password live in the S3's own flash (NVS, namespace "wifi"), never in a source file. Set them once
// over the USB console with 'wifi set' (2.4 GHz networks only). 'wifi' shows the status and IP, 'wifi off' forgets.
//
// The OTA password comes from src/ota_secret.h (local only, not shared; copy ota_secret.example.h). Without that file
// OTA stays off. The PC side reads the same file through ota_auth.py, so 'pio run -e ota -t upload' just works.
//
// Uploads are only accepted while the robot is idle (loop() is running): not mid-walk or mid sit/stand. The servos keep
// holding their pose during the upload and the reboot.
//
// The host tests (test/stub) have no WiFi: there this whole file compiles to no-ops.
#pragma once

#if __has_include(<ArduinoOTA.h>)
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#if __has_include("ota_secret.h")
#include "ota_secret.h"
#endif

void otaStarting();   // in main.cpp: LED + message when an upload begins

namespace ota {
const char* HOST = "canbot";   // -> canbot.local
bool started = false, haveCreds = false;
uint32_t lastNote = 0;
WiFiServer telnet(23);         // wireless console: telnet canbot.local (same commands as USB)
WiFiClient tc;
}  // namespace ota

// Console output to USB serial and, when connected, the telnet client. Use Con.print/println/printf everywhere.
class ConOut : public Print {
 public:
  size_t write(uint8_t b) override { Serial.write(b); if (ota::tc && ota::tc.connected()) ota::tc.write(b); return 1; }
  size_t write(const uint8_t* b, size_t n) override {
    Serial.write(b, n); if (ota::tc && ota::tc.connected()) ota::tc.write(b, n); return n;
  }
};
ConOut Con;
inline int conAvailable() { return Serial.available() + ((ota::tc && ota::tc.connected()) ? ota::tc.available() : 0); }
inline int conRead() {
  if (Serial.available()) return Serial.read();
  if (ota::tc && ota::tc.connected() && ota::tc.available()) return ota::tc.read();
  return -1;
}

namespace ota {

void loadAndConnect() {
  Preferences p;
  p.begin("wifi", true);
  String ss = p.getString("ssid", ""), pw = p.getString("pass", "");
  p.end();
  haveCreds = ss.length() > 0;
  if (!haveCreds) { WiFi.mode(WIFI_OFF); return; }
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOST);
  WiFi.setAutoReconnect(true);
  // Modem sleep stays ON (the default): the radio is shared with Bluetooth, and the core aborts if both run without it.
  WiFi.begin(ss.c_str(), pw.c_str());
}

void begin() {
#ifndef CANBOT_OTA_PASS
  Con.println("OTA off: no src/ota_secret.h (see ota_secret.example.h)");
  return;
#endif
  loadAndConnect();
  if (!haveCreds) Con.println("WiFi: not set up. Type 'wifi set' to enable wireless uploads.");
}

void startOta() {
#ifdef CANBOT_OTA_PASS
  ArduinoOTA.setHostname(HOST);
  ArduinoOTA.setPassword(CANBOT_OTA_PASS);
  ArduinoOTA.onStart([]() { otaStarting(); });
  ArduinoOTA.onEnd([]() { Con.println("\nOTA: upload done, restarting"); });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    static int lastPct = -1; int pct = total ? done * 100 / total : 0;
    if (pct / 10 != lastPct / 10) { Con.printf("OTA %d%%\n", pct); lastPct = pct; }
  });
  ArduinoOTA.onError([](ota_error_t e) { Con.printf("OTA error %u (upload failed, old firmware kept)\n", e); });
  ArduinoOTA.begin();
  telnet.begin();
  telnet.setNoDelay(true);
  started = true;
  Con.printf("WiFi: connected, IP %s. Wireless upload: pio run -e ota -t upload\n", WiFi.localIP().toString().c_str());
#endif
}

// Called from loop() while idle.
void handle() {
#ifdef CANBOT_OTA_PASS
  if (!haveCreds) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (!started) startOta();
    ArduinoOTA.handle();
    if (telnet.hasClient()) {
      if (tc && tc.connected()) tc.stop();          // one client at a time: the newest wins
      tc = telnet.available();
      tc.print("CanBot console (same commands as USB, 'help')\r\n");
    }
  }
#endif
}

void status() {
#ifndef CANBOT_OTA_PASS
  Con.println("OTA off: this build has no src/ota_secret.h");
#endif
  Con.printf("firmware built %s %s\n", __DATE__, __TIME__);
  if (!haveCreds) { Con.println("WiFi: not set up ('wifi set')"); return; }
  if (WiFi.status() == WL_CONNECTED)
    Con.printf("WiFi: connected to %s, IP %s, signal %d dBm, OTA host %s.local\n",
                  WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), WiFi.RSSI(), HOST);
  else Con.printf("WiFi: not connected (status %d). Wrong password, or a 5 GHz-only network?\n", (int)WiFi.status());
}

void setCreds(const String& ss, const String& pw) {
  Preferences p;
  p.begin("wifi", false);
  if (ss.length()) { p.putString("ssid", ss); p.putString("pass", pw); }
  else { p.remove("ssid"); p.remove("pass"); }
  p.end();
  WiFi.disconnect(true);
  delay(100);
  if (ss.length()) Con.println("WiFi saved, connecting... ('wifi' to check)");
  else Con.println("WiFi forgotten, radio off");
#ifdef CANBOT_OTA_PASS
  loadAndConnect();
#endif
}
}  // namespace ota

#else   // host tests: no WiFi
#define Con Serial
inline int conAvailable() { return Serial.available(); }
inline int conRead() { return Serial.read(); }
namespace ota {
inline void begin() {}
inline void handle() {}
inline void status() {}
inline void setCreds(const String&, const String&) {}
}
#endif
