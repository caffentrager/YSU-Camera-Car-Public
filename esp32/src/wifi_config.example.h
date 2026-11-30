// Copy this file to wifi_config.h (same folder) and fill in your Wi-Fi. wifi_config.h is not committed.
// List as many networks as you like; at boot the board scans and joins the strongest one it knows. Networks can also be
// added later on the bench page (stored in flash, up to 5), no rebuild needed.
// With none in reach the board starts its own access point: join AP_SSID and open http://192.168.4.1/
#pragma once

#define WIFI_NETWORKS { \
  {"", ""},             /* {"home", "password"}, {"phone hotspot", "password"}, ... (an empty name is ignored) */ \
}
#define AP_SSID "tracer-cam"
#define AP_PASS "tracer1234"        // at least 8 characters
#define HOSTNAME "tracer-cam"       // http://tracer-cam.local/ when mDNS works on your network
