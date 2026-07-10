// =============================================================================
//  ESPNowManager — DUAL-ROLE example (passive AND active at the same time)
//
//  This is the interesting one for the robot: it is simultaneously
//    • PASSIVE toward an upstream controller (advertises + accepts an incoming
//      pairing, e.g. from the 4D joystick), and
//    • ACTIVE toward downstream tools (periodically scans and auto-connects to
//      any advertiser whose name contains "Tool").
//  Both live in the multi-peer session table at once, so a joystick command can
//  arrive and a tool command can go out without dropping either link.
//
//  Wiring: just power + USB-Serial.
//
//  Try it with: one Active example (the "controller") pairing INTO this board,
//  and one Passive example named "...Tool" that this board discovers and pairs
//  WITH — three boards, two simultaneous sessions on this one.
// =============================================================================

#include <Arduino.h>
#include <ESPNowManager.h>

ESPNowManager espNow;

#define ADVERTISE_WINDOW_MS 60000UL   // stay reachable for an upstream controller
#define SCAN_WINDOW_MS       4000UL
#define SCAN_EVERY_MS       10000UL
#define TOOL_NAME_MATCH     "Tool"     // only auto-connect to tools

unsigned long lastScan = 0;

void onPaired(const uint8_t* mac, const char* name) {
    Serial.printf("[Dual] + paired '%s'  → %u active session(s)\n",
                  (name && name[0]) ? name : "?", espNow.getActivePeerCount());
}

void onLost(const uint8_t* mac) {
    Serial.printf("[Dual] - lost peer  → %u active session(s)\n",
                  espNow.getActivePeerCount());
}

void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    // A real hub would inspect `mac` to tell upstream (controller) traffic apart
    // from downstream (tool) traffic and relay/act accordingly.
    const char* pn = espNow.getPeerName(mac);
    Serial.printf("[Dual] %d byte(s) from '%s'\n", len, (pn && pn[0]) ? pn : "?");
}

void setup() {
    Serial.begin(115200);
    delay(600);

    espNow.setDeviceName("Robot-Hub");
    espNow.setPairedCallback(onPaired);
    espNow.setConnectionLostCallback(onLost);
    espNow.setUserRecvCallback(onRecv);
    espNow.begin();

    // Passive toward an upstream controller …
    espNow.startPassivePairing(ADVERTISE_WINDOW_MS);
    // … active toward tools is driven from loop() (scan + auto-connect).
    Serial.println("\n[Dual] Advertising to controllers AND scanning for tools.");
}

void loop() {
    espNow.update();

    // Kick off a fresh tool scan every SCAN_EVERY_MS
    if (!espNow.isScanning() && millis() - lastScan > SCAN_EVERY_MS) {
        lastScan = millis();
        espNow.startActiveScan(SCAN_WINDOW_MS);
    }

    // When a scan window closes, connect once to any new matching tool
    static bool wasScanning = false;
    if (wasScanning && !espNow.isScanning()) {
        const discovered_t* d = espNow.getDiscoveredList();
        for (uint8_t i = 0; i < espNow.getDiscoveredCount(); i++) {
            if (strstr(d[i].name, TOOL_NAME_MATCH) && !espNow.isPairedWith(d[i].mac)) {
                Serial.printf("[Dual] Found tool '%s' — connecting.\n", d[i].name);
                espNow.pairWith(d[i].mac);
            }
        }
        espNow.clearDiscovered();
    }
    wasScanning = espNow.isScanning();
}
