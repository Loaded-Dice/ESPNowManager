// =============================================================================
//  ESPNowManager — ACTIVE (scanner) example
//
//  Role in the system: the device that INITIATES pairing (a joystick, or a
//  robot controller choosing an end-effector). It scans for advertisers, lists
//  what it found over Serial, lets you pick one, then drives the handshake.
//
//  Wiring: just power + USB-Serial. No extra components required.
//
//  Serial commands:  's' = scan again    0-9 = pair with that discovery index
//
//  Pair this with the Passive_ESPNowManager example on a second board.
// =============================================================================

#include <Arduino.h>
#include <ESPNowManager.h>

#define SUB_NUMBER   0x01
#define SUB_FIZZBUZZ 0x02
struct payload_number_t   { uint8_t subtype; int32_t number; };
struct payload_fizzbuzz_t { uint8_t subtype; char    answer[16]; };

ESPNowManager espNow;

#define SCAN_WINDOW_MS   8000UL
#define SEND_INTERVAL_MS 2000UL

unsigned long lastSend = 0;
int32_t       counter  = 0;

void onPaired(const uint8_t* mac, const char* name) {
    Serial.printf("[Active] Paired with '%s'. Active sessions: %u\n",
                  (name && name[0]) ? name : "?", espNow.getActivePeerCount());
}

void onLost(const uint8_t* mac) {
    Serial.printf("[Active] Peer lost. Active sessions: %u\n",
                  espNow.getActivePeerCount());
}

void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    if (len >= 1 && data[0] == SUB_FIZZBUZZ && len >= (int)sizeof(payload_fizzbuzz_t)) {
        const payload_fizzbuzz_t* fb = (const payload_fizzbuzz_t*)data;
        const char* pn = espNow.getPeerName(mac);
        Serial.printf("[Active] reply from '%s': \"%s\"  (%d dBm)\n",
                      (pn && pn[0]) ? pn : "?", fb->answer, espNow.getRssi(mac));
    }
}

void listDiscovered() {
    uint8_t n = espNow.getDiscoveredCount();
    const discovered_t* d = espNow.getDiscoveredList();
    Serial.printf("\n── %u advertiser(s) found ─────────────────\n", n);
    for (uint8_t i = 0; i < n; i++) {
        Serial.printf("  [%u] %-16s %02X:%02X:%02X:%02X:%02X:%02X  %d dBm\n",
                      i, d[i].name,
                      d[i].mac[0], d[i].mac[1], d[i].mac[2],
                      d[i].mac[3], d[i].mac[4], d[i].mac[5], d[i].rssi);
    }
    Serial.println("Type an index (0-9) to pair, or 's' to scan again.");
}

void setup() {
    Serial.begin(115200);
    delay(600);

    espNow.setDeviceName("Robot-Controller");
    espNow.setPairedCallback(onPaired);
    espNow.setConnectionLostCallback(onLost);
    espNow.setUserRecvCallback(onRecv);
    espNow.begin();

    Serial.println("\n[Active] Scanning for advertisers...");
    espNow.startActiveScan(SCAN_WINDOW_MS);
}

void loop() {
    espNow.update();

    // Print the discovery list once the scan window closes
    static bool wasScanning = false;
    if (wasScanning && !espNow.isScanning()) listDiscovered();
    wasScanning = espNow.isScanning();

    if (Serial.available()) {
        char c = Serial.read();
        if (c == 's') {
            Serial.println("[Active] Scanning...");
            espNow.startActiveScan(SCAN_WINDOW_MS);
        } else if (c >= '0' && c <= '9') {
            uint8_t idx = c - '0';
            if (espNow.pairWith(idx)) Serial.printf("[Active] Pairing with #%u...\n", idx);
            else                      Serial.println("[Active] Invalid index.");
        }
    }

    // Once paired, poll every peer with a number and let them FizzBuzz it
    if (espNow.isPaired() && millis() - lastSend >= SEND_INTERVAL_MS) {
        lastSend = millis();
        payload_number_t pkt;
        pkt.subtype = SUB_NUMBER;
        pkt.number  = counter;
        espNow.sendDataAll((uint8_t*)&pkt, sizeof(pkt));   // broadcast to all peers
        counter = (counter + 1) % 100;
    }
}
