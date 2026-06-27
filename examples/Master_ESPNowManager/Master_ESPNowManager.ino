// =============================================================================
//  ESPNowManager — Master Example (generic ESP32, no special hardware needed)
//
//  Wiring: just power + USB-Serial. No extra components required.
//
//  Behaviour:
//    1. Prints EEPROM peer list to Serial on boot.
//    2. Empty list  → auto-pairing immediately.
//       Known peers → tries to connect to most-recently-used peer (index 0).
//                     Falls back to auto-pairing after CONNECT_TIMEOUT_MS.
//    3. Once paired, sends an incrementing number 0–99 every 2 s.
//    4. Slave replies with the FizzBuzz result; master prints it + RSSI.
//    5. Every ~30 s the master randomly picks a new duo-name and tells the slave.
//       When the slave notices the partner changed its name it follows suit —
//       and vice-versa. Good for demonstrating live alias updates.
// =============================================================================

#include <Arduino.h>
#include <ESPNowManager.h>

// ── User payload sub-types ────────────────────────────────────────────────────
// Every user frame starts with a 1-byte sub-type so both sides can share
// MSG_NES_COMMAND without ambiguity.
#define SUB_NUMBER   0x01   // master → slave : int32_t number
#define SUB_FIZZBUZZ 0x02   // slave  → master: null-terminated string

struct payload_number_t {
    uint8_t subtype;   // SUB_NUMBER
    int32_t number;
};

struct payload_fizzbuzz_t {
    uint8_t subtype;   // SUB_FIZZBUZZ
    char    answer[16];
};

// ── Famous duo names — master always [x][0], slave always [x][1] ─────────────
const char* duoNames[7][2] = {
    {"Bonny",   "Clyde"},
    {"Ernie",   "Bert"},
    {"Tom",     "Jerry"},
    {"Laurel",  "Hardy"},
    {"Abbott",  "Costello"},
    {"Starsky", "Hutch"},
    {"Holmes",  "Watson"}
};
uint8_t currentDuo = 0;

// ── ESPNowManager ─────────────────────────────────────────────────────────────
ESPNowManager espNow(MASTER);

// ── Timing ───────────────────────────────────────────────────────────────────
#define CONNECT_TIMEOUT_MS  8000UL
#define SEND_INTERVAL_MS    2000UL
#define RENAME_INTERVAL_MS  30000UL

unsigned long connectAttemptStart = 0;
bool          waitingForLastPeer  = false;
unsigned long lastSendMs          = 0;
unsigned long lastRenameMs        = 0;
int32_t       counter             = 0;

// ── Helper: print the EEPROM peer list ───────────────────────────────────────
void printPeerList() {
    Serial.println();
    Serial.println("┌─────────────────────────────────────────┐");
    Serial.printf ("│  Known peers in EEPROM: %-3d              │\n",
                   espNow.getPeerCount());
    Serial.println("├─────────────────────────────────────────┤");
    if (espNow.getPeerCount() == 0) {
        Serial.println("│  (empty)                                │");
    } else {
        const peer_entry_t* list = espNow.getPeerList();
        for (uint8_t i = 0; i < espNow.getPeerCount(); i++) {
            Serial.printf("│  [%d] %-12s  %02X:%02X:%02X:%02X:%02X:%02X  │\n",
                          i, list[i].name,
                          list[i].mac[0], list[i].mac[1], list[i].mac[2],
                          list[i].mac[3], list[i].mac[4], list[i].mac[5]);
        }
    }
    Serial.println("└─────────────────────────────────────────┘");
    Serial.println();
}

// ── Helper: randomly pick a new duo ──────────────────────────────────────────
void pickNewDuo() {
    uint8_t newDuo;
    do { newDuo = (uint8_t)random(7); } while (newDuo == currentDuo);

    char oldName[ESPNOW_NAME_LEN];
    strncpy(oldName, espNow.getDeviceName(), ESPNOW_NAME_LEN - 1);
    oldName[ESPNOW_NAME_LEN - 1] = '\0';

    currentDuo = newDuo;
    espNow.setDeviceName(duoNames[currentDuo][0]);

    Serial.printf("[%s → %s] I grew tired of being '%s'... "
                  "My new name is '%s'. "
                  "Let's see if my partner catches on.\n",
                  oldName, espNow.getDeviceName(), oldName, espNow.getDeviceName());
}

// ── ESPNowManager callbacks ───────────────────────────────────────────────────
void onConnectionLost() {
    Serial.printf("\n[%s] !! Connection lost !! Starting auto-pairing...\n\n",
                  espNow.getDeviceName());
    waitingForLastPeer = false;
}

void onDataReceived(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 1) return;

    if (data[0] == SUB_FIZZBUZZ && len >= (int)sizeof(payload_fizzbuzz_t)) {
        const payload_fizzbuzz_t* fb = (const payload_fizzbuzz_t*)data;
        int8_t rssi = espNow.getRssi(mac);

        Serial.printf("[%s] '%s' replied: It's \"%s\"!  "
                      "(RSSI: %d dBm, last seen: %lu ms ago)\n",
                      espNow.getDeviceName(),
                      espNow.getPeerName(),
                      fb->answer,
                      rssi,
                      millis() - espNow.getLastRecvMs());

        // ── Detect if the slave quietly changed its name ──────────────────────
        // The library updates getPeerName() automatically via NAME_RESPONSE.
        const char* expectedPartner = duoNames[currentDuo][1];
        if (strlen(espNow.getPeerName()) > 0 &&
            strncmp(espNow.getPeerName(), expectedPartner, ESPNOW_NAME_LEN) != 0) {

            for (uint8_t d = 0; d < 7; d++) {
                if (strncmp(espNow.getPeerName(), duoNames[d][1], ESPNOW_NAME_LEN) == 0) {
                    Serial.printf("[%s] Hm... '%s' changed their name to '%s'. "
                                  "Then my new name shall be '%s'.\n",
                                  espNow.getDeviceName(),
                                  duoNames[currentDuo][0],
                                  espNow.getPeerName(),
                                  duoNames[d][0]);
                    currentDuo = d;
                    espNow.setDeviceName(duoNames[d][0]);
                    break;
                }
            }
        }
    }
}

// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(600);
    randomSeed(esp_random());

    currentDuo = (uint8_t)random(7);

    Serial.println("\n╔══════════════════════════════════════════╗");
    Serial.println("║   ESPNowManager — Master Example         ║");
    Serial.println("╚══════════════════════════════════════════╝");

    espNow.setDeviceName(duoNames[currentDuo][0]);
    Serial.printf("[Setup] My name is '%s' (duo: %s & %s)\n",
                  espNow.getDeviceName(),
                  duoNames[currentDuo][0], duoNames[currentDuo][1]);

    // RSSI: capture at most once per second
    espNow.enableRssi(true);
    espNow.rssiDelay(1000);

    // Keepalive tuning
    espNow.aliveTimeoutMs     = 6000;
    espNow.aliveResponseMs    = 2000;
    espNow.repairingTimeoutMs = 15000;
    espNow.masterMaxRetries   = 3;

    espNow.setUserRecvCallback(onDataReceived);
    espNow.setConnectionLostCallback(onConnectionLost);

    espNow.begin();

    printPeerList();

    if (espNow.getPeerCount() > 0) {
        Serial.printf("[Setup] Last known peer: '%s'. Trying to connect...\n",
                      espNow.getPeerList()[0].name);
        espNow.connectOne((uint8_t)0);
        connectAttemptStart = millis();
        waitingForLastPeer  = true;
    } else {
        Serial.println("[Setup] No peers known. Starting auto-pairing — "
                       "flash the slave and wait for it to appear.");
        espNow.startPairingMode();
    }

    lastRenameMs = millis();
    lastSendMs   = millis();
}

// =============================================================================
void loop() {
    espNow.update();

    // ── Dead? Restart. ────────────────────────────────────────────────────────
    if (espNow.isDead()) {
        Serial.println("[Loop] ESP-NOW stopped. Restarting in 3 s...");
        delay(3000);
        espNow.begin();
        espNow.startPairingMode();
        waitingForLastPeer = false;
        return;
    }

    // ── Waiting for last known peer ───────────────────────────────────────────
    if (waitingForLastPeer && !espNow.isPaired()) {
        if (millis() - connectAttemptStart > CONNECT_TIMEOUT_MS) {
            Serial.println("[Loop] Last peer did not show up. "
                           "Starting auto-pairing instead.");
            espNow.startPairingMode();
            waitingForLastPeer = false;
        }
        return;
    }

    if (!espNow.isPaired()) return;

    // ── Send number every SEND_INTERVAL_MS ───────────────────────────────────
    if (millis() - lastSendMs >= SEND_INTERVAL_MS) {
        lastSendMs = millis();

        payload_number_t pkt;
        pkt.subtype = SUB_NUMBER;
        pkt.number  = counter;

        Serial.printf("[%s] Asking '%s': what is %d?\n",
                      espNow.getDeviceName(), espNow.getPeerName(), counter);

        if (!espNow.sendData((uint8_t*)&pkt, sizeof(pkt))) {
            Serial.println("[Loop] sendData() returned false — will retry next cycle.");
        }

        counter = (counter + 1) % 100;
    }

    // ── Periodic name change (master initiates) ───────────────────────────────
    if (millis() - lastRenameMs >= RENAME_INTERVAL_MS) {
        lastRenameMs = millis();
        if (random(3) == 0) {   // ~1 in 3 chance each interval to keep it surprising
            pickNewDuo();
        }
    }
}
