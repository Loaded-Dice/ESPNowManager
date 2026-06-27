// =============================================================================
//  ESPNowManager — Slave Example (generic ESP32, no special hardware needed)
//
//  Wiring: just power + USB-Serial. No extra components required.
//
//  Behaviour:
//    1. Prints EEPROM peer list to Serial on boot.
//    2. Empty list  → auto-pairing immediately (accepts any master).
//       Known peers → auto-allow mode: accepts pair requests from known masters.
//                     Falls back to full auto-pairing after CONNECT_TIMEOUT_MS
//                     if no master showed up.
//    3. Once paired, listens for numbers from master.
//       Replies with the FizzBuzz result + prints signal strength of master.
//    4. Occasionally picks a new partner name from the duo table and
//       updates its alias — the master should follow suit automatically.
// =============================================================================

#include <Arduino.h>
#include <ESPNowManager.h>

// ── User payload sub-types (must match Master example) ───────────────────────
#define SUB_NUMBER   0x01
#define SUB_FIZZBUZZ 0x02

struct payload_number_t {
    uint8_t subtype;
    int32_t number;
};

struct payload_fizzbuzz_t {
    uint8_t subtype;
    char    answer[16];
};

// ── Duo names — slave always [x][1] ──────────────────────────────────────────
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
ESPNowManager espNow(SLAVE);

// ── Timing ───────────────────────────────────────────────────────────────────
#define CONNECT_TIMEOUT_MS  8000UL
#define RENAME_INTERVAL_MS  30000UL

unsigned long connectAttemptStart = 0;
bool          waitingForLastPeer  = false;
unsigned long lastRenameMs        = 0;
unsigned long renameResponseDelay = 0;   // wait before following master's rename
bool          pendingRename       = false;
uint8_t       pendingDuo          = 0;

// ── FizzBuzz ─────────────────────────────────────────────────────────────────
String fizzBuzz(int32_t i) {
    if (i % 15 == 0) return "FizzBuzz";
    if (i %  3 == 0) return "Fizz";
    if (i %  5 == 0) return "Buzz";
    return String(i);
}

// ── Helper: print EEPROM peer list ───────────────────────────────────────────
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

// ── ESPNowManager callbacks ───────────────────────────────────────────────────
void onConnectionLost() {
    Serial.printf("\n[%s] !! Lost connection to '%s' !! "
                  "Waiting for them to come back...\n\n",
                  espNow.getDeviceName(), espNow.getPeerName());
    waitingForLastPeer = false;
}

void onDataReceived(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 1) return;

    if (data[0] == SUB_NUMBER && len >= (int)sizeof(payload_number_t)) {
        const payload_number_t* pkt = (const payload_number_t*)data;
        int8_t  rssi   = espNow.getRssi(mac);
        String  answer = fizzBuzz(pkt->number);

        Serial.printf("[%s] '%s' asked me: what is %d? "
                      "(their signal strength: %d dBm)\n",
                      espNow.getDeviceName(),
                      espNow.getPeerName(),
                      pkt->number,
                      rssi);

        // Build and send reply
        payload_fizzbuzz_t reply;
        reply.subtype = SUB_FIZZBUZZ;
        strncpy(reply.answer, answer.c_str(), sizeof(reply.answer) - 1);
        reply.answer[sizeof(reply.answer) - 1] = '\0';

        espNow.sendData((uint8_t*)&reply, sizeof(reply));

        Serial.printf("[%s] I replied: It's \"%s\"!\n",
                      espNow.getDeviceName(), reply.answer);

        // ── Detect master name change and follow suit ─────────────────────────
        // getPeerName() is updated by the library automatically on NAME_RESPONSE.
        const char* expectedPartner = duoNames[currentDuo][0];
        if (strlen(espNow.getPeerName()) > 0 &&
            strncmp(espNow.getPeerName(), expectedPartner, ESPNOW_NAME_LEN) != 0) {

            for (uint8_t d = 0; d < 7; d++) {
                if (strncmp(espNow.getPeerName(), duoNames[d][0], ESPNOW_NAME_LEN) == 0) {
                    if (!pendingRename || pendingDuo != d) {
                        pendingDuo         = d;
                        pendingRename      = true;
                        // Wait 5–15 s before adopting the new name
                        renameResponseDelay = millis() + (unsigned long)random(5000, 15000);

                        Serial.printf("[%s] Hm... '%s' changed their name to '%s'. "
                                      "Then my new name shall be '%s'. "
                                      "But I'll take my time about it...\n",
                                      espNow.getDeviceName(),
                                      duoNames[currentDuo][0],
                                      espNow.getPeerName(),
                                      duoNames[d][1]);
                    }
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
    Serial.println("║   ESPNowManager — Slave Example          ║");
    Serial.println("╚══════════════════════════════════════════╝");

    espNow.setDeviceName(duoNames[currentDuo][1]);
    Serial.printf("[Setup] My name is '%s' (duo: %s & %s)\n",
                  espNow.getDeviceName(),
                  duoNames[currentDuo][0], duoNames[currentDuo][1]);

    // RSSI: capture at most once per second
    espNow.enableRssi(true);
    espNow.rssiDelay(1000);

    // Keepalive tuning
    espNow.aliveTimeoutMs     = 8000;   // slave is patient — master may be slow
    espNow.aliveResponseMs    = 2000;
    espNow.repairingTimeoutMs = 20000;

    espNow.setUserRecvCallback(onDataReceived);
    espNow.setConnectionLostCallback(onConnectionLost);

    espNow.begin();
    // begin() enables autoPair(true) by default — accepts any master.
    // Switch to whitelist-only with:  espNow.autoPair(false);

    printPeerList();

    if (espNow.getPeerCount() > 0) {
        Serial.printf("[Setup] Last known master: '%s'. "
                      "Waiting for it to connect (whitelist mode)...\n",
                      espNow.getPeerList()[0].name);
        // Stay in whitelist mode (autoPair already false after begin with known peer)
        espNow.autoPair(false);
        connectAttemptStart = millis();
        waitingForLastPeer  = true;
    } else {
        Serial.println("[Setup] No peers known. Full auto-pairing active — "
                       "flash the master and wait.");
        espNow.startPairingMode();
    }

    lastRenameMs = millis();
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

    // ── Waiting for last known master — fall back to full auto-pair ───────────
    if (waitingForLastPeer && !espNow.isPaired()) {
        if (millis() - connectAttemptStart > CONNECT_TIMEOUT_MS) {
            Serial.println("[Loop] Last master did not show up. "
                           "Switching to full auto-pairing.");
            espNow.autoPair(true);
            espNow.startPairingMode();
            waitingForLastPeer = false;
        }
        return;
    }

    if (!espNow.isPaired()) return;

    // ── Delayed name adoption ─────────────────────────────────────────────────
    if (pendingRename && millis() >= renameResponseDelay) {
        pendingRename = false;
        char oldName[ESPNOW_NAME_LEN];
        strncpy(oldName, espNow.getDeviceName(), ESPNOW_NAME_LEN - 1);
        oldName[ESPNOW_NAME_LEN - 1] = '\0';

        currentDuo = pendingDuo;
        espNow.setDeviceName(duoNames[currentDuo][1]);

        Serial.printf("[%s → %s] OK, I've made up my mind. "
                      "I was '%s', now I'm '%s'. "
                      "Let's see how long it takes '%s' to notice.\n",
                      oldName, espNow.getDeviceName(),
                      oldName, espNow.getDeviceName(),
                      espNow.getPeerName());
    }

    // ── Slave-initiated name change (occasional, independent of master) ───────
    if (millis() - lastRenameMs >= RENAME_INTERVAL_MS && !pendingRename) {
        lastRenameMs = millis();
        if (random(4) == 0) {   // ~1 in 4 chance to keep the master on their toes
            uint8_t newDuo;
            do { newDuo = (uint8_t)random(7); } while (newDuo == currentDuo);

            char oldName[ESPNOW_NAME_LEN];
            strncpy(oldName, espNow.getDeviceName(), ESPNOW_NAME_LEN - 1);
            oldName[ESPNOW_NAME_LEN - 1] = '\0';

            currentDuo = newDuo;
            espNow.setDeviceName(duoNames[currentDuo][1]);

            Serial.printf("[%s → %s] I want a new name... "
                          "I pick '%s'. "
                          "Wonder how long '%s' takes to figure it out.\n",
                          oldName, espNow.getDeviceName(),
                          espNow.getDeviceName(),
                          espNow.getPeerName());
        }
    }
}
