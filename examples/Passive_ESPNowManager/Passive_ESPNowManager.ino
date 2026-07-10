// =============================================================================
//  ESPNowManager — PASSIVE (advertiser) example
//
//  Role in the system: an end-effector tool (e.g. gripper) that WAITS to be
//  paired. It advertises "I'm available" for a time window and auto-accepts the
//  incoming pairing request. Known peers (flash whitelist) are accepted ALWAYS,
//  even outside the window — so after the first pairing it reconnects on its own.
//
//  Wiring: just power + USB-Serial. No extra components required.
//
//  Serial commands:  'p' = advertise again (30 s)   'x' = drop all sessions
//
//  Pair this with the Active_ESPNowManager example on a second board.
// =============================================================================

#include <Arduino.h>
#include <ESPNowManager.h>

// ── User payload sub-types (shared with the Active example) ──────────────────
#define SUB_NUMBER   0x01   // active  → passive : int32_t number
#define SUB_FIZZBUZZ 0x02   // passive → active  : FizzBuzz string
struct payload_number_t   { uint8_t subtype; int32_t number; };
struct payload_fizzbuzz_t { uint8_t subtype; char    answer[16]; };

ESPNowManager espNow;   // role param defaults to MASTER — it only seeds the name

#define ADVERTISE_WINDOW_MS 30000UL

String fizzBuzz(int32_t i) {
    if (i % 15 == 0) return "FizzBuzz";
    if (i %  3 == 0) return "Fizz";
    if (i %  5 == 0) return "Buzz";
    return String(i);
}

void onPaired(const uint8_t* mac, const char* name) {
    Serial.printf("[Passive] Paired with '%s'. Active sessions: %u\n", (name && name[0]) ? name : "?", espNow.getActivePeerCount());
}

void onLost(const uint8_t* mac) {
    Serial.printf("[Passive] Peer lost. Active sessions: %u\n", espNow.getActivePeerCount());
}

void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    if (len < 1) return;
    if (data[0] == SUB_NUMBER && len >= (int)sizeof(payload_number_t)) {
        const payload_number_t* p = (const payload_number_t*)data;
        String a = fizzBuzz(p->number);

        payload_fizzbuzz_t reply;
        reply.subtype = SUB_FIZZBUZZ;
        strncpy(reply.answer, a.c_str(), sizeof(reply.answer) - 1);
        reply.answer[sizeof(reply.answer) - 1] = '\0';
        espNow.sendData(mac, (uint8_t*)&reply, sizeof(reply));   // reply to THIS peer

        Serial.printf("[Passive] %d -> \"%s\"\n", p->number, reply.answer);
    }
}

void setup() {
    Serial.begin(115200);
    delay(600);

    espNow.setDeviceName("Gripper-Tool");
    espNow.setPairedCallback(onPaired);
    espNow.setConnectionLostCallback(onLost);
    espNow.setUserRecvCallback(onRecv);
    espNow.begin();

    Serial.println("\n[Passive] Advertising for 30 s. Known peers auto-accept always.");
    Serial.println("[Passive] Serial: 'p' = advertise again, 'x' = drop sessions");
    espNow.startPassivePairing(ADVERTISE_WINDOW_MS);
}

void loop() {
    espNow.update();

    if (Serial.available()) {
        char c = Serial.read();
        if      (c == 'p') { espNow.startPassivePairing(ADVERTISE_WINDOW_MS); }
        else if (c == 'x') { espNow.unpairAll(); }
    }
}
