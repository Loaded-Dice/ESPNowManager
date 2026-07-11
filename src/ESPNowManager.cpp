#include "ESPNowManager.h"
#include <esp_wifi.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Static member definitions
// ---------------------------------------------------------------------------
ESPNowManager*                        ESPNowManager::_instance    = nullptr;
ESPNowManager::UserRecvCallback       ESPNowManager::_userRecvCb  = nullptr;
ESPNowManager::ConnectionLostCallback ESPNowManager::_connLostCb  = nullptr;
ESPNowManager::PairedCallback         ESPNowManager::_pairedCb    = nullptr;
ESPNowManager::RssiEchoCallback       ESPNowManager::_rssiEchoCb  = nullptr;

static const uint8_t BROADCAST_MAC[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

static void macToStr(const uint8_t* m, char* out) {
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", m[0],m[1],m[2],m[3],m[4],m[5]);
}

// ===========================================================================
// CRC-16 (CCITT, poly 0x1021, init 0x0000)
// ===========================================================================
uint16_t crc16_update(uint16_t crc, const uint8_t* data, uint16_t len) {
    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (crc << 1) ^ CRC16_POLY : (crc << 1);
    }
    return crc;
}

uint16_t crc16(const uint8_t* data, uint16_t len) {
    return crc16_update(0x0000, data, len);
}

// ===========================================================================
// Constructor
// ===========================================================================
ESPNowManager::ESPNowManager()
    : _driverState(ESPNOW_STATE_DOWN),
      _passiveActive(false),
      _passiveUntil(0),
      _lastAdvertiseMs(0),
      _scanActive(false),
      _scanUntil(0),
      _discoveredCount(0),
      _peerCount(0),
      _hasNewEntry(false),
      _lastSuccessfulSend(0),
      _lastSuccessfulRecv(0),
      _rssiEnabled(false),
      _rssiDelayMs(0),
      _rssiLastEval(0),
      _lastRssiRecv(-127),
      _lastRssiEcho(-127)
{
    _instance = this;
    memset(_sessions,   0, sizeof(_sessions));
    memset(_discovered, 0, sizeof(_discovered));
    memset(_rssiCache,  0, sizeof(_rssiCache));

    // Neutral default name — call setDeviceName() before begin() to override.
    strncpy(_deviceName, "ESPNow-Device", ESPNOW_NAME_LEN - 1);
    _deviceName[ESPNOW_NAME_LEN - 1] = '\0';
}

// ===========================================================================
// begin()
// ===========================================================================
void ESPNowManager::begin() {
    _passiveActive   = false;
    _scanActive      = false;
    _discoveredCount = 0;
    _hasNewEntry     = false;
    _peerCount       = 0;
    memset(_sessions, 0, sizeof(_sessions));

    EEPROM.begin(ESPNOW_EEPROM_SIZE);
    loadPeerList();

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    const uint8_t ESPNOW_CHANNEL = 1;
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    uint8_t ch = 0;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&ch, &sec);
    Serial.printf("[ESPNowManager] WiFi channel: %u\n", ch);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESPNowManager] ESP-NOW init failed");
        return;
    }

    esp_now_register_send_cb(esp_now_send_cb_t(OnDataSent));
    esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));

    // Register the broadcast peer for advertise / discovery beacons
    esp_now_peer_info_t bc;
    memset(&bc, 0, sizeof(bc));
    memcpy(bc.peer_addr, BROADCAST_MAC, 6);
    bc.channel = 1;
    bc.encrypt = false;
    esp_now_add_peer(&bc);

    _driverState = ESPNOW_STATE_UP;

    // On IDF 4.x (classic ESP32 Xtensa), RSSI is not available in the recv callback.
    // Enable promiscuous mode automatically so getRssi() works.
    // On IDF 5.x, recv_info->rx_ctrl->rssi is used instead — promiscuous not needed.
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
    _rssiEnabled = false;
    enableRssi(true);
#else
    if (_rssiEnabled) { _rssiEnabled = false; enableRssi(true); }
#endif

    Serial.println("[ESPNowManager] Initialized");
}

// ===========================================================================
// end()
// ===========================================================================
void ESPNowManager::end() { stopEspNow(); }

void ESPNowManager::stopEspNow() {
    if (_rssiEnabled) enableRssi(false);
    esp_now_deinit();
    WiFi.mode(WIFI_OFF);
    _driverState   = ESPNOW_STATE_DOWN;
    _passiveActive = false;
    _scanActive    = false;
    memset(_sessions, 0, sizeof(_sessions));
    Serial.println("[ESPNowManager] ESP-NOW stopped. Call begin() to restart.");
}

// ===========================================================================
// update()  — call from loop()
// ===========================================================================
void ESPNowManager::update() {
    if (_driverState != ESPNOW_STATE_UP) return;
    unsigned long now = millis();

    // --- Passive pairing window: expire + periodic advertise ---------------
    if (_passiveActive) {
        if ((long)(now - _passiveUntil) >= 0) {
            stopPassivePairing();
        } else if (now - _lastAdvertiseMs >= pairBroadcastIntervalMs) {
            _lastAdvertiseMs = now;
            sendAdvertise();
        }
    }

    // --- Active scan window: expire ----------------------------------------
    if (_scanActive && (long)(now - _scanUntil) >= 0) {
        stopActiveScan();
    }

    // --- Per-session keepalive ---------------------------------------------
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++) {
        session_t* s = &_sessions[i];
        if (!s->active) continue;

        // Half-open handshake that never completed → clean up silently
        if (!s->paired) {
            if (now - s->lastActivity > pairTimeoutMs) dropSession(s, false);
            continue;
        }

        // Name-exchange fallback: if the peer never reported its alias within
        // nameTimeoutMs, persist it as "unknown-<MAC>" so it still enters the list.
        if (s->namePending && now - s->namePendingSince > nameTimeoutMs) {
            s->namePending = false;
            persistUnknown(s->mac);
        }

        if (s->awaitingAlive) {
            if (now - s->aliveSentAt > aliveResponseMs) {
                Serial.println("[ESPNowManager] No ALIVE_RESPONSE. Session lost.");
                dropSession(s, true);
            }
            continue;
        }

        if (s->sendFailCount >= masterMaxRetries) {
            s->sendFailCount = 0;
            Serial.println("[ESPNowManager] Max send retries. Probing with ALIVE_REQUEST.");
            sendAliveRequest(s);
            continue;
        }

        if (now - s->lastActivity > aliveTimeoutMs) {
            sendAliveRequest(s);
        }
    }
}

// ===========================================================================
// Passive pairing (advertiser)
// ===========================================================================
void ESPNowManager::startPassivePairing(uint32_t durationMs) {
    _passiveActive   = true;
    _passiveUntil    = millis() + durationMs;
    _lastAdvertiseMs = 0;   // advertise immediately on next update()
    Serial.printf("[ESPNowManager] Passive pairing ON for %lu ms\n", (unsigned long)durationMs);
}

void ESPNowManager::stopPassivePairing() {
    if (!_passiveActive) return;
    _passiveActive = false;
    Serial.println("[ESPNowManager] Passive pairing OFF");
}

// ===========================================================================
// Active scan (scanner)
// ===========================================================================
void ESPNowManager::startActiveScan(uint32_t durationMs) {
    _scanActive      = true;
    _scanUntil       = millis() + durationMs;
    _discoveredCount = 0;
    memset(_discovered, 0, sizeof(_discovered));
    Serial.printf("[ESPNowManager] Active scan ON for %lu ms\n", (unsigned long)durationMs);
}

void ESPNowManager::stopActiveScan() {
    if (!_scanActive) return;
    _scanActive = false;
    Serial.printf("[ESPNowManager] Active scan OFF (%u device(s) found)\n", _discoveredCount);
}

uint8_t ESPNowManager::getDiscoveredCount() const { return _discoveredCount; }

void ESPNowManager::clearDiscovered() {
    _discoveredCount = 0;
    memset(_discovered, 0, sizeof(_discovered));
}

void ESPNowManager::addDiscovered(const uint8_t* mac, const char* name, int8_t rssi) {
    // Update if already seen
    for (uint8_t i = 0; i < _discoveredCount; i++) {
        if (memcmp(_discovered[i].mac, mac, 6) == 0) {
            strncpy(_discovered[i].name, name, ESPNOW_NAME_LEN - 1);
            _discovered[i].name[ESPNOW_NAME_LEN - 1] = '\0';
            _discovered[i].rssi     = rssi;
            _discovered[i].lastSeen = millis();
            return;
        }
    }
    if (_discoveredCount >= ESPNOW_MAX_DISCOVERED) return;
    discovered_t& d = _discovered[_discoveredCount++];
    memcpy(d.mac, mac, 6);
    strncpy(d.name, name, ESPNOW_NAME_LEN - 1);
    d.name[ESPNOW_NAME_LEN - 1] = '\0';
    d.rssi     = rssi;
    d.lastSeen = millis();
    char ms[18]; macToStr(mac, ms);
    Serial.printf("[ESPNowManager] Discovered '%s' @ %s (%d dBm)\n", d.name, ms, rssi);
}

void ESPNowManager::sendAdvertise() {
    name_message_t msg;
    msg.type = MSG_ADVERTISE;
    WiFi.macAddress(msg.mac);
    strncpy(msg.name, _deviceName, ESPNOW_NAME_LEN - 1);
    msg.name[ESPNOW_NAME_LEN - 1] = '\0';
    esp_now_send(BROADCAST_MAC, (uint8_t*)&msg, sizeof(msg));
}

// ===========================================================================
// pairWith() — initiate a handshake (active side)
// ===========================================================================
bool ESPNowManager::pairWith(const uint8_t* mac) {
    if (_driverState != ESPNOW_STATE_UP) {
        Serial.println("[ESPNowManager] pairWith: driver not running");
        return false;
    }
    session_t* s = findSession(mac);
    if (s && s->paired) {
        Serial.println("[ESPNowManager] pairWith: already paired with this peer");
        return true;
    }
    if (!s) s = newSession(mac, true);
    if (!s) {
        Serial.println("[ESPNowManager] pairWith: session table full");
        return false;
    }
    s->initiator = true;

    addEspNowPeer(mac);

    pairing_message_t req;
    req.type = MSG_PAIR_REQUEST;
    WiFi.macAddress(req.mac);
    memset(req.data, 0, sizeof(req.data));
    esp_err_t r = esp_now_send(mac, (uint8_t*)&req, sizeof(req));

    char ms[18]; macToStr(mac, ms);
    Serial.printf("[ESPNowManager] PAIR_REQUEST -> %s (err=%d)\n", ms, (int)r);
    return (r == ESP_OK);
}

bool ESPNowManager::pairWith(uint8_t discIdx) {
    if (discIdx >= _discoveredCount) return false;
    return pairWith(_discovered[discIdx].mac);
}

// ===========================================================================
// connectOne() — reconnect to a KNOWN peer (thin wrappers over pairWith)
// ===========================================================================
bool ESPNowManager::connectOne(uint8_t listIdx) {
    const peer_entry_t* e = getPeerByIndex(listIdx);
    if (!e) { Serial.println("[ESPNowManager] connectOne: index not found"); return false; }
    return pairWith(e->mac);
}

bool ESPNowManager::connectOne(const char* name) {
    const peer_entry_t* e = getPeerByName(name);
    if (!e) { Serial.println("[ESPNowManager] connectOne: name not found"); return false; }
    return pairWith(e->mac);
}

bool ESPNowManager::connectOne(const uint8_t* mac) {
    return pairWith(mac);
}

// ===========================================================================
// unpair()
// ===========================================================================
void ESPNowManager::unpair(const uint8_t* mac) {
    session_t* s = findSession(mac);
    if (s) dropSession(s, false);
}

void ESPNowManager::unpairAll() {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active) dropSession(&_sessions[i], false);
}

// ===========================================================================
// Session helpers
// ===========================================================================
session_t* ESPNowManager::findSession(const uint8_t* mac) {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active && memcmp(_sessions[i].mac, mac, 6) == 0)
            return &_sessions[i];
    return nullptr;
}

session_t* ESPNowManager::newSession(const uint8_t* mac, bool initiator) {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++) {
        if (_sessions[i].active) continue;
        session_t* s = &_sessions[i];
        memset(s, 0, sizeof(*s));
        s->active       = true;
        s->paired       = false;
        s->initiator    = initiator;
        s->lastActivity = millis();
        s->rssi         = -127;
        memcpy(s->mac, mac, 6);
        // Seed name from the known-peer list if available
        const peer_entry_t* e = getPeerByMac(mac);
        if (e) { strncpy(s->name, e->name, ESPNOW_NAME_LEN - 1); s->name[ESPNOW_NAME_LEN - 1] = '\0'; }
        return s;
    }
    return nullptr;
}

void ESPNowManager::dropSession(session_t* s, bool fireCallback) {
    if (!s || !s->active) return;
    uint8_t mac[6];
    memcpy(mac, s->mac, 6);
    bool wasPaired = s->paired;
    removeEspNowPeer(mac);
    memset(s, 0, sizeof(*s));
    char ms[18]; macToStr(mac, ms);
    Serial.printf("[ESPNowManager] Session dropped: %s\n", ms);
    if (fireCallback && wasPaired && _connLostCb) _connLostCb(mac);
}

uint8_t ESPNowManager::getActivePeerCount() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active && _sessions[i].paired) n++;
    return n;
}

// ===========================================================================
// Status
// ===========================================================================
bool ESPNowManager::isPaired() const { return getActivePeerCount() > 0; }
bool ESPNowManager::isDead()   const { return _driverState == ESPNOW_STATE_DOWN; }

bool ESPNowManager::isPairedWith(const uint8_t* mac) const {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active && _sessions[i].paired &&
            memcmp(_sessions[i].mac, mac, 6) == 0) return true;
    return false;
}

// ===========================================================================
// Device / peer name
// ===========================================================================
void ESPNowManager::setDeviceName(const char* name) {
    strncpy(_deviceName, name, ESPNOW_NAME_LEN - 1);
    _deviceName[ESPNOW_NAME_LEN - 1] = '\0';
}

const char* ESPNowManager::getDeviceName() const { return _deviceName; }

const char* ESPNowManager::getPeerName() const {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active && _sessions[i].paired) return _sessions[i].name;
    return "";
}

const char* ESPNowManager::getPeerName(const uint8_t* mac) const {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active && memcmp(_sessions[i].mac, mac, 6) == 0)
            return _sessions[i].name;
    return nullptr;
}

// ===========================================================================
// CRC helper for a peer_entry_t
// ===========================================================================
uint16_t ESPNowManager::calcEntryChecksum(const peer_entry_t& e) const {
    uint16_t crc = 0x0000;
    crc = crc16_update(crc, &e.idx, 1);
    crc = crc16_update(crc, e.mac,  6);
    crc = crc16_update(crc, (const uint8_t*)e.name, (uint16_t)strlen(e.name));
    return crc;
}

// ===========================================================================
// loadPeerList()
// ===========================================================================
void ESPNowManager::loadPeerList() {
    _peerCount      = 0;
    eepromCorrupted = false;

    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        peer_entry_t e;
        int base = ESPNOW_PEER_LIST_OFFSET + i * ESPNOW_PEER_ENTRY_SIZE;
        EEPROM.readBytes(base, &e, ESPNOW_PEER_ENTRY_SIZE);

        bool isSentinel = (e.idx == 0xFF);
        bool isSentinelMac = true;
        for (int m = 0; m < 6; m++) if (e.mac[m] != 0xFF) { isSentinelMac = false; break; }
        if (isSentinel && isSentinelMac) break;

        if (e.idx != i) {
            Serial.printf("[ESPNowManager] EEPROM slot %d: idx mismatch (got %d). Skipping.\n", i, e.idx);
            eepromCorrupted = true;
            continue;
        }

        uint16_t expected = calcEntryChecksum(e);
        if (e.crc != expected) {
            Serial.printf("[ESPNowManager] EEPROM slot %d: CRC error. Skipping.\n", i);
            eepromCorrupted = true;
            continue;
        }

        _peerList[_peerCount++] = e;
        Serial.printf("[ESPNowManager] Loaded peer %d: %s\n", i, e.name);
    }

    if (eepromCorrupted) {
        Serial.println("[ESPNowManager] EEPROM corruption detected. Rewriting.");
        savePeerList();
    }
}

// ===========================================================================
// savePeerList()
// ===========================================================================
void ESPNowManager::savePeerList() {
    int slot = 0;

    auto writeSlot = [&](peer_entry_t e) {
        if (slot >= ESPNOW_MAX_PEERS) return;
        e.idx = (uint8_t)slot;
        e.crc = calcEntryChecksum(e);
        int base = ESPNOW_PEER_LIST_OFFSET + slot * ESPNOW_PEER_ENTRY_SIZE;
        EEPROM.writeBytes(base, &e, ESPNOW_PEER_ENTRY_SIZE);
        slot++;
    };

    if (_hasNewEntry) writeSlot(_newEntry);

    for (uint8_t i = 0; i < _peerCount && slot < ESPNOW_MAX_PEERS; i++) {
        if (_hasNewEntry && memcmp(_peerList[i].mac, _newEntry.mac, 6) == 0)
            continue;
        writeSlot(_peerList[i]);
    }

    if (slot < ESPNOW_MAX_PEERS) {
        peer_entry_t sentinel;
        memset(&sentinel, 0xFF, sizeof(sentinel));
        int base = ESPNOW_PEER_LIST_OFFSET + slot * ESPNOW_PEER_ENTRY_SIZE;
        EEPROM.writeBytes(base, &sentinel, ESPNOW_PEER_ENTRY_SIZE);
    }

    EEPROM.commit();
    _hasNewEntry    = false;
    eepromCorrupted = false;
    Serial.println("[ESPNowManager] Peer list saved to EEPROM");
}

// ===========================================================================
// updateOrAddPeer()
// ===========================================================================
void ESPNowManager::updateOrAddPeer(const uint8_t* mac, const char* name) {
    if (name == nullptr || name[0] == '\0') return;   // never persist an empty name

    for (uint8_t i = 0; i < _peerCount; i++) {
        if (memcmp(_peerList[i].mac, mac, 6) == 0) {
            bool nameChanged = (strncmp(_peerList[i].name, name, ESPNOW_NAME_LEN) != 0);
            if (nameChanged) {
                strncpy(_peerList[i].name, name, ESPNOW_NAME_LEN - 1);
                _peerList[i].name[ESPNOW_NAME_LEN - 1] = '\0';
                Serial.printf("[ESPNowManager] Peer name updated: %s\n", name);
            }
            _newEntry    = _peerList[i];
            _hasNewEntry = true;
            savePeerList();
            loadPeerList();
            return;
        }
    }

    peer_entry_t e;
    e.idx = 0;
    memcpy(e.mac, mac, 6);
    strncpy(e.name, name, ESPNOW_NAME_LEN - 1);
    e.name[ESPNOW_NAME_LEN - 1] = '\0';
    e.crc = 0;

    _newEntry    = e;
    _hasNewEntry = true;
    savePeerList();
    loadPeerList();
    Serial.printf("[ESPNowManager] New peer added: %s\n", name);
}

// ===========================================================================
// deletePeer() / deleteAllPeers()
// ===========================================================================
void ESPNowManager::deletePeer(const uint8_t* mac) {
    bool found = false;
    for (uint8_t i = 0; i < _peerCount; i++) {
        if (memcmp(_peerList[i].mac, mac, 6) == 0) {
            for (uint8_t j = i; j < _peerCount - 1; j++)
                _peerList[j] = _peerList[j + 1];
            _peerCount--;
            found = true;
            break;
        }
    }
    if (found) {
        savePeerList();
        Serial.println("[ESPNowManager] Peer deleted");
    }
}

void ESPNowManager::deleteAllPeers() {
    _peerCount   = 0;
    _hasNewEntry = false;
    peer_entry_t sentinel;
    memset(&sentinel, 0xFF, sizeof(sentinel));
    EEPROM.writeBytes(ESPNOW_PEER_LIST_OFFSET, &sentinel, ESPNOW_PEER_ENTRY_SIZE);
    EEPROM.commit();
    Serial.println("[ESPNowManager] All peers deleted");
}

// ===========================================================================
// Peer list queries
// ===========================================================================
uint8_t             ESPNowManager::getPeerCount() const { return _peerCount; }
const peer_entry_t* ESPNowManager::getPeerList()  const { return _peerList;  }

const peer_entry_t* ESPNowManager::getPeerByMac(const uint8_t* mac) const {
    for (uint8_t i = 0; i < _peerCount; i++)
        if (memcmp(_peerList[i].mac, mac, 6) == 0) return &_peerList[i];
    return nullptr;
}

const peer_entry_t* ESPNowManager::getPeerByIndex(uint8_t idx) const {
    if (idx < _peerCount) return &_peerList[idx];
    return nullptr;
}

const peer_entry_t* ESPNowManager::getPeerByName(const char* name) const {
    for (uint8_t i = 0; i < _peerCount; i++)
        if (strncmp(_peerList[i].name, name, ESPNOW_NAME_LEN) == 0) return &_peerList[i];
    return nullptr;
}

// ===========================================================================
// sendData()
// ===========================================================================
bool ESPNowManager::sendData(const uint8_t* mac, uint8_t* data, size_t len) {
    session_t* s = findSession(mac);
    if (!s || !s->paired) {
        Serial.println("[ESPNowManager] sendData: no paired session for MAC");
        return false;
    }
    esp_err_t r = esp_now_send(s->mac, data, len);
    return (r == ESP_OK);
}

bool ESPNowManager::sendDataAll(uint8_t* data, size_t len) {
    bool anySent = false;
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++) {
        session_t* s = &_sessions[i];
        if (!s->active || !s->paired) continue;
        if (esp_now_send(s->mac, data, len) == ESP_OK) anySent = true;
    }
    return anySent;
}

// ===========================================================================
// Keepalive helpers
// ===========================================================================
void ESPNowManager::sendAliveRequest(session_t* s) {
    pairing_message_t msg;
    msg.type = MSG_ALIVE_REQUEST;
    WiFi.macAddress(msg.mac);
    memset(msg.data, 0, sizeof(msg.data));

    esp_err_t r = esp_now_send(s->mac, (uint8_t*)&msg, sizeof(msg));
    if (r == ESP_OK) {
        s->awaitingAlive = true;
        s->aliveSentAt   = millis();
        Serial.println("[ESPNowManager] ALIVE_REQUEST sent");
    } else {
        Serial.println("[ESPNowManager] Failed to send ALIVE_REQUEST. Dropping session.");
        dropSession(s, true);
    }
}

// ===========================================================================
// Name exchange  (NAME_REQUEST now carries the sender's own name, so both
// sides can persist each other's alias — enables bidirectional auto-accept.)
// ===========================================================================
void ESPNowManager::sendNameRequest(const uint8_t* dest_mac) {
    name_message_t msg;
    msg.type = MSG_NAME_REQUEST;
    WiFi.macAddress(msg.mac);
    strncpy(msg.name, _deviceName, ESPNOW_NAME_LEN - 1);
    msg.name[ESPNOW_NAME_LEN - 1] = '\0';
    esp_now_send(dest_mac, (uint8_t*)&msg, sizeof(msg));
    Serial.println("[ESPNowManager] NAME_REQUEST sent");
}

void ESPNowManager::sendNameResponse(const uint8_t* dest_mac) {
    name_message_t msg;
    msg.type = MSG_NAME_RESPONSE;
    WiFi.macAddress(msg.mac);
    strncpy(msg.name, _deviceName, ESPNOW_NAME_LEN - 1);
    msg.name[ESPNOW_NAME_LEN - 1] = '\0';
    esp_now_send(dest_mac, (uint8_t*)&msg, sizeof(msg));
    Serial.println("[ESPNowManager] NAME_RESPONSE sent");
}

// ===========================================================================
// ESP-NOW peer registration helpers
// ===========================================================================
void ESPNowManager::addEspNowPeer(const uint8_t* mac_addr) {
    esp_now_del_peer(mac_addr);
    esp_now_peer_info_t pi;
    memset(&pi, 0, sizeof(pi));
    memcpy(pi.peer_addr, mac_addr, 6);
    pi.channel = 1;
    pi.encrypt = false;
    esp_err_t r = esp_now_add_peer(&pi);
    if (r != ESP_OK) Serial.printf("[ESPNowManager] addPeer failed (err=%d)\n", (int)r);
}

void ESPNowManager::removeEspNowPeer(const uint8_t* mac_addr) {
    esp_now_del_peer(mac_addr);
}

// ===========================================================================
// Callbacks
// ===========================================================================
void ESPNowManager::setUserRecvCallback(UserRecvCallback cb)             { _userRecvCb = cb; }
void ESPNowManager::setConnectionLostCallback(ConnectionLostCallback cb) { _connLostCb = cb; }
void ESPNowManager::setPairedCallback(PairedCallback cb)                 { _pairedCb   = cb; }
void ESPNowManager::setRssiEchoCallback(RssiEchoCallback cb)             { _rssiEchoCb = cb; }

// ---------------------------------------------------------------------------
// sendRssiPing() — ask a peer to report the RSSI it measured for us
// ---------------------------------------------------------------------------
bool ESPNowManager::sendRssiPing() {
    for (uint8_t i = 0; i < ESPNOW_MAX_ACTIVE; i++)
        if (_sessions[i].active && _sessions[i].paired)
            return sendRssiPing(_sessions[i].mac);
    return false;
}

bool ESPNowManager::sendRssiPing(const uint8_t* mac) {
    if (!isPairedWith(mac)) return false;
    rssi_message_t msg;
    msg.type             = MSG_RSSI_PING;
    WiFi.macAddress(msg.mac);
    msg.rssi_sender      = getRssi(mac);
    msg.rssi_at_receiver = 0;
    esp_err_t r = esp_now_send(mac, (uint8_t*)&msg, sizeof(msg));
    Serial.printf("[ESPNowManager] RSSI_PING sent (our RSSI for peer: %d dBm)\n", msg.rssi_sender);
    return (r == ESP_OK);
}

void ESPNowManager::sendRssiEcho(const uint8_t* dest_mac, int8_t rssi_at_receiver) {
    rssi_message_t msg;
    msg.type             = MSG_RSSI_ECHO;
    WiFi.macAddress(msg.mac);
    msg.rssi_sender      = getRssi(dest_mac);
    msg.rssi_at_receiver = rssi_at_receiver;
    esp_now_send(dest_mac, (uint8_t*)&msg, sizeof(msg));
    Serial.printf("[ESPNowManager] RSSI_ECHO sent (peer's RSSI for us: %d dBm)\n", rssi_at_receiver);
}

// ===========================================================================
// RSSI
// ===========================================================================
void ESPNowManager::enableRssi(bool enable) {
    _rssiEnabled = enable;
    if (enable) {
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_promiscuous_rx_cb(&OnPromiscuousRx);
        Serial.println("[ESPNowManager] RSSI monitoring enabled");
    } else {
        esp_wifi_set_promiscuous(false);
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        Serial.println("[ESPNowManager] RSSI monitoring disabled");
    }
}

void ESPNowManager::rssiDelay(uint32_t ms) { _rssiDelayMs = ms; }

int8_t ESPNowManager::getRssi(const uint8_t* mac) const {
    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        bool allZero = true;
        for (int m = 0; m < 6; m++) if (_rssiCache[i].mac[m] != 0) { allZero = false; break; }
        if (allZero) continue;
        if (memcmp(_rssiCache[i].mac, mac, 6) == 0) return _rssiCache[i].rssi;
    }
    return -127;
}

void ESPNowManager::cacheRssi(const uint8_t* mac, int8_t rssi) {
    // Mirror into any live session
    session_t* s = findSession(mac);
    if (s) s->rssi = rssi;

    // Update-or-insert into the per-MAC cache
    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        if (memcmp(_rssiCache[i].mac, mac, 6) == 0) {
            _rssiCache[i].rssi = rssi;
            _rssiCache[i].ts   = millis();
            return;
        }
    }
    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        bool empty = true;
        for (int m = 0; m < 6; m++) if (_rssiCache[i].mac[m]) { empty = false; break; }
        if (empty) {
            memcpy(_rssiCache[i].mac, mac, 6);
            _rssiCache[i].rssi = rssi;
            _rssiCache[i].ts   = millis();
            return;
        }
    }
}

// ---------------------------------------------------------------------------
// Static promiscuous callback (IDF 4.x RSSI path)
// ---------------------------------------------------------------------------
void ESPNowManager::OnPromiscuousRx(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (!_instance || !_instance->_rssiEnabled) return;
    if (type != WIFI_PKT_MGMT) return;

    unsigned long now = millis();
    if (_instance->_rssiDelayMs > 0 &&
        (now - _instance->_rssiLastEval) < _instance->_rssiDelayMs) return;
    _instance->_rssiLastEval = now;

    static const uint8_t ACTION_SUBTYPE  = 0xD0;
    static const uint8_t ESPRESSIF_OUI[] = {0x18, 0xFE, 0x34};

    const wifi_promiscuous_pkt_t* ppkt    = (wifi_promiscuous_pkt_t*)buf;
    const uint8_t*                payload = ppkt->payload;

    uint8_t frame_ctrl_lsb = payload[0];
    const uint8_t* oui     = payload + 25;

    if (frame_ctrl_lsb != ACTION_SUBTYPE) return;
    if (memcmp(oui, ESPRESSIF_OUI, 3) != 0) return;

    const uint8_t* sender_mac = payload + 10;

    bool isBroadcast = true;
    for (int i = 0; i < 6; i++) if (sender_mac[i] != 0xFF) { isBroadcast = false; break; }
    if (isBroadcast) return;

    _instance->cacheRssi(sender_mac, (int8_t)ppkt->rx_ctrl.rssi);
}

// ===========================================================================
// OnDataSent (static) — signature varies between ESP32 Arduino Core 2.x / 3.x
// ===========================================================================
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void ESPNowManager::OnDataSent(const wifi_tx_info_t* tx_info, esp_now_send_status_t status) {
    if (_instance == nullptr) return;
    const uint8_t* mac_addr = tx_info->des_addr;
#else
void ESPNowManager::OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status) {
    if (_instance == nullptr) return;
#endif
    session_t* s = _instance->findSession(mac_addr);   // nullptr for broadcast frames

    if (status == ESP_NOW_SEND_SUCCESS) {
        _instance->_lastSuccessfulSend = millis();
        if (s) { s->lastActivity = millis(); s->sendFailCount = 0; }
    } else if (s) {
        if (s->sendFailCount < 255) s->sendFailCount++;
    }
}

// ===========================================================================
// OnDataRecv (static) — captures RSSI (IDF 5.x) then defers to handleRecv()
// ===========================================================================
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void ESPNowManager::OnDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
    if (_instance == nullptr) return;
    const uint8_t* mac_addr = recv_info->src_addr;
    if (recv_info->rx_ctrl != nullptr) {
        _instance->_lastRssiRecv = (int8_t)recv_info->rx_ctrl->rssi;
        _instance->cacheRssi(mac_addr, _instance->_lastRssiRecv);
    }
    _instance->handleRecv(mac_addr, data, len);
}
#else
void ESPNowManager::OnDataRecv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    if (_instance == nullptr) return;
    _instance->handleRecv(mac_addr, data, len);
}
#endif

// ===========================================================================
// persistUnknown() — save a paired peer that never sent its alias
// ===========================================================================
void ESPNowManager::persistUnknown(const uint8_t* mac) {
    if (getPeerByMac(mac) != nullptr) return;   // already known — keep its real name
    char nm[ESPNOW_NAME_LEN];
    snprintf(nm, sizeof(nm), "unknown-%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    updateOrAddPeer(mac, nm);                   // writes + reloads the flash list
    session_t* s = findSession(mac);            // reflect placeholder in the live session
    if (s) { strncpy(s->name, nm, ESPNOW_NAME_LEN - 1); s->name[ESPNOW_NAME_LEN - 1] = '\0'; }
    Serial.printf("[ESPNowManager] No name from peer — saved as '%s'\n", nm);
}

// ===========================================================================
// handleRecv() — instance-side dispatcher (no IDF-version branching here)
// ===========================================================================
void ESPNowManager::handleRecv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    if (len < 1) return;
    uint8_t msgType = data[0];
    char macStr[18]; macToStr(mac_addr, macStr);

    // ── Advertise beacon (only relevant while actively scanning) ────────────
    if (msgType == MSG_ADVERTISE) {
        if (_scanActive && len >= (int)sizeof(name_message_t)) {
            const name_message_t* nm = (const name_message_t*)data;
            addDiscovered(mac_addr, nm->name, getRssi(mac_addr));
        }
        return;
    }

    // ── Name exchange ───────────────────────────────────────────────────────
    if (msgType == MSG_NAME_REQUEST && len >= (int)sizeof(name_message_t)) {
        const name_message_t* nm = (const name_message_t*)data;
        updateOrAddPeer(mac_addr, nm->name);          // persist the requester
        session_t* s = findSession(mac_addr);
        if (s) {
            strncpy(s->name, nm->name, ESPNOW_NAME_LEN - 1); s->name[ESPNOW_NAME_LEN - 1] = '\0';
            s->namePending = false;
        }
        sendNameResponse(mac_addr);
        return;
    }

    if (msgType == MSG_NAME_RESPONSE && len >= (int)sizeof(name_message_t)) {
        const name_message_t* nm = (const name_message_t*)data;
        updateOrAddPeer(mac_addr, nm->name);
        session_t* s = findSession(mac_addr);
        if (s) {
            strncpy(s->name, nm->name, ESPNOW_NAME_LEN - 1); s->name[ESPNOW_NAME_LEN - 1] = '\0';
            s->namePending = false;
        }
        Serial.printf("[ESPNowManager] Peer name: %s\n", nm->name);
        return;
    }

    // ── RSSI ping / echo ─────────────────────────────────────────────────────
    if (msgType == MSG_RSSI_PING && len >= (int)sizeof(rssi_message_t)) {
        int8_t rssiForPeer = getRssi(mac_addr);
        sendRssiEcho(mac_addr, rssiForPeer);
        return;
    }

    if (msgType == MSG_RSSI_ECHO && len >= (int)sizeof(rssi_message_t)) {
        const rssi_message_t* rm = (const rssi_message_t*)data;
        _lastRssiEcho = rm->rssi_at_receiver;
        int8_t rssiLocal = getRssi(mac_addr);
        if (_rssiEchoCb) _rssiEchoCb(rssiLocal, rm->rssi_at_receiver);
        return;
    }

    // ── Keepalive ─────────────────────────────────────────────────────────────
    if (msgType == MSG_ALIVE_REQUEST) {
        session_t* s = findSession(mac_addr);
        if (s) s->lastActivity = millis();
        pairing_message_t resp;
        resp.type = MSG_ALIVE_RESPONSE;
        WiFi.macAddress(resp.mac);
        memset(resp.data, 0, sizeof(resp.data));
        esp_now_send(mac_addr, (uint8_t*)&resp, sizeof(resp));
        return;
    }

    if (msgType == MSG_ALIVE_RESPONSE) {
        session_t* s = findSession(mac_addr);
        if (s) { s->awaitingAlive = false; s->lastActivity = millis(); s->sendFailCount = 0; }
        _lastSuccessfulRecv = millis();
        return;
    }

    // ── Pairing handshake ─────────────────────────────────────────────────────
    if (len >= (int)sizeof(pairing_message_t)) {

        // Responder side: incoming PAIR_REQUEST
        if (msgType == MSG_PAIR_REQUEST) {
            bool known = (getPeerByMac(mac_addr) != nullptr);
            if (!(_passiveActive || known)) {
                Serial.printf("[ESPNowManager] PAIR_REQUEST from %s rejected "
                              "(not advertising, not known)\n", macStr);
                return;
            }
            Serial.println("[ESPNowManager] PAIR_REQUEST accepted");
            addEspNowPeer(mac_addr);
            session_t* s = findSession(mac_addr);
            if (!s) s = newSession(mac_addr, false);
            if (!s) { Serial.println("[ESPNowManager] session table full — request dropped"); return; }
            s->initiator    = false;
            s->paired       = false;
            s->lastActivity = millis();

            pairing_message_t resp;
            resp.type = MSG_PAIR_RESPONSE;
            WiFi.macAddress(resp.mac);
            memset(resp.data, 0, sizeof(resp.data));
            esp_now_send(mac_addr, (uint8_t*)&resp, sizeof(resp));
            Serial.println("[ESPNowManager] PAIR_RESPONSE sent");
            return;
        }

        // Initiator side: incoming PAIR_RESPONSE
        if (msgType == MSG_PAIR_RESPONSE) {
            session_t* s = findSession(mac_addr);
            if (!s || !s->initiator) return;   // unsolicited
            Serial.println("[ESPNowManager] PAIR_RESPONSE received");
            addEspNowPeer(mac_addr);
            s->paired       = true;
            s->lastActivity = millis();

            pairing_message_t conf;
            conf.type = MSG_PAIR_CONFIRM;
            WiFi.macAddress(conf.mac);
            memset(conf.data, 0, sizeof(conf.data));
            esp_now_send(mac_addr, (uint8_t*)&conf, sizeof(conf));
            Serial.println("[ESPNowManager] PAIR_CONFIRM sent");

            s->namePending      = true;        // await the peer's NAME_RESPONSE
            s->namePendingSince = millis();
            if (_pairedCb) _pairedCb(s->mac, s->name);
            sendNameRequest(mac_addr);         // triggers bidirectional name exchange
            return;
        }

        // Responder side: incoming PAIR_CONFIRM
        if (msgType == MSG_PAIR_CONFIRM) {
            session_t* s = findSession(mac_addr);
            if (!s || s->initiator) return;
            Serial.println("[ESPNowManager] PAIR_CONFIRM received — paired");
            s->paired           = true;
            s->lastActivity     = millis();
            s->namePending      = true;        // await the initiator's NAME_REQUEST
            s->namePendingSince = millis();
            if (_pairedCb) _pairedCb(s->mac, s->name);
            return;
        }
    }

    // ── User data ─────────────────────────────────────────────────────────────
    session_t* s = findSession(mac_addr);
    if (s) s->lastActivity = millis();
    _lastSuccessfulRecv = millis();
    if (_userRecvCb) _userRecvCb(mac_addr, data, len);
}
