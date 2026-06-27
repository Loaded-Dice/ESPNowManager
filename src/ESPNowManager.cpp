#include "ESPNowManager.h"
#include <esp_wifi.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Static member definitions
// ---------------------------------------------------------------------------
ESPNowManager*                       ESPNowManager::_instance     = nullptr;
ESPNowManager::UserRecvCallback      ESPNowManager::_userRecvCb   = nullptr;
ESPNowManager::ConnectionLostCallback ESPNowManager::_connLostCb  = nullptr;
ESPNowManager::RssiEchoCallback      ESPNowManager::_rssiEchoCb   = nullptr;
volatile bool                        ESPNowManager::_lastSendFailed = false;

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
ESPNowManager::ESPNowManager(DeviceRole role)
    : _role(role),
      _pairingStatus(PAIRING_NONE),
      _pairingMode(false),
      _autoPairEnabled(true),
      _peerCount(0),
      _hasNewEntry(false),
      _awaitingAliveResponse(false),
      _aliveRequestSentAt(0),
      _lastActivity(0),
      _lastSuccessfulSend(0),
      _lastSuccessfulRecv(0),
      _sendFailCount(0),
      _repairingStartedAt(0),
      _repairingActive(false),
      _lastPairBroadcastMs(0),
      _pairBroadcastIntervalMs(500),
      _rssiEnabled(false),
      _rssiDelayMs(0),
      _rssiLastEval(0),
      _lastRssiRecv(-127),
      _lastRssiEcho(-127)
{
    _instance = this;
    memset(_pairedMac,  0xFF, 6);
    memset(_peerName,   0,    ESPNOW_NAME_LEN);
    memset(_rssiCache,  0,    sizeof(_rssiCache));

    // Default device name based on role
    strncpy(_deviceName, (role == MASTER) ? "Master" : "Slave", ESPNOW_NAME_LEN - 1);
    _deviceName[ESPNOW_NAME_LEN - 1] = '\0';
}

// ===========================================================================
// begin()
// ===========================================================================
void ESPNowManager::begin() {
    _pairingStatus        = PAIRING_NONE;
    _awaitingAliveResponse = false;
    _sendFailCount         = 0;
    _repairingActive       = false;
    _lastSendFailed        = false;
    _hasNewEntry           = false;
    _peerCount             = 0;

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

    memset(&_peerInfo, 0, sizeof(_peerInfo));
    _peerInfo.channel = 1;
    _peerInfo.encrypt = false;

    // If we have a known peer (index 0 = most recently connected), use it
    if (_peerCount > 0) {
        memcpy(_peerInfo.peer_addr, _peerList[0].mac, 6);
        memcpy(_pairedMac,          _peerList[0].mac, 6);
        esp_now_add_peer(&_peerInfo);
        Serial.printf("[ESPNowManager] Loaded peer: %s\n", _peerList[0].name);
    }

    // Always register broadcast peer for pairing
    uint8_t broadcast[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    memcpy(_peerInfo.peer_addr, broadcast, 6);
    esp_now_add_peer(&_peerInfo);

    startPairingMode();

    // On IDF 4.x (classic ESP32 Xtensa), RSSI is not available in the recv callback.
    // Enable promiscuous mode automatically so getRssi() works without the user calling enableRssi().
    // On IDF 5.x, recv_info->rx_ctrl->rssi is used instead — promiscuous is not needed.
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
    _rssiEnabled = false;  // reset so enableRssi() actually calls the driver
    enableRssi(true);
#else
    // Re-arm RSSI if it was requested before begin() — WiFi must be up first
    if (_rssiEnabled) {
        _rssiEnabled = false;
        enableRssi(true);
    }
#endif

    _lastActivity = millis();
    Serial.println("[ESPNowManager] Initialized");
}

// ===========================================================================
// end()
// ===========================================================================
void ESPNowManager::end() {
    stopEspNow();
}

void ESPNowManager::stopEspNow() {
    if (_rssiEnabled) enableRssi(false);
    esp_now_deinit();
    WiFi.mode(WIFI_OFF);
    _pairingStatus  = PAIRING_DEAD;
    _pairingMode    = false;
    _repairingActive = false;
    Serial.println("[ESPNowManager] ESP-NOW stopped. Call begin() to restart.");
}

// ===========================================================================
// update()  — call from loop()
// ===========================================================================
void ESPNowManager::update() {
    if (_pairingStatus == PAIRING_DEAD) return;

    unsigned long now = millis();

    // Repairing timeout: give up, stop ESP-NOW
    if (_repairingActive && (now - _repairingStartedAt > repairingTimeoutMs)) {
        Serial.println("[ESPNowManager] Repairing timed out. Stopping ESP-NOW.");
        stopEspNow();
        return;
    }

    // Master: actively broadcast PAIR_REQUEST while in pairing mode and not yet paired
    if (_role == MASTER && _pairingMode && _pairingStatus != PAIRING_PAIRED) {
        if (now - _lastPairBroadcastMs >= pairBroadcastIntervalMs) {
            _lastPairBroadcastMs = now;
            static const uint8_t BROADCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
            pairing_message_t req;
            req.type = MSG_PAIR_REQUEST;
            WiFi.macAddress(req.mac);
            memset(req.data, 0, sizeof(req.data));
            esp_now_send(BROADCAST, (uint8_t*)&req, sizeof(req));
            Serial.println("[ESPNowManager] PAIR_REQUEST broadcast");
        }
        return;
    }

    if (_pairingStatus != PAIRING_PAIRED) return;

    // Waiting for ALIVE_RESPONSE
    if (_awaitingAliveResponse) {
        if (now - _aliveRequestSentAt > aliveResponseMs) {
            Serial.println("[ESPNowManager] No ALIVE_RESPONSE. Connection lost.");
            _awaitingAliveResponse = false;
            enterRepairingMode();
        }
        return;
    }

    // Master: consecutive send failures
    if (_role == MASTER && _lastSendFailed) {
        _lastSendFailed = false;
        _sendFailCount++;
        Serial.printf("[ESPNowManager] Send fail %d/%d\n", _sendFailCount, masterMaxRetries);
        if (_sendFailCount >= masterMaxRetries) {
            _sendFailCount = 0;
            Serial.println("[ESPNowManager] Max retries reached. Sending ALIVE_REQUEST.");
            sendAliveRequest();
            return;
        }
    }

    // Inactivity timeout
    if (now - _lastActivity > aliveTimeoutMs) {
        Serial.println("[ESPNowManager] Inactivity timeout. Sending ALIVE_REQUEST.");
        sendAliveRequest();
    }
}

// ===========================================================================
// Pairing mode control
// ===========================================================================
void ESPNowManager::startPairingMode() {
    _pairingMode = true;
    Serial.println("[ESPNowManager] Pairing mode ON");
}

void ESPNowManager::stopPairingMode() {
    _pairingMode = false;
    Serial.println("[ESPNowManager] Pairing mode OFF");
}

void ESPNowManager::autoPair(bool enable) {
    _autoPairEnabled = enable;
    Serial.printf("[ESPNowManager] autoPair: %s\n", enable ? "ON (accept all)" : "OFF (whitelist)");
}

// ===========================================================================
// Status
// ===========================================================================
bool ESPNowManager::isPaired() const { return _pairingStatus == PAIRING_PAIRED; }
bool ESPNowManager::isDead()   const { return _pairingStatus == PAIRING_DEAD;   }

// ===========================================================================
// Device / peer name
// ===========================================================================
void ESPNowManager::setDeviceName(const char* name) {
    strncpy(_deviceName, name, ESPNOW_NAME_LEN - 1);
    _deviceName[ESPNOW_NAME_LEN - 1] = '\0';
}

const char* ESPNowManager::getDeviceName() const { return _deviceName; }
const char* ESPNowManager::getPeerName()   const { return _peerName;   }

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
    _peerCount       = 0;
    eepromCorrupted  = false;

    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        peer_entry_t e;
        int base = ESPNOW_PEER_LIST_OFFSET + i * ESPNOW_PEER_ENTRY_SIZE;
        EEPROM.readBytes(base, &e, ESPNOW_PEER_ENTRY_SIZE);

        // Sentinel: end of written entries
        bool isSentinel = (e.idx == 0xFF);
        bool isSentinelMac = true;
        for (int m = 0; m < 6; m++) if (e.mac[m] != 0xFF) { isSentinelMac = false; break; }
        if (isSentinel && isSentinelMac) break;

        // Index mismatch: slot is corrupt or unformatted
        if (e.idx != i) {
            Serial.printf("[ESPNowManager] EEPROM slot %d: idx mismatch (got %d). Skipping.\n", i, e.idx);
            eepromCorrupted = true;
            continue;
        }

        // CRC check
        uint16_t expected = calcEntryChecksum(e);
        if (e.crc != expected) {
            Serial.printf("[ESPNowManager] EEPROM slot %d: CRC error. Skipping.\n", i);
            eepromCorrupted = true;
            continue;
        }

        _peerList[_peerCount++] = e;
        Serial.printf("[ESPNowManager] Loaded peer %d: %s\n", i, e.name);
    }

    // Re-write corrected list if any corruption was found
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

    // 1. Write _newEntry first (MRU), unless it duplicates an existing MAC
    if (_hasNewEntry) {
        writeSlot(_newEntry);
    }

    // 2. Write existing list, skipping duplicates of _newEntry
    for (uint8_t i = 0; i < _peerCount && slot < ESPNOW_MAX_PEERS; i++) {
        if (_hasNewEntry && memcmp(_peerList[i].mac, _newEntry.mac, 6) == 0)
            continue;  // already written as index 0
        writeSlot(_peerList[i]);
    }

    // 3. Sentinel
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
    // Search for existing entry by MAC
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
            // Reload so RAM list reflects MRU order
            loadPeerList();
            return;
        }
    }

    // New peer
    peer_entry_t e;
    e.idx = 0;   // will be set correctly in savePeerList
    memcpy(e.mac, mac, 6);
    strncpy(e.name, name, ESPNOW_NAME_LEN - 1);
    e.name[ESPNOW_NAME_LEN - 1] = '\0';
    e.crc = 0;   // will be recalculated in savePeerList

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
            // Shift remaining entries down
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

    // Write sentinel as first entry to signal empty list
    peer_entry_t sentinel;
    memset(&sentinel, 0xFF, sizeof(sentinel));
    EEPROM.writeBytes(ESPNOW_PEER_LIST_OFFSET, &sentinel, ESPNOW_PEER_ENTRY_SIZE);
    EEPROM.commit();
    Serial.println("[ESPNowManager] All peers deleted");
}

// ===========================================================================
// Peer list queries
// ===========================================================================
uint8_t            ESPNowManager::getPeerCount()  const { return _peerCount; }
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
// Master: connectOne()
// ===========================================================================
bool ESPNowManager::connectOne(uint8_t listIdx) {
    const peer_entry_t* e = getPeerByIndex(listIdx);
    if (!e) { Serial.println("[ESPNowManager] connectOne: index not found"); return false; }
    return connectOneByMac(e->mac);
}

bool ESPNowManager::connectOne(const char* name) {
    const peer_entry_t* e = getPeerByName(name);
    if (!e) { Serial.println("[ESPNowManager] connectOne: name not found"); return false; }
    return connectOneByMac(e->mac);
}

bool ESPNowManager::connectOne(const uint8_t* mac) {
    const peer_entry_t* e = getPeerByMac(mac);
    if (!e) { Serial.println("[ESPNowManager] connectOne: MAC not in peer list"); return false; }
    return connectOneByMac(mac);
}

bool ESPNowManager::connectOneByMac(const uint8_t* mac) {
    addEspNowPeer(mac);
    memcpy(_pairedMac, mac, 6);
    memcpy(_peerInfo.peer_addr, mac, 6);

    // Send PAIR_REQUEST directly to this MAC (skip broadcast)
    pairing_message_t req;
    req.type = MSG_PAIR_REQUEST;
    WiFi.macAddress(req.mac);
    memset(req.data, 0, sizeof(req.data));
    esp_err_t r = esp_now_send(mac, (uint8_t*)&req, sizeof(req));
    startPairingMode();
    Serial.printf("[ESPNowManager] connectOne: PAIR_REQUEST sent to known peer (err=%d)\n", (int)r);
    return (r == ESP_OK);
}

// ===========================================================================
// sendData()
// ===========================================================================
bool ESPNowManager::sendData(uint8_t* data, size_t len) {
    if (_pairingStatus != PAIRING_PAIRED) {
        Serial.println("[ESPNowManager] Not paired. Cannot send.");
        return false;
    }
    esp_err_t r = esp_now_send(_peerInfo.peer_addr, data, len);
    if (r != ESP_OK) _lastSendFailed = true;
    return (r == ESP_OK);
}

// ===========================================================================
// Keepalive helpers
// ===========================================================================
void ESPNowManager::sendAliveRequest() {
    pairing_message_t msg;
    msg.type = MSG_ALIVE_REQUEST;
    WiFi.macAddress(msg.mac);
    memset(msg.data, 0, sizeof(msg.data));

    esp_err_t r = esp_now_send(_peerInfo.peer_addr, (uint8_t*)&msg, sizeof(msg));
    if (r == ESP_OK) {
        _awaitingAliveResponse = true;
        _aliveRequestSentAt    = millis();
        Serial.println("[ESPNowManager] ALIVE_REQUEST sent");
    } else {
        Serial.println("[ESPNowManager] Failed to send ALIVE_REQUEST. Entering repairing mode.");
        enterRepairingMode();
    }
}

void ESPNowManager::enterRepairingMode() {
    if (_connLostCb) _connLostCb();
    _pairingStatus         = PAIRING_NONE;
    _awaitingAliveResponse = false;
    _sendFailCount         = 0;
    _repairingActive       = true;
    _repairingStartedAt    = millis();
    startPairingMode();
    Serial.println("[ESPNowManager] Repairing mode active");
}

// ===========================================================================
// Name exchange
// ===========================================================================
void ESPNowManager::sendNameRequest() {
    name_message_t msg;
    msg.type = MSG_NAME_REQUEST;
    WiFi.macAddress(msg.mac);
    memset(msg.name, 0, ESPNOW_NAME_LEN);
    esp_now_send(_peerInfo.peer_addr, (uint8_t*)&msg, sizeof(msg));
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
void ESPNowManager::setUserRecvCallback(UserRecvCallback cb)             { _userRecvCb  = cb; }
void ESPNowManager::setConnectionLostCallback(ConnectionLostCallback cb) { _connLostCb  = cb; }
void ESPNowManager::setRssiEchoCallback(RssiEchoCallback cb)             { _rssiEchoCb  = cb; }

// ---------------------------------------------------------------------------
// sendRssiPing() — ask the peer to report the RSSI it measured for us
// ---------------------------------------------------------------------------
bool ESPNowManager::sendRssiPing() {
    if (_pairingStatus != PAIRING_PAIRED) return false;
    int8_t myRssiForPeer = getRssi(_pairedMac);  // uses cache (works on both IDF 4.x and 5.x)
    rssi_message_t msg;
    msg.type             = MSG_RSSI_PING;
    WiFi.macAddress(msg.mac);
    msg.rssi_sender      = myRssiForPeer;
    msg.rssi_at_receiver = 0;  // unused in ping direction
    esp_err_t r = esp_now_send(_peerInfo.peer_addr, (uint8_t*)&msg, sizeof(msg));
    Serial.printf("[ESPNowManager] RSSI_PING sent (our RSSI for peer: %d dBm)\n", myRssiForPeer);
    return (r == ESP_OK);
}

// ---------------------------------------------------------------------------
// sendRssiEcho() — reply to a ping with the RSSI we measured for the sender
// ---------------------------------------------------------------------------
void ESPNowManager::sendRssiEcho(const uint8_t* dest_mac, int8_t rssi_at_receiver) {
    rssi_message_t msg;
    msg.type             = MSG_RSSI_ECHO;
    WiFi.macAddress(msg.mac);
    msg.rssi_sender      = getRssi(_pairedMac);  // our best known RSSI for the peer
    msg.rssi_at_receiver = rssi_at_receiver;      // RSSI we just measured for the ping
    esp_now_send(dest_mac, (uint8_t*)&msg, sizeof(msg));
    Serial.printf("[ESPNowManager] RSSI_ECHO sent (peer's RSSI for us: %d dBm)\n",
                  rssi_at_receiver);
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

void ESPNowManager::rssiDelay(uint32_t ms) {
    _rssiDelayMs = ms;
}

int8_t ESPNowManager::getRssi(const uint8_t* mac) const {
    // Check cache (populated by promiscuous RX on IDF 4.x or recv_info on IDF 5.x)
    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        bool allZero = true;
        for (int m = 0; m < 6; m++) if (_rssiCache[i].mac[m] != 0) { allZero = false; break; }
        if (allZero) continue;
        if (memcmp(_rssiCache[i].mac, mac, 6) == 0) return _rssiCache[i].rssi;
    }
    // Fallback: paired peer direct value (always valid on IDF 5.x after first frame)
    if (memcmp(_pairedMac, mac, 6) == 0) return _lastRssiRecv;
    return -127;
}

// ---------------------------------------------------------------------------
// Static promiscuous callback
// ---------------------------------------------------------------------------
void ESPNowManager::OnPromiscuousRx(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (!_instance || !_instance->_rssiEnabled) return;
    if (type != WIFI_PKT_MGMT) return;

    unsigned long now = millis();
    if (_instance->_rssiDelayMs > 0 &&
        (now - _instance->_rssiLastEval) < _instance->_rssiDelayMs) return;
    _instance->_rssiLastEval = now;

    // ESP-NOW uses action frames (subtype 0xD0) with Espressif OUI
    static const uint8_t ACTION_SUBTYPE  = 0xD0;
    static const uint8_t ESPRESSIF_OUI[] = {0x18, 0xFE, 0x34};

    const wifi_promiscuous_pkt_t* ppkt    = (wifi_promiscuous_pkt_t*)buf;
    const uint8_t*                payload = ppkt->payload;

    uint8_t frame_ctrl_lsb = payload[0];
    // 802.11 action frame: 24-byte MAC header, then 1-byte category, then 3-byte OUI
    const uint8_t* oui     = payload + 25;

    if (frame_ctrl_lsb != ACTION_SUBTYPE) return;
    if (memcmp(oui, ESPRESSIF_OUI, 3) != 0) return;

    // Sender MAC is at bytes 10..15 of the 802.11 header
    const uint8_t* sender_mac = payload + 10;

    // Ignore broadcast
    bool isBroadcast = true;
    for (int i = 0; i < 6; i++) if (sender_mac[i] != 0xFF) { isBroadcast = false; break; }
    if (isBroadcast) return;

    // Cache RSSI for any non-broadcast ESP-NOW sender — peer list check happens in getRssi()
    // This avoids a race condition where the sender is paired but not yet in _peerList

    int8_t rssi = ppkt->rx_ctrl.rssi;

    // Update or insert into cache
    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        if (memcmp(_instance->_rssiCache[i].mac, sender_mac, 6) == 0) {
            _instance->_rssiCache[i].rssi = rssi;
            _instance->_rssiCache[i].ts   = now;
            return;
        }
    }
    // Find empty slot
    for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
        bool empty = true;
        for (int m = 0; m < 6; m++) if (_instance->_rssiCache[i].mac[m] != 0) { empty = false; break; }
        if (empty) {
            memcpy(_instance->_rssiCache[i].mac, sender_mac, 6);
            _instance->_rssiCache[i].rssi = rssi;
            _instance->_rssiCache[i].ts   = now;
            return;
        }
    }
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

    if (status == ESP_NOW_SEND_SUCCESS) {
        _instance->_lastSuccessfulSend = millis();
        _instance->_lastActivity       = millis();
        _instance->_sendFailCount      = 0;
        _lastSendFailed                = false;
    } else {
        _lastSendFailed = true;
    }

    char mac[18];
    snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac_addr[0],mac_addr[1],mac_addr[2],mac_addr[3],mac_addr[4],mac_addr[5]);
    Serial.printf("[ESPNowManager] Sent to %s: %s\n", mac,
                  status == ESP_NOW_SEND_SUCCESS ? "OK" : "FAIL");
}

// ===========================================================================
// OnDataRecv (static) — signature varies between ESP32 Arduino Core 2.x / 3.x
// ===========================================================================
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void ESPNowManager::OnDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
    if (_instance == nullptr) return;
    const uint8_t* mac_addr = recv_info->src_addr;
    // Capture RSSI directly from the receive metadata — no promiscuous mode needed
    if (recv_info->rx_ctrl != nullptr) {
        _instance->_lastRssiRecv = (int8_t)recv_info->rx_ctrl->rssi;
        // Also update promiscuous cache for getRssi() compatibility
        const uint8_t* sm = mac_addr;
        for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
            if (memcmp(_instance->_rssiCache[i].mac, sm, 6) == 0) {
                _instance->_rssiCache[i].rssi = _instance->_lastRssiRecv;
                _instance->_rssiCache[i].ts   = millis();
                goto rssi_done;
            }
        }
        for (uint8_t i = 0; i < ESPNOW_MAX_PEERS; i++) {
            bool empty = true;
            for (int m = 0; m < 6; m++) if (_instance->_rssiCache[i].mac[m]) { empty = false; break; }
            if (empty) {
                memcpy(_instance->_rssiCache[i].mac, sm, 6);
                _instance->_rssiCache[i].rssi = _instance->_lastRssiRecv;
                _instance->_rssiCache[i].ts   = millis();
                break;
            }
        }
        rssi_done:;
    }
#else
void ESPNowManager::OnDataRecv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    if (_instance == nullptr) return;
#endif

    char macStr[18];
    snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac_addr[0],mac_addr[1],mac_addr[2],mac_addr[3],mac_addr[4],mac_addr[5]);

    if (len < 1) return;
    uint8_t msgType = data[0];

    // ── Name exchange ─────────────────────────────────────────────────────────
    if (msgType == MSG_NAME_REQUEST) {
        Serial.println("[ESPNowManager] NAME_REQUEST received");
        _instance->sendNameResponse(mac_addr);
        return;
    }

    if (msgType == MSG_NAME_RESPONSE && len >= (int)sizeof(name_message_t)) {
        const name_message_t* nm = (const name_message_t*)data;
        strncpy(_instance->_peerName, nm->name, ESPNOW_NAME_LEN - 1);
        _instance->_peerName[ESPNOW_NAME_LEN - 1] = '\0';
        // Persist: update peer list with received name
        _instance->updateOrAddPeer(mac_addr, _instance->_peerName);
        Serial.printf("[ESPNowManager] Peer name: %s\n", _instance->_peerName);
        return;
    }

    // ── RSSI ping / echo ─────────────────────────────────────────────────────
    if (msgType == MSG_RSSI_PING && len >= (int)sizeof(rssi_message_t)) {
        int8_t rssiForPeer = _instance->getRssi(_instance->_pairedMac);
        Serial.printf("[ESPNowManager] RSSI_PING received (peer has us at %d dBm). "
                      "We have peer at %d dBm.\n",
                      ((const rssi_message_t*)data)->rssi_sender,
                      rssiForPeer);
        _instance->sendRssiEcho(mac_addr, rssiForPeer);
        return;
    }

    if (msgType == MSG_RSSI_ECHO && len >= (int)sizeof(rssi_message_t)) {
        const rssi_message_t* rm = (const rssi_message_t*)data;
        _instance->_lastRssiEcho = rm->rssi_at_receiver;
        int8_t rssiLocal = _instance->getRssi(_instance->_pairedMac);
        Serial.printf("[ESPNowManager] RSSI_ECHO received: "
                      "peer has us at %d dBm, we have peer at %d dBm.\n",
                      rm->rssi_at_receiver, rssiLocal);
        if (_rssiEchoCb) _rssiEchoCb(rssiLocal, rm->rssi_at_receiver);
        return;
    }

    // ── Keepalive ─────────────────────────────────────────────────────────────
    if (msgType == MSG_ALIVE_REQUEST) {
        Serial.println("[ESPNowManager] ALIVE_REQUEST received. Responding.");
        _instance->_lastActivity = millis();

        pairing_message_t resp;
        resp.type = MSG_ALIVE_RESPONSE;
        WiFi.macAddress(resp.mac);
        memset(resp.data, 0, sizeof(resp.data));
        esp_now_send(mac_addr, (uint8_t*)&resp, sizeof(resp));
        return;
    }

    if (msgType == MSG_ALIVE_RESPONSE) {
        Serial.println("[ESPNowManager] ALIVE_RESPONSE received. Connection confirmed.");
        _instance->_awaitingAliveResponse = false;
        _instance->_lastActivity          = millis();
        _instance->_lastSuccessfulRecv    = millis();
        _instance->_sendFailCount         = 0;
        return;
    }

    // ── Pairing handshake ─────────────────────────────────────────────────────
    if (len >= (int)sizeof(pairing_message_t)) {
        const pairing_message_t* pm = (const pairing_message_t*)data;

        if (_instance->_pairingMode) {

            // SLAVE: receive PAIR_REQUEST
            if (_instance->_role == SLAVE && msgType == MSG_PAIR_REQUEST) {

                // Whitelist check when autoPair is OFF
                if (!_instance->_autoPairEnabled) {
                    if (_instance->getPeerByMac(mac_addr) == nullptr) {
                        Serial.printf("[ESPNowManager] PAIR_REQUEST from unknown peer %s rejected (whitelist)\n", macStr);
                        return;
                    }
                }

                Serial.println("[ESPNowManager] PAIR_REQUEST received");
                _instance->addEspNowPeer(mac_addr);

                pairing_message_t resp;
                resp.type = MSG_PAIR_RESPONSE;
                WiFi.macAddress(resp.mac);
                memset(resp.data, 0, sizeof(resp.data));
                esp_now_send(mac_addr, (uint8_t*)&resp, sizeof(resp));
                Serial.println("[ESPNowManager] PAIR_RESPONSE sent");
                return;
            }

            // MASTER: receive PAIR_RESPONSE
            if (_instance->_role == MASTER && msgType == MSG_PAIR_RESPONSE) {
                Serial.println("[ESPNowManager] PAIR_RESPONSE received");
                memcpy(_instance->_pairedMac, pm->mac, 6);
                _instance->_pairingStatus = PAIRING_PAIRED;
                memcpy(_instance->_peerInfo.peer_addr, pm->mac, 6);
                _instance->addEspNowPeer(pm->mac);

                pairing_message_t conf;
                conf.type = MSG_PAIR_CONFIRM;
                WiFi.macAddress(conf.mac);
                memset(conf.data, 0, sizeof(conf.data));
                esp_now_send(mac_addr, (uint8_t*)&conf, sizeof(conf));
                Serial.println("[ESPNowManager] PAIR_CONFIRM sent");

                _instance->stopPairingMode();
                _instance->_repairingActive = false;
                _instance->_lastActivity    = millis();

                // Kick off name exchange
                _instance->sendNameRequest();
                return;
            }

            // SLAVE: receive PAIR_CONFIRM
            if (_instance->_role == SLAVE && msgType == MSG_PAIR_CONFIRM) {
                Serial.println("[ESPNowManager] PAIR_CONFIRM received");
                memcpy(_instance->_pairedMac, pm->mac, 6);
                _instance->_pairingStatus = PAIRING_PAIRED;
                memcpy(_instance->_peerInfo.peer_addr, pm->mac, 6);
                _instance->addEspNowPeer(pm->mac);

                _instance->stopPairingMode();
                _instance->_repairingActive = false;
                _instance->_lastActivity    = millis();

                // Respond to the name request that master will send
                // (master initiates NAME_REQUEST, slave will respond in the NAME_REQUEST branch above)
                return;
            }
        }
    }

    // ── User data ─────────────────────────────────────────────────────────────
    _instance->_lastActivity       = millis();
    _instance->_lastSuccessfulRecv = millis();

    if (_userRecvCb) _userRecvCb(mac_addr, data, len);
}
