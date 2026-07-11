#ifndef ESPNOW_MANAGER_H
#define ESPNOW_MANAGER_H

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <EEPROM.h>

// ---------------------------------------------------------------------------
// Dynamic passive/active pairing with multi-peer support.
//
//   PASSIVE  (advertiser)  : broadcasts MSG_ADVERTISE beacons for a time
//                            window and auto-accepts incoming PAIR_REQUESTs
//                            during that window. Known peers (flash whitelist)
//                            are ALWAYS accepted, even outside the window.
//   ACTIVE   (scanner)     : listens for advertisers, collects them in a
//                            discovery list, then the user picks one and we
//                            initiate the handshake via pairWith().
//
// A single instance can hold several simultaneous sessions (e.g. be passive
// toward one peer and active toward another at the same time).
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Sizing — override before #include if needed
// ---------------------------------------------------------------------------
#ifndef ESPNOW_MAX_PEERS
#define ESPNOW_MAX_PEERS 10          // persisted known-peer / whitelist entries
#endif

#ifndef ESPNOW_MAX_ACTIVE
#define ESPNOW_MAX_ACTIVE 6          // simultaneous live sessions
#endif

#ifndef ESPNOW_MAX_DISCOVERED
#define ESPNOW_MAX_DISCOVERED 12     // advertisers cached during a scan
#endif

#define ESPNOW_NAME_LEN   26   // 25 usable chars + '\0'

// ---------------------------------------------------------------------------
// EEPROM layout
//   Bytes 0..25              : reserved for own device name (not written yet)
//   Bytes 26..26+35*MAX-1    : peer entries (35 bytes each)
// ---------------------------------------------------------------------------
#define ESPNOW_PEER_ENTRY_SIZE  35   // 1 (idx) + 6 (mac) + 26 (name) + 2 (crc)
#define ESPNOW_PEER_LIST_OFFSET 26
#define ESPNOW_EEPROM_SIZE      (ESPNOW_PEER_LIST_OFFSET + ESPNOW_PEER_ENTRY_SIZE * ESPNOW_MAX_PEERS)

// ---------------------------------------------------------------------------
// Message type bytes
// ---------------------------------------------------------------------------
#define MSG_PAIR_REQUEST    0x01
#define MSG_PAIR_RESPONSE   0x02
#define MSG_PAIR_CONFIRM    0x03
#define MSG_ADVERTISE       0x04   // passive beacon: "I am available for pairing"
#define MSG_NES_COMMAND     0x10   // user-defined command (pass-through)
#define MSG_ALIVE_REQUEST   0x20
#define MSG_ALIVE_RESPONSE  0x21
#define MSG_NAME_REQUEST    0x30
#define MSG_NAME_RESPONSE   0x31
#define MSG_RSSI_PING       0x40   // request peer to echo back its received RSSI
#define MSG_RSSI_ECHO       0x41   // response: peer's measured RSSI of our ping

// ---------------------------------------------------------------------------
// Overall driver state (not per-peer)
// ---------------------------------------------------------------------------
#define ESPNOW_STATE_DOWN   0x00   // ESP-NOW not running (before begin / after end)
#define ESPNOW_STATE_UP     0x01   // ESP-NOW running

// ---------------------------------------------------------------------------
// RSSI via promiscuous mode is NOT supported on ESP32-C3 (RISC-V) when
// ESP-NOW is active — the IDF 5.x driver disables promiscuous internally.
// It works on classic ESP32 (Xtensa, Arduino Core 2.x).
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Default keepalive timing (ms) — all overridable before begin()
// ---------------------------------------------------------------------------
#define DEFAULT_ALIVE_TIMEOUT_MS      5000
#define DEFAULT_ALIVE_RESPONSE_MS     2000
#define DEFAULT_MASTER_MAX_RETRIES    3

// ---------------------------------------------------------------------------
// CRC-16 (CCITT, poly 0x1021)
// ---------------------------------------------------------------------------
#define CRC16_POLY  0x1021

uint16_t crc16_update(uint16_t crc, const uint8_t* data, uint16_t len);
uint16_t crc16(const uint8_t* data, uint16_t len);

// ---------------------------------------------------------------------------
// Peer list entry stored in EEPROM and RAM (persistent known-peer whitelist)
// ---------------------------------------------------------------------------
struct peer_entry_t {
    uint8_t  idx;                  // position index; 0xFF = sentinel / invalid
    uint8_t  mac[6];
    char     name[ESPNOW_NAME_LEN];
    uint16_t crc;                  // CRC16 over idx + mac + name (strlen bytes)
};

// ---------------------------------------------------------------------------
// Discovered advertiser (RAM only, filled while actively scanning)
// ---------------------------------------------------------------------------
struct discovered_t {
    uint8_t       mac[6];
    char          name[ESPNOW_NAME_LEN];
    int8_t        rssi;
    unsigned long lastSeen;
};

// ---------------------------------------------------------------------------
// Live session with one peer (RAM only)
// ---------------------------------------------------------------------------
struct session_t {
    bool          active;          // slot in use
    bool          paired;          // handshake completed
    bool          initiator;       // true = we started the handshake (active side)
    uint8_t       mac[6];
    char          name[ESPNOW_NAME_LEN];
    unsigned long lastActivity;    // last frame in either direction
    bool          awaitingAlive;
    unsigned long aliveSentAt;
    uint8_t       sendFailCount;
    int8_t        rssi;
    bool          namePending;       // paired, still waiting for the peer's alias
    unsigned long namePendingSince;  // millis() when the name wait started
};

// ---------------------------------------------------------------------------
// Wire frame: standard pairing / keepalive messages
// ---------------------------------------------------------------------------
typedef struct {
    uint8_t type;
    uint8_t mac[6];
    uint8_t data[8];
} pairing_message_t;

// Wire frame: advertise beacon + name exchange (both carry a name)
typedef struct {
    uint8_t type;
    uint8_t mac[6];
    char    name[ESPNOW_NAME_LEN];
} name_message_t;

// Wire frame: RSSI ping / echo
typedef struct {
    uint8_t type;
    uint8_t mac[6];
    int8_t  rssi_sender;      // RSSI the sender has for the peer (from its cache)
    int8_t  rssi_at_receiver; // filled by receiver: RSSI it measured for this frame
} rssi_message_t;

// ---------------------------------------------------------------------------
// RSSI cache entry (one slot per seen MAC)
// ---------------------------------------------------------------------------
struct rssi_entry_t {
    uint8_t       mac[6];
    int8_t        rssi;
    unsigned long ts;
};

// ---------------------------------------------------------------------------
class ESPNowManager {
public:
    ESPNowManager();

    // Core lifecycle
    void begin();
    void update();   // must be called from loop()
    void end();      // stop ESP-NOW and release WiFi

    // ---- Passive pairing (advertiser) --------------------------------------
    // Broadcast availability + auto-accept incoming requests for durationMs.
    // Known peers are always accepted regardless of the window.
    void startPassivePairing(uint32_t durationMs);
    void stopPassivePairing();
    bool isAdvertising() const { return _passiveActive; }

    // ---- Active pairing (scanner) ------------------------------------------
    // Listen for advertisers for durationMs and collect them.
    void startActiveScan(uint32_t durationMs);
    void stopActiveScan();
    bool isScanning() const { return _scanActive; }

    uint8_t             getDiscoveredCount() const;
    const discovered_t* getDiscoveredList()  const { return _discovered; }
    void                clearDiscovered();

    // Initiate a handshake with a chosen peer (discovered OR known MAC).
    bool pairWith(const uint8_t* mac);
    bool pairWith(uint8_t discIdx);           // index into the discovery list

    // Connect to a KNOWN peer from the flash list (thin wrappers over pairWith)
    bool connectOne(uint8_t listIdx);
    bool connectOne(const char* name);
    bool connectOne(const uint8_t* mac);

    // Tear down an active session (or all of them)
    void unpair(const uint8_t* mac);
    void unpairAll();

    // ---- Status ------------------------------------------------------------
    bool    isPaired()      const;                    // any active session?
    bool    isPairedWith(const uint8_t* mac) const;
    uint8_t getActivePeerCount() const;
    bool    isDead()        const;                    // ESP-NOW stopped
    bool    eepromCorrupted = false;

    // Own device name (RAM only, reset on reboot)
    void        setDeviceName(const char* name);
    const char* getDeviceName() const;

    // Peer name of a session (nullptr if not connected to that MAC)
    const char* getPeerName() const;                  // first active session
    const char* getPeerName(const uint8_t* mac) const;

    // ---- Persistent peer list queries --------------------------------------
    uint8_t             getPeerCount()                     const;
    const peer_entry_t* getPeerList()                      const;
    const peer_entry_t* getPeerByMac(const uint8_t* mac)   const;
    const peer_entry_t* getPeerByIndex(uint8_t idx)        const;
    const peer_entry_t* getPeerByName(const char* name)    const;

    void deletePeer(const uint8_t* mac);
    void deleteAllPeers();

    // ---- Send --------------------------------------------------------------
    bool sendData(const uint8_t* mac, uint8_t* data, size_t len);  // one peer
    bool sendDataAll(uint8_t* data, size_t len);                   // all paired
    bool sendData(uint8_t* data, size_t len) { return sendDataAll(data, len); } // compat

    unsigned long getLastSentMs() const { return _lastSuccessfulSend; }
    unsigned long getLastRecvMs() const { return _lastSuccessfulRecv; }

    // ---- RSSI --------------------------------------------------------------
    void   enableRssi(bool enable);   // promiscuous path (IDF 4.x only)
    void   rssiDelay(uint32_t ms);
    int8_t getRssi(const uint8_t* mac) const;

    typedef void (*RssiEchoCallback)(int8_t rssi_local, int8_t rssi_remote);
    bool sendRssiPing();                       // first active session
    bool sendRssiPing(const uint8_t* mac);
    void setRssiEchoCallback(RssiEchoCallback cb);

    // ---- Keepalive timing — set before begin() -----------------------------
    uint32_t aliveTimeoutMs          = DEFAULT_ALIVE_TIMEOUT_MS;
    uint32_t aliveResponseMs         = DEFAULT_ALIVE_RESPONSE_MS;
    uint8_t  masterMaxRetries        = DEFAULT_MASTER_MAX_RETRIES;
    uint32_t pairBroadcastIntervalMs = 500;    // ms between MSG_ADVERTISE beacons
    uint32_t pairTimeoutMs           = 10000;  // drop a half-open handshake after this
    uint32_t nameTimeoutMs           = 1500;   // no name exchanged -> save peer as "unknown-<MAC>"

    // ---- Callbacks ---------------------------------------------------------
    typedef void (*UserRecvCallback)(const uint8_t* mac_addr,
                                     const uint8_t* data,
                                     int len);
    typedef void (*ConnectionLostCallback)(const uint8_t* mac);
    typedef void (*PairedCallback)(const uint8_t* mac, const char* name);

    void setUserRecvCallback(UserRecvCallback cb);
    void setConnectionLostCallback(ConnectionLostCallback cb);
    void setPairedCallback(PairedCallback cb);

private:
    // Driver / pairing-mode state
    uint8_t _driverState;

    bool          _passiveActive;
    unsigned long _passiveUntil;
    unsigned long _lastAdvertiseMs;

    bool          _scanActive;
    unsigned long _scanUntil;

    // Own name (RAM)
    char _deviceName[ESPNOW_NAME_LEN];

    // Live sessions
    session_t _sessions[ESPNOW_MAX_ACTIVE];

    // Discovery list (populated while scanning)
    discovered_t _discovered[ESPNOW_MAX_DISCOVERED];
    uint8_t      _discoveredCount;

    // Persistent peer list (RAM mirror of EEPROM)
    peer_entry_t _peerList[ESPNOW_MAX_PEERS];
    uint8_t      _peerCount;
    peer_entry_t _newEntry;
    bool         _hasNewEntry;

    // Global activity timestamps (any peer)
    unsigned long _lastSuccessfulSend;
    unsigned long _lastSuccessfulRecv;

    // RSSI
    bool          _rssiEnabled;
    uint32_t      _rssiDelayMs;
    unsigned long _rssiLastEval;
    rssi_entry_t  _rssiCache[ESPNOW_MAX_PEERS];
    int8_t        _lastRssiRecv;
    int8_t        _lastRssiEcho;

    // ---- Session helpers ---------------------------------------------------
    session_t* findSession(const uint8_t* mac);
    session_t* newSession(const uint8_t* mac, bool initiator);
    void       dropSession(session_t* s, bool fireCallback);

    // ---- Persistence helpers -----------------------------------------------
    void loadPeerList();
    void savePeerList();
    void updateOrAddPeer(const uint8_t* mac, const char* name);
    void persistUnknown(const uint8_t* mac);   // save a nameless paired peer as "unknown-<MAC>"
    uint16_t calcEntryChecksum(const peer_entry_t& e) const;

    // ---- ESP-NOW peer registration -----------------------------------------
    void addEspNowPeer(const uint8_t* mac_addr);
    void removeEspNowPeer(const uint8_t* mac_addr);

    // ---- Protocol helpers --------------------------------------------------
    void sendAdvertise();
    void addDiscovered(const uint8_t* mac, const char* name, int8_t rssi);

    void sendAliveRequest(session_t* s);
    void sendNameRequest(const uint8_t* dest_mac);
    void sendNameResponse(const uint8_t* dest_mac);
    void sendRssiEcho(const uint8_t* dest_mac, int8_t rssi_at_receiver);

    void stopEspNow();

    // Static ESP-NOW callbacks
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    static void OnDataSent(const wifi_tx_info_t* tx_info, esp_now_send_status_t status);
    static void OnDataRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len);
#else
    static void OnDataSent(const uint8_t* mac_addr, esp_now_send_status_t status);
    static void OnDataRecv(const uint8_t* mac_addr, const uint8_t* data, int len);
#endif

    // Promiscuous callback for RSSI
    static void OnPromiscuousRx(void* buf, wifi_promiscuous_pkt_type_t type);

    // Singleton pointer and static callback targets
    static ESPNowManager*         _instance;
    static UserRecvCallback       _userRecvCb;
    static ConnectionLostCallback _connLostCb;
    static PairedCallback         _pairedCb;
    static RssiEchoCallback       _rssiEchoCb;

    // Instance body of the recv handler (invoked from the static callback)
    void handleRecv(const uint8_t* mac_addr, const uint8_t* data, int len);
    void cacheRssi(const uint8_t* mac, int8_t rssi);
};

#endif // ESPNOW_MANAGER_H
