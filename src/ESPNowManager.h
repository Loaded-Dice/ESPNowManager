#ifndef ESPNOW_MANAGER_H
#define ESPNOW_MANAGER_H

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <EEPROM.h>

// ---------------------------------------------------------------------------
// Peer list size — override before #include if needed
// ---------------------------------------------------------------------------
#ifndef ESPNOW_MAX_PEERS
#define ESPNOW_MAX_PEERS 10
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
#define MSG_NES_COMMAND     0x10   // user-defined command (pass-through)
#define MSG_ALIVE_REQUEST   0x20
#define MSG_ALIVE_RESPONSE  0x21
#define MSG_NAME_REQUEST    0x30
#define MSG_NAME_RESPONSE   0x31
#define MSG_RSSI_PING       0x40   // request peer to echo back its received RSSI
#define MSG_RSSI_ECHO       0x41   // response: peer's measured RSSI of our ping

// ---------------------------------------------------------------------------
// Pairing / connection states
// ---------------------------------------------------------------------------
#define PAIRING_NONE    0x00   // not paired; pairing mode may be active
#define PAIRING_PAIRED  0x01   // paired and connection alive
#define PAIRING_DEAD    0x02   // ESP-NOW stopped — call begin() to restart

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
#define DEFAULT_REPAIRING_TIMEOUT_MS  10000
#define DEFAULT_MASTER_MAX_RETRIES    3

// ---------------------------------------------------------------------------
// CRC-16 (CCITT, poly 0x1021)
// ---------------------------------------------------------------------------
#define CRC16_POLY  0x1021

uint16_t crc16_update(uint16_t crc, const uint8_t* data, uint16_t len);
uint16_t crc16(const uint8_t* data, uint16_t len);

// ---------------------------------------------------------------------------
// Peer list entry stored in EEPROM and RAM
// ---------------------------------------------------------------------------
struct peer_entry_t {
    uint8_t  idx;                  // position index; 0xFF = sentinel / invalid
    uint8_t  mac[6];
    char     name[ESPNOW_NAME_LEN];
    uint16_t crc;                  // CRC16 over idx + mac + name (strlen bytes)
};

// ---------------------------------------------------------------------------
// Wire frame: standard pairing / keepalive messages
// ---------------------------------------------------------------------------
typedef struct {
    uint8_t type;
    uint8_t mac[6];
    uint8_t data[8];
} pairing_message_t;

// Wire frame: name exchange
typedef struct {
    uint8_t type;
    uint8_t mac[6];
    char    name[ESPNOW_NAME_LEN];
} name_message_t;

// Wire frame: RSSI ping / echo
// PING: sender fills rssi_sender = its own cached RSSI of peer (-127 if unknown)
// ECHO: responder fills rssi_at_receiver = RSSI it measured when receiving the PING
typedef struct {
    uint8_t type;
    uint8_t mac[6];
    int8_t  rssi_sender;      // RSSI the sender has for the peer (from its cache)
    int8_t  rssi_at_receiver; // filled by receiver: RSSI it measured for this frame
} rssi_message_t;

// ---------------------------------------------------------------------------
// RSSI cache entry (one slot per known peer)
// ---------------------------------------------------------------------------
struct rssi_entry_t {
    uint8_t       mac[6];
    int8_t        rssi;
    unsigned long ts;
};

// ---------------------------------------------------------------------------
enum DeviceRole { MASTER, SLAVE };

// ---------------------------------------------------------------------------
class ESPNowManager {
public:
    explicit ESPNowManager(DeviceRole role);

    // Core lifecycle
    void begin();
    void update();   // must be called from loop()
    void end();      // stop ESP-NOW and release WiFi

    // Pairing control
    void startPairingMode();
    void stopPairingMode();
    void autoPair(bool enable);   // slave only; true = accept all, false = whitelist

    // Status
    bool isPaired()  const;
    bool isDead()    const;
    bool eepromCorrupted = false;

    // Own device name (RAM only, reset on reboot)
    void        setDeviceName(const char* name);
    const char* getDeviceName() const;

    // Peer name (filled after NAME_RESPONSE received)
    const char* getPeerName() const;

    // Peer list queries
    uint8_t            getPeerCount()                        const;
    const peer_entry_t* getPeerList()                        const;
    const peer_entry_t* getPeerByMac(const uint8_t* mac)    const;
    const peer_entry_t* getPeerByIndex(uint8_t idx)         const;
    const peer_entry_t* getPeerByName(const char* name)     const;

    // Peer list management
    void deletePeer(const uint8_t* mac);
    void deleteAllPeers();

    // Master: connect to a known peer from the list
    bool connectOne(uint8_t listIdx);
    bool connectOne(const char* name);
    bool connectOne(const uint8_t* mac);

    // Send user data (returns false if not paired or driver error)
    bool sendData(uint8_t* data, size_t len);

    // Timestamps of last confirmed sent / received user-data packet
    unsigned long getLastSentMs() const { return _lastSuccessfulSend; }
    unsigned long getLastRecvMs() const { return _lastSuccessfulRecv; }

    // RSSI
    // On IDF 5.x (ESP32-C3, S3 etc.) RSSI is captured directly from the recv
    // callback — no promiscuous mode needed, always available after pairing.
    // On IDF 4.x (classic ESP32 Xtensa) the promiscuous path is used instead.
    void   enableRssi(bool enable);   // promiscuous path (IDF 4.x only)
    void   rssiDelay(uint32_t ms);
    int8_t getRssi(const uint8_t* mac) const;

    // RSSI echo: sends MSG_RSSI_PING to the paired peer.
    // The peer replies with MSG_RSSI_ECHO containing its measured RSSI for us.
    // Result delivered via RssiEchoCallback(rssi_we_measured, rssi_peer_measured).
    typedef void (*RssiEchoCallback)(int8_t rssi_local, int8_t rssi_remote);
    bool sendRssiPing();
    void setRssiEchoCallback(RssiEchoCallback cb);

    // Keepalive timing — set before begin()
    uint32_t aliveTimeoutMs          = DEFAULT_ALIVE_TIMEOUT_MS;
    uint32_t aliveResponseMs         = DEFAULT_ALIVE_RESPONSE_MS;
    uint32_t repairingTimeoutMs      = DEFAULT_REPAIRING_TIMEOUT_MS;
    uint8_t  masterMaxRetries        = DEFAULT_MASTER_MAX_RETRIES;
    uint32_t pairBroadcastIntervalMs = 500;  // master: ms between PAIR_REQUEST broadcasts

    // Callbacks
    typedef void (*UserRecvCallback)(const uint8_t* mac_addr,
                                     const uint8_t* data,
                                     int len);
    typedef void (*ConnectionLostCallback)();

    void setUserRecvCallback(UserRecvCallback cb);
    void setConnectionLostCallback(ConnectionLostCallback cb);

private:
    // Role & pairing state
    DeviceRole _role;
    uint8_t    _pairingStatus;
    bool       _pairingMode;
    bool       _autoPairEnabled;   // slave whitelist switch
    esp_now_peer_info_t _peerInfo;

    // Own name (RAM)
    char _deviceName[ESPNOW_NAME_LEN];

    // Connected peer's name (received via NAME_RESPONSE)
    char _peerName[ESPNOW_NAME_LEN];

    // Currently connected peer MAC (mirrors _peerInfo.peer_addr)
    uint8_t _pairedMac[6];

    // Peer list (RAM mirror of EEPROM)
    peer_entry_t _peerList[ESPNOW_MAX_PEERS];
    uint8_t      _peerCount;
    peer_entry_t _newEntry;
    bool         _hasNewEntry;

    // Keepalive state
    bool          _awaitingAliveResponse;
    unsigned long _aliveRequestSentAt;
    unsigned long _lastActivity;
    unsigned long _lastSuccessfulSend;
    unsigned long _lastSuccessfulRecv;

    // Master retry tracking
    uint8_t       _sendFailCount;

    // Repairing-after-loss state
    unsigned long _repairingStartedAt;
    bool          _repairingActive;

    // Master broadcast pairing
    unsigned long _lastPairBroadcastMs;
    uint32_t      _pairBroadcastIntervalMs;

    // RSSI
    bool          _rssiEnabled;
    uint32_t      _rssiDelayMs;
    unsigned long _rssiLastEval;
    rssi_entry_t  _rssiCache[ESPNOW_MAX_PEERS];

    // Internal helpers
    void loadPeerList();
    void savePeerList();
    void updateOrAddPeer(const uint8_t* mac, const char* name);
    uint16_t calcEntryChecksum(const peer_entry_t& e) const;

    void addEspNowPeer(const uint8_t* mac_addr);
    void removeEspNowPeer(const uint8_t* mac_addr);

    void sendAliveRequest();
    void sendNameRequest();
    void sendNameResponse(const uint8_t* dest_mac);
    void sendRssiEcho(const uint8_t* dest_mac, int8_t rssi_at_receiver);

    void enterRepairingMode();
    void stopEspNow();

    bool connectOneByMac(const uint8_t* mac);

    // Static ESP-NOW callbacks
    // ESP32 Arduino Core 3.x changed the callback signatures — handle both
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
    static ESPNowManager*        _instance;
    static UserRecvCallback      _userRecvCb;
    static ConnectionLostCallback _connLostCb;
    static RssiEchoCallback      _rssiEchoCb;
    static volatile bool         _lastSendFailed;

    // RSSI state: last measured RSSI for the paired peer (from recv callback)
    int8_t        _lastRssiRecv;   // RSSI of last frame we received from peer
    int8_t        _lastRssiEcho;   // RSSI the peer reported back via RSSI_ECHO
};

#endif // ESPNOW_MANAGER_H
