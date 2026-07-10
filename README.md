# ESPNowManager

Dynamic **passive / active** ESP-NOW pairing manager for ESP32, with **simultaneous
multi-peer sessions**, live device discovery, a persistent peer list, keepalive
watchdog and optional RSSI monitoring.

Instead of hard-coded Master/Slave roles, a device chooses its pairing behaviour at
runtime — think BLE advertiser / scanner:

- **Passive (advertiser):** broadcasts "I'm available" beacons for a time window and
  auto-accepts incoming pairing requests during it. Known peers (flash whitelist) are
  accepted **always**, so a device reconnects on its own after the first pairing.
- **Active (scanner):** listens for advertisers, collects them in a discovery list,
  then you pick one and it drives the handshake.

Because pairing is decoupled from the device, one board can be **passive toward one
peer and active toward another at the same time** — e.g. a robot controller that is
passive toward a joystick while actively pairing with an end-effector tool. All live
links are kept in a single multi-peer session table.

## Installation (PlatformIO)

```ini
lib_deps =
    https://github.com/Loaded-Dice/ESPNowManager.git#v1.0.0
```

## Quick start

### Passive device (a tool that waits to be paired)

```cpp
#include <ESPNowManager.h>

ESPNowManager espNow;

void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
    // handle payload from a controller; reply with espNow.sendData(mac, ...)
}

void setup() {
    espNow.setDeviceName("Gripper-Tool");
    espNow.setUserRecvCallback(onRecv);
    espNow.begin();
    espNow.startPassivePairing(30000);   // advertise + auto-accept for 30 s
}

void loop() {
    espNow.update();                     // must be called from loop()
}
```

### Active device (picks who to pair with)

```cpp
#include <ESPNowManager.h>

ESPNowManager espNow;

void setup() {
    espNow.setDeviceName("Robot-Controller");
    espNow.begin();
    espNow.startActiveScan(8000);        // collect advertisers for 8 s
}

void loop() {
    espNow.update();

    // once the scan window has closed, pick from the discovery list:
    // for (uint8_t i = 0; i < espNow.getDiscoveredCount(); i++) { ... }
    // espNow.pairWith(index);           // or espNow.pairWith(mac)

    if (espNow.isPaired()) {
        uint8_t payload[] = { 0x42 };
        espNow.sendDataAll(payload, sizeof(payload));   // to every paired peer
    }
}
```

See the [`examples/`](examples) folder for complete `Passive`, `Active` and
`DualRole` sketches (the last one is passive and active simultaneously).

## API overview

### Lifecycle
| Method | Description |
| --- | --- |
| `begin()` | Bring up WiFi STA + ESP-NOW, load the peer list from EEPROM. |
| `update()` | Drive advertise/scan windows and per-session keepalive. Call from `loop()`. |
| `end()` | Stop ESP-NOW and release WiFi. |

### Pairing (runtime role)
| Method | Description |
| --- | --- |
| `startPassivePairing(ms)` / `stopPassivePairing()` | Advertise + auto-accept for a window. |
| `startActiveScan(ms)` / `stopActiveScan()` | Collect nearby advertisers. |
| `isAdvertising()` / `isScanning()` | Current mode flags. |
| `getDiscoveredCount()` / `getDiscoveredList()` / `clearDiscovered()` | The scan results. |
| `pairWith(mac)` / `pairWith(index)` | Initiate a handshake with a chosen peer. |
| `connectOne(idx\|name\|mac)` | Reconnect to a **known** (persisted) peer. |
| `unpair(mac)` / `unpairAll()` | Tear down a live session. |

### Status & sessions
| Method | Description |
| --- | --- |
| `isPaired()` | Any active session? |
| `isPairedWith(mac)` | Paired with a specific peer? |
| `getActivePeerCount()` | Number of live sessions. |
| `isDead()` | ESP-NOW stopped (after `end()`). |

### Send
| Method | Description |
| --- | --- |
| `sendData(mac, data, len)` | Send to one peer. |
| `sendDataAll(data, len)` | Send to every paired peer. |

### Names & persistent peer list
`setDeviceName()`, `getDeviceName()`, `getPeerName([mac])`, `getPeerCount()`,
`getPeerList()`, `getPeerByMac/Index/Name()`, `deletePeer()`, `deleteAllPeers()`.
Peer aliases are exchanged automatically after pairing and persisted in EEPROM, so
both sides remember each other and auto-accept on reconnect.

### RSSI (optional)
`enableRssi()`, `rssiDelay()`, `getRssi(mac)`, `sendRssiPing([mac])`,
`setRssiEchoCallback()`. On IDF 5.x RSSI is captured from the receive metadata; on
IDF 4.x a promiscuous path is used.

### Callbacks
```cpp
espNow.setUserRecvCallback([](const uint8_t* mac, const uint8_t* data, int len){ ... });
espNow.setPairedCallback  ([](const uint8_t* mac, const char* name){ ... });
espNow.setConnectionLostCallback([](const uint8_t* mac){ ... });
```

## Compile-time configuration

Override before including the header (or via `build_flags`):

| Macro | Default | Meaning |
| --- | --- | --- |
| `ESPNOW_MAX_ACTIVE` | 6 | Simultaneous live sessions. |
| `ESPNOW_MAX_PEERS` | 10 | Persisted known-peer / whitelist entries. |
| `ESPNOW_MAX_DISCOVERED` | 12 | Advertisers cached during a scan. |

Keepalive timing is tunable at runtime before `begin()`: `aliveTimeoutMs`,
`aliveResponseMs`, `masterMaxRetries`, `pairBroadcastIntervalMs`, `pairTimeoutMs`.

## Notes

- All ESP-NOW callbacks run in a driver context — keep your `UserRecvCallback` short;
  copy data into a buffer/flag and do heavy work (displays, SPI, etc.) from `loop()`.
- The first byte of every frame is a message type. When sending raw user data, avoid
  colliding with the reserved `MSG_*` bytes.

## License

MIT — see [LICENSE](LICENSE).
