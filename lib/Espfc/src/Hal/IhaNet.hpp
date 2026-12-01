#pragma once

#if defined(ESPFC_IHA_LINK)

#include <cstddef>
#include <cstdint>
#include "Utils/Stats.h"
#include <vehicle_protocol.h>

namespace Espfc::Hal {

// The access point's name and password, kept in flash (NVS) across restarts (docs/protocol.md §2.6).
// First start, or after a reset: setup mode, an open network IHA-XXXX and a random password the app offers to set.
class IhaWifiStore : public iha::WifiSettings
{
public:
  // Reads flash; generates and keeps the setup password on first start.
  void load();
  bool setupMode() const override
  {
    return _setup;
  }
#if defined(ESPFC_IHA_BOAT)
  const char* ssidPrefix() const override
  {
    return kBoatPrefix;
  }
#endif
  const char* ssid() const override
  {
    return _ssid;
  }
  const char* proposedPassword() const override
  {
    return _setup ? _proposed : "";
  }
  // Network password; null in setup mode (open network).
  const char* password() const
  {
    return _setup ? nullptr : _password;
  }
  // Stores the network and asks for a restart (the reply to the app must get out first).
  void apply(const char* ssid, const char* password) override;
  // Back to setup mode with a new password (BOOT button held).
  void reset();
  // A restart is pending and its time has come.
  bool restartDue(uint64_t nowUs) const
  {
    return _restartAtUs != 0 && nowUs >= _restartAtUs;
  }

private:
  static constexpr uint64_t RESTART_DELAY_US = 800000;

  char _ssid[iha::Protocol::kMaxSsid + 1] = {0};
  char _password[iha::Protocol::kMaxPassword + 1] = {0};
  char _proposed[11] = {0};
  bool _setup = true;
  uint64_t _restartAtUs = 0;
};

// Radio settings tuned on the bench from the CLI (`iha_radio`), kept in flash apart from the network name and
// password, so a Wi-Fi reset (BOOT button) does not change them.
namespace IhaRadio {
constexpr uint8_t CHANNEL = 12;
// Bench, phone connected (2026-11-30): barometer noise 2.9 Pa at 8.5, 3.4 Pa at 11, 6.1 Pa at 15 dBm (medians).
constexpr float DEFAULT_TX_DBM = 11.f;
constexpr float MIN_TX_DBM = 2.f;
constexpr float MAX_TX_DBM = 19.5f;
// Stored transmit power, dBm (DEFAULT_TX_DBM until set).
float storedTxDbm();
// Clamps, applies at once and stores; returns what the radio actually uses, dBm.
float setTxDbm(float dbm);
// What the radio uses now, dBm.
float actualTxDbm();
// Connected clients (phone, PC): count and the strongest signal as received here, dBm (0 without clients).
int clients(int8_t& bestRssi);
} // namespace IhaRadio

// The vehicle's permanent identity for the session handshake (docs/protocol.md §3.10): an X25519 secret made from
// the hardware random source on first start and kept in flash. Not touched by a Wi-Fi reset; the app remembers the
// public key and warns when it changes (a different board, or a full flash erase).
namespace IhaIdentity {
void load(uint8_t secret[32]);
} // namespace IhaIdentity

#if defined(ESPFC_IHA_BOAT)
// How the boat's outputs are wired (CLI `iha_boat`), kept in flash. Read at boot: esp-fc sets its outputs up from it
// before they start, so a change needs a restart.
namespace IhaBoat {
iha::BoatConfig load();
void save(const iha::BoatConfig& c);
} // namespace IhaBoat
#endif

// Network side of the phone link: own Wi-Fi access point, TCP session, MAVLink and diagnostics over UDP.
class IhaNet : public iha::Transport
{
public:
  static constexpr uint16_t DIAG_PORT = 14560;

  // Starts the access point with the stored name (open in setup mode) and opens the sockets.
  bool begin(const IhaWifiStore& wifi);

  // The board's BOOT button (GPIO 0) is held down.
  static bool bootButtonPressed();
  // Restarts the whole board (new access point settings).
  [[noreturn]] static void restart();
  const char* ssid() const
  {
    return _ssid;
  }

  // Waits at most timeoutMs for traffic and hands it to the protocol. The handling (not the wait) is measured in
  // `stats` as the phone link's load.
  void poll(iha::Protocol& protocol, uint32_t timeoutMs, Utils::Stats& stats);

  // A line for the PC diagnostics tool, sent to whoever last sent a datagram to DIAG_PORT.
  void sendDiag(const char* line);

  void sendLine(const char* line) override;
  void sendDatagram(const uint8_t* data, size_t len, iha::Traffic traffic) override;

  static uint64_t nowUs();

private:
  void closeSession(iha::Protocol& protocol);
  void readSession(iha::Protocol& protocol, uint64_t now);
  void answerDiscovery(const iha::Protocol& protocol, uint64_t now);
  void readEmergency(iha::Protocol& protocol);

  static constexpr size_t MAX_LINE = 1024;

  char _ssid[iha::Protocol::kMaxSsid + 1] = {0};
  int _server = -1;
  int _udp = -1;
  int _udpCommand = -1; // command answers to the same app port, marked for the Wi-Fi voice queue
  int _diag = -1;
  int _discovery = -1;
  int _emergency = -1;
  int _client = -1;
  uint32_t _clientIp = 0;
  uint16_t _appPort = 0;
  uint32_t _diagIp = 0;

public:
  // The diagnostics listener is the session's phone (diagnostics in flight go only there).
  bool diagToSessionPhone() const
  {
    return _diagIp != 0 && _diagIp == _clientIp;
  }

private:
  uint16_t _diagPort = 0;
  char _line[MAX_LINE + 2];
  size_t _lineLen = 0;
  bool _lineOverflow = false;
};

} // namespace Espfc::Hal

#endif
