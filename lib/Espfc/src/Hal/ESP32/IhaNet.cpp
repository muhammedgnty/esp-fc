#if defined(ESP32) && defined(ESPFC_IHA_LINK)

#include "Hal/IhaNet.hpp"
#include <Preferences.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_random.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>

namespace {

constexpr uint8_t AP_MAX_CLIENTS = 3; // phone, a second phone that gets "busy", diagnostics PC
// DSCP classes (docs/protocol.md §3.8): Wi-Fi WMM sends CS7 / CS6 from the voice queue, ahead of telemetry.
constexpr int EMERGENCY_TOS = 0xE0; // STOP
constexpr int COMMAND_TOS = 0xC0;   // COMMAND_ACK, STATUSTEXT

int openSocket(int type, uint16_t port)
{
  const int fd = socket(AF_INET, type, 0);
  if (fd < 0) return -1;
  const int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
  {
    close(fd);
    return -1;
  }
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
  return fd;
}

void sendAll(int fd, const char* data, size_t len)
{
  while (len > 0)
  {
    const int n = send(fd, data, len, 0);
    if (n <= 0) return; // a full send buffer means the app is gone; the session check closes it
    data += n;
    len -= n;
  }
}

// Writes to a socket that is about to be closed.
class OneShot : public iha::Transport
{
public:
  explicit OneShot(int fd): _fd(fd) {}
  void sendLine(const char* line) override
  {
    sendAll(_fd, line, strlen(line));
    sendAll(_fd, "\n", 1);
  }
  void sendDatagram(const uint8_t*, size_t, iha::Traffic) override {}

private:
  int _fd;
};

} // namespace

namespace Espfc::Hal {

uint64_t IhaNet::nowUs()
{
  return static_cast<uint64_t>(esp_timer_get_time());
}

namespace {

constexpr const char* NVS_NAMESPACE = "ihawifi";
constexpr gpio_num_t BOOT_BUTTON = GPIO_NUM_0;

// No look-alikes (0/O, 1/l/I): the password is read off a phone screen and typed in.
void randomPassword(char* out, size_t len)
{
  static const char alphabet[] = "abcdefghijkmnopqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  for (size_t i = 0; i < len; i++) out[i] = alphabet[esp_random() % (sizeof(alphabet) - 1)];
  out[len] = '\0';
}

} // namespace

void IhaWifiStore::load()
{
  Preferences nvs;
  nvs.begin(NVS_NAMESPACE, false);
  _setup = !nvs.getBool("set", false);
  nvs.getString("ssid", _ssid, sizeof(_ssid));
  nvs.getString("pass", _password, sizeof(_password));
  nvs.getString("proposed", _proposed, sizeof(_proposed));
  if (_ssid[0] == '\0' || _setup)
  {
    // Read from eFuse: WiFi.softAPmacAddress() gives zeros before Wi-Fi is started.
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(_ssid, sizeof(_ssid), "%s%02X%02X", ssidPrefix(), mac[4], mac[5]);
  }
  else if (strncmp(_ssid, ssidPrefix(), strlen(ssidPrefix())) != 0)
  {
    // A name set before the fixed prefix existed, or by the other vehicle type's firmware (IHA- / IDA-): keep the
    // rest after this firmware's prefix (the phone sees a new network name).
    char old[sizeof(_ssid)];
    strncpy(old, _ssid, sizeof(old));
    const char* rest = old;
    for (const char* other : {kDronePrefix, kBoatPrefix})
    {
      if (strncmp(old, other, strlen(other)) == 0 && old[strlen(other)] != '\0') rest = old + strlen(other);
    }
    snprintf(_ssid, sizeof(_ssid), "%s%s", ssidPrefix(), rest);
    nvs.putString("ssid", _ssid);
  }
  if (_setup && strlen(_proposed) != sizeof(_proposed) - 1)
  {
    randomPassword(_proposed, sizeof(_proposed) - 1);
    nvs.putString("proposed", _proposed);
  }
  nvs.end();
  pinMode(BOOT_BUTTON, INPUT_PULLUP);
}

void IhaWifiStore::apply(const char* ssid, const char* password)
{
  Preferences nvs;
  nvs.begin(NVS_NAMESPACE, false);
  nvs.putString("ssid", ssid);
  nvs.putString("pass", password);
  nvs.putBool("set", true);
  nvs.remove("proposed");
  nvs.end();
  _restartAtUs = IhaNet::nowUs() + RESTART_DELAY_US;
}

void IhaWifiStore::reset()
{
  Preferences nvs;
  nvs.begin(NVS_NAMESPACE, false);
  nvs.clear();
  nvs.end();
  _restartAtUs = IhaNet::nowUs();
}

namespace IhaRadio {

namespace {
constexpr const char* NVS_RADIO = "iharadio";
}

float storedTxDbm()
{
  Preferences nvs;
  nvs.begin(NVS_RADIO, true);
  const float dbm = nvs.getFloat("tx", DEFAULT_TX_DBM);
  nvs.end();
  return dbm < MIN_TX_DBM ? MIN_TX_DBM : (dbm > MAX_TX_DBM ? MAX_TX_DBM : dbm);
}

float setTxDbm(float dbm)
{
  dbm = dbm < MIN_TX_DBM ? MIN_TX_DBM : (dbm > MAX_TX_DBM ? MAX_TX_DBM : dbm);
  esp_wifi_set_max_tx_power(static_cast<int8_t>(lroundf(dbm * 4)));
  Preferences nvs;
  nvs.begin(NVS_RADIO, false);
  nvs.putFloat("tx", dbm);
  nvs.end();
  return actualTxDbm();
}

float actualTxDbm()
{
  int8_t q = 0;
  return esp_wifi_get_max_tx_power(&q) == ESP_OK ? q * 0.25f : 0.f;
}

int clients(int8_t& bestRssi)
{
  bestRssi = 0;
  wifi_sta_list_t list;
  if (esp_wifi_ap_get_sta_list(&list) != ESP_OK) return 0;
  for (int i = 0; i < list.num; i++)
  {
    if (bestRssi == 0 || list.sta[i].rssi > bestRssi) bestRssi = list.sta[i].rssi;
  }
  return list.num;
}

} // namespace IhaRadio

namespace IhaIdentity {

void load(uint8_t secret[32])
{
  Preferences nvs;
  nvs.begin("ihaid", false);
  if (nvs.getBytes("sk", secret, 32) != 32)
  {
    esp_fill_random(secret, 32); // hardware RNG; Wi-Fi is up, so it is a true random source
    nvs.putBytes("sk", secret, 32);
  }
  nvs.end();
}

} // namespace IhaIdentity

#if defined(ESPFC_IHA_BOAT)
namespace IhaBoat {

namespace {
constexpr const char* NVS_BOAT = "ihaboat";
}

iha::BoatConfig load()
{
  iha::BoatConfig c;
  Preferences nvs;
  if (nvs.begin(NVS_BOAT, true))
  {
    c.differential = nvs.getBool("diff", c.differential);
    c.reversible = nvs.getBool("rev", c.reversible);
    nvs.end();
  }
  return c;
}

void save(const iha::BoatConfig& c)
{
  Preferences nvs;
  nvs.begin(NVS_BOAT, false);
  nvs.putBool("diff", c.differential);
  nvs.putBool("rev", c.reversible);
  nvs.end();
}

} // namespace IhaBoat
#endif

bool IhaNet::bootButtonPressed()
{
  return digitalRead(BOOT_BUTTON) == LOW;
}

void IhaNet::restart()
{
  ESP.restart();
  for (;;) {}
}

bool IhaNet::begin(const IhaWifiStore& wifi)
{
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  // Turkey: channels 1-13. Set explicitly so channel 12 is allowed whatever the SDK's default country is.
  wifi_country_t country = {};
  memcpy(country.cc, "TR", 3);
  country.schan = 1;
  country.nchan = 13;
  country.max_tx_power = 20; // dBm (this board still reports at most 16.25 when asked for more)
  country.policy = WIFI_COUNTRY_POLICY_MANUAL;
  esp_wifi_set_country(&country);
  strncpy(_ssid, wifi.ssid(), sizeof(_ssid) - 1);
  // Setup mode is an open network: the app shows the generated password and sets the real one (protocol.md §2.6).
  if (!WiFi.softAP(_ssid, wifi.password(), IhaRadio::CHANNEL, 0, AP_MAX_CLIENTS)) return false;
  // Power save adds tens of ms of latency on the control link.
  esp_wifi_set_ps(WIFI_PS_NONE);
  // 20 MHz: 40 MHz trades range and noise margin for speed this link does not need.
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
  // More power disturbs the barometer next to the board (see DEFAULT_TX_DBM); tuned with `iha_radio tx <dBm>`.
  esp_wifi_set_max_tx_power(static_cast<int8_t>(lroundf(IhaRadio::storedTxDbm() * 4)));

  _server = openSocket(SOCK_STREAM, iha::ProtocolConfig::kTcpPort);
  _udp = openSocket(SOCK_DGRAM, iha::ProtocolConfig::kUdpPort);
  _diag = openSocket(SOCK_DGRAM, DIAG_PORT);
  _discovery = openSocket(SOCK_DGRAM, iha::ProtocolConfig::kDiscoveryPort);
  _emergency = openSocket(SOCK_DGRAM, iha::ProtocolConfig::kEmergencyPort);
  if (_server < 0 || _udp < 0 || _diag < 0 || _discovery < 0 || _emergency < 0) return false;
  setsockopt(_emergency, IPPROTO_IP, IP_TOS, &EMERGENCY_TOS, sizeof(EMERGENCY_TOS));
  _udpCommand = socket(AF_INET, SOCK_DGRAM, 0);
  if (_udpCommand < 0) return false;
  setsockopt(_udpCommand, IPPROTO_IP, IP_TOS, &COMMAND_TOS, sizeof(COMMAND_TOS));
  // Scans arrive as broadcasts; lwIP may only deliver those to sockets that ask for them.
  const int one = 1;
  setsockopt(_discovery, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
  return listen(_server, 2) == 0;
}

void IhaNet::closeSession(iha::Protocol& protocol)
{
  close(_client);
  _client = -1;
  _appPort = 0;
  protocol.onSessionClosed();
}

void IhaNet::poll(iha::Protocol& protocol, uint32_t timeoutMs, Utils::Stats& stats)
{
  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(_server, &fds);
  FD_SET(_udp, &fds);
  FD_SET(_diag, &fds);
  FD_SET(_discovery, &fds);
  FD_SET(_emergency, &fds);
  int maxFd = std::max(std::max(std::max(_server, _udp), std::max(_diag, _discovery)), _emergency);
  if (_client >= 0)
  {
    FD_SET(_client, &fds);
    maxFd = std::max(maxFd, _client);
  }
  timeval tv{static_cast<time_t>(timeoutMs / 1000), static_cast<suseconds_t>((timeoutMs % 1000) * 1000)};
  if (select(maxFd + 1, &fds, nullptr, nullptr, &tv) <= 0) return;
  Utils::Stats::Measure measure(stats, COUNTER_IHA_LINK);
  const uint64_t now = nowUs();

  // Priority: STOP, then the session, then commands and sticks (docs/protocol.md §3.7).
  if (FD_ISSET(_emergency, &fds)) readEmergency(protocol);

  if (FD_ISSET(_server, &fds))
  {
    sockaddr_in peer{};
    socklen_t len = sizeof(peer);
    const int c = accept(_server, reinterpret_cast<sockaddr*>(&peer), &len);
    if (c >= 0)
    {
      // The app behind a silent session crashed or left the Wi-Fi; let the new one in. While armed only the same
      // phone (iha::Protocol::admitsSession).
      const bool sameApp = _clientIp == 0 || peer.sin_addr.s_addr == _clientIp;
      if (!protocol.admitsSession(_client >= 0, sameApp, now))
      {
        OneShot busy(c);
        iha::Protocol::rejectBusy(busy);
        close(c);
      }
      else
      {
        if (_client >= 0) closeSession(protocol);
        const int one = 1;
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        fcntl(c, F_SETFL, fcntl(c, F_GETFL, 0) | O_NONBLOCK);
        _client = c;
        _clientIp = peer.sin_addr.s_addr;
        _lineLen = 0;
        _lineOverflow = false;
        protocol.onSessionOpened(now);
      }
    }
  }

  if (_client >= 0 && FD_ISSET(_client, &fds)) readSession(protocol, now);

  if (FD_ISSET(_udp, &fds))
  {
    uint8_t buf[512];
    for (;;)
    {
      sockaddr_in peer{};
      socklen_t len = sizeof(peer);
      const int n = recvfrom(_udp, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer), &len);
      if (n <= 0) break;
      // Only the session's phone. The signature already keeps everyone else out; this saves parsing their packets.
      if (_clientIp == 0 || peer.sin_addr.s_addr != _clientIp) continue;
      protocol.onDatagram(buf, static_cast<size_t>(n), now);
    }
  }

  if (FD_ISSET(_discovery, &fds)) answerDiscovery(protocol, now);

  if (FD_ISSET(_diag, &fds))
  {
    uint8_t buf[64];
    sockaddr_in peer{};
    socklen_t len = sizeof(peer);
    while (recvfrom(_diag, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer), &len) > 0)
    {
      _diagIp = peer.sin_addr.s_addr;
      _diagPort = ntohs(peer.sin_port);
      len = sizeof(peer);
    }
  }
}

// Only the app of the current (or last) session may stop the motors; its ACK goes out before anything else.
void IhaNet::readEmergency(iha::Protocol& protocol)
{
  uint8_t in[128];
  uint8_t ack[iha::Protocol::kAckBufferLen];
  sockaddr_in peer{};
  socklen_t len = sizeof(peer);
  for (;;)
  {
    const int n = recvfrom(_emergency, in, sizeof(in), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer), &len);
    if (n <= 0) break;
    if (_clientIp != 0 && peer.sin_addr.s_addr == _clientIp)
    {
      const size_t reply = protocol.onEmergencyDatagram(in, static_cast<size_t>(n), ack, sizeof(ack));
      if (reply > 0) sendto(_emergency, ack, reply, 0, reinterpret_cast<sockaddr*>(&peer), len);
    }
    len = sizeof(peer);
  }
}

// Answered right away from this task; a scan is a few datagrams at most.
void IhaNet::answerDiscovery(const iha::Protocol& protocol, uint64_t now)
{
  char in[128];
  char out[256];
  sockaddr_in peer{};
  socklen_t len = sizeof(peer);
  for (;;)
  {
    const int n = recvfrom(_discovery, in, sizeof(in), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer), &len);
    if (n <= 0) break;
    const bool sameApp = _clientIp == 0 || peer.sin_addr.s_addr == _clientIp;
    const bool busy = !protocol.admitsSession(_client >= 0, sameApp, now);
    const size_t reply = protocol.discoveryReply(in, static_cast<size_t>(n), _ssid, busy, out, sizeof(out));
    if (reply > 0) sendto(_discovery, out, reply, 0, reinterpret_cast<sockaddr*>(&peer), len);
    len = sizeof(peer);
  }
}

void IhaNet::readSession(iha::Protocol& protocol, uint64_t now)
{
  char buf[256];
  const int n = recv(_client, buf, sizeof(buf), MSG_DONTWAIT);
  if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK))
  {
    closeSession(protocol);
    return;
  }
  for (int i = 0; i < n; i++)
  {
    if (buf[i] == '\n')
    {
      if (!_lineOverflow)
      {
        _line[_lineLen] = '\0';
        protocol.onSessionLine(_line, now);
        if (protocol.streaming() && _appPort == 0) _appPort = protocol.appUdpPort();
      }
      _lineLen = 0;
      _lineOverflow = false;
    }
    else if (_lineLen < MAX_LINE)
    {
      _line[_lineLen++] = buf[i];
    }
    else
    {
      _lineOverflow = true; // drop the oversized line
    }
  }
}

void IhaNet::sendLine(const char* line)
{
  if (_client < 0) return;
  // One write, so the line goes out in one segment.
  char out[MAX_LINE + 2];
  const size_t len = std::min(strlen(line), MAX_LINE);
  memcpy(out, line, len);
  out[len] = '\n';
  sendAll(_client, out, len + 1);
}

void IhaNet::sendDatagram(const uint8_t* data, size_t len, iha::Traffic traffic)
{
  if (_appPort == 0) return;
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_addr.s_addr = _clientIp;
  to.sin_port = htons(_appPort);
  const int fd = traffic == iha::Traffic::Command ? _udpCommand : _udp;
  sendto(fd, data, len, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
}

void IhaNet::sendDiag(const char* line)
{
  if (_diagPort == 0) return;
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_addr.s_addr = _diagIp;
  to.sin_port = htons(_diagPort);
  sendto(_diag, line, strlen(line), 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
}

} // namespace Espfc::Hal

#endif
