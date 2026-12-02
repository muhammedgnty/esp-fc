#if defined(ESPFC_IHA_LINK)

#include "Connect/IhaLink.hpp"
#include "Hal/PulseProbe.hpp"
#include "Hal/Task.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <esp_random.h>
#include <rc_channels.h>
#include <session_crypto.h>

#if defined(ESPFC_IHA_BOAT)
#define ESPFC_IHA_VERSION "ida 0.1.0"
#else
#define ESPFC_IHA_VERSION "iha 0.1.0"
#endif


namespace Espfc::Connect {

namespace {

constexpr uint32_t DIAG_INTERVAL_US = 200000;

iha::ProtocolConfig protocolConfig()
{
  iha::ProtocolConfig c;
  c.firmware = "esp-fc " ESPFC_IHA_VERSION;
  c.fillRandom = esp_fill_random; // hardware RNG (Wi-Fi is on, so it is a true random source)
#if defined(ESPFC_IHA_BOAT)
  // The boat stops at once on stale commands (100 ms); after 1 s without a link it disarms.
  c.failsafeMs = 1000;
#endif
  return c;
}

const char* armBlockReason(uint32_t flags)
{
  if (flags & ARMING_DISABLED_NO_GYRO) return "gyro yok / I2C hatası";
  if (flags & (ARMING_DISABLED_CALIBRATING | ARMING_DISABLED_ACC_CALIBRATION)) return "kalibrasyon sürüyor";
  if (flags & ARMING_DISABLED_CLI) return "CLI açık";
  if (flags & ARMING_DISABLED_MSP) return "Configurator bağlı";
  if (flags & ARMING_DISABLED_MOTOR_PROTOCOL) return "ESC protokolü kapalı";
  if (flags & ARMING_DISABLED_REBOOT_REQUIRED) return "yeniden başlatın";
  if (flags & ARMING_DISABLED_ANGLE) return "araç eğik";
  if (flags & ARMING_DISABLED_THROTTLE) return "gaz yüksek";
  if (flags & (ARMING_DISABLED_FAILSAFE | ARMING_DISABLED_RX_FAILSAFE)) return "alıcı kaybı (veri gecikti)";
  if (flags & ARMING_DISABLED_ARM_SWITCH) return "arm anahtarı kilitli";
  return nullptr;
}

} // namespace

FcVehicle::FcVehicle(Model& model, Device::Input::InputIha& input): _model(model), _input(input)
{
#if defined(ESPFC_IHA_BOAT)
  setKind(iha::VehicleKind::Boat);
#endif
  const iha::RcChannels idle;
  for (size_t i = 0; i < Device::Input::InputIha::CHANNELS; i++)
  {
    _channels[i] = i < iha::RcChannels::kCount ? idle.us[i] : 1500;
  }
}

int FcVehicle::measuredThrottle() const
{
  if (!_fcArmed) return 0;
  const float thrust = _model.state.output.ch[AXIS_THRUST]; // -1..1
  return std::clamp(static_cast<int>(lrintf((thrust + 1.f) * 500.f)), 0, 1000);
}

bool FcVehicle::baroHealthy() const
{
  return _model.baroActive() && std::isfinite(_model.state.altitude.height) &&
         std::isfinite(_model.state.altitude.vario);
}

void FcVehicle::syncArming(uint32_t dtMs)
{
  _fcArmed = _model.isModeActive(MODE_ARMED);
  if (!isArmed())
  {
    _armPendingMs = 0;
    _armSeenFlags = 0;
    _armRetries = 0;
    _armToggleTicks = 0;
    _wasArmed = false;
    return;
  }
  if (_fcArmed)
  {
    _armRetries = 0;
    _armSeenFlags = 0;
    if (!_wasArmed) _armHeight = _model.state.altitude.height;
    _wasArmed = true;
    return;
  }
  if (_wasArmed)
  {
    disarm("Uçuş kontrolcüsü motorları kapattı");
    return;
  }
  _armPendingMs += dtMs;
  // Everything that blocked arming while we waited: a block that flickers (and leaves only the ARM_SWITCH latch
  // behind) is still named in the refusal.
  _armSeenFlags |= _model.state.mode.armingDisabledFlags & ~ARMING_DISABLED_ARM_SWITCH;
  // esp-fc latches ARM_SWITCH when another block was active for a moment as the arm channel went up (a single I2C
  // error is enough), and keeps it while the channel stays up. Like a pilot flipping the switch: take the arm channel
  // down for a few ticks and try again. Only for that latch alone: a real block is reported below.
  const uint32_t flags = _model.state.mode.armingDisabledFlags;
  if (flags == ARMING_DISABLED_ARM_SWITCH && _armRetries < ARM_RETRIES && _armPendingMs >= ARM_RETRY_AFTER_MS)
  {
    _armRetries++;
    _armToggleTicks = ARM_TOGGLE_TICKS;
    _armPendingMs = 0;
    return;
  }
  if (_armPendingMs < ARM_TIMEOUT_MS) return;
  char text[64];
  const uint32_t cause = _armSeenFlags ? _armSeenFlags : flags;
  const char* reason = armBlockReason(cause);
  if (reason)
  {
    snprintf(text, sizeof(text), "Arm reddedildi: %s", reason);
  }
  else
  {
    snprintf(text, sizeof(text), "Arm reddedildi (0x%lx)", static_cast<unsigned long>(cause));
  }
  disarm(text);
}

void FcVehicle::step(uint32_t dtMs)
{
  // The Configurator (Receiver / Modes tabs) or the CLI change these at once, without a restart: a changed channel
  // order would send the throttle to yaw. Put them back before the channels are used.
  if (_model.config.ihaKeepLinkPreset())
  {
    _model.logger.info().logln("IHA kanal ayarlari geri alindi");
    text("Kanal ayarları değiştirilmişti, düzeltildi");
  }
  iha::VehicleSensors sensors;
  sensors.baroOk = baroHealthy();
  sensors.throttle = measuredThrottle();
  sensors.landed = sensors.baroOk && std::fabs(_model.state.altitude.vario) < LANDED_VARIO &&
                   _model.state.altitude.height - _armHeight < LANDED_HEIGHT;
  // Position hold and return (docs/protocol.md §10): the estimate, the compass heading, the altitude.
  sensors.nav.nav = &nav;
  sensors.nav.boat = isBoat();
  sensors.nav.headingValid = _model.magActive();
  sensors.nav.yaw = -_model.state.attitude.euler[AXIS_YAW]; // as in telemetry(): clockwise from north
  sensors.nav.baroOk = sensors.baroOk;
  sensors.nav.altitudeCm = (_model.state.altitude.height - (_wasArmed ? _armHeight : 0.f)) * 100.f;
  // A full stick is esp-fc's angle limit in ANGLE mode.
  setStickMaxTiltDeg(_model.config.level.angleLimit);
  update(sensors, dtMs);
  syncArming(dtMs);

  iha::RcChannels rc = isBoat() ? iha::RcChannels::forBoat(*this, _boat) : iha::RcChannels::from(*this);
  // Until esp-fc has switched to ALT HOLD the throttle channel is still absolute: hold the current throttle.
  if (climbRateControl() && !_model.isModeActive(MODE_ALTHOLD))
  {
    rc.us[iha::RcChannels::kThrottle] = iha::RcChannels::throttleUs(sensors.throttle);
  }
  if (_armToggleTicks > 0)
  {
    rc.us[iha::RcChannels::kAux1] = iha::RcChannels::kArmOff; // arm switch briefly off, see syncArming
    _armToggleTicks--;
  }
  std::copy(rc.us, rc.us + iha::RcChannels::kCount, _channels);
  _input.publish(_channels, Device::Input::InputIha::CHANNELS);
}

// esp-fc's gyro calibration measures the accelerometer too (the board must rest level) and saves the result.
bool FcVehicle::startLevelCalibration()
{
  if (_model.isModeActive(MODE_ARMED) || _model.calibrationActive() || !_model.accelActive()) return false;
  _model.calibrateGyro();
  _levelCalibrating = true;
  return true;
}

bool FcVehicle::levelCalibrationFinished()
{
  if (!_levelCalibrating || _model.calibrationActive()) return false;
  _levelCalibrating = false;
  return true;
}

iha::VehicleTelemetry FcVehicle::telemetry() const
{
  iha::VehicleTelemetry t;
  if (baroHealthy() && !isBoat())
  {
    t.altitudeCm = (_model.state.altitude.height - (_wasArmed ? _armHeight : 0.f)) * 100.f;
    t.varioCms = _model.state.altitude.vario * 100.f;
  }
  // MANUAL: the accumulated throttle the app shows, without esp-fc's input smoothing lag.
  t.throttle = climbRateControl() ? measuredThrottle() : commandThrottle();
  t.batteryMv = std::max(0.f, _model.state.battery.voltage * 1000.f);
  t.armingDisabled = _model.state.mode.armingDisabledFlags;
  // For the app's hologram: the attitude esp-fc estimates from the MPU-6050 (radians).
  t.hasAttitude = true;
  t.roll = _model.state.attitude.euler[AXIS_ROLL];
  t.pitch = -_model.state.attitude.euler[AXIS_PITCH]; // esp-fc: nose down positive; MAVLink: nose up
  // esp-fc's frame has pitch and yaw the other way round from MAVLink's (Betaflight's MSP_ATTITUDE negates yaw
  // too). Flipping only one of them mirrors the rotation, which shows at ±90° pitch as a model spinning around.
  t.yaw = -_model.state.attitude.euler[AXIS_YAW];

  // GPS (esp-fc's u-blox driver, docs/protocol.md §9).
  const auto& g = _model.state.gps;
  t.gps.present = g.present;
  t.gps.fixType = g.fix ? 3 : (g.fixType >= 2 ? 2 : (g.present ? 1 : 0));
  t.gps.sats = g.numSats;
  t.gps.lat = g.location.raw.lat;
  t.gps.lon = g.location.raw.lon;
  t.gps.altMm = g.location.raw.height;
  t.gps.velN = g.velocity.raw.north;
  t.gps.velE = g.velocity.raw.east;
  t.gps.velD = g.velocity.raw.down;
  t.gps.hAccMm = g.accuracy.horizontal;
  t.gps.seq = g.lastMsgTs; // changes with every solution
  // Earth-frame acceleration for the estimate between fixes, only with a compass: without one esp-fc's yaw drifts
  // and "north" turns with it. esp-fc's world frame is taken as x north, y west, z up (TO BE CHECKED on the board:
  // CLI iha_nav, slide the board north and east).
  if (_model.magActive() && _accelForNav)
  {
    t.accelN = _model.state.accel.world.x;
    t.accelE = -_model.state.accel.world.y;
  }
  return t;
}

IhaLink::IhaLink(Model& model, Device::Input::InputIha& input)
    : _model(model), _vehicle(model, input), _protocol(_vehicle, _net, protocolConfig())
{
}

void IhaLink::begin(bool commsCore0)
{
  _running = this;
#if defined(ESPFC_IHA_BOAT)
  _vehicle.setBoatConfig(Hal::IhaBoat::load()); // not in the constructor: flash is not ready that early
#endif
  _vehicle.setTextCallback(onText, this);
  const uint8_t core = commsCore0 || Hal::CORE_COUNT < 2 ? 0 : 1;
  Hal::Task::create(taskMain, "ihaLink", 8192, this, Hal::Task::Priority::Low, core);
}

void IhaLink::onText(void* ctx, const char* text)
{
  auto* self = static_cast<IhaLink*>(ctx);
  self->_model.logger.info().log("IHA").logln(text);
  iha::Protocol::simText(&self->_protocol, text);
}

BaroNoise IhaLink::_baroNoise;
IhaLink* IhaLink::_running = nullptr;

void IhaLink::sampleBaro()
{
  if (!_model.baroActive()) return;
  const double v[2] = {_model.state.baro.pressureRaw, _model.state.baro.altitude * 100.0};
  for (int i = 0; i < 2; i++)
  {
    _baroSum[i] += v[i];
    _baroSq[i] += v[i] * v[i];
  }
  if (++_baroCount < BARO_WINDOW) return;
  float sd[2];
  for (int i = 0; i < 2; i++)
  {
    const double mean = _baroSum[i] / _baroCount;
    const double var = _baroSq[i] / _baroCount - mean * mean;
    sd[i] = var > 0 ? static_cast<float>(std::sqrt(var)) : 0.f;
    _baroSum[i] = _baroSq[i] = 0;
  }
  _baroCount = 0;
  BaroNoise n;
  n.pressurePa = sd[0];
  n.altitudeCm = sd[1];
  n.windows = _baroNoise.windows + 1;
  _baroNoise = n;
}

void IhaLink::taskMain(void* arg)
{
  static_cast<IhaLink*>(arg)->run();
}

void IhaLink::run()
{
  _wifi.load();
  const bool ok = _net.begin(_wifi);
  {
    uint8_t id[32];
    Hal::IhaIdentity::load(id); // after Wi-Fi is up: the random source is then truly random
    _protocol.setIdentity(id);
    iha::crypto::wipe(id, sizeof(id));
    char hex[65];
    iha::crypto::toHex(_protocol.identity(), 8, hex);
    _model.logger.info().log("IHA KIMLIK").logln(hex); // first 8 bytes, as the app shows it
  }
  _protocol.setWifiSettings(&_wifi);
  _model.logger.info().log("IHA AP").log(_net.ssid()).logln(ok);
  if (_wifi.setupMode())
  {
    // Also on the serial console, in case the phone does not get to show it.
    _model.logger.info().log("IHA KURULUM, acik ag, onerilen parola").logln(_wifi.proposedPassword());
  }

  const int8_t* pins = &_model.config.pin[PIN_OUTPUT_0];
  Hal::PulseProbe::begin(pins, Hal::PulseProbe::MAX_PINS);

  constexpr uint64_t tickUs = iha::Vehicle::kTickMs * 1000;
  uint64_t nextTick = Hal::IhaNet::nowUs();
  for (;;)
  {
    const uint64_t now = Hal::IhaNet::nowUs();
    if (_wifi.restartDue(now)) Hal::IhaNet::restart();
    if (now >= nextTick)
    {
      Utils::Stats::Measure measure(_model.state.stats, COUNTER_IHA_LINK);
      checkResetButton(now);
      sampleBaro();
      _protocol.tick(now);
      nextTick += tickUs;
      // After a long stall do not try to catch up tick by tick.
      if (now > nextTick + 100000) nextTick = now + tickUs;
      // Bench diagnostics (iha_diag.py) for anyone on the Wi-Fi while disarmed; in flight only to the session's phone:
      // nobody else learns where the vehicle is or what it does.
      if (now - _lastDiagUs >= DIAG_INTERVAL_US && (!_vehicle.isArmed() || _net.diagToSessionPhone())) sendDiag(now);
      continue;
    }
    _net.poll(_protocol, static_cast<uint32_t>((nextTick - now + 999) / 1000), _model.state.stats);
  }
}

// BOOT held 5 s while disarmed: forget the network, restart into setup mode with a new password.
void IhaLink::checkResetButton(uint64_t now)
{
  if (!Hal::IhaNet::bootButtonPressed() || _vehicle.isArmed())
  {
    _bootPressedUs = 0;
    return;
  }
  if (_bootPressedUs == 0) _bootPressedUs = now;
  if (now - _bootPressedUs < RESET_HOLD_US) return;
  _model.logger.info().logln("IHA WIFI SIFIRLANDI");
  _wifi.reset();
}

// One JSON line for firmware/tools/iha_diag.py.
void IhaLink::sendDiag(uint64_t now)
{
  const uint32_t intervalMs = static_cast<uint32_t>((now - _lastDiagUs) / 1000);
  _lastDiagUs = now;
  const auto& s = _model.state;
  const uint16_t* ch = _vehicle.channels();
  Hal::PulseProbe::Reading p[Hal::PulseProbe::MAX_PINS];
  for (size_t i = 0; i < Hal::PulseProbe::MAX_PINS; i++) p[i] = Hal::PulseProbe::read(i, intervalMs);
  const iha::VehicleTelemetry t = _vehicle.telemetry();
  char line[512];
  snprintf(line, sizeof(line),
           "{\"ms\":%lu,\"state\":%d,\"mode\":%d,\"fc_armed\":%d,\"fc_modes\":%lu,\"arm_flags\":%lu,"
           "\"rc\":[%u,%u,%u,%u,%u,%u],\"motor\":[%d,%d,%d,%d],"
           "\"pin\":[%d,%d,%d,%d],\"pulse_us\":[%u,%u,%u,%u],\"pulse_hz\":[%u,%u,%u,%u],"
           "\"thr\":%d,\"alt_cm\":%d,\"vario_cms\":%d,\"baro\":%d,\"vbat_mv\":%d,"
           "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"fresh\":%lu,\"stale\":%lu,"
           "\"press_pa\":%.1f,\"baro_alt\":%.2f,\"temp\":%.2f,\"i2c_err\":%lu}",
           static_cast<unsigned long>(now / 1000), static_cast<int>(_vehicle.state()),
           static_cast<int>(_vehicle.mode()), _model.isModeActive(MODE_ARMED) ? 1 : 0,
           static_cast<unsigned long>(s.mode.mask), static_cast<unsigned long>(s.mode.armingDisabledFlags), ch[0],
           ch[1], ch[2], ch[3], ch[4], ch[5], s.output.us[0], s.output.us[1], s.output.us[2], s.output.us[3],
           _model.config.pin[PIN_OUTPUT_0], _model.config.pin[PIN_OUTPUT_1], _model.config.pin[PIN_OUTPUT_2],
           _model.config.pin[PIN_OUTPUT_3], p[0].widthUs, p[1].widthUs, p[2].widthUs, p[3].widthUs, p[0].hz, p[1].hz,
           p[2].hz, p[3].hz, t.throttle, static_cast<int>(lrintf(t.altitudeCm)), static_cast<int>(lrintf(t.varioCms)),
           _vehicle.baroOk() ? 1 : 0, static_cast<int>(t.batteryMv), Utils::toDeg(s.attitude.euler[AXIS_ROLL]),
           Utils::toDeg(s.attitude.euler[AXIS_PITCH]), Utils::toDeg(s.attitude.euler[AXIS_YAW]),
           static_cast<unsigned long>(_protocol.freshCommands()),
           static_cast<unsigned long>(_protocol.staleCommands()), s.baro.pressureRaw, s.baro.altitudeRaw,
           s.baro.temperature, static_cast<unsigned long>(s.i2cErrorCount));
  _net.sendDiag(line);
}

} // namespace Espfc::Connect

#endif
