#pragma once

#if defined(ESPFC_IHA_LINK)

#include "Device/Input/InputIha.hpp"
#include "Hal/IhaNet.hpp"
#include "Model.h"
#include <vehicle.h>
#include <vehicle_protocol.h>

namespace Espfc::Connect {

// The flight controller as seen by the phone protocol: VehicleLogic decides, esp-fc flies.
// Commands become RC channels (iha-link rc_channels.h); telemetry comes from the model.
class FcVehicle : public iha::Vehicle
{
public:
  FcVehicle(Model& model, Device::Input::InputIha& input);

  void step(uint32_t dtMs = kTickMs) override;
  iha::VehicleTelemetry telemetry() const override;
  bool startLevelCalibration() override;
  bool levelCalibrationFinished() override;
  // İDA: how the outputs are wired (the same setting esp-fc's outputs were set up from at boot).
  void setBoatConfig(const iha::BoatConfig& boat)
  {
    _boat = boat;
  }

  // Last channels sent to esp-fc.
  const uint16_t* channels() const
  {
    return _channels;
  }

private:
  int measuredThrottle() const;
  bool baroHealthy() const;
  void syncArming(uint32_t dtMs);

  static constexpr uint32_t ARM_TIMEOUT_MS = 500;
  static constexpr uint32_t ARM_RETRY_AFTER_MS = 60; // let esp-fc settle the latch first
  static constexpr uint32_t ARM_RETRIES = 2;
  static constexpr uint8_t ARM_TOGGLE_TICKS = 3; // 60 ms with the arm channel down
  uint32_t _armRetries = 0;
  uint32_t _armSeenFlags = 0;
  uint8_t _armToggleTicks = 0;
  static constexpr float LANDED_VARIO = 0.25f; // m/s
  static constexpr float LANDED_HEIGHT = 1.0f; // m above the arming point

  Model& _model;
  Device::Input::InputIha& _input;
  uint16_t _channels[Device::Input::InputIha::CHANNELS];
  uint32_t _armPendingMs = 0;
  bool _fcArmed = false;
  bool _wasArmed = false;
  bool _levelCalibrating = false;
  float _armHeight = 0.f;
  iha::BoatConfig _boat; // İDA only: how the outputs are wired

public:
  // The accelerometer in the GPS estimate (CLI iha_nav accel on|off; on by default, used only with a compass).
  bool _accelForNav = true;

private:
};

// Barometer noise over the last window (bench tuning of the radio, CLI `iha_radio`): standard deviation of the
// raw pressure and of the filtered altitude esp-fc flies with.
struct BaroNoise
{
  float pressurePa = 0.f;
  float altitudeCm = 0.f;
  uint32_t windows = 0; // finished windows since boot; 0: nothing measured yet
};

// Runs the phone link in its own task: Wi-Fi access point, session, MAVLink, 50 Hz vehicle tick.
class IhaLink
{
public:
  IhaLink(Model& model, Device::Input::InputIha& input);

  // Starts the task; call after everything else is up. commsCore0: the flight loop has core 1 to itself, so the
  // link goes next to the Wi-Fi driver on core 0; otherwise core 1 beside the gyro task, which preempts it.
  void begin(bool commsCore0);

private:
  static void taskMain(void* arg);
  void run();
  void sendDiag(uint64_t now);
  static void onText(void* ctx, const char* text);

  Model& _model;
  FcVehicle _vehicle;
  Hal::IhaNet _net;
  Hal::IhaWifiStore _wifi;
  uint64_t _bootPressedUs = 0;
  void checkResetButton(uint64_t now);
  void sampleBaro();
  static constexpr int BARO_WINDOW = 150; // 3 s of 50 Hz ticks
  double _baroSum[2] = {0, 0};
  double _baroSq[2] = {0, 0};
  int _baroCount = 0;
  static BaroNoise _baroNoise;
  static IhaLink* _running;

public:
  static BaroNoise baroNoise()
  {
    return _baroNoise;
  }
  // CLI iha_nav: the running link's vehicle (null before begin()).
  static FcVehicle* vehicle()
  {
    return _running ? &_running->_vehicle : nullptr;
  }

private:
  static constexpr uint64_t RESET_HOLD_US = 5000000;
  iha::Protocol _protocol;
  uint64_t _lastDiagUs = 0;
};

} // namespace Espfc::Connect

#endif
