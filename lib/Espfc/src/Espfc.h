#pragma once

#include "Blackbox/Blackbox.h"
#include "Connect/Buzzer.hpp"
#include "Connect/IhaLink.hpp"
#include "Control/Actuator.h"
#include "Control/Controller.h"
#include "Hardware.h"
#include "Input.h"
#include "Model.h"
#include "Output/Mixer.h"
#include "SensorManager.h"
#include "SerialManager.h"
#include "TelemetryManager.h"

namespace Espfc {

class Espfc
{
public:
  Espfc();

  int load();
  int begin();
  int update(bool externalTrigger = false);
  int updateOther();

  // Gyro / PID split over two cores (esp-fc's layout) or the whole flight loop on one; decided in begin().
  bool splitCores() const
  {
    return _split;
  }

  int getGyroInterval() const
  {
    return _model.state.gyro.timer.interval;
  }

  bool beginGyroTimer(Hal::HwTimer::Callback callback)
  {
    return _model.state.gyro.hwTimer.begin(getGyroInterval(), callback);
  }

private:
  Model _model;
  Hardware _hardware;
  Control::Controller _controller;
  TelemetryManager _telemetry;
  Input _input;
  Control::Actuator _actuator;
  SensorManager _sensor;
  Output::Mixer _mixer;
  Blackbox::Blackbox _blackbox;
  Connect::Buzzer _buzzer;
  SerialManager _serial;
#if defined(ESPFC_IHA_LINK)
  Connect::IhaLink _ihaLink;
#endif
  uint32_t _loop_next;
  bool _split = Hal::MULTI_CORE;
};

} // namespace Espfc
