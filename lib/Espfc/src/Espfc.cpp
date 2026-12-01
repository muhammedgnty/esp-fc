#include "Espfc.h"
#include "Debug_Espfc.h"
#include "Hal/FastCode.hpp"
#include "Hal/Platform.hpp"
#include "Hal/Time.hpp"

namespace Espfc {

#if defined(ESPFC_IHA_LINK)
static constexpr int32_t IHA_SINGLE_CORE_MAX_LOOP_HZ = 2000;
#endif

Espfc::Espfc()
    : _hardware{_model}, _controller{_model}, _telemetry{_model}, _input{_model, _telemetry}, _actuator{_model},
      _sensor{_model}, _mixer{_model}, _blackbox{_model}, _buzzer{_model}, _serial{_model, _telemetry}
#if defined(ESPFC_IHA_LINK)
      ,
      _ihaLink{_model, _input.getIha()}
#endif
{
}

int Espfc::load()
{
  PIN_DEBUG_INIT();
  _model.load();
#if defined(ESPFC_IHA_LINK)
  _model.config.ihaPreset();
#endif
#if defined(ESPFC_IHA_BOAT)
  const iha::BoatConfig boat = Hal::IhaBoat::load();
  _model.config.ihaBoatPreset(boat.differential, boat.reversible);
#endif
  _model.appQueue.begin();
  return 1;
}

int Espfc::begin()
{
  _model.state.led.begin(_model.config.pin[PIN_LED_BLINK], _model.config.led.type, _model.config.led.invert);

  _serial.begin();   // requires _model.load()
  _hardware.begin(); // requires _model.load()
  _model.begin();    // requires _hardware.begin()
  _mixer.begin();
  _sensor.begin();   // requires _hardware.begin()
  _input.begin();    // requires _serial.begin()
  _actuator.begin(); // requires _model.begin()
  _controller.begin();
  _blackbox.begin(); // requires _serial.begin(), _actuator.begin()
  _buzzer.begin();
#if defined(ESPFC_IHA_LINK)
  // Up to 2 kHz one core runs the whole flight loop (gyro, PID, mixer, motors) and the other is left to Wi-Fi and
  // the phone link, so radio bursts never delay the loop. A faster gyro needs esp-fc's split: one core reads, the
  // other computes, the link runs as low priority beside the gyro task.
  _split = Hal::MULTI_CORE && _model.state.loopRate > IHA_SINGLE_CORE_MAX_LOOP_HZ;
  _model.logger.info().log("CORES").log(_model.state.loopRate).logln(_split ? "split" : "flight core 1, link core 0");
  _ihaLink.begin(!_split); // requires _input.begin(), _mixer.begin()
#endif

  _model.state.buzzer.push(BUZZER_SYSTEM_INIT);

  _model.setConfigChangeListener([this](ModelChangeEvent event) {
    _serial.reload(event);
    _sensor.reload(event);
    _input.reload(event);
    _controller.reload(event);
  });

  return 1;
}

int FAST_CODE_ATTR Espfc::update(bool externalTrigger)
{
  if (externalTrigger)
  {
    _model.state.gyro.timer.update();
  }
  else
  {
    if (!_model.state.gyro.timer.check()) return 0;
  }
  Utils::Stats::Measure measure(_model.state.stats, COUNTER_CPU_0);

  if (_split)
  {
    _sensor.read();
    if (_model.state.input.timer.syncTo(_model.state.gyro.timer, 1u))
    {
      _input.update();
    }
    if (_model.state.actuatorTimer.check())
    {
      _actuator.update();
    }
  }
  else
  {
    _sensor.update();
#if defined(ESPFC_IHA_LINK)
    // The input reads on gyro iteration 1 of every 2 and the loop on iteration 0 of every loopSync (4 at 2 kHz gyro,
    // 500 Hz loop): nested, the input would never be read, and the phone's channels (and the RX failsafe) never seen.
    // On its own timer here.
    if (_model.state.input.timer.syncTo(_model.state.gyro.timer, 1u))
    {
      _input.update();
    }
#endif
    if (_model.state.loopTimer.syncTo(_model.state.gyro.timer))
    {
      _controller.update();
      if (_model.state.mixer.timer.syncTo(_model.state.loopTimer))
      {
        _mixer.update();
      }
      _blackbox.update();
#if !defined(ESPFC_IHA_LINK)
      if (_model.state.input.timer.syncTo(_model.state.gyro.timer, 1u))
      {
        _input.update();
      }
#endif
      if (_model.state.actuatorTimer.check())
      {
        _actuator.update();
      }
    }
    _sensor.updateDelayed();
  }

  _serial.update();
  _buzzer.update();
  _model.state.led.update();
  _model.state.stats.update();

  return 1;
}

// other task
int FAST_CODE_ATTR Espfc::updateOther()
{
  if (_split)
  {
    Event e;
    if (!_model.appQueue.pop(e))
    {
      return 0;
    }

    Utils::Stats::Measure measure(_model.state.stats, COUNTER_CPU_1);

    switch (e.type)
    {
      case EVENT_GYRO_READ:
        _sensor.preLoop();
        _controller.update();
        // skip mixer and bb if earlier than half cycle, possible delay in previous iteration,
        // to keep space to receive dshot erpm frame, but process rest
        if (_loop_next < micros())
        {
          _loop_next = micros() + _model.state.loopTimer.interval / 2;
          _mixer.update();
          _blackbox.update();
        }
        _sensor.postLoop();
        break;
      case EVENT_ACCEL_READ:
        _sensor.fusion();
        break;
      default:
        break;
        // nothing
    }
  }

  return 1;
}

} // namespace Espfc
