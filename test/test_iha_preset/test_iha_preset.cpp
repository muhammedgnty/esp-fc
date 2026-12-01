// The phone link's esp-fc settings (ModelConfig::ihaPreset): kept right even when changed while running.
#define ESPFC_IHA_LINK
#define ESPFC_IHA_BOAT
#include "ModelConfig.h"
#include "Output/Mixer.h"
#include <ArduinoFake.h>
#include <Gps.hpp>
#include <unity.h>

using namespace Espfc;

void test_preset_is_intact_after_applying()
{
  ModelConfig c;
  c.ihaPreset();
  c.ihaBoatPreset(false, true);
  TEST_ASSERT_TRUE(c.ihaLinkPresetIntact());
  TEST_ASSERT_FALSE(c.ihaKeepLinkPreset());
  // AETR from the link: esp-fc's yaw reads slot 3, its throttle slot 2.
  TEST_ASSERT_EQUAL(AXIS_THRUST, c.input.channel[AXIS_YAW].map);
  TEST_ASSERT_EQUAL(AXIS_YAW, c.input.channel[AXIS_THRUST].map);
  TEST_ASSERT_EQUAL(0, c.input.deadband);
}

void test_changed_channel_order_is_put_back()
{
  ModelConfig c;
  c.ihaPreset();
  c.input.channel[AXIS_YAW].map = AXIS_YAW;  // Configurator: "TAER"
  c.input.channel[AXIS_THRUST].map = AXIS_THRUST;
  TEST_ASSERT_FALSE(c.ihaLinkPresetIntact());
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  TEST_ASSERT_TRUE(c.ihaLinkPresetIntact());
  TEST_ASSERT_EQUAL(AXIS_THRUST, c.input.channel[AXIS_YAW].map);
}

void test_ranges_deadband_and_modes_are_put_back()
{
  ModelConfig c;
  c.ihaPreset();
  c.input.channel[AXIS_ROLL].max = 1900;
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  c.input.deadband = 20;
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  c.input.midRc = 1520;
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  c.conditions[0].ch = AXIS_AUX_1 + 3;  // ARM moved to another switch
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  TEST_ASSERT_EQUAL(AXIS_AUX_1, c.conditions[0].ch);
  c.conditions[2].max = 1800;  // ALT HOLD range
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  TEST_ASSERT_TRUE(c.ihaLinkPresetIntact());
}

void test_boat_mix_is_put_back()
{
  ModelConfig c;
  c.ihaPreset();
  c.ihaBoatPreset(true, false);
  c.customMixes[1] = MixerEntry(MIXER_SOURCE_RC_YAW, 1, 100);
  TEST_ASSERT_TRUE(c.ihaKeepLinkPreset());
  TEST_ASSERT_EQUAL(MIXER_SOURCE_RC_ROLL, c.customMixes[1].src);
  TEST_ASSERT_TRUE(c.ihaLinkPresetIntact());
}

void test_boat_outputs_follow_the_setting()
{
  ModelConfig c;
  c.ihaPreset();
  c.ihaBoatPreset(false, true);  // motor + rudder, ESC with reverse
  TEST_ASSERT_TRUE(c.output.channel[0].servo);
  TEST_ASSERT_TRUE(c.output.channel[1].servo);
  TEST_ASSERT_EQUAL(50, c.output.servoRate);
  TEST_ASSERT_EQUAL(0, c.output.motorIdle);
  c.ihaBoatPreset(true, false);  // two forward-only motors
  TEST_ASSERT_FALSE(c.output.channel[0].servo);
  TEST_ASSERT_FALSE(c.output.channel[1].servo);
  c.ihaBoatPreset(false, false);  // forward-only motor + rudder servo
  TEST_ASSERT_FALSE(c.output.channel[0].servo);
  TEST_ASSERT_TRUE(c.output.channel[1].servo);
}

int main(int, char**)
{
  UNITY_BEGIN();
  RUN_TEST(test_preset_is_intact_after_applying);
  RUN_TEST(test_changed_channel_order_is_put_back);
  RUN_TEST(test_ranges_deadband_and_modes_are_put_back);
  RUN_TEST(test_boat_mix_is_put_back);
  RUN_TEST(test_boat_outputs_follow_the_setting);
  return UNITY_END();
}
