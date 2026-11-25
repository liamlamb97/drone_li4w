#include <gtest/gtest.h>

#include "app/config.hpp"

using namespace drone;

TEST(Config, OverridesKnownKeys) {
  Params p;
  apply_config_text(p, "# chỉnh PID\nrate_rp_kp = 0.1   # mới\nbutton_kill=5\n");
  EXPECT_DOUBLE_EQ(p.rate_rp_kp, 0.1);
  EXPECT_EQ(p.button_kill, 5);
}

TEST(Config, UnknownKeyIsAnError) {
  Params p;
  EXPECT_THROW(apply_config_text(p, "rate_kp = 0.1\n"), std::runtime_error);
}

TEST(Config, BadValueIsAnError) {
  Params p;
  EXPECT_THROW(apply_config_text(p, "rate_rp_kp = 0.1x\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "button_kill = 4.5\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "att_kp\n"), std::runtime_error);
}

TEST(Config, ShippedFileLoads) {
  Params p;
  load_config_file(p, DRONE_SOURCE_DIR "/config/flight.conf");
}
