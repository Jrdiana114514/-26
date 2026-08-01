from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / "src/include/line_follow_logic.h").read_text(encoding="utf-8")
SOURCE = (ROOT / "src/software/line_follow_logic.c").read_text(encoding="utf-8")
TASK = (ROOT / "src/software/task_control.c").read_text(encoding="utf-8")
APP_TASKS = (ROOT / "src/include/app_tasks.h").read_text(encoding="utf-8")
LOGGER = (ROOT / "src/software/task_indicator.c").read_text(encoding="utf-8")


class SunLineFollowSourceContract(unittest.TestCase):
    def test_reference_pd_tuning_points_are_explicit(self):
        for token in (
            "LINE_FOLLOW_FPOS_DEADBAND",
            "LINE_FOLLOW_PD_GAIN_DIV",
            "LINE_FOLLOW_PD_REF_SPEED",
            "LINE_FOLLOW_POSITION_SIGN",
        ):
            self.assertIn(token, HEADER + SOURCE)

    def test_controller_owns_reference_position_filter_state(self):
        for field in ("filtered_position", "previous_position"):
            self.assertIn(field, HEADER)

    def test_step_uses_mask_not_legacy_weighted_average(self):
        declaration = "line_follow_step(LineFollowController *controller,"
        self.assertIn(declaration, HEADER)
        self.assertNotIn("int16_t position_error", HEADER)
        self.assertNotIn("line8_get_error(),", TASK)

    def test_400_mm_s_tuning_uses_reduced_outer_pd_gains(self):
        self.assertRegex(
            HEADER,
            r"#define\s+LINE_FOLLOW_CRUISE_SPEED_MM_S\s+400\.0f",
        )
        self.assertRegex(
            HEADER,
            r"#define\s+LINE_FOLLOW_PD_KP\s+0\.10f",
        )
        self.assertRegex(
            HEADER,
            r"#define\s+LINE_FOLLOW_PD_KD\s+0\.08f",
        )
        self.assertIn("LINE_FOLLOW_PD_KP", SOURCE)
        self.assertIn("LINE_FOLLOW_PD_KD", SOURCE)
        self.assertRegex(
            HEADER,
            r"#define\s+LINE_FOLLOW_SINGLE_SPEED_MULTIPLIER\s+1\.0f",
        )
        self.assertRegex(
            HEADER,
            r"#define\s+LINE_FOLLOW_LOST_TIMEOUT_MS\s+200U",
        )
        self.assertIn("0.8f", HEADER + SOURCE)
        self.assertIn("last_left_mm_s", HEADER + SOURCE)
        self.assertIn("LINE_FOLLOW_LOST_STOP_CYCLES", HEADER + SOURCE)

    def test_telemetry_names_reference_controller_channels(self):
        combined = APP_TASKS + TASK + LOGGER
        for channel in (
            "g_ctrl_fpos",
            "g_ctrl_steering",
            "g_ctrl_base_speed",
        ):
            self.assertIn(channel, combined)
        self.assertNotIn("g_ctrl_err_left", combined)


if __name__ == "__main__":
    unittest.main()
