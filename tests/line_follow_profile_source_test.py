import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
LINE_FOLLOW_SOURCE = ROOT / "src" / "software" / "line_follow_logic.c"
UART_SOURCE = ROOT / "src" / "driver" / "board" / "XDS110_cdc.c"


class LineFollowProfileSourceTest(unittest.TestCase):
    def test_proven_center_deadband_is_present(self) -> None:
        source = LINE_FOLLOW_SOURCE.read_text(encoding="utf-8")

        self.assertIn("#define LINE_FOLLOW_CENTER_DEADBAND", source)

    def test_steering_gain_is_not_scaled_with_cruise_speed(self) -> None:
        source = LINE_FOLLOW_SOURCE.read_text(encoding="utf-8")

        self.assertNotIn("speed_scale", source)

    def test_uart_pid_parser_avoids_libc_scanf_stack_cost(self) -> None:
        source = LINE_FOLLOW_SOURCE.read_text(encoding="utf-8")

        self.assertNotIn("sscanf(", source)

    def test_debug_uart_receive_is_non_blocking(self) -> None:
        source = UART_SOURCE.read_text(encoding="utf-8")

        self.assertNotIn("DL_UART_receiveDataBlocking", source)
        self.assertIn("DL_UART_receiveDataCheck", source)


if __name__ == "__main__":
    unittest.main()
