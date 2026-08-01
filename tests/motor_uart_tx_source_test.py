import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
MOTOR_DRIVER = ROOT / "src" / "driver" / "board" / "motor_driver_uart.c"


def function_body(source: str, signature: str) -> str:
    start = source.index(signature)
    open_brace = source.index("{", start)
    depth = 0

    for index in range(open_brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[open_brace + 1:index]

    raise AssertionError(f"unterminated function: {signature}")


class MotorUartTxSourceTest(unittest.TestCase):
    def test_speed_command_has_bounded_fifo_wait(self) -> None:
        source = MOTOR_DRIVER.read_text(encoding="utf-8")
        body = function_body(
            source, "motor_uart_send_locked(const char *s"
        )

        self.assertIn("DL_UART_Main_transmitDataCheck", body)
        self.assertIn("xTaskGetTickCount", body)
        self.assertIn("timeout_ticks", body)
        self.assertNotIn("DL_UART_Main_transmitDataBlocking", body)
        self.assertNotIn("DL_UART_Main_isBusy", body)

    def test_speed_command_does_not_wait_forever_for_tx_mutex(self) -> None:
        source = MOTOR_DRIVER.read_text(encoding="utf-8")
        body = function_body(source, "motor_uart_send(const char *s)")

        self.assertIn("MOTOR_UART_TX_TIMEOUT_TICKS", body)
        self.assertNotIn(
            "xSemaphoreTake(g_tx_mutex, portMAX_DELAY)", source
        )


if __name__ == "__main__":
    unittest.main()
