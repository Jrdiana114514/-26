import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
MOTOR_DRIVER = ROOT / "src" / "driver" / "board" / "motor_driver_uart.c"
MOTOR_HEADER = ROOT / "src" / "include" / "motor_driver_uart.h"
CONTROL_TASK = ROOT / "src" / "software" / "task_control.c"
LOGGER_TASK = ROOT / "src" / "software" / "task_indicator.c"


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

    def test_speed_delivery_failure_is_counted_and_faults_control(self) -> None:
        driver = MOTOR_DRIVER.read_text(encoding="utf-8")
        header = MOTOR_HEADER.read_text(encoding="utf-8")
        control = CONTROL_TASK.read_text(encoding="utf-8")

        self.assertIn("g_tx_timeout_count", driver)
        self.assertIn("motor_get_uart_tx_timeout_count", header)
        self.assertIn("bool motor_send_speed_mm_s", header)
        self.assertIn("bool motor_motion_arm", header)
        self.assertIn("if (!motor_motion_arm())", control)
        self.assertIn("if (!motor_send_speed_mm_s", control)
        self.assertIn("CAR_CTRL_CONTROL_FAULT", control)

    def test_uart1_timeout_counter_is_reported_without_changing_pid_csv(self) -> None:
        logger = LOGGER_TASK.read_text(encoding="utf-8")

        self.assertIn("motor_get_uart_tx_timeout_count", logger)
        self.assertIn("# UART1_TX_TIMEOUT:%lu", logger)

    def test_control_fault_retries_motor_stop(self) -> None:
        control = CONTROL_TASK.read_text(encoding="utf-8")
        body = function_body(control, "void vMotorSafetyTask")

        self.assertIn("CAR_CTRL_CONTROL_FAULT", body)
        self.assertGreaterEqual(body.count("publish_stop();"), 2)


if __name__ == "__main__":
    unittest.main()
