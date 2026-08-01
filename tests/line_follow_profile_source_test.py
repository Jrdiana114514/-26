import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
LINE_FOLLOW_SOURCE = ROOT / "src" / "software" / "line_follow_logic.c"
UART_SOURCE = ROOT / "src" / "driver" / "board" / "XDS110_cdc.c"
CONTROL_SOURCE = ROOT / "src" / "software" / "task_control.c"
LOGGER_SOURCE = ROOT / "src" / "software" / "task_indicator.c"
MOTOR_SOURCE = ROOT / "src" / "driver" / "board" / "motor_driver_uart.c"
MAIN_SOURCE = ROOT / "src" / "main.c"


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
        self.assertIn("DL_UART_Main_receiveDataCheck", source)

    def test_debug_uart_init_reasserts_pa11_receive_function(self) -> None:
        source = UART_SOURCE.read_text(encoding="utf-8")

        self.assertIn("DL_UART_Main_disable(UART_0_INST)", source)
        self.assertIn("DL_GPIO_initPeripheralOutputFunction", source)
        self.assertIn("GPIO_UART_0_IOMUX_TX", source)
        self.assertIn("DL_GPIO_initPeripheralInputFunction", source)
        self.assertIn("GPIO_UART_0_IOMUX_RX", source)
        self.assertIn("DL_UART_MAIN_RX_FIFO_LEVEL_ONE_ENTRY", source)
        self.assertIn("DL_UART_Main_enable(UART_0_INST)", source)

    def test_debug_uart_uses_interrupt_backed_receive_ring(self) -> None:
        source = UART_SOURCE.read_text(encoding="utf-8")

        # A complete command arrives in less than one 10 ms control period at
        # 115200 baud, so polling the hardware FIFO from that task loses bytes.
        self.assertIn("UART_0_INST_IRQHandler", source)
        self.assertIn("DL_UART_Main_enableInterrupt", source)
        self.assertIn("DL_UART_MAIN_INTERRUPT_RX", source)
        self.assertIn("NVIC_EnableIRQ(UART_0_INST_INT_IRQN)", source)
        self.assertIn("uart_rx_ring_push", source)
        self.assertIn("uart_rx_ring_pop", source)

        receive_function = source.split(
            "bool uart_try_recv_byte", 1
        )[1]
        self.assertIn("uart_rx_ring_pop", receive_function)
        self.assertNotIn("DL_UART_receiveDataCheck", receive_function)

    def test_tuning_commands_publish_a_logger_ack(self) -> None:
        control = CONTROL_SOURCE.read_text(encoding="utf-8")
        logger = LOGGER_SOURCE.read_text(encoding="utf-8")

        self.assertIn("publish_tuning_ack", control)
        self.assertIn("app_tuning_ack_pop", logger)
        self.assertIn("control_trace_format_tuning_ack", logger)

    def test_wireless_tuner_stream_is_decimated_in_control_task(self) -> None:
        control = CONTROL_SOURCE.read_text(encoding="utf-8")

        self.assertIn("control_trace_should_emit_for_tuner", control)

    def test_independent_motor_watchdog_and_stop_latch_are_present(self) -> None:
        control = CONTROL_SOURCE.read_text(encoding="utf-8")
        motor = MOTOR_SOURCE.read_text(encoding="utf-8")
        main = MAIN_SOURCE.read_text(encoding="utf-8")

        self.assertIn("vMotorSafetyTask", control)
        self.assertIn("g_ctrl_heartbeat_tick", control)
        self.assertIn("motor_motion_arm", control)
        self.assertIn("g_motion_inhibited", motor)
        self.assertIn("xSemaphoreCreateMutex", motor)
        self.assertIn("vMotorSafetyTask", main)


if __name__ == "__main__":
    unittest.main()
