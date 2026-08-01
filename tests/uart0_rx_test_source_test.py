import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
DIAGNOSTIC_SOURCE = ROOT / "src" / "diagnostics" / "uart0_rx_test.c"
BUILD_TOOL_SOURCE = ROOT / "build_tool" / "src" / "main.rs"


class Uart0RxDiagnosticSourceTest(unittest.TestCase):
    def test_diagnostic_firmware_is_isolated_from_car_control(self) -> None:
        source = DIAGNOSTIC_SOURCE.read_text(encoding="utf-8")

        self.assertIn("DL_GPIO_initPeripheralInputFunction", source)
        self.assertIn("DL_UART_Main_receiveDataCheck", source)
        self.assertIn("DL_UART_Main_transmitDataBlocking", source)
        self.assertNotIn("#include <FreeRTOS.h>", source)
        self.assertNotIn("motor_driver", source)
        self.assertNotIn("line_follow_logic", source)

    def test_build_tool_has_a_separate_uart0_rx_test_image(self) -> None:
        source = BUILD_TOOL_SOURCE.read_text(encoding="utf-8")

        self.assertIn('"--uart0-rx-test"', source)
        self.assertIn('"src/diagnostics/uart0_rx_test.c"', source)
        self.assertIn('format!("{image_name}.out")', source)
        self.assertIn('format!("{image_name}.hex")', source)


if __name__ == "__main__":
    unittest.main()
