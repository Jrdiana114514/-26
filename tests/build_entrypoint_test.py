import json
import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class BuildEntrypointTests(unittest.TestCase):
    def setUp(self):
        tasks_path = ROOT / ".vscode" / "tasks.json"
        self.tasks = {
            task["label"]: task
            for task in json.loads(tasks_path.read_text(encoding="utf-8"))["tasks"]
        }

    def test_build_task_passes_workspace_path_as_one_argument(self):
        task = self.tasks["MSPM0: Build (Rust)"]

        self.assertEqual("process", task["type"])
        self.assertEqual("powershell.exe", task["command"])
        self.assertIn("${workspaceFolder}/build_tool/build.ps1", task["args"])

    def test_clean_task_uses_the_same_safe_entrypoint(self):
        task = self.tasks["MSPM0: Clean"]

        self.assertEqual("process", task["type"])
        self.assertEqual("powershell.exe", task["command"])
        self.assertIn("${workspaceFolder}/build_tool/build.ps1", task["args"])
        self.assertIn("-Clean", task["args"])

    def test_dslite_flash_task_uses_the_ascii_safe_entrypoint(self):
        task = self.tasks["MSPM0: Flash (DSLite)"]

        self.assertEqual("process", task["type"])
        self.assertEqual("powershell.exe", task["command"])
        self.assertIn("${workspaceFolder}/build_tool/build.ps1", task["args"])
        self.assertIn("-Flash", task["args"])
        self.assertNotIn("dependsOn", task)


if __name__ == "__main__":
    unittest.main()
