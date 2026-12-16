import sys
import unittest
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import artemis_flash


class ManagedFlashTests(unittest.TestCase):
    def test_failed_write_closes_uart_and_resets_before_retrying(self):
        events = []

        @contextmanager
        def open_port(port, baud, timeout, **kwargs):
            events.append(("open", baud))
            try:
                yield baud
            finally:
                events.append(("close", baud))

        def loader(baud, **kwargs):
            def write_memory(address, data):
                events.append(("write", baud))
                if baud == 460800:
                    raise artemis_flash.BootloaderError("Write ACK timed out")

            return SimpleNamespace(
                sync=lambda **kwargs: None,
                get=lambda: (1, [0x44]),
                get_id=lambda: 0x442,
                erase_mass=lambda commands: events.append(("erase", baud)),
                write_memory=write_memory,
            )

        with TemporaryDirectory() as temporary:
            image = Path(temporary) / "firmware.bin"
            image.write_bytes(b"test")
            with (
                patch.object(artemis_flash, "serial", object()),
                patch.object(artemis_flash, "open_serial_port", open_port),
                patch.object(artemis_flash, "STM32UartBootloader", loader),
                patch.object(artemis_flash, "enter_bootloader", lambda: events.append("bootloader")),
                patch.object(artemis_flash, "exit_bootloader_and_run_app", lambda: events.append("reset")),
            ):
                self.assertEqual(artemis_flash.main([str(image), "--retry-baud", "115200"]), 0)

        self.assertEqual(events, [
            ("open", 460800), "bootloader", ("erase", 460800), ("write", 460800), ("close", 460800), "reset",
            ("open", 115200), "bootloader", ("erase", 115200), ("write", 115200), ("close", 115200), "reset",
        ])
