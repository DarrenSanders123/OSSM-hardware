import threading
import time
import unittest

from ossm_ble_pair import Console, homed, open_window, passkey, window_answer


class FakePort:
    """An OSSM console that answers `blepair` and then prints a code."""

    def __init__(self, reply=b'RAD_BLE_PAIRING open pairings=0\r\n'):
        self.reply, self.out, self.written = reply, [], []
        self.lock = threading.Lock()

    def read(self, size):
        with self.lock:
            data = self.out.pop(0) if self.out else b''
        if not data:
            time.sleep(0.01)
        return data

    def write(self, data):
        self.written.append(data)
        if data == b'blepair\n' and self.reply:
            with self.lock:
                self.out += [b'[RAD BLE] pairing window open for 120 s\r\n', self.reply]

    def flush(self):
        pass


class PairingConsoleTests(unittest.TestCase):
    def test_lines(self):
        self.assertEqual(passkey('RAD_BLE_PASSKEY 004213\r'), '004213')
        self.assertIsNone(passkey('[RAD BLE] pairing code shown'))
        self.assertIsNone(passkey('RAD_BLE_PASSKEY 42'))
        self.assertEqual(window_answer('RAD_BLE_PAIRING open pairings=2'), 'open')
        self.assertEqual(window_answer('RAD_BLE_PAIRING off'), 'off')
        self.assertIsNone(window_answer('RAD_HEALTH {}'))

    def test_homed_main_menu(self):
        beat = ('OSSM_HEALTH {"event":"heartbeat","boot_id":7,"uptime_ms":40000,'
                '"main_menu":%s,"menu_age_ms":12,"hat":true,"homed":%s}')
        self.assertTrue(homed(beat % ('true', 'true')))
        self.assertTrue(homed('[42] ' + beat % ('true', 'true')))
        self.assertFalse(homed(beat % ('false', 'true')))
        self.assertFalse(homed(beat % ('true', 'false')))
        self.assertFalse(homed('OSSM_HEALTH {"event":"boot","main_menu":true,"homed":true}'))
        self.assertFalse(homed('OSSM_HEALTH {"event":"heartbeat",'))
        self.assertFalse(homed('RAD_HEALTH {"event":"heartbeat","ready":true}'))

    def test_opens_the_window_then_reads_the_code(self):
        port = FakePort()
        console = Console(port)
        try:
            open_window(console)
            self.assertEqual(port.written, [b'blepair\n'])
            with port.lock:
                port.out.append(b'RAD_BLE_PASSKEY 123456\r\n')
            self.assertEqual(console.wait_for(passkey, 2), '123456')
        finally:
            console.close()

    def test_firmware_without_the_command_fails(self):
        for reply, message in ((None, 'did not answer'), (b'RAD_BLE_PAIRING off\n', 'does not use')):
            console = Console(FakePort(reply))
            try:
                with patch_timeout(0.3), self.assertRaisesRegex(RuntimeError, message):
                    open_window(console)
            finally:
                console.close()


class patch_timeout:
    def __init__(self, seconds):
        self.seconds = seconds

    def __enter__(self):
        import ossm_ble_pair
        self.saved, ossm_ble_pair.OPEN_TIMEOUT_S = ossm_ble_pair.OPEN_TIMEOUT_S, self.seconds

    def __exit__(self, *exc):
        import ossm_ble_pair
        ossm_ble_pair.OPEN_TIMEOUT_S = self.saved


if __name__ == '__main__':
    unittest.main()
