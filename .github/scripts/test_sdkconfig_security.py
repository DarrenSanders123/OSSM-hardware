"""Pins the TLS and platform options chosen for every OSSM build configuration.

The full configurations (sdkconfig.production, .development, .staging) are used
as they are; the generated ones start from sdkconfig.defaults. Both kinds must
carry the same choices (rad-app#3160, rad-app#3161).
"""

import unittest
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parents[2] / "software" / "firmware"

# Options that must never be enabled in any configuration file.
FORBIDDEN = (
    "CONFIG_ESP_TLS_INSECURE",
    "CONFIG_ESP_TLS_SKIP_SERVER_CERT_VERIFY",
    "CONFIG_MBEDTLS_SSL_PROTO_SSL3",
    "CONFIG_MBEDTLS_SSL_PROTO_TLS1",
    "CONFIG_MBEDTLS_SSL_PROTO_TLS1_1",
    "CONFIG_MBEDTLS_SSL_RENEGOTIATION",
)

# Options every base configuration must set.
REQUIRED = (
    "CONFIG_MBEDTLS_SSL_PROTO_TLS1_2",
    "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE",
    "CONFIG_COMPILER_STACK_CHECK_MODE_NORM",
)

BASE_CONFIGURATIONS = (
    "sdkconfig.defaults",
    "sdkconfig.development",
    "sdkconfig.production",
    "sdkconfig.staging",
)


def enabled_options(path):
    options = set()
    for line in path.read_text(errors="replace").splitlines():
        line = line.strip()
        if line.startswith("CONFIG_") and line.endswith("=y"):
            options.add(line[: -len("=y")])
    return options


class SdkconfigSecurityTests(unittest.TestCase):
    def test_configuration_files_exist(self):
        for name in BASE_CONFIGURATIONS:
            self.assertTrue((FIRMWARE / name).is_file(), name)

    def test_insecure_tls_options_are_off_everywhere(self):
        paths = sorted(FIRMWARE.glob("sdkconfig*"))
        self.assertTrue(paths)
        for path in paths:
            enabled = enabled_options(path)
            for option in FORBIDDEN:
                self.assertNotIn(option, enabled, f"{option} is enabled in {path.name}")

    def test_chosen_options_are_on_in_every_base_configuration(self):
        for name in BASE_CONFIGURATIONS:
            enabled = enabled_options(FIRMWARE / name)
            for option in REQUIRED:
                self.assertIn(option, enabled, f"{option} is not enabled in {name}")


if __name__ == "__main__":
    unittest.main()
