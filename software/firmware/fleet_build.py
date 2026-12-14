# Adds the fleet server settings to the `fleet` build.
#
# FLEET_SERVER  base address of your fleet server, e.g. https://ossm.example.com
# FLEET_KEY     the FLEET_DEVICE_KEY from that server's .env
#
# Both come from environment variables (used by the GitHub workflow) or from a
# `fleet.env` file next to platformio.ini, which is git-ignored.
Import("env")

import os
import sys

values = {}
env_file = os.path.join(env["PROJECT_DIR"], "fleet.env")
if os.path.isfile(env_file):
    with open(env_file) as handle:
        for line in handle:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                key, value = line.split("=", 1)
                values[key.strip()] = value.strip().strip('"').strip("'")

# FLEET_SERVER may name a second address after a comma; devices fall back to it.
servers = [
    part.strip().rstrip("/")
    for part in os.getenv("FLEET_SERVER", values.get("FLEET_SERVER", "")).split(",")
    if part.strip()
]
server = servers[0] if servers else ""
alternative = servers[1] if len(servers) > 1 else server
key = os.getenv("FLEET_KEY", values.get("FLEET_KEY", ""))

if len(servers) > 2 or not key or not all(s.startswith("https://") for s in servers or [""]):
    sys.stderr.write(
        "fleet build: set FLEET_SERVER (https://...) and FLEET_KEY, either as "
        "environment variables or in software/firmware/fleet.env\n"
    )
    env.Exit(1)

env.Append(
    CPPDEFINES=[
        ("FLEET_SERVER", env.StringifyMacro(server)),
        ("FLEET_KEY", env.StringifyMacro(key)),
        ("FLEET_SERVER_ALT", env.StringifyMacro(alternative)),
        ("FLEET_ARTIFACT_PREFIX_ALT", env.StringifyMacro(alternative + "/firmware/releases/")),
        ("FLEET_LINK_URL_ALT", env.StringifyMacro("wss://" + alternative[len("https://"):] + "/link")),
        ("FLEET_ARTIFACT_PREFIX", env.StringifyMacro(server + "/firmware/releases/")),
        # The live link: a WebSocket on the same host.
        ("FLEET_LINK_URL", env.StringifyMacro("wss://" + server[len("https://"):] + "/link")),
    ]
)
