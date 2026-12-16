#!/usr/bin/env bash
set -euo pipefail

# ---------------------------------------------------------------------------------------------------------
# These commands are run on the docker container every time the container starts
# ---------------------------------------------------------------------------------------------------------

# Start the system D-Bus daemon so QtWebEngine/Chromium can connect to /run/dbus/system_bus_socket
if command -v dbus-daemon >/dev/null 2>&1 && [ -x /etc/init.d/dbus ]; then
    if ! sudo /usr/sbin/service dbus status >/dev/null 2>&1; then
        sudo /usr/sbin/service dbus start
    fi
fi
