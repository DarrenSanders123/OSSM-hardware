"""Pair the Test Rig PC with the rig's OSSM over Bluetooth.

Staging and production OSSM firmware takes Bluetooth control only from a phone,
computer or remote that paired by typing the six-digit code the OSSM shows. The
rig's play phase (software/scripts/hil/ossm_play.py) runs from the runner's
NETWORK SERVICE account, where Windows cannot pair, but a pairing belongs to the
whole PC: once this script has paired from a signed-in desktop session, every
run reconnects with it. The OSSM keeps the pairing in NVS, which flashing
preserves (write.py checks it). Run this again after an NVS erase, after
"Forget Bluetooth" on the OSSM, or when the play phase reports that the OSSM
refused the PC.

Run it in the desktop session with the installed harness's Python:

    C:\\rad-hil\\venv\\Scripts\\python.exe ossm_ble_pair.py ^
        --fixture C:\\rad-hil\\fixture.json --lock-directory C:\\rad-hil\\locks

A rig run leaves the OSSM parked in its ROM loader, so this starts it the way a
rig run does: it holds the OSSM and Radar fixture locks like any manual bench
session (a pull-request run stops it), keeps the Radar in its ROM loader,
requires the RS-485 guard (asking it to recover if needed) and an empty homing
session, then resets the OSSM, which homes under the guard. Once the OSSM is
homed on its main menu it sends the staging-only `blepair` command on the USB
console and answers Windows' PIN request with the code the OSSM prints there
(`RAD_BLE_PASSKEY`). It then reads the identity characteristic, which needs the
pairing, and checks the factory MAC. At the end the OSSM is parked in its ROM
loader again and the Radar released, as after a rig run. Production firmware
has no `blepair` command.
"""
from __future__ import annotations

import argparse
import asyncio
from contextlib import ExitStack
import json
import queue
import re
import sys
import threading
import time
from pathlib import Path

OPEN_TIMEOUT_S = 5.0
CODE_TIMEOUT_S = 30.0
PAIR_TIMEOUT_S = 60.0
# The OSSM boots, joins Wi-Fi and homes; a rig run allows the same.
HOMED_TIMEOUT_S = 180.0
OSSM = 'researchanddesire/OSSM'
PASSKEY = re.compile(r'^RAD_BLE_PASSKEY (\d{6})$')
OPENED = re.compile(r'^RAD_BLE_PAIRING (open|off|unavailable)\b')


def passkey(line):
    """The six-digit code from a `RAD_BLE_PASSKEY` console line, else None."""
    match = PASSKEY.match(line.strip())
    return match.group(1) if match else None


def window_answer(line):
    """'open', 'off' or 'unavailable' from the `blepair` reply, else None."""
    match = OPENED.match(line.strip())
    return match.group(1) if match else None


def homed(line):
    """True for an `OSSM_HEALTH` heartbeat that reports the homed OSSM on its main menu."""
    if 'OSSM_HEALTH ' not in line:
        return False
    try:
        record = json.loads(line.split('OSSM_HEALTH ', 1)[1])
    except ValueError:
        return False
    return (isinstance(record, dict) and record.get('event') == 'heartbeat'
            and record.get('main_menu') is True and record.get('homed') is True)


class Console:
    """The OSSM's USB console: a reader thread queues lines, writes are commands."""

    def __init__(self, port):
        self.port = port
        self.lines = queue.Queue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, name='ossm-console', daemon=True)
        self._thread.start()

    def _read(self):
        pending = b''
        while not self._stop.is_set():
            chunk = self.port.read(256)
            if not chunk:
                continue
            pending += chunk
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                self.lines.put(line.decode('utf-8', 'replace').rstrip('\r'))

    def send(self, command):
        self.port.write(command.encode('ascii') + b'\n')
        self.port.flush()

    def wait_for(self, parse, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                value = parse(self.lines.get(timeout=max(0.0, deadline - time.monotonic())))
            except queue.Empty:
                break
            if value is not None:
                return value
        return None

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)


def open_window(console):
    """Asks the OSSM to open its pairing window; raises unless it did."""
    while not console.lines.empty():
        console.lines.get_nowait()
    console.send('blepair')
    answer = console.wait_for(window_answer, OPEN_TIMEOUT_S)
    if answer != 'open':
        raise RuntimeError({None: 'the OSSM did not answer blepair (production firmware has no such command)',
                            'off': 'this OSSM firmware does not use Bluetooth pairing; nothing to do',
                            'unavailable': 'the OSSM could not open its pairing window'}[answer])


def wait_until_homed(console, guard, fault, timeout=HOMED_TIMEOUT_S):
    """Waits for the homed main menu while the guard watches; raises on a fault or the deadline."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        guard.check()
        try:
            line = console.lines.get(timeout=0.5)
        except queue.Empty:
            continue
        if fault.search(line):
            raise RuntimeError('the OSSM reported a crash, watchdog or brownout while starting')
        if homed(line):
            return
    raise RuntimeError(f'the OSSM was not homed on its main menu within {timeout:.0f} s')


async def pair_and_verify(address, device_id, console):
    """Pairs Windows with the OSSM over a Bluetooth link, typing the code the OSSM
    prints on its console, then reads the identity characteristic over the pairing.

    This follows the recipe that pairs on this rig: connect first, then pair that
    device through Windows' custom pairing with PIN entry only."""
    from bleak import BleakClient, BleakScanner
    from winrt.windows.devices.enumeration import (DeviceInformation, DevicePairingKinds,
                                                   DevicePairingProtectionLevel, DevicePairingResultStatus)
    from ossm_play import CONNECT_TIMEOUT_S, PAIRING, pairing_mac

    found = await BleakScanner.find_device_by_address(address, timeout=CONNECT_TIMEOUT_S)
    if found is None:
        raise RuntimeError(f'the OSSM is not advertising at {address}')
    async with BleakClient(found, timeout=CONNECT_TIMEOUT_S) as client:
        device_info_id = client._backend._requester.device_information.id
        info = await DeviceInformation.create_from_id_async(device_info_id)
        if info.pairing.is_paired:
            # The OSSM forgot it (NVS erased, Forget Bluetooth): start again.
            await info.pairing.unpair_async()
            info = await DeviceInformation.create_from_id_async(device_info_id)
        custom = info.pairing.custom
        answered = {}

        def requested(_sender, args):
            deferral = args.get_deferral()
            try:
                if args.pairing_kind != DevicePairingKinds.PROVIDE_PIN:
                    return  # anything else is refused
                code = console.wait_for(passkey, CODE_TIMEOUT_S)
                answered['code'] = code is not None
                if code is not None:
                    args.accept_with_pin(code)
            finally:
                deferral.complete()

        token = custom.add_pairing_requested(requested)
        try:
            result = await asyncio.wait_for(custom.pair_with_protection_level_async(
                DevicePairingKinds.PROVIDE_PIN, DevicePairingProtectionLevel.ENCRYPTION_AND_AUTHENTICATION),
                PAIR_TIMEOUT_S)
        finally:
            custom.remove_pairing_requested(token)
        if result.status not in (DevicePairingResultStatus.PAIRED, DevicePairingResultStatus.ALREADY_PAIRED):
            detail = '' if answered.get('code') else ' (no code arrived on the console)'
            raise RuntimeError(f'Windows pairing failed: {result.status}{detail}')
        # A paired build answers this read only over the pairing.
        if pairing_mac(await client.read_gatt_char(PAIRING)) != device_id:
            raise RuntimeError('the paired peer did not report the enrolled factory MAC')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--fixture', type=Path, required=True)
    parser.add_argument('--lock-directory', type=Path, required=True)
    parser.add_argument('--harness', type=Path, default=Path(r'C:\rad-hil\harness'),
                        help='the installed harness (locks, fixture, guard and port lookup)')
    parser.add_argument('--output', type=Path, default=Path('ossm-ble-pair'),
                        help='where the guard record and esptool logs go')
    args = parser.parse_args()
    sys.path.insert(0, str(args.harness))
    import serial
    from esptool.reset import HardReset
    from monitor import FAULT
    from ossm_guard import GuardWatch
    from ossm_play import ble_address
    from run import RadarHold, enrolled_radar, find_port, load_fixture, park, policy, rig_lock

    devices = load_fixture(args.fixture, OSSM)
    (variant, device), = devices.items()
    spec = policy(OSSM, variant)
    address = ble_address(device['device_id'])
    owner = 'manual Bluetooth pairing'
    args.output.mkdir(parents=True, exist_ok=True)

    def event(name, text):
        print(f'{name}: {text}', flush=True)

    def park_ossm():
        with (args.output/'ossm-park.log').open('a', encoding='utf-8') as log:
            park(device, spec, log)

    with ExitStack() as stack:
        stack.enter_context(rig_lock(args.lock_directory/'ossm.lock', owner=owner))
        radar = enrolled_radar(args.fixture)
        if radar is not None:
            stack.enter_context(rig_lock(args.lock_directory/'radr.lock', owner=owner))
        guard = GuardWatch(args.fixture.with_name('rs485-guard')/'status.json', args.output,
                           args.lock_directory/'ossm-guard.request', owner)
        # Closed last, after the OSSM is parked again.
        stack.callback(guard.close)
        if radar is not None:
            # A running Radar would connect to the booting OSSM and start a second homing.
            hold = RadarHold(radar, devices, OSSM, args.output, event)
            stack.callback(hold.release)  # parks the OSSM, then releases the Radar
            hold.hold()
        else:
            stack.callback(park_ossm)
        park_ossm()
        event(variant, 'parked in its ROM loader')
        guard.require(quiet=park_ossm)
        guard.wait_session_clear()
        event(variant, 'RS-485 guard ready; homing session clear')
        port = serial.Serial(port=None, baudrate=115200, timeout=.25, write_timeout=1)
        port.dtr = False; port.rts = False; port.port = find_port(device)
        port.open()
        stack.callback(port.close)
        console = Console(port)
        stack.callback(console.close)
        HardReset(port, uses_usb=device['usb_vid'] == 0x303a and device['usb_pid'] == 0x1001)()
        event(variant, 'reset; waiting for it to home under the guard')
        wait_until_homed(console, guard, FAULT)
        open_window(console)
        event(variant, f'pairing window open; pairing Windows with {address}')
        asyncio.run(pair_and_verify(address, device['device_id'], console))
        guard.check()
    print(f'OSSM {variant}: paired with this PC; the identity read over the pairing matches', flush=True)


if __name__ == '__main__':
    main()
