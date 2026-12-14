"""OSSM play phase: internal RAM while a BLE central drives motion, Wi-Fi and MQTT up.

After the idle soak passes, the run connects to the OSSM over BLE as the R+D app
does, checks that the board answering is the enrolled one (the Wi-Fi MAC its
pairing characteristic reports is the factory MAC), and plays a slow Stroke
Engine pattern in the middle of the rail for PLAY_SECONDS. Every RAD_HEALTH
heartbeat in that window must show the bench Wi-Fi, the OSSM's own MQTT session
and the BLE link up, and internal RAM inside the budget below. The run then sets
the speed to zero, returns to the menu and disconnects, and the OSSM must show
the internet reachable again (its staging probe pauses while a BLE central is
connected or a mode runs).

The RS-485 guard keeps watching. Its encoder, not the OSSM's report, confirms
that the carriage moved and stayed clear of the measured stops. Speed, window
and budget are fixed here; nothing in a pull request or bundle sets them.
"""
from __future__ import annotations

import asyncio
import json
import threading
import time

from monitor import EvidenceError
from ossm_guard import COUNTS_PER_MM, read_status

SERVICE = '522b443a-4f53-534d-0001-420badbabe69'
# RAD BLE Protocol Info: readable without pairing, names the security mode.
PROTOCOL_INFO = '522b443a-4f53-534d-0002-420badbabe69'
PAIRING = '522b443a-4f53-534d-0010-420badbabe69'
COMMAND = '522b443a-4f53-534d-1000-420badbabe69'
SPEED_KNOB_AS_LIMIT = '522b443a-4f53-534d-1010-420badbabe69'
STATE = '522b443a-4f53-534d-2000-420badbabe69'

PLAY_SECONDS = 120.0
CONNECT_TIMEOUT_S = 45.0
START_TIMEOUT_S = 30.0
STOP_TIMEOUT_S = 20.0
# The probe runs every 30 s once the menu is idle and no central is connected,
# and waits out a pairing status round, so give it a few chances.
RECOVERY_TIMEOUT_S = 150.0
HEARTBEAT_S = 5.0
# A heartbeat every 5 s; allow a few to land outside the window.
MIN_PLAY_HEARTBEATS = int(PLAY_SECONDS / HEARTBEAT_S) - 4

# Stroke Engine, SimpleStroke, between 30 % and 60 % of the measured stroke. Speed is a
# percentage of the 1000 mm/s top speed: 5 peaks at about 50 mm/s.
SPEED, STROKE, DEPTH, SENSATION, PATTERN = 5, 30, 60, 50, 0
MIN_TRAVEL_MM = 5.0
# The carriage must stay this far from both measured stops while playing. After
# homing it rests about 8.6 mm from the home-end stop (the firmware keeps a 6 mm
# keepout), so the floor never asks for more room than it had at rest; the
# tolerance covers encoder jitter.
STOP_MARGIN_MM = 10.0
STOP_TOLERANCE_MM = 1.0

# Internal RAM budget while playing (bytes). ram_free and ram_largest are
# sampled at every heartbeat; ram_min is the firmware's low-water mark since
# boot, so a dip between two heartbeats (a TLS record, a BLE burst) still
# counts, and only a new low set while playing is judged. Measured on the rig
# OSSM (16 MB, staging, MQTT up, unpaired) on 2026-12-03: Stroke Engine takes
# about 9.6 KB, and two minutes of play stayed at 14.6 KB free or more with a
# 10 KB largest block, and at 16.2 KB with a 12 KB block once the staging
# probe stopped opening TLS beside MQTT. An MQTT TLS record needs one block of
# about 4.5 KB.
RAM_FREE_FLOOR = 12 * 1024
RAM_LARGEST_FLOOR = 8 * 1024
RAM_MIN_FLOOR = 4 * 1024

MEMORY_FIELDS = ('ram_free', 'ram_largest', 'ram_min')


def ble_address(device_id):
    """The ESP32's Bluetooth address: its factory (Wi-Fi station) MAC plus two."""
    value = (int(device_id, 16) + 2) % (1 << 48)
    text = f'{value:012X}'
    return ':'.join(text[i:i+2] for i in range(0, 12, 2))


def pairing_mac(value):
    """The factory MAC from the pairing characteristic's `mac;chip;wifi;md5;version`."""
    text = bytes(value).decode('ascii', errors='replace')
    mac = text.split(';', 1)[0].replace(':', '').strip().upper()
    return mac if len(mac) == 12 and all(c in '0123456789ABCDEF' for c in mac) else None


def security_mode(value):
    """'paired' or 'open' from Protocol Info; firmware without the field is open."""
    try:
        info = json.loads(bytes(value).decode('utf-8'))
    except (ValueError, UnicodeDecodeError):
        return 'open'
    return 'paired' if isinstance(info, dict) and info.get('security') == 'paired' else 'open'


PAIRING_NEEDED = ('the OSSM requires Bluetooth pairing and refused this rig PC: pair the PC once from the '
                  'desktop session (ossm_ble_pair.py, README "Bluetooth pairing"); no command was sent')


def state_summary(value):
    """State name, speed and position from the state characteristic; nothing else is kept."""
    try:
        data = json.loads(bytes(value).decode('utf-8'))
        position = float(data.get('position', 'nan'))
        return dict(state=str(data.get('state', ''))[:40], speed=int(data.get('speed', 0)),
                    position_mm=round(position, 1) if position == position else None)
    except (ValueError, TypeError, AttributeError):
        return None


class PlayBudget:
    """Checks every RAD_HEALTH heartbeat from the end of the idle soak on.

    Stages: pending (idle soak) -> connecting -> playing -> stopping ->
    recovering -> passed. The BLE session moves it through the first four;
    heartbeats decide recovery.
    """
    ORDER = ('pending', 'connecting', 'playing', 'stopping', 'recovering', 'passed')

    def __init__(self, free_floor=RAM_FREE_FLOOR, largest_floor=RAM_LARGEST_FLOOR, min_floor=RAM_MIN_FLOOR,
                 min_heartbeats=MIN_PLAY_HEARTBEATS, recovery_s=RECOVERY_TIMEOUT_S):
        self.floors = dict(ram_free=free_floor, ram_largest=largest_floor, ram_min=min_floor)
        self.min_heartbeats = min_heartbeats
        self.recovery_s = recovery_s
        self.stage = 'pending'
        self.entered = None
        self.heartbeats = 0
        self.idle = dict(ram_free=None, ram_largest=None, ram_min=None)
        self.low = dict(ram_free=None, ram_largest=None, ram_min=None)
        # Returning to the menu (stopping) is recorded, not judged: freeing the
        # motion task and redrawing the menu briefly splits the largest block
        # (8 and 6.4 KB on the rig). The network checks still apply there.
        self.after = dict(ram_free=None, ram_largest=None, ram_min=None)

    @property
    def active(self):
        return self.stage not in ('pending', 'passed')

    @property
    def passed(self):
        return self.stage == 'passed'

    def enter(self, stage, now):
        if self.ORDER.index(stage) != self.ORDER.index(self.stage) + 1:
            raise EvidenceError(f'play phase cannot go from {self.stage} to {stage}')
        if stage == 'recovering' and self.heartbeats < self.min_heartbeats:
            raise EvidenceError(f'only {self.heartbeats} heartbeats while playing; '
                                f'at least {self.min_heartbeats} are required')
        self.stage, self.entered = stage, now

    def tick(self, now):
        if self.stage == 'recovering' and now - self.entered > self.recovery_s:
            raise EvidenceError('the OSSM did not reach the internet again within '
                                f'{self.recovery_s:.0f} s of leaving play')

    @staticmethod
    def _memory(record):
        memory = {key: record.get(key) for key in MEMORY_FIELDS}
        if any(type(value) is not int or value < 0 for value in memory.values()):
            raise EvidenceError('the firmware does not report internal RAM in RAD_HEALTH')
        return memory

    def idle_heartbeat(self, record):
        """A heartbeat of the idle soak: its lows, and the low-water mark play starts from."""
        memory = self._memory(record)
        for key in ('ram_free', 'ram_largest'):
            if self.idle[key] is None or memory[key] < self.idle[key]:
                self.idle[key] = memory[key]
        self.idle['ram_min'] = memory['ram_min']

    def heartbeat(self, record, valid_ip, now):
        memory = self._memory(record)
        if not (record.get('wifi') is True and record.get('bench_wifi') is True and valid_ip):
            raise EvidenceError(f'Wi-Fi lost while {self.stage}')
        if record.get('mqtt') is not True:
            raise EvidenceError(f'MQTT session lost while {self.stage}')
        if self.stage in ('connecting', 'playing', 'stopping'):
            # Connecting includes the BLE link itself: it is part of the budget.
            if self.stage == 'playing':
                if record.get('ble') is not True:
                    raise EvidenceError('BLE link lost while playing')
                self.heartbeats += 1
            lows = self.after if self.stage == 'stopping' else self.low
            for key in ('ram_free', 'ram_largest'):
                if lows[key] is None or memory[key] < lows[key]:
                    lows[key] = memory[key]
            # Only a low-water mark set since the idle soak belongs to play.
            before = self.idle['ram_min']
            if (before is None or memory['ram_min'] < before) and (
                    lows['ram_min'] is None or memory['ram_min'] < lows['ram_min']):
                lows['ram_min'] = memory['ram_min']
            for key, floor in self.floors.items():
                value = self.low[key]
                if self.stage != 'stopping' and value is not None and value < floor:
                    raise EvidenceError(f'internal RAM over budget while {self.stage}: {key} {value} B, '
                                        f'below the {floor} B floor')
        elif self.stage == 'recovering':
            app_age, network_age = record.get('app_age_ms'), record.get('network_age_ms')
            if (record.get('ready') is True and record.get('ble') is False and record.get('internet') is True
                    and type(app_age) is int and 0 <= app_age <= 20000
                    and type(network_age) is int and 0 <= network_age <= 60000):
                self.stage, self.entered = 'passed', now

    def result(self):
        return dict(stage=self.stage, heartbeats=self.heartbeats, floors=self.floors,
                    idle=self.idle, low=self.low, after=self.after)


class OssmPlay:
    """The BLE side of the play phase, on a thread of its own with its own event loop."""

    def __init__(self, device, guard, event=lambda *_: None, budget=None, play_s=PLAY_SECONDS):
        self.device = device
        self.guard = guard
        self.event = event
        self.budget = budget or PlayBudget()
        self.play_s = play_s
        self.address = ble_address(device['device_id'])
        self.error = None
        self.record = dict(address=self.address, security=None, identity=False, states=[], speed_seen=0,
                           travel_mm=None, rest_margin_mm=None, stop_margin_mm=None, stopped=False)
        self._abort = threading.Event()
        self._thread = None
        self._positions = []
        self._stops = None

    # Main (serial) thread.
    def start(self):
        self.budget.enter('connecting', time.monotonic())
        self._thread = threading.Thread(target=self._run, name='ossm-play', daemon=True)
        self._thread.start()

    def check(self):
        if self.error:
            raise EvidenceError(self.error)

    def close(self):
        """Stop motion if it still runs, then wait for the link to close. Never raises."""
        self._abort.set()
        if self._thread:
            self._thread.join(timeout=STOP_TIMEOUT_S + 15)

    def result(self):
        return dict(self.record, budget=self.budget.result(), error=self.error)

    # BLE thread.
    def _fail(self, error):
        if not self.error:
            self.error = (str(error) if isinstance(error, EvidenceError)
                          else f'play phase: {type(error).__name__}: {error}')

    def _run(self):
        try:
            asyncio.run(self._session())
        except Exception as error:  # noqa: BLE001 - every failure ends play and fails the run
            self._fail(error)
        if self.record['stopped'] and not self.error:
            try:
                self.budget.enter('recovering', time.monotonic())
            except EvidenceError as error:
                self.error = str(error)

    def _note_state(self, summary):
        if summary is None:
            return
        if summary['state'] and summary['state'] not in self.record['states'] and len(self.record['states']) < 12:
            self.record['states'].append(summary['state'])
        self.record['speed_seen'] = max(self.record['speed_seen'], summary['speed'])

    def _sample_guard(self):
        try:
            status = read_status(self.guard.path)
        except (OSError, ValueError, KeyError):
            return  # GuardWatch fails the run if the guard stops reporting
        position = (status.get('latest') or {}).get('position')
        stops = status.get('stops') or []
        if type(position) is int:
            self._positions.append(position)
        if len(stops) == 2 and all(type(s) is int for s in stops):
            self._stops = sorted(stops)
        if self._positions and self._stops:
            low, high = min(self._positions), max(self._positions)
            margin = min(low - self._stops[0], self._stops[1] - high) / COUNTS_PER_MM
            if self.record['rest_margin_mm'] is None:
                # The first reading is where the carriage rested before play.
                self.record['rest_margin_mm'] = round(margin, 1)
            self.record['travel_mm'] = round((high - low) / COUNTS_PER_MM, 1)
            self.record['stop_margin_mm'] = round(margin, 1)
            floor = min(STOP_MARGIN_MM, self.record['rest_margin_mm']) - STOP_TOLERANCE_MM
            if margin < floor:
                raise EvidenceError(f'the carriage came within {margin:.1f} mm of a measured stop while playing '
                                    f'(rested {self.record["rest_margin_mm"]:.1f} mm away; floor {floor:.1f} mm)')

    async def _state(self, client):
        summary = state_summary(await client.read_gatt_char(STATE))
        self._note_state(summary)
        return summary

    async def _wait_state(self, client, want, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            summary = await self._state(client)
            if summary and summary['state'] == want:
                return summary
            await asyncio.sleep(0.5)
        last = summary['state'] if summary else 'unknown'
        hint = '; is the speed knob at zero?' if 'preflight' in last else ''
        raise EvidenceError(f'the OSSM did not reach {want} within {timeout:.0f} s (it shows {last}){hint}')

    async def _command(self, client, text):
        await client.write_gatt_char(COMMAND, text.encode('ascii'), response=True)

    async def _session(self):
        from bleak import BleakClient, BleakScanner
        found = await BleakScanner.find_device_by_address(self.address, timeout=CONNECT_TIMEOUT_S)
        if found is None:
            raise EvidenceError(f'the OSSM is not advertising over BLE at {self.address}')
        async with BleakClient(found, timeout=CONNECT_TIMEOUT_S) as client:
            try:
                self.record['security'] = security_mode(await client.read_gatt_char(PROTOCOL_INFO))
            except Exception:  # noqa: BLE001 - firmware without RAD BLE has no Protocol Info
                self.record['security'] = 'open'
            try:
                identity = await client.read_gatt_char(PAIRING)
            except Exception as error:  # noqa: BLE001
                # A paired build refuses an unpaired link (insufficient
                # authentication); Windows encrypts with a stored pairing.
                if self.record['security'] == 'paired':
                    raise EvidenceError(PAIRING_NEEDED) from error
                raise
            if pairing_mac(identity) != self.device['device_id']:
                raise EvidenceError('the BLE peer did not report the enrolled factory MAC; no command was sent')
            self.record['identity'] = True
            self.event(self.device.get('variant', 'ossm'), 'BLE connected; identity matches')
            try:
                await self._play(client)
            except Exception as error:  # noqa: BLE001 - reported before the stop below runs
                self._fail(error)
                raise
            finally:
                # Never leave the OSSM moving: speed 0, then the menu, on every path.
                try:
                    await self._command(client, 'set:speed:0')
                    await self._command(client, 'go:menu')
                    await self._wait_state(client, 'menu.idle', STOP_TIMEOUT_S)
                    self.record['stopped'] = True
                except Exception as error:  # noqa: BLE001
                    self._fail(EvidenceError(f'the OSSM did not return to its menu after play: {error}'))
        self.event(self.device.get('variant', 'ossm'), 'BLE disconnected')

    async def _play(self, client):
        await self._wait_state(client, 'menu.idle', START_TIMEOUT_S)
        # The knob is the speed limit by default; for this link only (not stored).
        await client.write_gatt_char(SPEED_KNOB_AS_LIMIT, b'false', response=True)
        await self._command(client, 'go:strokeEngine')
        await self._wait_state(client, 'strokeEngine.idle', START_TIMEOUT_S)
        self._sample_guard()  # where the carriage rests, before it moves
        for text in (f'set:pattern:{PATTERN}', f'set:depth:{DEPTH}', f'set:stroke:{STROKE}',
                     f'set:sensation:{SENSATION}', f'set:speed:{SPEED}'):
            await self._command(client, text)
        self.budget.enter('playing', time.monotonic())
        self.event(self.device.get('variant', 'ossm'), f'playing Stroke Engine at speed {SPEED}')
        started = time.monotonic()
        next_state = next_speed = 0.0
        while time.monotonic() - started < self.play_s:
            if self._abort.is_set():
                raise EvidenceError('play phase stopped early')
            now = time.monotonic()
            self._sample_guard()
            if now >= next_state:
                summary = await self._state(client)
                if summary is None or summary['state'] != 'strokeEngine.idle':
                    raise EvidenceError(f"the OSSM left Stroke Engine while playing ({summary and summary['state']})")
                next_state = now + 2.0
            if now >= next_speed:
                # A knob twitch hands speed back to the knob; keep it on BLE.
                await self._command(client, f'set:speed:{SPEED}')
                next_speed = now + 5.0
            await asyncio.sleep(0.5)
        if self.record['speed_seen'] <= 0:
            raise EvidenceError('the OSSM never reported a running speed while playing')
        if (self.record['travel_mm'] or 0) < MIN_TRAVEL_MM:
            raise EvidenceError(f"the guard's encoder saw {self.record['travel_mm'] or 0} mm of travel while "
                                f'playing; at least {MIN_TRAVEL_MM:.0f} mm is required')
        self.budget.enter('stopping', time.monotonic())
