"""
Piezosystem Jena NV200/D NET — triggered step mode with automatic
"re-arm at index 0" on every tomoscan start.

Same as ``nv200_trigger_step_range.py`` (loads a position list into each
controller's waveform buffer, drives it with TRG-IN pulses, optional
``--range`` cap), but also subscribes to the tomoscan ``StartScan``
busy PV. On every ``0 → 1`` transition of that PV (i.e., every time
you press the tomoscan Start button), both piezo controllers are
re-armed so their next step is ``positions[0]``. This guarantees the
first camera frame of each scan is acquired at the first buffer
position, regardless of where the previous scan left the cursor.

Requirements:
    pip install nv200 numpy pyepics

Usage:
    1. Stop the EPICS IOC (only one Telnet connection allowed at a time).
    2. Run this script.
    3. Start tomoscans normally — every scan begins at positions[0].
    4. Press Enter to stop and restore manual control, then restart the IOC.

Scan log:
    Every run appends to ``coded_aperture_scans.log`` in the current
    directory, next to the positions files: one ``script_start`` line naming
    the positions files, a ``scan_start`` / ``scan_end`` pair per tomoscan
    scan (``scan_end`` carries the HDF file name, projections requested,
    frames captured and exposure), and a ``script_stop`` line. This is the
    link between each HDF file and the aperture positions it was taken at;
    projection k of a scan is at line k of the positions files.

Notes:
    - Requires a sensor-equipped actuator for closed loop (closed_loop=True).
    - Positions must be within the actuator's closed-loop stroke range.
    - The library's WaveformUnit.POSITION converts µm values to % of range internally.
"""

import argparse
import asyncio
import os
from datetime import datetime

import numpy as np

from epics import PV

from nv200.nv200_device import NV200Device
from nv200.waveform_generator import WaveformGenerator, WaveformUnit
from nv200.shared_types import TransportType, PidLoopMode, TriggerInFunction
from nv200.telnet_protocol import TelnetProtocol


# softGlue delay generator PVs (per-axis piezo trigger delay), appended to
# --fpga-prefix. X piezo TRG IN is on FPGA out2, Y on out3.
# Delay units are 10 MHz clock cycles = 100 ns per unit, i.e.
# 10_000_000 units per second (0.5 s exposure -> 5_000_000).
DEFAULT_FPGA_PREFIX = '32idMZ2:SG:'
GATE_DELAY_X_SUFFIX = 'GateDly-2_DLY'
GATE_DELAY_Y_SUFFIX = 'GateDly-3_DLY'
DELAY_UNITS_PER_SECOND = 10_000_000

# Append-only record linking each tomoscan HDF file to the positions files
# that were loaded while it was collected. Written in the current directory.
SCAN_LOG_NAME = 'coded_aperture_scans.log'


def log_event(path: str, event: str, **fields) -> None:
    """Append one tab-separated line: ISO time, event, then key=value fields.

    The file is opened and closed on every call so each line is on disk
    immediately, even if the script is killed later.
    """
    parts = [datetime.now().isoformat(timespec='seconds'), event]
    parts += [f'{k}={v}' for k, v in fields.items()]
    try:
        with open(path, 'a') as f:
            f.write('\t'.join(parts) + '\n')
    except OSError as e:
        print(f'[log] write to {path} FAILED: {e}', flush=True)


async def _progress(done: int, total: int) -> None:
    if done % 128 == 0 or done == total:
        print(f'    {done}/{total}', flush=True)


async def setup_triggered_step(
    dev: NV200Device,
    positions: list[float] | None = None,
    n: int = 256,
    closed_loop: bool = True,
    random: bool = False,
    label: str = '',
    range_max: float | None = None,
) -> WaveformGenerator:
    """
    Configure the NV200 so each rising edge on TRG IN moves to the next position.

    Parameters
    ----------
    dev : NV200Device
        Connected device instance.
    positions : list of float or None
        Positions in µm (closed-loop physical units). Max 1024 values.
        If None, n evenly spaced positions spanning ``[posmin, effective_posmax]``
        are used, where ``effective_posmax`` = ``range_max`` if provided else
        the actuator's own stroke max.
    n : int
        Number of positions to generate when positions is None.
    closed_loop : bool
        True for closed loop (requires sensor), False for open loop.
    random : bool
        True for uniform random sampling in ``[posmin, effective_posmax]``;
        False for evenly-spaced (``numpy.linspace``).
    label : str
        Optional label for console output.
    range_max : float or None
        Upper limit (µm) for auto-generated positions. Must satisfy
        ``posmin <= range_max <= posmax_device``. If None, the full
        actuator stroke is used.

    Returns
    -------
    WaveformGenerator
        The running waveform generator (call wg.stop() to halt).
    """
    if label:
        print(f'--- {label} ---')

    # Set control mode
    await dev.pid.set_mode(PidLoopMode.CLOSED_LOOP if closed_loop else PidLoopMode.OPEN_LOOP)

    # Read device stroke limits
    posmin, posmax_device = await dev.get_position_range()
    print(f'  Actuator stroke: {posmin} … {posmax_device} µm')

    if range_max is not None:
        if range_max <= posmin:
            raise ValueError(
                f'--range {range_max} must be greater than actuator minimum {posmin}'
            )
        if range_max > posmax_device:
            raise ValueError(
                f'--range {range_max} exceeds actuator maximum {posmax_device}'
            )
        posmax = range_max
        print(f'  Requested position range: {posmin} … {posmax} µm')
    else:
        posmax = posmax_device

    if positions is None:
        if random:
            positions = list(np.random.uniform(posmin, posmax, n))
            print(f'  Auto-generated {n} random positions in [{posmin}, {posmax}] µm.')
        else:
            positions = list(np.linspace(posmin, posmax, n))
            print(f'  Auto-generated {n} evenly-spaced positions in [{posmin}, {posmax}] µm.')

    # Validate against effective range
    out_of_range = [p for p in positions if p < posmin or p > posmax]
    if out_of_range:
        raise ValueError(
            f'{len(out_of_range)} position(s) outside requested range '
            f'[{posmin}, {posmax}]: e.g. {out_of_range[0]}'
        )

    n_pos = len(positions)
    if n_pos > WaveformGenerator.NV200_WAVEFORM_BUFFER_SIZE:
        raise ValueError(
            f'Maximum {WaveformGenerator.NV200_WAVEFORM_BUFFER_SIZE} positions, got {n_pos}'
        )

    # Load positions into the waveform buffer.
    print(f'  Loading {n_pos} positions into buffer...', flush=True)
    wg = WaveformGenerator(dev)
    await wg.set_waveform_buffer(
        buffer=positions,
        unit=WaveformUnit.POSITION,
        on_progress=_progress,
    )

    await wg.configure_waveform_loop(
        start_index=0,
        loop_start_index=0,
        loop_end_index=n_pos - 1,
    )
    await dev.set_trigger_function(TriggerInFunction.WAVEFORM_STEP)
    await wg.start(cycles=0, start_index=0)

    pos = await dev.get_current_position()
    print(f'  Running. {n_pos} positions loaded. Current position: {pos:.3f} µm')
    return wg, positions


async def rearm_at_zero(wgs: list[WaveformGenerator], labels: list[str]) -> None:
    """Re-issue wg.start(cycles=0, start_index=0) on each waveform generator.

    Called on every tomoscan StartScan 0→1 transition so the piezos are
    positioned at ``positions[0]`` when the first camera trigger arrives.
    """
    for wg, label in zip(wgs, labels):
        try:
            await wg.start(cycles=0, start_index=0)
            print(f'  [{label}] re-armed at index 0', flush=True)
        except Exception as e:
            print(f'  [{label}] re-arm FAILED: {type(e).__name__}: {e}', flush=True)


async def disarm(wgs: list[WaveformGenerator], labels: list[str]) -> None:
    """Stop the waveform generator on each controller.

    Called when tomoscan ScanStatus transitions to 'Scan complete', so
    stray trigger pulses arriving between scans don't advance the buffer.
    A subsequent StartScan re-arm re-issues wg.start() cleanly.
    """
    for wg, label in zip(wgs, labels):
        try:
            await wg.stop()
            print(f'  [{label}] disarmed', flush=True)
        except Exception as e:
            print(f'  [{label}] disarm FAILED: {type(e).__name__}: {e}', flush=True)


async def main():
    parser = argparse.ArgumentParser(description='NV200 triggered step mode with tomoscan re-arm')
    parser.add_argument('--random', action='store_true',
                        help='Use random positions instead of evenly-spaced (default: linspace)')
    parser.add_argument('--n', type=int, default=256,
                        help='Number of positions to load (default: 256, max: 1024)')
    parser.add_argument('--range', dest='range_max', type=float, default=None, metavar='MAX_UM',
                        help='Upper limit for generated positions in µm. Positions span '
                             '[actuator_min, MAX_UM]. Must be within the actuator stroke '
                             '(0–100 µm for the current XY flexure). Default: use the '
                             'full actuator stroke.')
    parser.add_argument('--tomoscan-prefix', default='32id:TomoScan:', metavar='PREFIX',
                        help='PV prefix of the tomoscan instance to monitor. The script '
                             'subscribes to <PREFIX>StartScan and re-arms both piezos at '
                             'index 0 on every 0->1 transition. Default: %(default)s')
    parser.add_argument('--fpga-prefix', default=DEFAULT_FPGA_PREFIX, metavar='PREFIX',
                        help='PV prefix of the softGlueZynq board that delays the piezo '
                             f'triggers. The script writes <PREFIX>{GATE_DELAY_X_SUFFIX} (X) '
                             f'and <PREFIX>{GATE_DELAY_Y_SUFFIX} (Y). Default: %(default)s')
    args = parser.parse_args()

    gate_delay_x_name = f'{args.fpga_prefix}{GATE_DELAY_X_SUFFIX}'
    gate_delay_y_name = f'{args.fpga_prefix}{GATE_DELAY_Y_SUFFIX}'

    IP_X = '10.54.102.8'   # piexo3.xray.aps.anl.gov (MAC 00-80-A3-6F-BD-6E)
    IP_Y = '10.54.102.46'  # piexo4.xray.aps.anl.gov (MAC 00-80-A3-6F-BD-64)

    print(f'Connecting to X ({IP_X})...', flush=True)
    dev_x = NV200Device(transport=TelnetProtocol(host=IP_X))
    await dev_x.connect(auto_adjust_comm_params=True)
    print(f'Connecting to Y ({IP_Y})...', flush=True)
    dev_y = NV200Device(transport=TelnetProtocol(host=IP_Y))
    await dev_y.connect(auto_adjust_comm_params=True)

    wg_x = wg_y = None
    start_scan_pv = None
    scan_status_pv = None
    exposure_pv = None
    gate_delay_x_pv = None
    gate_delay_y_pv = None
    num_angles_pv = None
    full_file_name_pv = None
    num_captured_pv = None
    scan_log = None
    try:
        wg_x, pos_x = await setup_triggered_step(
            dev_x, n=args.n, closed_loop=True, random=args.random,
            label='X axis', range_max=args.range_max,
        )
        wg_y, pos_y = await setup_triggered_step(
            dev_y, n=args.n, closed_loop=True, random=args.random,
            label='Y axis', range_max=args.range_max,
        )

        timestamp = datetime.now().strftime('%Y%m%d-%H%M%S')
        fname_x = f'positions_x_{timestamp}.txt'
        fname_y = f'positions_y_{timestamp}.txt'
        np.savetxt(fname_x, pos_x, fmt='%.4f', header='X positions (um)')
        np.savetxt(fname_y, pos_y, fmt='%.4f', header='Y positions (um)')
        print(f'Positions saved to {fname_x} and {fname_y}')

        scan_log = os.path.abspath(SCAN_LOG_NAME)
        n_pos = len(pos_x)
        log_event(scan_log, 'script_start',
                  positions_x=os.path.abspath(fname_x),
                  positions_y=os.path.abspath(fname_y),
                  n=n_pos, random=args.random, range_max=args.range_max,
                  tomoscan_prefix=args.tomoscan_prefix,
                  fpga_prefix=args.fpga_prefix)
        print(f'Logging scans to {scan_log}')

        # PVs read when a scan ends, monitored so the scan-end callback only
        # reads cached values and makes no Channel Access calls of its own.
        num_angles_pv = PV(f'{args.tomoscan_prefix}NumAngles', auto_monitor=True)
        fp_prefix = PV(f'{args.tomoscan_prefix}FilePluginPVPrefix').get(as_string=True, timeout=5.0)
        if fp_prefix:
            full_file_name_pv = PV(f'{fp_prefix}FullFileName_RBV', auto_monitor=True)
            num_captured_pv = PV(f'{fp_prefix}NumCaptured_RBV', auto_monitor=True)
        else:
            print(f'[log] WARNING: could not read {args.tomoscan_prefix}FilePluginPVPrefix; '
                  'scan_end lines will not name the HDF file.', flush=True)

        # Set by a StartScan 0->1 seen during this run. A scan_end is only
        # logged after one, so the initial monitor callback on connect, or a
        # scan already running when the script started, does not produce a
        # scan_end for a scan this run did not arm.
        scan_armed = {'value': False}

        # Subscribe to tomoscan StartScan. pyepics fires the callback in a
        # background thread; marshal work back onto the main asyncio loop
        # via run_coroutine_threadsafe so all wg operations run in the
        # same loop as the connections that own them.
        loop = asyncio.get_running_loop()
        start_pv_name = f'{args.tomoscan_prefix}StartScan'

        def on_start_scan(value=None, **kwargs):
            if int(value) == 1:
                print(f'\n[tomoscan] {start_pv_name} -> 1 : re-arming both piezos at index 0', flush=True)
                asyncio.run_coroutine_threadsafe(
                    rearm_at_zero([wg_x, wg_y], ['X', 'Y']), loop
                )
                scan_armed['value'] = True
                log_event(scan_log, 'scan_start', positions=timestamp)

        start_scan_pv = PV(start_pv_name, callback=on_start_scan, auto_monitor=True)
        # Wait for CA connection so we surface any typo/prefix mistake immediately.
        if not start_scan_pv.wait_for_connection(timeout=5.0):
            raise RuntimeError(
                f'Could not connect to {start_pv_name} within 5s. '
                f'Check --tomoscan-prefix (currently "{args.tomoscan_prefix}") '
                f'and that the tomoscan IOC is running.'
            )
        print(f'Subscribed to {start_pv_name} (current value: {start_scan_pv.get()})')

        # Disarm both piezos when tomoscan reports the scan is done.
        # ScanStatus is a UCHAR waveform record — pyepics gives us the
        # decoded string in char_value. tomoscan's end_scan() sets
        # 'Scan complete' for every scan, aborted or not; 'Scan cleanup
        # failed' is set instead only when end_scan() itself raised.
        scan_status_pv_name = f'{args.tomoscan_prefix}ScanStatus'

        def on_scan_status(char_value=None, **kwargs):
            if char_value in ('Scan complete', 'Scan cleanup failed'):
                print(f'\n[tomoscan] {scan_status_pv_name} -> "{char_value}" : disarming both piezos', flush=True)
                asyncio.run_coroutine_threadsafe(
                    disarm([wg_x, wg_y], ['X', 'Y']), loop
                )
                if not scan_armed['value']:
                    return
                scan_armed['value'] = False
                hdf = full_file_name_pv.get(as_string=True) if full_file_name_pv else 'unknown'
                captured = num_captured_pv.get() if num_captured_pv else 'unknown'
                projections = num_angles_pv.get()
                exposure = exposure_pv.get() if exposure_pv else 'unknown'
                wraps = projections is not None and projections > n_pos
                log_event(scan_log, 'scan_end', status=char_value.replace(' ', '_'),
                          file=hdf, projections=projections, captured=captured,
                          exposure=exposure, positions=timestamp, n=n_pos,
                          wraps=wraps)
                print(f'[log] {hdf} -> positions_[xy]_{timestamp}.txt', flush=True)

        scan_status_pv = PV(scan_status_pv_name, callback=on_scan_status, auto_monitor=True)
        if not scan_status_pv.wait_for_connection(timeout=5.0):
            raise RuntimeError(f'Could not connect to {scan_status_pv_name} within 5s.')
        print(f'Subscribed to {scan_status_pv_name} (current value: "{scan_status_pv.get(as_string=True)}")')

        # Auto-sync softGlue delay to detector exposure time. On every change
        # of <tomoscan_prefix>ExposureTime, both GateDly PVs are set to the
        # equivalent number of 100 ns units. This keeps the piezo step firing
        # during camera readout (i.e., after the exposure window).
        gate_delay_x_pv = PV(gate_delay_x_name)
        gate_delay_y_pv = PV(gate_delay_y_name)
        if not gate_delay_x_pv.wait_for_connection(timeout=5.0):
            raise RuntimeError(f'Could not connect to {gate_delay_x_name} within 5s. '
                               f'Check --fpga-prefix (currently "{args.fpga_prefix}").')
        if not gate_delay_y_pv.wait_for_connection(timeout=5.0):
            raise RuntimeError(f'Could not connect to {gate_delay_y_name} within 5s. '
                               f'Check --fpga-prefix (currently "{args.fpga_prefix}").')

        def update_delays(exposure_seconds: float) -> None:
            delay_units = int(round(exposure_seconds * DELAY_UNITS_PER_SECOND))
            gate_delay_x_pv.put(delay_units)
            gate_delay_y_pv.put(delay_units)
            print(f'[delay] exposure={exposure_seconds:.6f} s '
                  f'-> {gate_delay_x_name} = {gate_delay_y_name} = {delay_units} units',
                  flush=True)

        def on_exposure_change(value=None, **kwargs):
            if value is None:
                return
            try:
                update_delays(float(value))
            except Exception as e:
                print(f'[delay] update FAILED: {type(e).__name__}: {e}', flush=True)

        exposure_pv_name = f'{args.tomoscan_prefix}ExposureTime'
        exposure_pv = PV(exposure_pv_name, callback=on_exposure_change, auto_monitor=True)
        if not exposure_pv.wait_for_connection(timeout=5.0):
            raise RuntimeError(f'Could not connect to {exposure_pv_name} within 5s.')
        # Force an initial sync using the current exposure value (in case the
        # PV was set before this script started).
        current_exposure = exposure_pv.get()
        if current_exposure is not None:
            update_delays(float(current_exposure))
        print(f'Subscribed to {exposure_pv_name} (current value: {current_exposure} s)')

        print('\nRunning. Each rising edge on TRG IN (I/O connector pin 3) steps to the next position.')
        print('Each tomoscan Start (StartScan 0->1) will re-arm both piezos at index 0.')
        print('Each tomoscan ScanStatus -> "Scan complete" will disarm both piezos.')
        print('Each ExposureTime change will update both piezo trigger delays.')
        await loop.run_in_executor(None, lambda: input('Press Enter to stop...\n'))
    finally:
        print('Stopping...')
        if scan_log is not None:
            log_event(scan_log, 'script_stop', positions=timestamp)
        for pv in (start_scan_pv, scan_status_pv, exposure_pv, gate_delay_x_pv, gate_delay_y_pv,
                   num_angles_pv, full_file_name_pv, num_captured_pv):
            if pv is not None:
                try:
                    pv.clear_callbacks()
                    pv.disconnect()
                except Exception:
                    pass
        for wg, dev in [(wg_x, dev_x), (wg_y, dev_y)]:
            if wg is not None:
                try:
                    await wg.stop()
                except Exception:
                    pass
            # Restore normal closed-loop serial-driven control so the next user
            # (Python or the EPICS IOC) inherits a sane state. Without the mode
            # reset and a serial move, the setpoint source stays tied to the
            # waveform buffer and serial `set` commands are silently ignored.
            try:
                await dev.set_trigger_function(TriggerInFunction.DISABLED)
            except Exception:
                pass
            try:
                await dev.pid.set_mode(PidLoopMode.CLOSED_LOOP)
            except Exception:
                pass
            try:
                await dev.move_to_position(0.0)
            except Exception:
                pass
            try:
                await dev.close()
            except Exception:
                pass
        print('Stopped. Manual control restored.')


if __name__ == '__main__':
    asyncio.run(main())
