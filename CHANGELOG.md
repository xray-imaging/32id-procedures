# Changelog

All notable changes to `32id-procedures` are recorded here.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/);
versions follow [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## Unreleased

### Changed

- `nv200_trigger_step_tomoscan`: the softGlue board that delays the piezo
  triggers is now selected with `--fpga-prefix` (default `32idMZ2:SG:`)
  instead of the hardcoded `32idMZ1:SG:`. The 32-ID softGlue board
  `32idMZ1` failed and was replaced by `32idMZ2` (`mz-32id02`,
  `10.54.102.27`) on 2026-12-16. The delay lines (`GateDly-2` for X,
  `GateDly-3` for Y) and units (100 ns) are unchanged.

### Added

- `nv200_trigger_step_tomoscan`: appends to `coded_aperture_scans.log`
  in the current directory, next to the positions files. It writes a
  `script_start` line naming the positions files, a `scan_start` /
  `scan_end` pair per tomoscan scan, and a `script_stop` line. The
  `scan_end` line has the HDF file name, projections requested, frames
  captured, exposure and the positions timestamp. Before this, scans
  could only be matched to positions by time, and a scan taken while
  the script was not running looked the same as one taken while it was.
  The piezos are now also disarmed on `Scan cleanup failed`, not only
  on `Scan complete`.

---

## v0.0.1 — `nv200_trigger_step` ported from 2bm-procedures

### Summary

First procedure in the 32-ID repository: `procedures.nv200_trigger_step`.
Loads the per-axis coded-aperture position list into the two Piezosystem
Jena NV200D/NET controllers and arms them so each rising edge on TRG IN
advances the actuator to the next buffered position during a tomography
fly-scan.

The controllers and the `nanoSXY 120 CAP` (T-223-06D) XY flexure stage
are the same hardware previously operated at 2-BM, relocated to 32-ID
and re-addressed on the 32-ID private subnet:

| Axis | Hostname                    | IP             | MAC                   |
|------|-----------------------------|----------------|-----------------------|
| X    | `piexo3.xray.aps.anl.gov`   | `10.54.102.8`  | `00-80-A3-6F-BD-6E`   |
| Y    | `piexo4.xray.aps.anl.gov`   | `10.54.102.46` | `00-80-A3-6F-BD-64`   |

Axis identity is fixed by controller MAC address (unchanged by the
move), not by IP.

### What this procedure does

Connects to both NV200D controllers in parallel (`asyncio`), generates a
per-axis position list (default 256, max 1024 positions), loads it into
each controller's arbitrary-waveform-generator buffer via the vendor's
Telnet interface, sets `TriggerInFunction = WAVEFORM_STEP`, and starts
the waveform generator in trigger-driven mode. Each rising TTL edge on
the TRG IN connector (pin 3 of the I/O D-Sub, 0/3.3–5 V) then advances
to the next position. On exit it stops the generator, sets
`TriggerInFunction = DISABLED`, and closes the Telnet connections.

Positions are saved to `positions_x.txt` / `positions_y.txt` in the
current working directory as a per-run provenance record.

### Port from 2bm-procedures

Ported unchanged from
[`2bm-procedures`](https://github.com/xray-imaging/2bm-procedures)
except for the two controller IPs (2-BM used `10.54.113.126` /
`10.54.113.125`; 32-ID uses `10.54.102.8` / `10.54.102.46`).

### CLI surface

```
python -m procedures.nv200_trigger_step [OPTIONS]

  --n N        Number of positions to load (default: 256, max: 1024)
  --random     Uniformly-sampled positions for compressive-sensing
               dithered sampling (default: evenly-spaced linspace)
```

### Requirements

```
pip install nv200 numpy
```

### Operational notes

- Each controller accepts **one Telnet connection at a time**, so the
  `JenaNV200D` EPICS IOC must be stopped before running and restarted
  afterwards.
- The waveform buffer lives in controller RAM and is lost on power
  cycle unless persisted to EEPROM.

### Open follow-ups

- Confirm the FPGA-output-to-NV200D-TRG-IN channel mapping at 32-ID.
- Register the procedure in cora's 32-ID deployment procedures.
