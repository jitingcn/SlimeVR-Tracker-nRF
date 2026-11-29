# Tests

Four layers, all runnable from a checkout without target hardware.

## Host suites — `tests/host`

```sh
make -C tests/host -j check      # add -k to keep going and see every failure
```

56 suites compile production sources against host stubs. Some extract functions
from `src/` into generated fixtures; when a production rename breaks an
extraction anchor, the suite fails loudly — extend the fixture, never weaken
the assertion.

### Environment dependencies

Three suites need external trees and skip nothing — they fail with a pointer
to the missing variable:

| Suite | Needs | Variable |
|---|---|---|
| `battery_precision` | nRF Connect SDK checkout | `NCS_ROOT` |
| `config_invariants` | Zephyr tree (kconfig.py) | `ZEPHYR_BASE` |
| `tcal_backup` | Zephyr tree (crc32_sw.c) | `ZEPHYR_BASE` |

`tracker_events/check_protocol_sync.py` compares the wire header with the
sibling `SlimeVR-Tracker-nRF-Receiver` checkout when that repo (and its copy of
the header) is present.

`vqf_native` wraps the compiler and binaries with `rtk proxy` when `rtk` is on
`PATH`, and falls back to plain execution otherwise.

## Replay harness — `tools/replay`

```sh
make -C tools/replay check    # VQF replay: clean-field hold and drift scenario
```

## Zephyr tests — `tests/zephyr`

Twister-based integration tests. They need a Zephyr/NCS workspace (see
`west.yml`); run from that workspace:

```sh
west twister -p nrf54l15dk/nrf54l15/cpuapp -T tests/zephyr
```
