# TinyOS WSN Collaborative Storage

A TinyOS-based wireless sensor network application with a Python host shell and lightweight collaborative storage.

## Repository Structure

```text
.
├── BaseStation/
├── SensorNode/
├── tinyos_wsn_shell.py
└── README.md
```

## System Overview

```text
PC Host Shell
      │
      │ Serial Communication
      ▼
 BaseStation
      │
      │ Wireless Communication
      ▼
 SensorNodes
```

The BaseStation forwards packets between the PC and SensorNodes.
SensorNodes process commands and forward evicted events to another alive node when local storage is full.

## Requirements

* TinyOS
* TelosB-compatible motes
* Python 3
* `pyserial`

```bash
pip install pyserial
```

## Build and Install

```bash
cd BaseStation
make telosb

cd ../SensorNode
make telosb
```

Install firmware:

```bash
make telosb install,<NODE_ID> bsl,<DEVICE>
```

Example:

```bash
make telosb install,1 bsl,/dev/ttyUSB0
```

## Run the Host Shell

Windows:

```bash
python tinyos_wsn_shell.py COM3
```

Linux:

```bash
python3 tinyos_wsn_shell.py /dev/ttyUSB0
```

## Configuration Notes

The following values are hardcoded in `tinyos_wsn_shell.py`.

```python
KNOWN_NODES = [1, 2, 3, 4]
BASE_STATION_ADDR = 0
AM_BROADCAST_ADDR = 0xFFFF
```

Update them to match your testbed configuration before running the shell.

Also make sure that each SensorNode uses the same value for its AM address and logical Node ID.

