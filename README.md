# libfprint-2-tod-surface-fpc

Open-source Linux **`libfprint-2-tod1`** driver for the **Microsoft Surface Type Cover with Fingerprint ID** (Fingerprint Cards AB `FPC TSD TX` USB sensor).

Tested and working on **Microsoft Surface Pro 7** running **Linux Mint 22.3** (Ubuntu 24.04 Noble base) with `fprintd` and PAM (`sudo`, lock screen, desktop login).

## Supported Hardware

| USB ID | Device | Sensor Interface |
| :--- | :--- | :--- |
| `045e:09c2` | Microsoft Surface Pro Type Cover with Fingerprint ID | Interface 1 (`FPC TSD TX`) — **Tested (FPC1021, 160×160)** |
| `045e:09c3` | Microsoft Surface Type Cover with Fingerprint ID (variant) | Interface 1 (`FPC TSD TX`) |
| `045e:07e4` | Microsoft Surface Pro 4 Type Cover with Fingerprint ID | Interface 1 (`FPC TSD TX`) |
| `045e:07e5` | Microsoft Surface Pro 4 Type Cover with Fingerprint ID (variant) | Interface 1 (`FPC TSD TX`) |

Sensor models detected dynamically via the `0x0001` identify command:

* `0x021x` — **FPC1021** (`160×160`, 508 DPI)
* `0x020x` — **FPC1020** (`192×192`, 508 DPI)
* `0x1500` — **FPC1150** (`80×208`)
* `0x1400` — **FPC1140** (`56×192`)
* `0x01x1` — **FPC1022** (`112×88`)

> **Note:** This driver only claims USB **Interface 1** (`Vendor Specific`, `FPC TSD TX`). **Interface 0** (`usbhid` keyboard & trackpad) is left untouched.

---

## Requirements

* A Linux distribution shipping `libfprint-2-tod1` (e.g., **Ubuntu 22.04 / 24.04**, **Linux Mint 21 / 22**, Pop!\_OS, or `libfprint-tod` on Arch/Fedora)
* Build tools and `libfprint-2-tod-dev`

On Ubuntu / Linux Mint / Debian-based systems:

```bash
sudo apt update
sudo apt install build-essential pkg-config libfprint-2-tod-dev fprintd libpam-fprintd
```

---

## Build & Install

```bash
make
sudo make install
```

`sudo make install` will:
1. Install `libfprint-2-tod-surface-fpc.so` into the `libfprint-2-tod1` plugin directory (auto-detected via `pkg-config`).
2. Install `60-surface-fingerprint.rules` into `/etc/udev/rules.d/` (keeps `power/control=on` so the sensor interface does not autosuspend aggressively during capture).
3. Reload `udev` rules and restart `fprintd.service`.

### Uninstall

```bash
sudo make uninstall
```

---

## Enroll, Verify & Enable System Authentication

1. **Enroll a finger** (12 taps — center your finger on the sensor and slightly vary angle/position between taps):
   ```bash
   fprintd-enroll
   ```
   To enroll additional fingers:
   ```bash
   fprintd-enroll -f left-index-finger
   ```

2. **Test verification** (try both the enrolled finger and a non-enrolled finger to confirm no false matches):
   ```bash
   fprintd-verify
   ```

3. **Enable fingerprint login / `sudo` / lock screen (PAM):**
   ```bash
   sudo pam-auth-update
   ```
   Check **Fingerprint authentication** and confirm.
   When the Type Cover is detached (tablet mode), `fprintd` reports no device and PAM falls back immediately to password authentication.

---

## Protocol Overview

The Surface Type Cover MCU manages the FPC capacitive sensor internally and exposes a clean, unencrypted raw-image protocol over **USB Interface 1** (`Bulk OUT 0x04`, `Bulk IN 0x83`, 64-byte packets):

| Command (LE16 on EP `0x04`) | Response (on EP `0x83`) | Purpose |
| :--- | :--- | :--- |
| `01 00` (`0x0001`) | 6 bytes (`01 10 <status:u16> <hw_id:u16>`) | Identify FPC sensor silicon |
| `05 00` (`0x0005`) | 4 bytes (`05 10 <status:u16>`) | Query sensor status |
| `07 00` (`0x0007`) | Packet 0: 64B (`07 10 <err:u16> <size:u16>` + 58 px)<br>Packets 1..N: ≤64B (`<hdr:u16>` + ≤62 px) | Wait for finger touch and stream raw 8-bit grayscale image (508 DPI) |
| `08 00` (`0x0008`) | 4 bytes (`08 10 00 00`) | Cancel / reset active capture |

For FPC1020/FPC1021 sensors, the driver also applies 8-column edge-stripe compensation, local adaptive contrast normalization, and a 7 px feathered 16 px white border before handing the native 508 DPI (`20.0 ppmm`) image to `libfprint`'s NBIS matcher (`bz3_threshold = 15`, 12 enroll stages) so `mindtct` retains real minutiae near the sensor edges without introducing rectangular border artifacts.

### Standalone Diagnostic Tool

A zero-dependency Python test script using `libusb-1.0.so.0` via `ctypes` is included in [`tools/probe.py`](tools/probe.py):

```bash
# Identify the sensor (no touch required)
sudo python3 tools/probe.py

# Capture a single raw 160x160 grayscale PGM image
sudo python3 tools/probe.py --capture test.pgm
```

*(Stop `fprintd` first if it is currently claiming Interface 1.)*

---

## Troubleshooting

* **`fprintd-enroll` says "No devices available":**
  * Check `lsusb -d 045e:09c2` (or your Type Cover PID).
  * Check `journalctl -u fprintd -n 50 --no-pager` to verify `libfprint-2-tod-surface-fpc.so` was loaded.
  * Make sure `libfprint-2-tod1` is installed (`dpkg -l libfprint-2-tod1`).
* **Frequent `enroll-finger-not-centered`:**
  * The FPC1021 sensor area is 8 mm × 8 mm; press the pad of your finger squarely over the sensor rather than the fingertip edge.
* **Tuning matching strictness:**
  * Adjust `img_class->bz3_threshold` in [`surface_fpc.c`](surface_fpc.c) (default `15`; increase for stricter matching, decrease if genuine scans are occasionally rejected), then run `make && sudo make install`.

---

## License

This project is licensed under the **GNU Lesser General Public License v2.1 or later (`LGPL-2.1-or-later`)** — see [`LICENSE`](LICENSE) for details.
