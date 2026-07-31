# Uploading to the Uno from WSL2 (usbipd)

WSL2 can't see USB serial devices natively. `usbipd-win` shares the Uno from
the Windows host into WSL2 so PlatformIO can flash it.

## One-time setup

On Windows (PowerShell as Administrator):

```powershell
winget install usbipd
```

Reopen PowerShell after install so `usbipd` is on PATH.

In WSL2:

```bash
sudo apt update && sudo apt install python3 python3-venv python3-pip
sudo usermod -aG dialout $USER   # then restart WSL for this to take effect
```

## Per-session (repeat after every replug)

On Windows (Admin PowerShell):

```powershell
usbipd list                      # find the Uno's BUSID (e.g. 2-4)
usbipd bind --busid 5-1          # one-time per device, persists across reboots
usbipd attach --wsl --busid 5-1  # repeat each time you replug
```

In WSL2, confirm the device appeared:

```bash
ls /dev/ttyUSB* /dev/ttyACM*     # CH340 clone -> ttyUSB0, genuine Uno -> ttyACM0
```

Point PlatformIO at that port (`upload_port` / `monitor_port` in
`platformio.ini`) and flash.

## Notes

- Bind is one-time; attach is per-replug.
- The WSL2 kernel ships the `ch341` driver, so CH340 clones normally enumerate
  as `/dev/ttyUSB0`. If the device attaches (visible in `dmesg`) but no node
  appears, the kernel lacks the module and needs rebuilding.
- `dialout` group membership lets PlatformIO open the port without sudo.