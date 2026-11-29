#!/bin/sh
# Start the REAL station on this machine, on its own port (8800). Starting it does not move
# the arm: the arm stays disabled until a client enables it. Extra arguments are passed on,
# for example:  ./start_real_station.sh --camera wrist=2     (see: rua camera-devices)
config="${SO101_SETUP_DIRECTORY:-${XDG_CONFIG_HOME:-$HOME/.config}/so101-setup}"
if ! ls /dev/cu.usb* >/dev/null 2>&1; then
  echo "No USB serial device found: plug in the arm's controller board first." >&2
  exit 1
fi
if [ ! -d "$config/arms" ]; then
  echo "No arm setup in $config/arms." >&2
  echo "Copy arms/<USB-serial>/ (setup.toml and calibration.json) from the machine that calibrated the arm." >&2
  exit 1
fi
echo "USB serial devices: $(ls /dev/cu.usb* | tr '\n' ' ')"
echo "Arm setups found:   $(ls "$config/arms" | tr '\n' ' ')"
echo "Starting the real station on http://127.0.0.1:8800 (state: http://127.0.0.1:8800/state)"
# Name the folder explicitly: on macOS the station's own default is under
# ~/Library/Application Support, not ~/.config.
exec uvx --python 3.12 --from hebbian-rua==0.1.8 rua serve \
  --so101-config-directory "$config" \
  --local-only-no-remote-cameras --no-recording \
  --http-address 127.0.0.1:8800 --media-address 127.0.0.1:8801 "$@"
