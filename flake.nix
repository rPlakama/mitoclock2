{
  description = "Arduino Uno (arduino-cli) development environment for mitoclock2";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
  };

  outputs =
    { self, nixpkgs }:
    let
      supportedSystems = [
        "x86_64-linux"
        "aarch64-linux"
        "x86_64-darwin"
        "aarch64-darwin"
      ];
      forAllSystems = nixpkgs.lib.genAttrs supportedSystems;
    in
    {
      devShells = forAllSystems (
        system:
        let
          pkgs = nixpkgs.legacyPackages.${system};

          # Helper script to detect connected Arduino Uno USB/serial devices
          # (/dev/ttyACM*, /dev/ttyUSB*, /dev/usb*) and ensure read/write permissions.
          arduino-chmod = pkgs.writeShellScriptBin "arduino-chmod" ''
            set -euo pipefail
            shopt -s nullglob

            is_arduino_uno_sysfs() {
              local dev="$1"
              local name
              name="$(basename "$dev")"

              local sys_path=""
              if [ -e "/sys/class/tty/$name/device" ]; then
                sys_path="$(readlink -f "/sys/class/tty/$name/device")"
              elif [ -e "/sys/class/usbmisc/$name/device" ]; then
                sys_path="$(readlink -f "/sys/class/usbmisc/$name/device")"
              fi

              [ -n "$sys_path" ] || return 1

              # Walk up sysfs to locate USB device attributes (idVendor, product, manufacturer)
              local dir="$sys_path"
              while [ "$dir" != "/" ] && [ "$dir" != "/sys" ]; do
                if [ -f "$dir/idVendor" ]; then
                  local vid product manufacturer
                  vid="$(tr '[:upper:]' '[:lower:]' < "$dir/idVendor" 2>/dev/null || true)"
                  product="$(tr '[:upper:]' '[:lower:]' < "$dir/product" 2>/dev/null || true)"
                  manufacturer="$(tr '[:upper:]' '[:lower:]' < "$dir/manufacturer" 2>/dev/null || true)"

                  # Match Arduino Uno USB vendor IDs:
                  # 2341 = Arduino SA (Uno R3 / R4)
                  # 2a03 = Arduino.org (Uno)
                  # 1a86 = QinHeng CH340/CH341 (Uno clones)
                  # 0403 = FTDI (Uno clones)
                  # 10c4 = Silicon Labs CP210x (Uno clones)
                  case "$vid" in
                    2341|2a03|1a86|0403|10c4)
                      return 0
                      ;;
                  esac

                  case "$product $manufacturer" in
                    *arduino*|*uno*)
                      return 0
                      ;;
                  esac
                  return 1
                fi
                dir="$(dirname "$dir")"
              done
              return 1
            }

            chmod_device() {
              local dev="$1"
              if [ -r "$dev" ] && [ -w "$dev" ]; then
                echo "[arduino-uno] Ready (rw): $dev"
                return 0
              fi

              echo "[arduino-uno] Setting rw permissions (chmod 666) on $dev..."
              if chmod 666 "$dev" 2>/dev/null; then
                echo "[arduino-uno] Updated permissions on $dev"
              elif [ -t 0 ]; then
                sudo chmod 666 "$dev"
              elif sudo -n chmod 666 "$dev" 2>/dev/null; then
                echo "[arduino-uno] Updated permissions on $dev via sudo"
              else
                echo "[arduino-uno] Warning: could not chmod $dev without interactive sudo. Run: sudo chmod 666 $dev" >&2
              fi
            }

            found_devices=()

            # Check /dev/usb* as well as standard Arduino Uno serial nodes (/dev/ttyACM*, /dev/ttyUSB*)
            for dev in /dev/ttyACM* /dev/ttyUSB* /dev/usb*; do
              [ -c "$dev" ] || continue
              real_dev="$(readlink -f "$dev")"

              if is_arduino_uno_sysfs "$real_dev"; then
                found_devices+=("$real_dev")
              elif [[ "$dev" == /dev/usb* ]]; then
                # Handle custom /dev/usb* udev symlinks or nodes pointing to the Arduino Uno
                found_devices+=("$real_dev")
              fi
            done

            # Also check /dev/serial/by-id/* for explicit Arduino identifiers
            for link in /dev/serial/by-id/*Arduino* /dev/serial/by-id/*arduino* /dev/serial/by-id/*2341* /dev/serial/by-id/*2a03*; do
              [ -e "$link" ] || continue
              real_dev="$(readlink -f "$link")"
              [ -c "$real_dev" ] || continue
              found_devices+=("$real_dev")
            done

            # Deduplicate detected devices
            declare -A seen=()
            unique_devices=()
            for dev in "''${found_devices[@]}"; do
              if [ -z "''${seen[$dev]+x}" ]; then
                seen["$dev"]=1
                unique_devices+=("$dev")
              fi
            done

            if [ "''${#unique_devices[@]}" -eq 0 ]; then
              echo "[arduino-uno] No Arduino Uno USB device detected on /dev/ttyACM*, /dev/ttyUSB*, or /dev/usb*."
              echo "[arduino-uno] Plug in your Arduino Uno and run 'arduino-chmod' to fix permissions."
              exit 0
            fi

            for dev in "''${unique_devices[@]}"; do
              chmod_device "$dev"
            done
          '';
        in
        {
          default = pkgs.mkShell {
            name = "arduino-uno-dev";

            packages =
              with pkgs;
              [
                arduino-cli
                gnumake
                picocom
              ]
              ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [
                usbutils
                arduino-chmod
              ];

            ARDUINO_FQBN = "arduino:avr:uno";

            shellHook = ''
              export ARDUINO_FQBN="arduino:avr:uno"

              if [ "$(uname -s)" = "Linux" ]; then
                arduino-chmod

                # Export first detected Arduino Uno serial port for convenience
                for _dev in /dev/ttyACM* /dev/ttyUSB* /dev/usb*; do
                  if [ -c "$_dev" ] && [ -r "$_dev" ] && [ -w "$_dev" ]; then
                    export ARDUINO_PORT="$_dev"
                    break
                  fi
                done
                unset _dev
              fi

              if ! arduino-cli core list 2>/dev/null | grep -q "^arduino:avr"; then
                echo "[arduino-uno] Core 'arduino:avr' is not installed yet."
                echo "[arduino-uno] Run: make setup  (or: arduino-cli core update-index && arduino-cli core install arduino:avr)"
              fi

              echo "[arduino-uno] Environment ready (FQBN=$ARDUINO_FQBN''${ARDUINO_PORT:+, PORT=$ARDUINO_PORT})"
              echo "[arduino-uno] Commands: make setup | make compile | make upload | make monitor | arduino-chmod"
            '';
          };
        }
      );
    };
}
