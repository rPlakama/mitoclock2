FQBN ?= arduino:avr:uno
PORT ?= $(or $(ARDUINO_PORT),$(firstword $(wildcard /dev/ttyACM* /dev/ttyUSB* /dev/usb*)))
BAUD ?= 9600
BUILD_DIR ?= build

.PHONY: setup boards chmod compile upload monitor clean

setup:
	arduino-cli core update-index
	arduino-cli core install arduino:avr

boards:
	arduino-cli board list

chmod:
	arduino-chmod

compile:
	arduino-cli compile --fqbn $(FQBN) --output-dir $(BUILD_DIR) .

upload: compile
	@if [ -z "$(PORT)" ]; then \
		echo "Error: No Arduino Uno port detected. Specify PORT=/dev/ttyACM0 (or plug in board and run 'make chmod')." >&2; \
		exit 1; \
	fi
	arduino-cli upload --fqbn $(FQBN) -p $(PORT) --input-dir $(BUILD_DIR) .

monitor:
	@if [ -z "$(PORT)" ]; then \
		echo "Error: No Arduino Uno port detected. Specify PORT=/dev/ttyACM0." >&2; \
		exit 1; \
	fi
	arduino-cli monitor -p $(PORT) -c baudrate=$(BAUD)

clean:
	rm -rf $(BUILD_DIR)
