#!/usr/bin/env bash
# Builds the example firmware with avr-gcc and the official Arduino AVR core.
# Requirements (Debian/Ubuntu): sudo apt install gcc-avr avr-libc arduino-core-avr
# Output: ../assets/firmware/*.hex  (these are the same .hex files the Arduino IDE
# produces with "Sketch > Export compiled Binary").
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
CORE_ROOT="${ARDUINO_AVR_CORE:-/usr/share/arduino/hardware/arduino/avr}"
OUT="$HERE/../assets/firmware"
BUILD="$HERE/build"
mkdir -p "$OUT" "$BUILD"

COMMON_FLAGS="-Os -g0 -ffunction-sections -fdata-sections -MMD -flto -fno-fat-lto-objects -DARDUINO=10806 -DARDUINO_ARCH_AVR"
CXX_FLAGS="-std=gnu++11 -fpermissive -fno-exceptions -fno-threadsafe-statics -Wno-error=narrowing"

# build <sketch> <mcu> <f_cpu> <variant> <board define> <use wire 0|1>
build() {
  local sketch="$1" mcu="$2" fcpu="$3" variant="$4" board="$5" wire="$6"
  local dir="$BUILD/$sketch"
  rm -rf "$dir"; mkdir -p "$dir"
  local inc="-I$CORE_ROOT/cores/arduino -I$CORE_ROOT/variants/$variant -I$HERE/common"
  local flags="$COMMON_FLAGS -mmcu=$mcu -DF_CPU=$fcpu -D$board $inc"
  local srcs=(wiring.c wiring_digital.c wiring_analog.c wiring_pulse.c wiring_shift.c hooks.c main.cpp abi.cpp new.cpp WMath.cpp Print.cpp WString.cpp Stream.cpp)
  if [ "$mcu" = "atmega328p" ]; then
    srcs+=(HardwareSerial.cpp HardwareSerial0.cpp WInterrupts.c)
  fi
  local objs=()
  for s in "${srcs[@]}"; do
    local o="$dir/${s}.o"
    case "$s" in
      *.c) avr-gcc $flags -std=gnu11 -c "$CORE_ROOT/cores/arduino/$s" -o "$o" ;;
      *.cpp) avr-g++ $flags $CXX_FLAGS -c "$CORE_ROOT/cores/arduino/$s" -o "$o" ;;
    esac
    objs+=("$o")
  done
  if [ "$wire" = "1" ]; then
    local w="$CORE_ROOT/libraries/Wire/src"
    avr-gcc $flags -std=gnu11 -I"$w" -I"$w/utility" -c "$w/utility/twi.c" -o "$dir/twi.o"
    avr-g++ $flags $CXX_FLAGS -I"$w" -I"$w/utility" -c "$w/Wire.cpp" -o "$dir/Wire.o"
    objs+=("$dir/twi.o" "$dir/Wire.o")
    inc="$inc -I$w"
  fi
  avr-g++ $COMMON_FLAGS -mmcu=$mcu -DF_CPU=$fcpu -D$board $inc $CXX_FLAGS -x c++ -c "$HERE/sketches/$sketch/$sketch.ino" -o "$dir/sketch.o"
  objs+=("$dir/sketch.o")
  avr-gcc -Os -flto -fuse-linker-plugin -Wl,--gc-sections -mmcu=$mcu -o "$dir/$sketch.elf" "${objs[@]}" -lm
  avr-objcopy -O ihex -R .eeprom "$dir/$sketch.elf" "$OUT/$sketch.hex"
  avr-size --mcu=$mcu -C "$dir/$sketch.elf" | grep -E "Program|Data" | sed "s/^/  [$sketch] /"
}

build nano_blink      atmega328p 16000000L standard ARDUINO_AVR_NANO 0
build nano_oled_pot   atmega328p 16000000L standard ARDUINO_AVR_NANO 1
build nano_servo_esc  atmega328p 16000000L standard ARDUINO_AVR_NANO 0
build rf_tx           atmega328p 16000000L standard ARDUINO_AVR_NANO 0
build rf_rx           atmega328p 16000000L standard ARDUINO_AVR_NANO 1
build quad_fc         atmega328p 16000000L standard ARDUINO_AVR_NANO 1
build bomb_prop       atmega328p 16000000L standard ARDUINO_AVR_NANO 1
build digispark_oled  attiny85   16500000L gemma    ARDUINO_AVR_DIGISPARK 0
echo "Firmware written to $OUT"
