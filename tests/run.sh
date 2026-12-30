#!/bin/sh
# Builds and runs the PC tests, several at the same time (gcc, python3; about a minute). No hardware needed; all signals are generated here.
cd "$(dirname "$0")" || exit 1
out=$(mktemp -d) || exit 1
names=
run() {      # run NAME COMMAND: in the background, its output is shown at the end
    names="$names $1"; ( sh -c "$2" > "$out/$1.txt" 2>&1 || touch "$out/$1.bad" ) &
}
chip() {     # chip NAME SOURCE [options]: decoders of the other chips
    name=$1 source=$2; shift 2
    run "$name" "gcc -O2 -Wall -Wno-unused-function -Wno-unused-variable $* $source -o $out/$name -lm && $out/$name"
}
run host "gcc -O2 -Wall -Wno-unused-function -I../firmware/main/elrs -I../firmware/main/targets/esp32 host_test.c -o $out/host -lm && $out/host && $out/host frames | python3 frames.py"
chip chips8266 chips_test.c -DCHIP_8266 -I../firmware-esp8266
for t in crsf downlink wifi agc drift doubt weak seek slow fast; do      # wifi: the radio's "Enable Rx WiFi". drift: a crystal that warms up, packets that come early and late.
    chip "${t}8266" "${t}8266_test.c" -I../firmware-esp8266               # doubt: wrong packets with a right checksum. weak: at the edge of the range. seek: how weak a lost link is found again.
done                                                                      # slow: 150 Hz, 100 Hz Full, 50 Hz. fast: 500 Hz, 333 Hz Full
chip trim trim_test.c
chip chipsc3 chips_test.c -DCHIP_C3 -I../firmware-c3/main/targets/esp32c3
chip c3_run c3_run_test.c -finstrument-functions -I../firmware-c3/main/targets/esp32c3      # its receiver loop with a made-up radio
chip classic_filter classic_filter_test.c -I../firmware-classic/main/targets/esp32
chip classic_decoder classic_decoder_test.c -I../firmware-classic/main/elrs -I../firmware-esp8266
for row in 0 1 2 3 4 5; do run "classic_crsf$row" "gcc -O2 -Wall -Wno-unused-function -Wno-unused-variable -I../firmware-classic/main/targets/esp32/crsf classic_crsf_test.c -o $out/crsf$row -lm && $out/crsf$row $row"; done      # the CRSF receiver loop with a made-up radio
# the original receiver of the classic ESP32
C="-I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32"; L=../firmware-classic/main/elrs/elrs_lora.c
chip classic_chips chips_test.c $C $L
run classic_noise "gcc -O2 -w $C classic_link.c $L -o $out/noise -lm && $out/noise"      # noise against the checksum, finding the SFD
weak() { run "classic_weak$1" "gcc -O2 -ffast-math -Wall -Wno-unused-function $C weak_bench.c $L -o $out/weak$1 -lm && $out/weak$1 $2"; }      # weak signals
weak 1 "250 60 new 1 -6.5"; weak 2 "250 60 new 4 -7 329"; weak 3 "500 60 new 2 -4"; weak 4 "250 400 new 6 0"; weak 5 "500 400 new 6 0"
mkdir "$out/driver"; : > "$out/driver/ledc.h"; : > "$out/driver/gpio.h"      # the test brings its own small stand-ins
# serial frames of the classic ESP32: the same as the ESP32-S3's
run classic_ports "gcc -O2 -Wall -Wno-unused-function -DCHIP_S3 -I../firmware/main/elrs -I../firmware/main/targets/esp32 ports_test.c -o $out/s3 -lm &&
gcc -O2 -Wall -Wno-unused-function -I$out $C ports_test.c $L -o $out/ports -lm &&
$out/s3 frames > $out/a && $out/ports frames > $out/b && cmp $out/a $out/b && echo 'ok      classic ESP32, CRSF and SBUS frames equal the ones of the ESP32-S3' && $out/ports"
wait; status=0
for n in $names; do echo "== $n"; cat "$out/$n.txt"; if [ -e "$out/$n.bad" ]; then echo "FAILED: $n"; status=1; fi; done
rm -r "$out"; exit $status
