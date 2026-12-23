#!/bin/sh
set -eu

LED_DIR=/sys/class/leds
POWER_DIR=/sys/class/power_supply
mode=${1:-auto}

set_color()
{
    red_percent=$1
    green_percent=$2
    blue_percent=$3

    for color in red green blue; do
        case $color in
            red) percent=$red_percent ;;
            green) percent=$green_percent ;;
            blue) percent=$blue_percent ;;
        esac

        for side in "" "-right"; do
            led="$LED_DIR/$color$side"
            [ -d "$led" ] || continue
            [ ! -w "$led/trigger" ] || printf '%s\n' none > "$led/trigger"
            max=$(cat "$led/max_brightness")
            value=$((max * percent / 100))
            printf '%s\n' "$value" > "$led/brightness"
        done
    done
}

if [ "$mode" = auto ]; then
    mode=off
    online=0

    for supply in "$POWER_DIR"/*; do
        [ -r "$supply/online" ] || continue
        [ "$(cat "$supply/online")" = 1 ] && online=1
    done

    if [ "$online" = 1 ] && [ -r "$POWER_DIR/battery/capacity" ]; then
        status=$(cat "$POWER_DIR/battery/status")
        capacity=$(cat "$POWER_DIR/battery/capacity")
        if [ "$status" = Full ] || [ "$capacity" -ge 100 ]; then
            mode=green
        else
            mode=orange
        fi
    fi
fi

case $mode in
    orange) set_color 100 45 0 ;;
    green) set_color 0 100 0 ;;
    off) set_color 0 0 0 ;;
    *)
        printf '用法: %s [auto|orange|green|off]\n' "$0" >&2
        exit 2
        ;;
esac
