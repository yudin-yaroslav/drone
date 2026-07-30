#!/bin/bash

disable_motors() {
    pinctrl set 12,13,18,19 op dl
}

enable_motors() {
    pinctrl set 12,13 a0
    pinctrl set 18,19 a3
}

trap disable_motors EXIT SIGINT SIGTERM

echo "Watchdog initialized. Monitoring flight_computer..."

state="UNKNOWN"

while true; do
    if pgrep -f "flight_computer" > /dev/null; then
        if [ "$state" != "ENABLED" ]; then
            echo "flight_computer detected -> Restoring PWM modes"
            enable_motors
            state="ENABLED"
        fi
    else
        if [ "$state" != "DISABLED" ]; then
            echo "flight_computer absent -> Safely disabling PWM pins"
            disable_motors
            state="DISABLED"
        fi
    fi

    sleep 0.5
done
