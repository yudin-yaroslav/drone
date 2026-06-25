#!/bin/bash

echo "Service initialized. Entering monitor loop..."

while true; do
	if ! pgrep -f "flight_computer" > /dev/null; then
		echo "Setting OE HIGH (Motors Disabled)..."
		pinctrl set 12 op dh
	else
		echo "Setting OE LOW (Motors Enabled)..."
		pinctrl set 12 op dl
	fi

	sleep 0.5
done
