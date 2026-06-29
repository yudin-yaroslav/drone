#!/bin/bash

gst-launch-1.0 \
	libcamerasrc src::stream-role=view-finder ! \
	video/x-raw,format=NV12,width=1280,height=720,framerate=30/1 ! \
	queue ! \
	videoconvert ! \
	queue ! \
	x264enc tune=zerolatency speed-preset=ultrafast bitrate=4000 key-int-max=30 ! \
	queue ! \
	rtph264pay config-interval=1 pt=96 ! \
	queue ! \
	udpsink host=192.168.4.7 port=5000 sync=false async=false
