# Workflow Walet Ceklok

1. Camera acquistion
2. EventMaker

3.1 ImageStorer
3.2 Tracker

## Preinstall
``` 
1. Put in ~/.bashrc "export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libgomp.so.1"
2. 
```

NVIDIA side
``` 
cd nvidia_side
pip3 install -r requirements
```

## Run
``` 
gst-launch-1.0 nvarguscamerasrc ! 'video/x-raw(memory:NVMM), format=NV12, width=640, height=480, framerate=60/1' ! nvv4l2h264enc insert-sps-pps=true ! h264parse config-interval=-1 !   rtph264pay pt=96 ! udpsink host=localhost port=51234 &
```

