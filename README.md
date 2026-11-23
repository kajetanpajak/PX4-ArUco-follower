# PX4 ArUco follower

Simulated PX4 multicopter that searches for an ArUco marker, then flies to it and follows it.

## Requirements

- Docker with the compose plugin, usable without sudo
- NVIDIA GPU + [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)

## Starting the container

```bash
./run.sh          # first run builds the image (long: PX4 is compiled)
```

`run.sh` starts the container if needed and opens a shell in it. Run it again in other terminals for
more shells. After changing `compose.yaml` or the Dockerfile, run `docker compose down` first so the
container is recreated. Stop it with `docker compose down`.

## Inside the container

```bash
# Terminal 1: PX4
cd ~/px4/PX4-Autopilot
PX4_SYS_AUTOSTART=4014 PX4_SIM_MODEL=gz_x500_mono_cam_down PX4_GZ_WORLD=aruco \
  PX4_GZ_MODEL_POSE="6,4,0,0,0,0" ./build/px4_sitl_default/bin/px4

```
