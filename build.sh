#!/bin/bash
xhost +
apt install -y nvidia-container-runtime \
               nvidia-container-toolkit \
               nvidia-container-toolkit-base
