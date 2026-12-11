#!/bin/bash

set -o errexit
set -o verbose

sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-prerelease `lsb_release -cs` main" | sudo tee /etc/apt/sources.list.d/gazebo-prerelease.list > /dev/null
