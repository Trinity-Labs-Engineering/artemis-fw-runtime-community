#!/usr/bin/env bash
set -euo pipefail

sudo i2cset -y -f 1 0x46 0x40 0x80
sleep 0.1
sudo i2cset -y -f 1 0x46 0x40 0xC0
echo "artemis-fw ::: Codec has been hard reset"