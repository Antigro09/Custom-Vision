#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
./manage.sh pull
open ../../data/orangepi
