#!/bin/bash
xacro car.sdf.xacro -o car.sdf
set -e
gz sim car.sdf
