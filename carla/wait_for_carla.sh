#!/usr/bin/env bash
# Blocks until the CARLA RPC server answers on localhost:2000.
until python3 -c "
import carla, sys
try:
    c = carla.Client('localhost', 2000)
    c.set_timeout(2.0)
    c.get_world()
except Exception:
    sys.exit(1)
" >/dev/null 2>&1; do
  sleep 1
done
