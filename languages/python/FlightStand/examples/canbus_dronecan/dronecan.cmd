@echo off
rem Short launcher. uv reads the dependency block at the top of dronecan_esc.py.
uv run "%~dp0dronecan_esc.py" %*
