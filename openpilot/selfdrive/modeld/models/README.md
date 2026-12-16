## Neural networks in openpilot
To view the architecture of the ONNX networks, you can use [netron](https://netron.app/)

This branch backports openpilot 1.0's Scarab driving model (`driving_supercombo.onnx`, v16). It is not compiled by the boot build: after boot, with the car off, `scarab_buildd` (`openpilot/starpilot/models/scarab_build.py`) compiles it against `legacy9d` into `scarab_driving_tinygrad.pkl` at most twice per software version. Cheddar (`cheddar_driving_tinygrad.pkl`) remains bundled as the prebuilt model and fallback.
