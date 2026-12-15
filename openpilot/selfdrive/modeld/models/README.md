## Neural networks in openpilot
To view the architecture of the ONNX networks, you can use [netron](https://netron.app/)

This branch backports openpilot 1.0's on-device Scarab driving model (`driving_supercombo.onnx`, v16), compiled against `legacy9d` into `scarab_driving_tinygrad.pkl` during device builds. Cheddar (`cheddar_driving_tinygrad.pkl`) remains bundled as the prebuilt fallback.
