# Extrinsic Sensor Calib (TAS) — Foxglove/Lichtblick panel

A panel that drives the `extrinsic_sensor_calib` tool from inside Foxglove Studio or Lichtblick
(the same `.foxe` works in both). It talks to the calibration node over a `foxglove_bridge`
started with the `parameters`, `parametersSubscribe` and `services` capabilities.

```
npm install
npm run package       # → unibwtas.extrinsic_sensor_calib-<version>.foxe
```

Add the `.foxe` to the viewer (drag it on, or `npm run local-install`) and add the panel via
*Add panel → Extrinsic Sensor Calib (TAS)*. See the repository's main `README.md` for the full
calibration workflow.
