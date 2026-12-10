# Calabogie Stock Car 43 — Road Course Physics & OpenModelica Telemetry (v1.3)

Assetto Corsa 525 hp Canadian road-course stock car specification, MoTeC telemetry, and OpenModelica Δt = Work / Power correlator calibrated for Calabogie Motorsports Park (Stadium / East Circuit, 1.74 mi, 13 turns).

## Highlights (v1.3)
* **Car Spec:** 525 hp crank (~475 whp) V8, 1,430 kg (incl. driver), 4-speed dogbox (`2.35/1.75/1.30/1.00`, `4.00` final), symmetrical road suspension, low-DF silhouette aero, and 9.5" bias-ply road tires.
* **Benchmark Telemetry:** `1:14.60 s` AI baseline (`137.1 mph` straight peak, `42.8 mph` min hairpin, `73 °C` Lap-1 FL outer tire temp).
* **OpenModelica Correlation:** `185.0 kW` avg wheel power, longitudinal `RMSE = 53.1 kW`, and full Δt = Work / Power loss breakdown (`lap_summary.png`).

## Download
Grab `CalabogieStockCar43_v1.3.zip` from **Releases → v1.3** and extract into `assettocorsa\content\cars\`.