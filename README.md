# Warehouse Twin · KhoTwin

**Warehouse simulation, fleet telemetry and a 3D operations dashboard.**

Built around **Isaac Sim 6.1 · ROS 2 Humble · Python · Three.js · SQLite**.

![KhoTwin dashboard with demo data](docs/diagrams/warehouse_dashboard.png)

*Dashboard screenshot uses demo data, not live operational measurements.*

KhoTwin connects a simulated warehouse to a local dashboard for observing AGVs, production telemetry and inventory transfers. The scene spans **120 × 80 m**, with **10 Ridgeback cargo AGVs**, **40 racks**, **4 conveyors** and **8 Comau N220 arms**.

## Try the dashboard

No Isaac, ROS, GPU, npm or additional Python packages are required for the demo. Use system Python 3.10+ on Ubuntu:

```bash
bash scripts/run_web.sh --demo
```

Open **http://127.0.0.1:8080**. Demo inventory is held in a temporary database and never updates operational stock.

## Capabilities

| Area | Included |
| --- | --- |
| Digital twin | Interactive 3D, 2D map, configured routes, trails, occupancy heatmap and vehicle selection |
| Fleet | Pose, estimated speed, lidar freshness, task phase, load state and completed cycles |
| Inventory | SKU intake, location stock, reservations, minimum stock alerts and CSV export |
| Transfers | Priority queue, trip assignment, pickup/delivery accounting, event history and reconciliation |
| Production | Conveyor/carton motion, eight arm animations, output counters and telemetry charts |
| Reliability | SSE updates, stale data indicators, SQLite persistence and isolated demo mode |

See the detailed [feature inventory](docs/WEB_FEATURES.md).

## Warehouse scene & layout

| Top-down layout (120 × 80 m) | Storage zone & control room (Isaac Sim) |
| --- | --- |
| ![Top-down 120 x 80 m warehouse layout](docs/diagrams/warehouse_topdown_layout.jpg) | ![Isaac Sim storage racks and control room overview](docs/diagrams/isaac_storage_overview.jpg) |
| Two 20-rack storage banks with a 5.5 m center aisle, robot corridor (`y = 32–48 m`), assembly zone, packing zone, and control room. | Overhead Isaac Sim view of the 40 pallet racks, overhead cranes, forklift staging lanes, and control room. |

| Assembly lines (Isaac Sim) | Packing lines (Isaac Sim) |
| --- | --- |
| ![Isaac Sim assembly lines with 8 Comau N220 arms](docs/diagrams/isaac_assembly_lines.jpg) | ![Isaac Sim packing lines with gantry stations](docs/diagrams/isaac_packing_lines.jpg) |
| Two assembly conveyors with 8 Comau N220 robotic arms and operator stations. | Two packing conveyors with overhead gantry stations and outbound pallet staging. |

## Architecture

```mermaid
flowchart LR
    Isaac[Isaac Sim: warehouse and sensors] -->|ROS 2 telemetry| Backend[Python dashboard backend]
    Dispatcher[AGV dispatcher] -->|Task and trip events| Backend
    Dispatcher -->|Goals through existing APF| AGV[AGV motion bridge]
    AGV --> Isaac
    Backend <--> DB[(SQLite)]
    Backend -->|HTTP and SSE| UI[Three.js dashboard]
```

The dashboard subscribes to ROS telemetry and manages declared inventory. The default continuous flow uses ten independent stage workers: AGV 01–02 put away intake, 03–05 supply two assembly lines, 06–08 transfer to two packing lines, and 09–10 stage outbound goods. Scripted forklift F1 brings pallets through the opening west shutter; F0 hands finished goods to the outside truck. The west side extends by 6 m for separate traffic lanes. Local reservations and position-aware replanning let independent trips run together. See the [continuous workflow](docs/WAREHOUSE_FLOW.md) for opening WIP, stage handoffs and test limits.

## Six-stage workflow

Conveyors and arms animate continuously with illustrative cartons by default; these visual counts are separate from AGV delivery counts. Use `--linked-animation` to visualize only tracked lot cartons. Per-robot delivery counters persist across web restarts.

The default run replenishes continuously, with explicit simulated opening stock and a bounded WIP window (36 lots). It keeps simulated material separate from operator-declared SKU inventory. Use `--finite-flow` with `WAREHOUSE_BATCHES=1..52` for the previous finite flow, or `--legacy-cycles` for the original loops.

## Run the simulation

Full simulation requires a separately installed Isaac Sim, ROS 2, downloaded assets and the external APF workspace. Start with the [setup and reproducibility guide](docs/SETUP.md); those dependencies are not included in this repository.

```bash
# Terminal 1: wait for Ready, then press Play
bash scripts/run_factory_live.sh

# Terminal 2
WAREHOUSE_FACTORY=1 bash scripts/run_warehouse_cycles.sh

# Terminal 3
bash scripts/run_web.sh
```

The factory launcher defaults to the `quality` GUI render profile (Isaac's original RealTimePathTracing, 1280 × 720), with all 10 RTX lidars active. Optional `--quality fast` uses RaytracedLighting at 960 × 540; `--quality turbo` reduces it to 640 × 360. `--quality minimal` is an experimental textured diffuse mode that can degrade materials and image quality. Speed in real time depends on the simulation's real-time factor (RTF). See [measuring AGV performance](docs/FACTORY_LIVE.md#đo-tốc-độ-và-kiểm-tra-lidar) to compare commands, actual motion and RTF.

## Project layout

| Path | Purpose |
| --- | --- |
| `src/` | Scene generation, ROS bridges, AGV dispatch and factory runtime |
| `web/` | Local HTTP/SSE backend, accounting model and 3D dashboard |
| `config/` | Asset sources, motion plans and lightweight web geometry |
| `scripts/` | Launch, build and validation commands |
| `tests/` | Offline models, web accounting and separate ROS/GPU checks |
| `tools/` | Geometry export and read-only ROS diagnostics |
| `docs/` | Operating guides, verification notes and diagrams |
| `maps/`, `assets/` | Generated scenes and downloads; excluded from Git |

## Validation and limitations

Lightweight checks cover factory flow and dashboard accounting/HTTP. ROS, USD, physics and GPU checks require the corresponding local dependencies. See the operating guides for the precise scope of historical verification.

- Factory pick/place uses scripted motion rather than contact-based grasping; AGV-mounted UR5 arms are removed; centered cargo decks carry 80 × 64 × 65 cm visual cartons.
- Inventory is declared and updated from dispatcher events; USD carton meshes do not automatically become SKU stock.
- No PLC/ERP integration, barcode scanning, authentication or Internet deployment hardening is implemented.
- Full GUI + APF + dashboard endurance and collision-free fleet operation are not established by offline tests.

## Documentation

- [Setup](docs/SETUP.md) · [Local operations](docs/LOCAL_OPERATIONS.md)
- [Dashboard guide](docs/WEB_DASHBOARD.md) · [Feature list](docs/WEB_FEATURES.md)
- [Six-stage material flow](docs/WAREHOUSE_FLOW.md) · [Factory runtime](docs/FACTORY_LIVE.md) · [AGV cycles](docs/WAREHOUSE_CYCLES.md)
- [Warehouse models](docs/WAREHOUSE_MODELS.md)
- [Contributing](CONTRIBUTING.md) · [Third-party notices](THIRD_PARTY_NOTICES.md)

## License

An original-code license has not yet been selected. See [third-party notices](THIRD_PARTY_NOTICES.md) for bundled libraries and external model attribution.
