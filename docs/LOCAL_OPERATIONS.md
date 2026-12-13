# Vận hành Warehouse Twin

Mở `~/warehouse_twin` trong VS Code. Quy trình chi tiết nằm trong
[WAREHOUSE_FLOW.md](WAREHOUSE_FLOW.md).

## Khởi động

Dừng bộ điều khiển và web cũ trước, rồi đóng hẳn Isaac nếu đang đổi scene.

Terminal 1:

```bash
bash ~/warehouse_twin/scripts/run_factory_live.sh
```

Đợi `[FACTORY] Ready`, bấm **Play**. Terminal 2:

```bash
bash ~/warehouse_twin/scripts/run_warehouse_cycles.sh
```

Hệ thống có 10 AGV: 01–02 nhập kệ, 03–05 cấp sản xuất, 06–08 chuyển sang
đóng gói, 09–10 đưa hàng ra bãi xuất. Hai xe nâng phục vụ nhập/xuất.
Băng chuyền và tay máy chạy liên tục; giao thông AGV vẫn có nhường đường.

Terminal 3:

```bash
bash ~/warehouse_twin/scripts/run_web.sh --host 0.0.0.0 --port 8081
```

Trên máy hiện tại mở http://127.0.0.1:8081; máy khác dùng địa chỉ IP LAN của
máy chạy web. Xem [WEB_DASHBOARD.md](WEB_DASHBOARD.md) để biết chức năng.

## Cấu trúc thư mục

| Thư mục | Nội dung |
|---|---|
| `scripts/` | Lệnh chạy, build và kiểm thử |
| `src/` | Sinh scene, ROS, điều phối và chuyển động nhà máy |
| `web/` | Backend, giao diện và dữ liệu vận hành SQLite |
| `config/` | Cấu hình, navigation hiện tại và dữ liệu chữ biển hiệu |
| `maps/` | USD môi trường, USD ROS2 và runtime tối ưu được sinh tự động |
| `assets/` | Model và các tài nguyên vật liệu được USD tham chiếu |
| `tools/` | Công cụ kiểm tra, chỉnh đội xe và sinh biển hiệu |
| `tests/` | Kiểm thử quy trình, điều phối, USD và web |
| `docs/` | Hướng dẫn và hình minh họa |
| `apf_ws` | Liên kết đến workspace ROS bên ngoài `~/apf_ws` |

Giữ cả `warehouse_environment_models.usd` và `warehouse_ros2_ridgeback.usd`:
file đầu là đầu vào tạo graph, file sau phục vụ mô phỏng ROS2.
Launcher tự tạo lại `warehouse_factory_runtime.usda` và file props đi kèm.

Giữ liên kết `~/warehouse_assets` nếu model còn tham chiếu đường dẫn này.
Không xóa SQLite/WAL/SHM khi web đang chạy; đó là dữ liệu vận hành.
Các bản sao lưu `.bak`, cache Python và script SLAM 6 xe cũ đã được dọn bỏ.
Chế độ `--finite-flow` và `--legacy-cycles` vẫn được hỗ trợ bởi mã hiện tại.

## Build và kiểm tra

Khi thay bố cục nguồn:

```bash
bash ~/warehouse_twin/scripts/build_warehouse_map.sh
bash ~/warehouse_twin/scripts/build_ros2_graph.sh
```

Kiểm tra:

```bash
bash ~/warehouse_twin/scripts/test_project.sh --unit
bash ~/warehouse_twin/scripts/test_project.sh --usd
```

Xem [SETUP.md](SETUP.md) để cài môi trường và [FACTORY_LIVE.md](FACTORY_LIVE.md)
để hiểu giới hạn mô phỏng. GS-SLAM hiện chưa dùng.
