# Nhà máy hoạt động trong Isaac

> **AGV chở hàng hiện tại:** đã bỏ tay UR5 khỏi 10 AGV, gồm cả link/khớp vật lý. Khay rộng 86 × 70 cm, thùng khoảng 80 × 64 × 65 cm đặt giữa xe. Web 3D dùng cùng kích thước thùng. Các mô tả tay gập phía dưới ghi lại cấu hình trước đây; 8 tay Comau tại dây chuyền vẫn hoạt động.

> **Quy trình mặc định mới:** xem [WAREHOUSE_FLOW.md](WAREHOUSE_FLOW.md). Nhà máy mặc định chạy liên tục, AGV chia vai trò, F1 nhập/F0 xuất và dùng hai chuyền mỗi khu; các mô tả hai nhóm 1–3/4–6 và đơn ghép chuyến dưới đây thuộc chế độ `--legacy-cycles`. GS-SLAM chưa dùng.

Chế độ mô phỏng theo kịch bản: thùng chạy trên 4 tuyến băng chuyền, 8 tay Comau
N220-27 gắp/nhấc/đặt bằng đầu hút bổ sung, AGV hiện hàng sau khi nhận và ẩn hàng
sau khi giao. AGV chia vai trò nhập kệ, cấp liệu, chuyển công đoạn và tập kết; mặc định chạy liên tục.
AGV đã bỏ tay UR5 để chừa toàn bộ mặt khay chở hàng.
APF trong `~/apf_ws/src` không sửa.

> Launcher hiện mặc định cho băng chuyền có hàng và tay máy chạy minh họa liên tục khi Play, độc lập với trạng thái chờ AGV. Web đếm chuyến giao AGV riêng; dùng `--linked-animation` để khôi phục animation bám theo lô. Xem [quy trình và bộ đếm](WAREHOUSE_FLOW.md).

## Chạy

1. Ctrl+C terminal đang chạy chu trình AGV. Đóng cửa sổ Isaac cũ để chỉ có một
   mô phỏng phát topic. Không cần xóa hoặc sinh lại USD nguồn.
2. Trong terminal mới, chạy:

```bash
bash ~/warehouse_twin/scripts/run_factory_live.sh
```

Script tạo hai file runtime dùng chung model trong `maps/`, rồi mở
`warehouse_factory_runtime.usda` (tham chiếu `warehouse_ros2_ridgeback.usd`), nạp chuyển động rồi in
`[FACTORY] Ready: 4 conveyors, 8 Comau pick/place workcells, 10 AGV load displays`.
Bản launcher chọn camera `/Warehouse/Camera` nhìn toàn kho trong session tạm.
Các dòng `[FACTORY LOAD]` báo đã mở USD, chọn camera, chờ tài nguyên và nạp
animation/ROS. Chờ tài nguyên nền tối đa 30 giây kể từ khi bắt đầu vòng chờ;
nếu texture vẫn đang tải, launcher tiếp tục nạp runtime trên USD đã mở.
Giới hạn này không tính thời gian khởi động Isaac hoặc thời gian xử lý một frame.
Bấm **Play**. Trước khi có bộ điều phối, dây chuyền chạy xem trước (`mode=preview`).

Launcher mặc định dùng profile `quality`: RealTimePathTracing và cấu hình hiển
thị gốc của Isaac, 1280 × 720. Giữ giao diện 3D và 10 LiDAR RTX. Chế độ
`--quality minimal` (Textured Diffuse, 640 × 360) chỉ là tùy chọn thử nghiệm:
đã phát đủ 10 stream scan/pose nhưng người dùng báo hình ảnh bị vỡ, nên không
dùng làm mặc định. Chế độ này không cải thiện RTF rõ rệt trong lần đo.
Phiên thử RaytracedLighting từng gặp `Out of resource descriptors`.
Không thay timestep vật lý, tuyến hoặc thuật toán APF khi đổi profile.
Chạy chất lượng gốc: `bash scripts/run_factory_live.sh --quality quality`.
Các lựa chọn RaytracedLighting: `--quality turbo` (640 × 360) hoặc `--quality fast`
(960 × 540). Launcher áp dụng lại profile sau khi mở USD, để cấu hình cảnh
không thay thế cấu hình render đã chọn.
Cần đóng phiên Isaac cũ và chạy lại launcher để áp dụng. Mức cải thiện RTF
phải đo trên phiên thực tế, không suy ra trực tiếp từ độ phân giải.

### Đo tốc độ và kiểm tra LiDAR

```bash
source /opt/ros/humble/setup.bash
python3 ~/warehouse_twin/tools/measure_agv_performance.py --seconds 20
```

Công cụ chỉ đọc topic của cả 10 xe: RTF, lệnh APF, lệnh bridge, tỷ lệ mở
khóa chạy, khoảng cách LiDAR nhỏ nhất và tốc độ suy ra từ pose theo thời gian
mô phỏng. `actual_wall_mps_estimate` ước lượng tốc độ nhìn thấy theo thời gian
thực; trung bình có tính cả lúc xe dừng/chờ/quay trong khoảng đo.

Bản sửa LiDAR cập nhật translate op trực tiếp trên stack có quaternion:
`XformCommonAPI.SetTranslate` trước đây không đặt được vị trí trên asset này,
khiến cảm biến ở gốc thân sát nền và thường xuyên nhận điểm gần 0,4 m.
Scanner hiện ở góc trước-phải, nằm hoàn toàn trong hình chiếu thân xe, trên mặt
thân 0,04 m và dưới khay hàng; TF được cập nhật cùng vị trí. Bản sửa đầu tiên
từng đặt scanner nhô trước xe 0,20 m; bố trí đó đã được thay bằng bố trí gọn này.
Launcher áp dụng trong runtime overlay,
không ghi đè USD nguồn, không bỏ các điểm vật cản bằng bộ lọc khoảng cách.
Sinh lại graph ROS cũng dùng chung hàm đặt LiDAR. Khởi động lại launcher và
chu trình AGV để áp dụng cho phiên cũ.

Kết quả đo trực tiếp ngày 2026-11-03: trước sửa, xe 1 trung bình 0,129 m/s,
xe 6 là 0,229 m/s; min scan của cả 10 xe khoảng 0,4 m. Sau sửa, một cửa sổ
20 giây khi xe 1 chạy thẳng cho 0,994 m/s theo pose, lệnh APF trung bình
1,000 m/s, lệnh bridge 0,968 m/s. RTF vẫn 0,258, tương ứng khoảng 0,256 m/s
theo thời gian thực. Đây là hai khoảng đo trong quy trình, không phải benchmark
cùng đoạn đường; kết quả không áp dụng cho đoạn quay, dừng trạm hoặc chờ đường.
Vẫn còn giới hạn hiệu năng toàn cảnh; bản sửa không đưa RTF lên 1,0.

### Bố trí mặt AGV

`src/agv_deck.py` dùng chung cho builder và runtime overlay:

- Bỏ toàn bộ link và khớp UR5 khỏi cả hiển thị lẫn PhysX; giữ ba khớp điều
  khiển di chuyển X/Y/yaw và graph ROS2.
- Khay giữa xe rộng 86 × 70 cm, mặt khay cao 0,395 m theo `base_link`.
- Thùng tham chiếu được chuẩn hóa kích thước khoảng 80 × 64 × 65 cm;
  đáy tại `(0, 0, 0.40)`, cách mặt khay 5 mm, hiện/ẩn theo nhận/giao.
- LiDAR ở khoảng `(0.351, -0.302, 0.341)`, nằm dưới mặt khay và thùng.
  Không lọc bỏ vật cản gần. Kích thước thân xe và tuyến đường không đổi.
- Web 3D bỏ tay trên AGV, tăng thùng cùng kích thước và đặt giữa khay.
  Tám tay Comau ở khu sản xuất vẫn hoạt động.
- Hàng và khay chỉ minh họa tải; chưa bổ sung khối lượng hay gắp bằng tiếp xúc.
  Runtime không ghi đè bản đồ USD nguồn.

Kiểm tra USD 10 xe bằng `tests/test_lidar_mount.py`: khớp tay không còn hoạt
động, còn ba khớp lái, thùng nằm trong khay và phía trên mặt quét.
Kiểm tra riêng một xe bằng PhysX/RTX trên ROS domain 171:

```bash
bash scripts/test_project.sh --agv-deck
```

Đóng bộ điều phối cũ trước, đóng hẳn Isaac, mở lại launcher rồi Play và chạy
lại điều phối. Tải lại web để nhận mẫu xe không tay gắp.

Kiểm thử PhysX/RTX riêng một xe với cấu hình không tay đã đạt: còn 3 DOF,
xe chạy thẳng/đi ngang/quay/phanh và Stop/Play; khay/thùng bám theo thân
(sai lệch tương đối dưới 0,1 mm). Trong cảnh thử có tường cách 3 m,
min scan không tải/có tải khoảng 2,529/2,527 m; vật cản thử ở gần được
phát hiện tại 0,474 m. Đây là kiểm thử một xe, không phải benchmark RTF toàn kho.
Kiểm thử Chrome web demo 10 xe, hai xe nâng, desktop/mobile đạt, không có lỗi JS.

#### Kết quả lịch sử với cấu hình tay gập

Kiểm chứng GPU riêng một xe ngày 2026-11-03: tay giữ các góc đặt với sai số
dưới 0,01 độ; min scan khoảng 0,579 m khi không hàng và 0,581 m khi có hàng.
Một vật cản ngoài vẫn được nhận ở 0,474 m. Sau sửa lỗi session layer, cả sáu
link tay theo thân xe khi chạy/quay/phanh, sai lệch vị trí tương đối tối đa
khoảng 0,1 mm trong bài thử. Đây là thử nghiệm riêng một xe, không thay thế
chạy bền cả đội 10 xe trong kho.

3. Terminal thứ hai:

```bash
WAREHOUSE_FACTORY=1 bash ~/warehouse_twin/scripts/run_warehouse_cycles.sh
```

Sau khi dữ liệu đủ, log có `robot1: pickup`, `robot4: pickup` và
`[FACTORY] mode=linked sim=...s physics_steps=... arm_cycles=... belt_outputs=...`.
Các số tăng dần khi mô phỏng chạy. Xe đến điểm nhận, chờ 3 giây mô phỏng rồi có
thùng trên sàn xe; đến điểm giao, chờ rồi thùng biến mất; xe về bãi và đổi xe.
Đây là hiển thị nhận/trả theo sự kiện, chưa mô phỏng tay gắp chuyển thùng lên AGV.

Pause dừng dây chuyền. `DATA HOLD`, lỗi điều phối hoặc Ctrl+C terminal AGV cũng
giữ dây chuyền. Trong chế độ `WAREHOUSE_FACTORY=1`, mất heartbeat nhà máy sẽ đóng
khóa chạy AGV. Khi chốt lỗi, Ctrl+C, Stop/reset Isaac rồi khởi động chu trình lại.

Chỉ muốn xem dây chuyền và tay máy, không nối điều phối AGV:

```bash
bash ~/warehouse_twin/scripts/run_factory_live.sh --no-ros
```

Hoặc nạp vào cửa sổ Isaac đang mở đúng USD bằng Script Editor, khi đã dừng/reset xe:

```python
import sys
sys.path.insert(0, "/home/dhqg/warehouse_twin/src")
from factory_live import start_factory
start_factory()
```

Không lưu đè USD sau khi nạp animation. Các thay đổi nằm trong session layer tạm,
được gỡ khi dừng driver hoặc đóng app. Mở USD bình thường sẽ không tự chạy animation;
dùng launcher hoặc Script Editor ở trên.

## Phạm vi

- N220 dùng đúng 6 khớp và giới hạn khớp của model, giải tư thế gắp/đặt trước;
  runtime ghi chuyển động các link. Đầu hút và thùng không dùng solver tiếp xúc.
- Thùng trên băng chuyền giữ khoảng cách, chờ trạm, theo đầu hút rồi tiếp tục đi.
  Hàng ra cuối tuyến được tạo lại ở đầu vào để chạy demo liên tục.
- Đồng bộ hiện tại là nhận/trả hàng của AGV và trạng thái chạy/dừng chung. Chưa
  quản lý tồn kho giữa AGV và dây chuyền, chưa mô phỏng PLC hay cảm biến nhà máy thật.
- Dây chuyền chạy theo thời gian mô phỏng: nếu Isaac chạy chậm hơn thời gian thực,
  toàn bộ chuyển động trên màn hình cũng chậm tương ứng.
  Runtime tích lũy `dt` từ callback sau bước vật lý (`omni.physics.core`), không lấy
  độ chênh của timeline hiển thị: USD hiện tại có `startTimeCode=endTimeCode=0`,
  timeline có thể đứng ở 0 trong khi PhysX, AGV và `/clock` vẫn chạy.
  Pause không tích lũy chuyển động bù; Stop reset chu trình.

Chiều cao thùng lấy từ mặt con lăn thực trong USD, không lấy đỉnh khung bảo vệ.
A05 hiện cao khoảng 0,769 m ở lắp ráp và 0,750 m ở đóng gói. Runtime đặt đáy
thùng cách mặt đỡ 2 mm, cập nhật lại vị trí gắp/đặt của N220 theo cùng mặt đỡ.
Module A61 là cổng quét có băng tải ngang; runtime căn mặt con lăn và bỏ chuyển
động lên dốc giả. Dải băng chạy cũng được đặt sát con lăn. Các điều chỉnh runtime
nằm trong session layer; hai USD nguồn cũ không bị ghi đè. Lần build map mới sẽ
sinh thùng đúng chiều cao và đặt tên module `ScanningTransfer`.
Web dùng cùng số đo qua `config/web_scene.json`; cần khởi động lại web và tải
lại trang khi thay cấu hình hình học.

## Lỗi RTX hết resource descriptors

`[Fatal] [omni.rtx] Out of resource descriptors!` là lỗi cấp phát tài nguyên
render, làm Isaac dừng và topic ROS mất dữ liệu. Đây không phải bằng chứng GPU
hết VRAM; không thể kết luận riêng các cảnh báo tham số `OmniGlass` gây lỗi Fatal.

Launcher hiện chuẩn bị 1.034 model lặp thành instance tham chiếu 10 định nghĩa
dùng chung trước khi RTX nạp cảnh. Giữ nguyên model, texture, vị trí, collider,
6 graph ROS và các khớp tay máy. Các opinion tắt physics và bỏ bánh quạt được
đưa vào định nghĩa dùng chung; không đánh dấu instance trực tiếp rồi làm mất
opinion con. Tám N220 và sáu Ridgeback vẫn chỉnh khớp độc lập.

`warehouse_factory_runtime.usda` và `warehouse_factory_runtime.props.usda` là
file sinh lại tự động, không thay thế/xóa hai USD nguồn. Sau lỗi Fatal, đóng
Isaac cũ và dừng chu trình AGV, rồi chạy lại launcher để dùng bản runtime này.

Kiểm tra USD/physics/chuyển động bằng `bash scripts/test_project.sh --render`.
Kiểm thử GPU riêng, khoảng 8–10 phút kể cả khởi động:
`bash scripts/test_project.sh --render-gpu`. Test dùng ROS domain 171 và không
phát lệnh lái; kết quả headless không thay thế kiểm chứng GUI/APF chạy lâu dài.
Tham khảo [tối ưu asset của NVIDIA](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/robot_setup/asset_transformer_rules.html).

## Kiểm chứng

- `test_factory_cycle.py`: mô phỏng 480 giây, cả 4 tuyến xuất hàng, cả 8 tay hoàn
  thành chu kỳ, kiểm tra khoảng cách và tính lặp lại sau reset.
- `test_factory_scene.py`: dùng USD/model thật, giả lập API timeline/event của GUI;
  đầu hút tới đỉnh thùng sai số dưới 5 mm, thùng theo tay khi nhấc, mọi tay hoàn
  thành chu kỳ; kiểm tra hiển thị tải AGV, hold/pause/reset và gỡ session layer.
- `test_warehouse_cycle_dispatch.py`: cả 6 xe hoàn tất chu trình offline; sự kiện
  tải/giao hàng đúng thời điểm; heartbeat nhà máy khóa chạy khi thiếu/hỏng.
- `test_factory_scene.py --ros`: đã chạy với thư viện Humble/Python 3.12 đi kèm
  Isaac, domain thử riêng 171. Hai node trao đổi trạng thái và heartbeat khi
  context mặc định chưa khởi tạo; lỗi transport chỉ xử lý một lần và phát
  heartbeat lỗi. Runtime giữ executor riêng cùng context với node, không dùng
  executor mặc định của Kit.
- `test_factory_startup.py`: tài nguyên nền bị treo không gây vòng chờ vô hạn;
  chờ hữu hạn và đóng app được xử lý; camera chứa toàn bộ 8 góc kho 120 × 80 × 12 m
  trong khung hình và không ghi đè camera ở file USD gốc.
- `test_factory_scene.py`: bổ sung hồi quy timeline luôn bằng 0 nhưng callback
  vật lý vẫn tăng thời gian, chuyển ma trận USD của thùng, chạy đủ 8 tay và xuất
  hàng; không bỏ qua bước tích lũy lớn hơn 1 giây.
- `test_factory_physics_clock.py`: đã chạy Isaac headless với PhysX thật trên
  RTX 2000 Ada, cảnh thử có timeline 0..0, không tải AGV/ROS bridge. Đạt 22 giây
  vật lý/1320 bước, timeline `0.000s`, tổng 12 chu kỳ tay và 4 thùng ra; Pause
  giữ nguyên số bước. Đây là kiểm thử tích hợp clock, chưa phải chạy toàn kho
  cùng 6 lidar và APF.

- `test_factory_render.py`: 1.034 instance dùng chung 10 định nghĩa; toàn bộ số
  lượng hình học khi duyệt proxy, cờ physics, bbox từng model và 6 graph ROS
  khớp bản gốc. Tám tay máy vẫn chỉnh khớp độc lập. USD nguồn không đổi.
  `test_factory_scene.py` cũng chạy đạt trên bản runtime tối ưu.
- Hồi quy thùng/băng chuyền: kiểm tra đáy cả 52 thùng với mặt con lăn thực
  tại nhiều bước chạy, kiểm tra A61 ngang và căn đúng mặt đỡ; N220 vẫn gắp đúng
  đỉnh thùng trong 5 mm. Build thử ra `/tmp` cũng đặt đúng 52 thùng ngay trong USD.
  Isaac GPU chạy đạt 26 giây vật lý (100,2 giây thực sau khởi động), đủ 6 scan/odom,
  8 tay máy hoàn tất chu kỳ và có thùng ra. Chrome kiểm tra độ cao 3D và nghiệp vụ
  nhập hàng/tạo đơn đạt; 11 kiểm thử web và kiểm thử điều phối vẫn đạt.
- `test_factory_render_gpu.py`: đã chạy toàn kho headless trên RTX 2000 Ada,
  6 lidar RTX + 6 odom và camera 960 × 540, đủ chuyển động tay máy/băng chuyền.
  Chạy 450 giây thực sau khởi động (203,6 giây vật lý), mỗi lidar nhận hơn
  1.900 bản tin; số render product giữ ở 8; không tái hiện lỗi Fatal descriptor.
  Các cảnh báo vật liệu của asset vẫn còn, gồm OmniGlass và shader cần trục.
  Lượt 450 giây bị kẹt lúc teardown mặc định của Kit sau khi các kiểm tra đạt;
  đã dừng riêng tiến trình thử. Test chuyển sang `SimulationApp.close` với
  `skip_cleanup=True` (không có USD/capture cần lưu); lượt xác nhận 100 giây
  chạy đạt 31 giây vật lý và tự thoát mã 0, trả lại tài nguyên GPU.

Chưa kiểm chứng GUI chạy lâu cùng APF và web sau tối ưu. Thử nghiệm GPU dùng
domain 171, không phát lệnh lái; chưa kiểm chứng hành trình AGV hay DDS điều
phối giữa hai tiến trình trong lượt thử này. Không kết luận đã loại bỏ mọi
nguyên nhân có thể gây hết descriptor khi chạy dài hơn.

## File

- `run_factory_live.sh`, `factory_app.py`: mở Isaac và nạp runtime.
- `factory_render.py`: sinh wrapper/định nghĩa prop dùng chung trước khi nạp RTX.
- `factory_surfaces.py`: đo mặt con lăn/băng đỡ và căn module A61; dùng chung
  chiều cao cho runtime, sinh map, giải tư thế tay và export mô hình web.
- `factory_live.py`: chuyển động USD, đầu hút, hàng trên AGV, liên kết ROS.
- `factory_cycle_core.py`: dòng thùng và trạng thái gắp/đặt.
- `factory_kinematics.py`, `factory_motion_plan.json`: động học model Comau và tư thế.
- `prepare_factory_motion.py`: giải lại tư thế khi đổi model/vị trí trạm.
- `warehouse_cycles.py`: phát `/warehouse/factory_state`, nhận
  `/warehouse/factory_heartbeat`; `run_warehouse_cycles.sh` bật kiểm tra bằng
  `WAREHOUSE_FACTORY=1`.

## Hoàn thiện ngoại hình AGV — bước 1

`agv_appearance.py` gắn panel màu, dải phản quang, đèn báo và nhãn thùng.
Bảng dán số trên thân đã được bỏ theo yêu cầu; nhãn AGV trên bản đồ web vẫn giữ. Màu nhiệm vụ: 01–02 xanh ngọc (nhập kệ), 03–05
xanh dương (cấp sản xuất), 06–08 tím (chuyển đóng gói), 09–10 cam (xuất hàng).

Đèn trắng: chờ nhiệm vụ; xanh dương: đang làm nhiệm vụ; xanh lá: mang hàng;
vàng: đang giữ/nhường đường; đỏ: bộ điều phối hoặc runtime báo lỗi. Đây là
màu vật liệu phát sáng, không thêm đèn chiếu hoặc thay đổi điều khiển AGV.
Trạng thái giữ/nhường đường và lỗi được ưu tiên hơn trạng thái mang hàng.

Thùng có băng keo, mũi tên hướng lên và nhãn `SIM-RAW`/`SIM-FG` đổi theo
nhiệm vụ cấp liệu hoặc vận chuyển thành phẩm. Toàn bộ chi tiết nhãn ẩn cùng
thùng khi xe giao hàng xong. Không thêm collider/rigid body, không đổi thân
xe hoặc khay hàng. Web 3D dùng cùng màu nhóm và nhãn SKU, không dán số lên thân xe.

Mesh chữ được tạo sẵn trong `config/agv_label_meshes.json`; runtime không cần
font hoặc thư viện vẽ. Có thể sinh lại bằng `tools/build_agv_labels.py`.
Kiểm tra USD bằng `tests/test_agv_appearance.py`; kiểm tra PhysX/RTX qua
`bash scripts/test_project.sh --agv-deck`.

[Ảnh bản thử trước khi bỏ bảng dán số](diagrams/agv_cargo_finish.png)
