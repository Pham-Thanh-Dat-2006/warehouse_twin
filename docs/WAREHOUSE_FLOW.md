# Vận hành liên tục: nhập kệ → sản xuất → đóng gói → xuất hàng

Mặc định nhà máy chạy liên tục, không kết thúc sau 10 lô. Xe nâng F1 đưa hàng
qua cửa cuốn phía tây vào bãi nhập; AGV nhập kệ, cấp hai chuyền lắp ráp, chuyển
sang hai chuyền đóng gói rồi đưa kiện ra bãi xuất. F0 chở kiện từ bãi xuất ra
xe tải bên ngoài dock đông. GS-SLAM chưa dùng.

## Đội xe và giao việc

| Xe | Vai trò chính | Khi thiếu việc chính |
| --- | --- | --- |
| AGV 01–02 | Bãi nhập → kệ | Hỗ trợ cấp sản xuất sau lượt nhập đầu tiên |
| AGV 03–05 | Kệ → sản xuất | Hỗ trợ nhập kệ |
| AGV 06–08 | Lắp ráp → đóng gói | Hỗ trợ đưa kiện ra bãi xuất |
| AGV 09–10 | Đóng gói → bãi xuất | Hỗ trợ chuyển từ lắp ráp |
| Xe nâng F1 | Hàng bên ngoài → bãi nhập | Chờ sức chứa bãi/WIP |
| Xe nâng F0 | Bãi xuất → xe tải đông | Chờ kiện tập kết |

Một AGV không còn sở hữu lô qua toàn bộ quy trình. Sau khi giao, xe nhận ngay
việc phù hợp tiếp theo từ vị trí hiện tại; có việc mới thì bỏ chặng về bãi.
Nếu chưa có nguyên liệu/thành phẩm, xe về vị trí chờ riêng. Xe khác tiếp tục
làm việc; không có quy tắc chờ xe trước hoàn thành cả vòng.

Mỗi lô giữ mã riêng, công thức mô phỏng `SIM-RAW → SIM-FG`, tỉ lệ 1:1.
`putaway` chỉ hoàn thành khi AGV giao lên kệ; cấp sản xuất chỉ bắt đầu với hàng
đã lưu kệ. Thành phẩm/kiện mới chỉ sẵn sàng sau phản hồi ra cuối băng chuyền
thực của mô hình `FactoryProcess`. Xuất kho chỉ được đếm sau F0 giao ra xe tải.
Các kho SKU do người dùng khai báo vẫn tách khỏi dữ liệu mô phỏng này.

## Bố trí và đường đi

Kho mở rộng **6 m về phía tây**, thành vùng sàn từ x=-6 tới x=120, y=0..80.
Tường, cột, cửa sổ và module cửa cuốn phía tây cùng dời sang vị trí mới; thêm
sàn và tường nối đầu bắc/nam. Cảnh gốc không bị ghi đè: launcher tạo runtime
overlay và vẫn dùng instancing cho đồ vật lặp lại.

- Cửa cuốn mở trong 4 giây mô phỏng đầu của phiên điều phối. F1 chỉ bắt đầu
  nhập khi cửa mở; có sân nối bên ngoài tại phía tây.
- F1 xuất phát tại `(-13,16)`, nhận ở `(-12,16)`, đi vào qua cửa tây, theo làn
  bắc x=3 tới bãi giao `(6,29)`, về qua làn nam x=0. Mỗi lượt nhập 4 đơn vị.
- AGV nhận hàng nhập tại `(10,29)` hoặc `(14,29)`.
- Lắp ráp: đầu vào `(3,10)/(3,23)`, đầu ra `(48.5,10)/(48.5,23)`.
- Đóng gói: đầu vào `(52,8)/(52,21)`, đầu ra `(101.5,8)/(101.5,21)`.
- AGV giao bãi xuất tại `(111,29)/(111,32.5)`. F0 nhận vùng `(115,31)`,
  giao xe tải tại `(120.5,22)` ngoài vỏ kho, rồi về `(112,16)`.

`continuous_navigation.py` raster hóa collider USD, chừa 1,15 m cho tâm AGV,
chặn các lối tắt xuyên qua đảo máy và thiết lập các làn một chiều. Bản cảnh
hiện tại có **28 vị trí kệ tiếp cận được, trải cả hai khối kệ và nhiều dãy**.
Các vị trí bị cản bởi gantry/đồ vật không được chọn làm trạm. Cấu hình dẫn đường
được tái tạo khi chạy launcher và lưu ở `config/continuous_navigation.json`;
web demo dùng cùng cấu hình này mà không cần mở Isaac.

Các trạm có đoạn rời trạm bắt buộc để xe vừa giao không quay ngược chắn xe đang
đến. Tuyến luôn tránh bãi đỗ của xe khác. Khi đoạn đường bị chiếm lâu, bộ điều
phối thử tuyến khác dựa trên vị trí hiện tại, giữ nguyên nhiệm vụ và hàng đang
mang. Đường tránh vẫn phải qua kiểm tra vật cản và quyền chạy cục bộ.

## Chạy đồng thời và giới hạn

Quyền đường chỉ bao phủ khoảng 5 m phía trước, không giữ cả chặng. Nhiều xe
cùng hành lang có thể chạy cách nhau; hai xe nâng vận hành độc lập. Hệ thống
vẫn giữ khoảng cách, nhường ở giao cắt/trạm bị chiếm và dừng khi pose/scan,
heartbeat, clock hoặc telemetry lỗi. Không bảo đảm mười xe cùng chuyển động
mọi thời điểm: hàng chưa ra chuyền, trạm đang phục vụ và bãi đầy là các lý do
chờ hợp lệ. Việc chờ không khóa những xe ở các vùng độc lập.

Xe nâng, cửa cuốn, nhận/trả tại trạm, khay/marker hàng vẫn là chuyển động theo
kịch bản, chưa có solver gắp/đặt, điều khiển càng nâng thực, PLC hoặc BOM/SKU
sản xuất thật. AGV vẫn dùng APF và bridge hiện có. Băng chuyền/tám tay Comau
chạy minh họa liên tục khi Play; bộ đếm animation tách khỏi chuyến/lô đã giao.

## Tồn đầu kỳ, tái cấp và bộ nhớ

Phiên mặc định khai báo rõ **24 lô tồn đầu kỳ mô phỏng**: 10 trên kệ, 4 chờ
sản xuất, 4 thành phẩm, 2 chờ đóng gói, 2 đã đóng gói và 2 ở bãi xuất. Đây là
WIP ban đầu được ghi sự kiện ngay lúc khởi tạo, giúp các vai trò có việc trong
khi F1 nhập lượt đầu; không coi chúng là hàng vừa được F1 giao.

Sau đó chỉ F1 giao xong mới có thêm hàng ở bãi nhập. Giới hạn mặc định là
**36 lô WIP**; khi đạt giới hạn, xe nâng nhập chờ sức chứa thay vì tạo hàng vô
hạn. Khi hàng xuất đi, F1 nhận thêm pallet. `--wip-limit 28..100` đổi giới hạn.

Mã lô không tái sử dụng. Tổng nhận/xuất và chuyến AGV là số tích lũy; snapshot
chỉ giữ WIP, 8 lô xuất gần nhất và 256 sự kiện gần nhất. `FactoryProcess` dọn
định danh lô đã rời cửa sổ theo dõi để bộ nhớ không tăng theo thời gian chạy.
SQLite web lưu sự kiện nhận được bằng `(run_id,seq)` và bộ đếm chuyến bằng
`(run_id,robot)`, không ghi trùng. Nếu web kết nối muộn/mất kết nối quá lâu,
nhật ký ghi khoảng sự kiện thiếu, giữ tổng từ bộ điều phối và không tự dựng
lại lịch sử. Khi đổi phiên, WIP cũ được đánh dấu gián đoạn để đối soát.

## Khởi động

Dừng bộ điều phối cũ bằng Ctrl+C, đóng Isaac cũ rồi mở lại để nạp cảnh mở rộng:

```bash
bash ~/warehouse_twin/scripts/run_factory_live.sh
```

Đợi `Ready`, bấm **Play**. Terminal thứ hai:

```bash
bash ~/warehouse_twin/scripts/run_warehouse_cycles.sh
```

Khởi động lại web trong terminal riêng rồi làm mới trình duyệt:

```bash
bash ~/warehouse_twin/scripts/run_web.sh
```

Mặc định không cần `WAREHOUSE_BATCHES`. Muốn chế độ lô hữu hạn cũ:

```bash
WAREHOUSE_BATCHES=10 bash scripts/run_warehouse_cycles.sh --finite-flow
```

`--legacy-cycles` giữ hai vòng độc lập đời đầu. `--linked-animation` ở launcher
chỉ hiện thùng theo lô thay cho animation minh họa; `--headless` là tùy chọn,
GUI chất lượng gốc vẫn là mặc định. Không chạy hai bộ điều phối cùng lúc.

Web hiển thị vai trò, hàng nhập, WIP, hai xe nâng, cửa cuốn và lô gần nhất.
Demo không điều khiển ROS: `bash scripts/run_web.sh --demo`.

Ảnh demo: [tổng quan](diagrams/warehouse_continuous_dashboard.png) ·
[góc cửa nhập](diagrams/warehouse_continuous_inbound.png).
Chọn **Nhập hàng / cửa trái** trong danh sách góc nhìn để theo dõi F1.
Nếu bộ điều phối báo `Isaac runtime/layout is outdated`, cần đóng hẳn Isaac
và mở lại bằng launcher; Stop/Play trên cảnh cũ không nạp bố trí mới.

## Kiểm chứng

```bash
bash scripts/test_project.sh --continuous
bash scripts/test_project.sh --render
bash scripts/test_project.sh --web
```

- Mô phỏng tuyến một giờ: 44 lô xuất, 56 đơn vị F1 giao vào; cả 10 AGV giao
  hàng, sử dụng 28 vị trí kệ; có lúc 10 xe được cấp chạy, khoảng cách nhỏ nhất
  giữa AGV khoảng 2,42 m. WIP/sự kiện/định danh process được giữ trong giới hạn.
- Callback bộ điều phối thực, dùng pose/goal giả lập và mô hình băng chuyền:
  lô nhập mới đi hết tới xe tải, cả 10 xe có giao, không kết thúc sau lô đầu.
- USD thật: hai thân xe nâng 4 x 1,8 m cộng biên 5 cm không chạm collider trên
  các đoạn tuyến; cửa cuốn/F1/payload/marker bám trạng thái và dọn session đúng.
- Web: kế toán/HTTP, demo liên tục, vai trò 10 xe, hai xe nâng, 3D/mobile và
  không có lỗi JavaScript trong kiểm tra Chrome riêng.

Các phép thử trên không thay thế chạy bền cả đội bằng APF trong Isaac GUI.
Không có cam kết RTF=1 hoặc mọi xe luôn chạy; cần đo lại trên phiên thực tế.
