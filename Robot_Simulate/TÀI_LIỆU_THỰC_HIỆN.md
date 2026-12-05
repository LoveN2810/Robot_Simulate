# TÀI LIỆU THỰC HIỆN
## Trạm thí nghiệm MotoMINI — đối chiếu phần cứng thật ↔ mô phỏng

> Mục đích: mô tả trạm thí nghiệm thật (chụp tại phòng Kỹ thuật Robot, HCMUT —
> hệ i³-Mechatronics) và cách bộ mô phỏng `Robot_Simulate` dựng lại trạm đó:
> thiết bị, hệ tọa, I/O, 4 bài thí nghiệm, cơ chế va chạm và cách verify.

---

## 1. Tổng quan trạm thật (từ ảnh phòng thí nghiệm)

Trạm bao gồm **khu vực thao tác trên bàn** và **nhóm tủ điều khiển**:

**Khu vực thao tác (trên bàn, gắn quanh robot):**
- **Yaskawa MotoMINI** — robot 6 trục, thân xanh Yaskawa, đế bạc
  191 × 124 × 44, gắn trên bệ hình hộp nhôm; cổ tay đen, flange 4×M3,
  đầu gắn **nam châm điện** (đầu công cụ thật của trạm).
  Thông số hãng (HW1484782): tải **0,5 kg**, lặp lại **±0,02 mm**, tầm với
  **350 mm**, khối lượng **7 kg**, IP30, điều khiển **YRC1000micro**,
  công suất **0,5 kVA**; đế **191×124 mm**, chiều cao vỏ **397 mm**,
  bao hình cao nhất **433 mm**. Hành trình: S ±170°, L −85…+90°,
  U −50…+90°, R ±140°, B −30…+210°, T ±360°; tốc độ S/L 315 °/s,
  U 420 °/s, R/B/T 600 °/s. Nguồn: trang sản phẩm Yaskawa MotoMINI
  (yaskawa.com/products/robotics/robots-with-iec/miniature-robots/motomini)
  và tài liệu HW1484782.
- **Băng tải** — mặt **xanh lá**, 2 đầu pulley bạc, con lăn ló 2 bên hông,
  mô-tơ **OMRON 2IK6GN-A** gắn ổ bên hông đầu băng tải; nhịp phôi chạy tới
  điểm dừng có **cảm biến** (dừng đúng 1 phôi cho robot nhặt).
- **Bàn xoay (turntable)** — đĩa **trắng** có **4 ô chữ thập** trên nền, đặt
  trên cụm trống truyền **đai** (motor + hộp số nằm bên, ốc neo 4 góc).
  Phôi nhặt từ băng tải được đặt vào một ô.
- **Gantry 1 trục X (B)** + trục Z (C) — thanh ngang đen, **drag chain**,
  xe trượt mang **nam châm dạng puck** treo bằng cần ngắn; gắp/thả phôi
  theo trục X–Z độc lập với robot.
- **Khay 3×2** (nạp phôi) và **thùng đựng (bin)** ở các góc bàn.
- **Hộp I/O YASKAWA** — INPUT I0..I7 / OUTPUT Q0..Q7 / 24V−0V, đặt trên
  bàn, đèn LED xanh Q0..Q7.
- **Pendant AKS-000E cầm tay** — nút jog **S / L / U / R / B / T**,
  E-STOP, màn LCD (chỉnh JOB, dạy/trình điểm, chạy trình).
- **Poster nghiên cứu** "Tracking & Grasping … **Inverse Velocity
  Kinematic with Damped Least Square**" + camera **RealSense D435i** (USB)
  — bài toán thị giác + điều khiển vận tốc nghịch.

**Nhóm điều khiển:**
- **YRC1000micro / VRC1000micro** (khối máy điều khiển MotoMINI) +
  pendant AKS-000E.
- **3 servo pack MP3300** — phát xung cho 6 trục MotoMINI.
- **Nguồn & thiết bị điện**: PSU **MDR-60-24** (24 VDC), **J1000**, **S-T10**,
  **smartPanel**.
- **Control panel**: Start / Stop / **Servo_ON** / **Robot_ON** +
  nút **E-Stop**.
- **2 hộp I/O**: **I/O PLC-0** (hộp tường, terminal IN0..7 / OUT0..7 /
  HOME / STAND OUT) và **I/O PLC-1** (YASKAWA I/O BOX — INPUT I0..I7 /
  OUTPUT Q0..Q7 / 24V−0V).
- **Router Tenda** — SSID `yaskawa_Demo1`, mật khẩu `yaskawa1`, IP máy
  điều khiển **192.168.1.101**; **Laptop ↔ YRC1000 qua Ethernet/UDP**
  (khung HSES 32 byte, cửa sổ PC Client §4.1).

---

## 2. Kiến trúc mô phỏng

```
Robot_Simulate.py            — entry (python Robot_Simulate.py)
robot_sim/
  app.py                     — dựng MainWindow, selftest
  core/
    kinematics.py            — FK/IK + Damped Least Square (khớp poster)
    robot.py                 — model 6 trục, jog, trình JOB, metric va chạm
    cell.py                  — bố trí trạm (băng tải, bàn xoay, gantry…)
    io_bus.py                — bus I/O robot↔PLC (OT#, DI, DO…)
    inform.py                — parser/compiler trình INFORM (JOB)
    mc.py                    — MP3300 MC: ladder, 3 trục servo, gantry
    logger.py                — log dữ liệu/ sự kiện cho đồ thị + CSV
    net_yerc.py              — codec HSES 32 byte + UDP server/handler
  ui/
    main_window.py           — cửa sổ chính, 4 bài thí nghiệm, va chạm
    gl3d.py                  — sàn 3D OpenGL (cell + robot + thiết bị)
    panels.py                — pendant (tab), I/O, JOB editor, Bài 4…
    pc_client.py             — cửa sổ PC Client §4.1 (Bài 4, UDP/HSES)
    meshes.py                — sinh mesh (lathe, tube, box, cyl…)
    charts.py                — đồ thị thời gian thực + dải bit
```

### 2.1 Hệ tọa (một nguồn duy nhất)
| Hệ | Nguồn | Ý nghĩa |
|---|---|---|
| **Cell** | `cell.ROBOT_BASE = (0,0,80)` — gốc XY = tâm chân robot, mặt bàn z = 80, sàn z = 0 | Hệ **hình 3D & bản đồ va chạm & thiết bị** |
| **Chân robot (FK)** | `K.KIN.fk` | Hệ **pendant / JOB / dạy điểm** — như YRC thật (gốc đế robot) |

Chuyển đổi: FK → cell ≔ **+80 mm** theo z (`cell.robot_tcp_get()` trả
`tz + 80`); cell → FK ≔ **−80** (`fk_t` trong `teach_bai2_points`).
→ Điểm dạy trên pendant luôn khớp vị trí hình 3D.

### 2.2 Bố trí trạm (hệ cell, mm)
| Thiết bị | Vùng chiếm chỗ (AABB) | Ghi chú |
|---|---|---|
| Bàn robot | z 0..80, x −212..218, y −80..320 | mặt bàn = z 80 |
| Băng tải | x −350..185, y −266..−204, z −10..150 | mặt băng `BELT_TOP`, điểm dừng `STOP_X`, cảm biến **DI_11** |
| Bàn xoay | tâm (45,205), đĩa bán kính `TT_R`, mặt **`TT_TOP`=130** | 3 ô logic −90°/0°/+90° + 1 ô trang trí 180° |
| Gantry | cột trái x 85 (trên bàn), cột phải x 315 (trên sàn), y 290 — **sau** bàn xoay/thùng; thanh nối ra trước, dầm chính y 188..229, z 222..238 | xe + nam châm MAG2 (`mc_do[5]`), z nam châm = `C_Z_AT_0 + c_mm`; cột không xuyên qua thiết bị |
| Khay 3×2 | x −85..85, y −333..−242 | `PALETTE_TOP` |
| Thùng (bin) | tâm (340,205), x 294..386 | đích thả phôi |
| Tủ MC | x −395..−285, y −22..62, cao 252 + đèn 3 màu | Start/Stop/Q0..Q7 |
| Hộp I/O | x 137..233, y 233..297, z 80..132 | đèn Q0..Q7 |

### 2.3 Đối chiếu đồ hoạ 3D ↔ ảnh thật (đã tinh chỉnh)
| Chi tiết | Ảnh thật | Sim (gl3d.py) |
|---|---|---|
| Robot | MotoMINI xanh, đế bạc, cổ tay đen | `C_ARM` xanh Yaskawa, đế `C_SILVER` 191×124×44, `m_s_drum` Ø101, **kích thước khớp theo URDF hãng**: S→L 103, L-arm 165, U-arm 165, R/B/T **đồng tâm** tại cổ tay, flange 40 + tool 25; flange 4×M3 |
| Băng tải | mặt xanh lá, mô-tơ OMRON 2IK6GN-A đen (nhãn trắng) dưới đầu phải | băng **xanh lá** trên khung bạc; mô-tơ trụ **đen + nhãn trắng** dọc X dưới đầu phải, hộp số; 2 chân trắng vào giữa + pad chân; giá cảm biến tại STOP_X |
| Phôi | đĩa **đỏ** nổi trên băng | `PART_R=14, PART_H=10` — màu **đỏ**; c trên tay robot = vàng; trên gantry = cam |
| Bàn | bàn nhôm T-slot xám | mặt bàn xám + 4 **khe T-slot** tối dài theo Y |
| Bàn xoay | đĩa trắng 4 **khe chữ thập** trên trống truyền đai | đĩa **trắng** Ø2×62 + 4 khe chữ thập **tối** (vẽ động, xoay theo đĩa; ô 180° trang trí); trống r44 xám tối + cụm motor/hộp số bên |
| Gantry | beam đen + drag chain + nam châm puck | thanh ngang + **drag chain**, tấm trượt, nam châm Ø15 |
| Tủ MC | Start/Stop + Q0..Q7 + đèn 3 màu | xanh nút Start / đỏ nút Stop / 8 đèn Q / **đèn 3 màu** |
| Hộp I/O | INPUT I0..I7 / OUTPUT Q0..Q7 | hộp bàn (185,265) — 8 đèn LED theo `mc_do[24..31]` |
| Pendant | AKS-000E + cáp | hộp đen + màn + cáp (chi tiết đầy đủ ở **tab Pendant**) |

---

## 3. Bus I/O — ánh xạ thực ↔ sim

| Nút/đèn thực | Sim | Ghi chú |
|---|---|---|
| Nút jog S/L/U/R/B/T pendant | tab Pendant — giữ nút jog | khung **Jog hold**: `jog_tick` |
| E-STOP pendant | nút E-STOP → tắt servo | dựng lại = nhấn SERVO ON |
| OT#1 nam châm robot | `DOUT OT#1 ON/OFF` → `rb_out[0]` | nhặt/nhả trên đầu công cụ |
| OT#3 hoàn tất công việc | `rb_out[2]` → `mc_di[12]` (`RB_TO_MC`) | LED xanh trên thân công cụ |
| IN#1..IN#4 | `rb_in[0..3]` ← `mc_do[1..4]` | nhịp MC→START |
| Robot OT#5..8 → đèn Q4..Q7 tủ | `RBOTPANEL` | |
| MC DI_11 | cảm biến phôi tại `STOP_X` (băng tải) | báo "còn phôi" |
| MAG2 nam châm gantry | `mc_do[5]` | nam châm xe gantry |

Sim dựng **2 mức I/O tương đương 2 hộp thật**:
- **Tab Pendant / I/O** — bảng OT#1..8, IN#1..8, nhịp DO→IN (PLC-0).
- **Đèn LED thực** trên hình 3D — hộp I/O bàn (PLC-1) sáng theo
  `mc_do[24..31]`.

**Ladder MP3300 (kịch bản MC)**: `WAIT DIx…=… T=t` **quá hạn → LỖI** như
PLC thật — chu trình dừng ngay (`ladder.fault`), PULSE + DO_0 tắt (băng
tải đứng), không lặp rỗng; dòng trạng thái Bài 2 hiển thị
`Ladder LỖI · WAIT … quá hạn — dừng kịch bản`.

**Robot REMOTE nhận nhịp START như tủ thật**: IN#1 là tín hiệu START do
MC **giữ mức 1** tới khi nhịp xong — robot chạy MAIN ngay khi rảnh; nếu
cạnh lên trúng lúc robot còn bận (đang trả hover sau nhịp trước) thì yêu
cầu được **nhốt lại** và khởi động đúng lúc robot sẵn sàng (cạnh không bị
nuốt). Trình MAIN chạy do IN#1, khi xong (kết thúc hoặc lỗi POINT/IK)
**tự trở về chế độ REMOTE** để nhận nhịp kế — hết cảnh nhịp thứ hai
"điếc" không chạy. **▶ Chạy kịch bản** luôn RESET tủ trước khi nạp: tắt
mọi DO, dừng trình dở dang, robot coi IN#1=0 làm mốc cạnh — bấm bao
nhiêu lần liên tiếp cũng chạy lại đúng như lần đầu.

Địa chỉ **LAN thật**: SSID `yaskawa_Demo1`, pass `yaskawa1`, IP YRC1000
`192.168.1.101`, giao thức **Ethernet/UDP — HSES 32 byte** — sim chạy nội
bộ, không cần mạng (phần liên kết UDP thật là ngoại lệ, xem mục 8).

---

## 4. Động học robot (khớp poster RealSense)

- **Quy ước góc CONTROLLER** (đúng Hình 5-3 HW1484782): pose S=L=U=R=B=T=0
  có **cánh tay dưới thẳng đứng, cánh tay trên nằm ngang** (U=0 vuông góc)
  và **trục công cụ chúc thẳng xuống** (B=0). Nội bộ FK dùng góc gập
  `φ = 90° − U` và pitch cổ tay `β = 90° − B`; nhờ vậy số hiển thị, giới hạn
  và xung đều là góc controller thật, còn hình học/IK giữ nguyên.
- **FK**: `K.KIN.fk(joints, True)` trả TCP + 6 khung gốc khớp S,L,U,R,B,T
  theo chuẩn **MotoMINI** (`LRAD = (51,38,36,30,27,10)`).
- **IK hướng (pointing)**: `K.KIN.ik_pointing(target, tool_dir, seed)`
  — chọn nghiệm đầu công cụ đúng hướng (nhất cho nhặt từ trên).
- **IK toàn dáng kèm DLS** (`jacobian` — Damped Least-Square, damping λ)
  — dùng khi cần kéo về pose toàn dáng. Khớp phương pháp trong poster:
  *Inverse Velocity Kinematic with Damped Least Square*.
- **Giới hạn khớp**: `J_LIMITS` đúng datasheet: S ±170, L −85…+90,
  U −50…+90, R ±140, B −30…+210, T ±360; **home** = tư thế an toàn cho RESET.
- **Tỷ lệ xung** (Bài 4): S 34816/30°, L 102400/90°, U 51200/90°,
  R/B/T 10204/30° — áp trực tiếp lên góc controller.

---

## 5. Bốn bài thí nghiệm (tab Pendant)

Mỗi bài = một JOB với tập điểm riêng; nhấn **▶ RUN** để chạy từng tick
giữ-phát-dừng như teach pendant thật (SERVO ON trước khi chạy).

**⏭ Bước 1 lệnh** — mỗi bấm hoàn thành đúng **1 LỆNH hiện hành**
(DOUT/PULSE/TIMER/WAIT — hoặc MOVJ/MOVL chạy xong) rồi **TẠM DỪNG**
chờ bấm kế; NOP/label/JUMP chỉ đi ngang trong cùng bấm. Bấm ⏭ khi
trình đã kết thúc → khởi động đúng job đang chọn từ dòng 0 (không
bước vào trình cũ còn ná trong bộ nhớ).

**Cảnh báo jog như thật**: home treo đầu công cụ ~18 mm trên mặt
băng tải — trục **T** quay quanh trục công cụ (TCP đứng im, an toàn);
**U+ duỗi thẳng tay lên**, còn **U− gập thêm sẽ hạ đầu công cụ xuống** —
jog nhẹ tay, nếu đâm băng tải thì alarm như thật (jog hướng RA khỏi chạm
hoặc ⛔ RESET).

**Các bài THÍ NGHIỆM ĐỘC LẬP NHAU — chuyển tab là một thế giới mới:**
rời tab **đóng băng toàn bộ** tiến trình bài cũ (trình đang chạy, jog giữ
phím, ladder + xóa PULSE, alarm va chạm + banner ⛔, toàn bộ DO/DI/OT,
trục MP3300 về HOME tức thì); vào tab **dựng lại cảnh riêng của bài đó**
(robot về home + phôi riêng: Bài 1 = 1 phôi tại điểm dừng — **dựng sẵn
ngay lúc mở app**, Bài 2 = 3 phôi xếp hàng trên băng, Bài 3 = 1 phôi ở ô
−90 bàn xoay, Bài 4 = 1 phôi **tại điểm dừng** + 1 xếp hàng sau) và
mode/servo đúng ngữ cảnh (TEACH/REMOTE). Bài 2/4 nạp **MAIN tạm**
(P001–P004 đã dạy sẵn + trình nhặt–đặt) khi vào tab và **trả lại MAIN
của người dùng khi rời** (nếu chưa từng có MAIN thì gỡ hẳn); MP3300 chỉ
SERVO khi bấm ▶ chạy kịch bản. Tập điểm đã dạy của mỗi bài lưu riêng
(`_points_tab`) — quay lại bài nào giữ nguyên điểm bài đó. Riêng **Bài 2**
có thêm chế độ **TỰ DẠY**: giữ nguyên điểm/job người dùng khi chuyển tab,
không dạy lại bộ mẫu; nút **↺ Bộ mẫu** mới xóa điểm tự dạy và trả lại
P001–P004 + MAIN mẫu.

| Bài | Nội dung | Trình chính |
|---|---|---|
| **Bài 1 — Dạy điểm + jog** | Nhấn jog S/L/U/R/B/T, SAVE điểm, xóa điểm đã dạy, chạy lại | `MAIN` (NOP/MOVJ/MOVL/DOUT/TIMER/END) |
| **Bài 2 — Nhặt phôi băng tải → đặt bàn xoay** | Bộ mẫu 4 điểm P001–P004, OT#1 nam châm; hoặc **TỰ DẠY P0…P999 + MAIN tự do** (mục 5.1b) | `BAI2_MAIN` mẫu / MAIN người dùng |
| **Bài 3 — Điều khiển gantry + PLC** | PLC bật băng tải, nam châm gantry gắp/thả | `mc_do[0..5]`, `WAIT IN#n` |
| **Bài 4 — Điều khiển qua Ethernet** | Máy chủ UDP 10040 nhận khung **HSES 32 byte** từ UI, từ cửa sổ **PC Client §4.1** và từ tiến trình Python ngoài: 0x81 trạng thái · 0x82 vị trí · 0x83 servo · 0x84 chế độ · 0x85 xung khớp · 0x86 **CHẠY JOB** MAIN (nhặt 1 phôi tại điểm dừng → thả ô −90°) · 0x87 dừng · 0x88 GHI OT# · 0x89 ĐỌC IN# · 0x8A MOVE · 0x8B HOME · 0x8C FK; phản hồi ACK `Service|0x80`, data mở đầu `Status|size|added` | `net_yerc.py` + `pc_client.py` |

### 5.1 Bài 2 — trình và tập điểm
```job
NOP
// Bài 2 — nhặt phôi tại điểm dừng băng tải, đặt bàn xoay
MOVJ P001 V=50          ; hover băng tải (an toàn khi đi dài)
MOVL P002 V=25          ; xuống nhặt (chậm, chính xác)
DOUT OT#1 ON            ; bật nam châm
TIMER T=0.3
MOVJ P003 V=60          ; hover bàn xoay (đi dài = MOVJ)
MOVL P004 V=25          ; xuống thả (cách đĩa ~50 mm, phôi rơi tự do)
DOUT OT#1 OFF
TIMER T=0.2
MOVL P003 V=40
MOVJ P001 V=50          ; trở về hover
DOUT OT#3 ON            ; báo hoàn tất
TIMER T=0.4
DOUT OT#3 OFF
END
```

**Điểm dạy mặc định (`teach_bai2_points`— tọa cell chuyển về hệ chân
robot, IK pointing hướng (0,0,−1)):**

| Điểm | Vị trí (cell) | Ý nghĩa |
|---|---|---|
| P001.hover | `(STOP_X, −235, BELT_TOP+90)` | hover CAO trên băng — cung MOVJ từ home/bàn xoay bay trên thân băng (đỉnh 150) không quét vào |
| P002.pick | `(STOP_X, −235, BELT_TOP+PART_H+1)` | nam châm chạm phôi (hạ thẳng bằng MOVL từ P001) |
| P003.hoverTT | `(TT_C[−90], 240)` | hover ô −90° của bàn xoay |
| P004.drop | `(TT_C[−90], TT_TOP+60)` | thả ~60 mm trên mặt đĩa (50 mm trên mặt phôi) — cụm nam châm gantry đậu ô 0° (`B=0, C=60`) chặn cánh tay khi hạ sâu hơn; U thật chỉ tới **+90°** |

**Lưu ý thực tế đã sửa theo giáo trình**: đoạn đi dài băng tải → bàn xoay
phải dùng **MOVJ** (đường nối khớp) — MOVL tool-down thẳng P002→P003/
P003→P004 là **bất khả thi** vì bị cụm gantry + hình học ô mép chặn; chỉ
các MOVL "xuống nhặt / xuống thả" (V=25) và MOVL ngắn P003→… dùng MOVL.

**Điểm thả P004 là điểm CỐ ĐỊNH (ô −90° khi đĩa ở gốc)** — mọi phôi đều
rơi đúng tâm ô vì MC **xoay bàn xoay (trục A của MP3300) −90° sau mỗi
nhịp**: tâm ô kế luôn quay về dưới P004 trước khi phát nhịp tiếp
(thứ tự: OT#3 báo xong → `TIMER 0.3` → `MOVE A=-90` → `WAIT A` → nhịp
mới). 3 nhịp = 3 phôi vào 3 ô riêng **−90° / 0° / +90°**.

**HAI PHIÊN BẢN KỊCH BẢN LADDER — chọn trong ô thõng "Phiên bản"
(cạnh nút ▶, nút **Nạp mẫu** nạp lại bản đang chọn):**
- **Vòng lặp (mặc định)**: `JUMP *CHU1` sau ô +90° — gắp–đặt–xoay đĩa
  **lặp vô hạn**; nút **＋ Nhả thêm phôi vào băng** tiếp mồi robot gắp
  tiếp bất lúc nào. Đĩa đủ 3 phôi thì phôi thả tiếp **trượt khỏi đĩa —
  bị loại** (`CellModel._release`: ô bận + đủ 3 ô → xóa phôi), robot
  vẫn chạy theo kịch bản như thật. Bấm ■ Dừng khi muốn ngừng.
- **1 lô 3 nhịp (bản trước)**: `END` sau ô thứ ba — lô mới bấm ▶ lần
  nữa, tủ reset (trục A về 0, DO về 0, robot coi IN#1=0 làm mốc cạnh).
- Bấm ▶ (cứ hai bản) đều **RESET tủ**: tắt toàn bộ DO_0..5 cặn, dừng
  trình dở, trục MP3300 về home tức thì — kịch bản chạy từ đầu sạch.
- `WAIT DI11=1 T=60` / `DI12 T=30` quá hạn → ladder **LỖI như PLC**
  (`WAIT … quá hạn — dừng kịch bản`), tắt sạch DO; bấm ▶ chạy lại được.

### 5.1b Tự dạy điểm & tự viết job ngay trong Bài 2
Tab con **Dạy điểm & Job robot** (trong tab Bài 2) cho phép làm đúng việc
của giáo trình, **không giới hạn P000–P005**:
- Pendant riêng: SERVO ON/OFF · TEACH/PLAY/REMOTE · jog S…T theo hệ
  Khớp/Tọa đế/Công cụ · **Dạy điểm** vào P# bất kỳ **0…999** · xóa · đi tới ·
  về Home. Bảng điểm hiển thị toàn bộ P# đã dạy.
- Job editor INFORM tự do: đặt tên job tùy ý (MAIN, SUB1…), soạn
  MOVJ/MOVL/DOUT/PULSE/WAIT/TIMER/IF/JUMP/CALL/END, **Nạp job (biên dịch)**
  rồi chạy bằng ▶/F5 hoặc để MC chạy qua **REMOTE/IN#1**.
- Nút **✎ TỰ DẠY** bật chế độ giữ điểm/job: rời tab rồi quay lại vẫn còn
  nguyên điểm đã dạy + MAIN đã biên dịch (không bị dạy lại bộ mẫu).
- MC luôn gọi job tên **MAIN** khi IN#1 lên; muốn chia nhỏ chương trình thì
  đặt job phụ (ví dụ `SUB1`) và `CALL SUB1` trong MAIN.
- Nút **↺ Bộ mẫu** (hoặc **Chuẩn bị Bài 2**) thoát chế độ tự dạy, xóa điểm
  tự dạy và nạp lại P001–P004 + `BAI2_MAIN`, robot về REMOTE.

### 5.2 Dạy / xóa điểm
- **SAVE** trên tab Pendant ghi điểm mới (P001…P0xx) theo tư thế hiện tại
  (hệ chân robot, TCP = FK).
- **Xóa điểm P#** — xóa đúng điểm đã dạy từ danh sách; trình JOB giữ
  nguyên (nếu trỏ tới điểm đã xóa, chạy sẽ báo lỗi như pendant thật).

---

## 6. Va chạm — đèn đỏ, báo nơi, chặn jog, RESET

Metric check mỗi tick: `_collide()` đo **độ xâm nhập** (mm) giữa 6 capsule
thân robot (bỏ qua cặp an toàn chỉ khi hở > `ESC_GAP=25`) với **OBST**
(bảng 2.2) + **hộp nam châm gantry** động (`b_mm`, `c_mm`). Trả:
- `≤ 0` — sạch.
- `> COLLIDE_HIT = 2.0` — **ALARM VA CHẠM**.
- Sentinel `−1000` khi mọi vật hở ≥ 25 mm (cờ "an toàn về home").

Khi alarm:
1. **Đèn đỏ nhấp nháy** trên đèn 3 màu tủ MC (gl3d `_cell_draws`).
2. **Banner + nơi va chạm** (tên cặp gần nhất) trên tiêu đề + tab Pendant.
3. **Chặn jog hướng gây va chạm**: thử 12 hướng jog quanh — hướng làm
   `_collide` tăng bị **block**, chỉ còn hướng thoát (`try_jog` —
   dừng ngay khi block).
4. **⛔ RESET** (`reset_collision`): đợi **ESC sạch 25 mm** bằng
   `escape_collision` (rà xét 12 hướng mỗi vòng, giữ hướng cũ khi hòa; tối
   đa 3 vòng) → tắt jog → **waypoint LIFT** (đỉnh cell z ≈ 270 = FK 190,
   `MOVJ 25%` — tránh cọ đĩa tại exit-pose) → `MOVJ` về
   `home_joints` 40% → xóa alarm.

Cách kiểm: `probe_collision_old.py` — **12 mục** (xem §7) — **PASS**.

---

## 7. Chạy & verify

```
cd Robot_Simulate
python Robot_Simulate.py               # GUI đầy đủ
python Robot_Simulate.py --selftest    # 6 PNG các tab (ui_shots) + exit 0
python Robot_Simulate.py --selftest-gl # kiểm tra GL dựng cell (ảnh thật)
```

Các file kiểm đã PASS:
- `probe_all_labs.py` — **35 mục tự test CẢ 4 BÀI qua panel thật**:
  Bài 1 (SERVO · jog giữ+ramp · dạy điểm · job MOVJ · ⏭ Bước
  1-lệnh/bấm · xóa điểm) — Bài 2 (3 nhịp → 3 ô riêng · đĩa đầy phôi
  bị loại) — Bài 3 (HOME 3 trục · jog B · kịch bản gantry nhặt ô −90
  → bin) — xuyên bài (độc lập + trả MAIN gốc) — PASS.
- `probe_hses.py` — **43 mục**: codec khung HSES 32 byte (magic/size/cmd/
  block/req), handler 0x81–0x8C, ACK `Service|0x80`, servo/mode/IO/FK,
  MOVE/HOME/STOP, lỗi thiếu body/lệnh lạ, UDP 10040 thật, cửa sổ PC Client
  kết nối + Get Position/đóng-mở lại — PASS.
- `probe_collision_old.py` — **12 mục**: home treo ~18 mm trên băng,
  jog U− đâm băng → alarm, chặn jog vào vật, RESET về home, jog ra,
  sang bài khác sạch — PASS.
- `probe_bai2_custom.py` — **34 mục**: bộ mẫu mặc định; bật TỰ DẠY; dạy
  P010…P999; MAIN tự do + `CALL SUB1`; chạy PLAY; giữ điểm/MAIN qua
  chuyển tab; quay bộ mẫu; MC REMOTE chạy đúng MAIN tự soạn + OT#3 — PASS.
- `--selftest` & `--selftest-gl` — exit 0, **6 ảnh** `ui_shots` (thêm
  `2b_bai2_teach` — tab tự dạy Bài 2).
- 3D: 2 cột gantry đặt **sau** bàn xoay/thùng (y=290), thanh nối ra
  trước — không thiết bị nào bị xuyên qua; kiểm bằng ảnh `ui_shots`.

---

## 8. Những gì mô phỏng có / không có (đối chiếu thật)

**Có (khớp thật):**
- Động học MotoMINI 6 trục + IK DLS (poster), jog theo tên trục S…T.
- Trình JOB NOP/MOVJ/MOVL/DOUT/PULSE/TIMER/WAIT/END + dạy & xóa điểm.
- Bài 2: dạy **P0…P999** và viết **MAIN tự do** (kể cả job phụ `CALL`) rồi
  chạy qua MC REMOTE đúng như job robot thật.
- Băng tải (DI_11 + STOP_X), bàn xoay 3 ô logic, gantry nam châm MAG2,
  khay, bin, hộp I/O, tủ MC — đủ bố cục cell theo ảnh.
- I/O: OT#1 nam châm / OT#3 hoàn tất / IN#1..4 nhịp / đèn Q theo MC.
- Va chạm theo độ xâm nhập thật + chặn jog + RESET có LIFT.
- Pendant AKS-000E (nút jog, E-STOP, RUN hold, CURSOR…) dựng UX đầy đủ.

**Không dựng (ngoài phạm vi, ghi chú minh bạch):**
- Kết nối tới **thiết bị YRC1000/PLC thật** (cáp Ethernet/RJ45, Modbus RTU
  PLC FX3U gripper PWM, camera RealSense USB) — sim **giả thiết bị**:
  máy chủ UDP 10040 triển khai **khung HSES 32 byte** + cửa sổ **PC Client
  §4.1** như Bài 4, còn dây I/O nội bộ thay cho BUS phần cứng.
- Pendant/máy thật chia **vài màn hình** — sim gộp thành tab (I/O, JOB,
  camera…); tên bảng hằng (`RBOTPANEL`…) tương đương chức năng, không cần
  1:1 nhãn firmware thật.
- Chi tiết văn bản firmware/unit phụ (S-T10, smartPanel…) chỉ mô phỏng
  ở mức khối thiết bị.

---

*Chiều dài trục, kích thước băng tải/đĩa, vị trí đầu nhặt lấy chuẩn các
hằng `cell.py`; chỉnh `cell.py` để căn lại về trạm thật mới.*
