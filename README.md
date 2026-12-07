# ROBOT BAYMAX TỰ CÂN BẰNG (ESP32 — MicroPython)

Đồ án giữa kỳ học phần **Lập trình nâng cao trong Đo lường Điều khiển (Python)** — Trường Đại học Công nghệ, ĐHQGHN.

- **Giảng viên hướng dẫn:** Thầy Lê Duy Minh (`leduyminh@vnu.edu.vn`)
- **Thành viên thực hiện:**
  1. Phạm Khánh Lâm (`24021145`) — Nhóm trưởng
  2. Phạm Ngọc Hiếu (`24021113`) — Thành viên
  3. Phạm Thành Long (`24021149`) — Thành viên

<p align="center">
  <img src="docs/robot_3d_cad.png" alt="Mô hình 3D CAD Robot Baymax tự cân bằng" width="520">
</p>

---

## 1. Tổng quan hệ thống

Robot hai bánh tự cân bằng **Baymax** vận hành độc lập (standalone) trên vi điều khiển **ESP32 DevKit V1** bằng **MicroPython** (không dùng thư viện ngoài, tổng 651 dòng trên 2 tệp `main.py` và `web_pid.py`):

- **Cảm biến góc nghiêng:** MPU6050 (`I2C0 400 kHz`, địa chỉ `0x68`, DLPF `~20 Hz`, Gyro `±1000 °/s`, Accel `±2 g`), kết hợp **bộ lọc bù (Complementary Filter)** `99,5%` Gyro / `0,5%` Accel có cổng chống nhiễu `ACC_GATE = 0,15` quanh `norm_base ≈ 0,90 g`.
- **Điều khiển nối tầng `200 Hz` (`5 ms`):**
  - **Vòng ngoài:** Phanh chống trôi theo vận tốc (`KV`) + giữ vị trí bằng **encoder ảo** (`KPOS`, tích phân lệnh tốc độ, kẹp `±2,5 vòng`, dịch góc mục tiêu `trim` tối đa `±5,0°`).
  - **Vòng trong:** Bộ điều khiển **PID** xuất lệnh tốc độ bước/giây + giới hạn gia tốc chống mất bước (`MAX_ACCEL = 18 vòng/s²`) + ngắt an toàn khi nghiêng quá `±35°`.
- **Phát xung động cơ bước đồng bộ:** `Timer(0)` `4000 Hz` với ngắt **`@micropython.native step_isr`** 1-tick (`~4–6 µs > 1,9 µs` của DRV8825), bộ cộng pha dùng chung cho 2 bánh, tuyến tính `100%` tới **`3600 Hz`** (`4,5 vòng/giây` ở vi bước `1/4`).
- **Tinh chỉnh không dây & lưu Flash:** Wi-Fi AP nội bộ (`Baymax-PID` / `12345678` $\rightarrow$ `http://192.168.4.1`) xử lý không chặn (`select.poll(0)` mỗi `50 ms`) với **8 thanh trượt** và tự động **lưu cứng góc cân bằng `base`/`nb`** cùng thông số PID vào `pid_cfg.json`.
- **Hiển thị trạng thái cục bộ:** Đèn LED `3–6 V` tích hợp sẵn trở hạn dòng trong công tắc nhấn giữ `Ø22 mm` nối trực tiếp **`GPIO 18`**.

![Sơ đồ đi dây phần cứng thực tế](docs/wiring_diagram.png)

---

## 2. Phần cứng & Sơ đồ kết nối chân (ESP32 DevKit V1)

| Chân ESP32 | Tín hiệu | Thiết bị kết nối | Ghi chú |
| :---: | :--- | :--- | :--- |
| `GPIO 21` | `I2C_SDA` | MPU6050 (`SDA`) | I2C0 `400 kHz`, địa chỉ `0x68` (`AD0 = GND`) |
| `GPIO 22` | `I2C_SCL` | MPU6050 (`SCL`) | Bus I2C độc quyền cho MPU6050 |
| `GPIO 14` | `DIR1` | DRV8825 #1 (`DIR`) | Chiều quay động cơ 1 (`INVERT_M1 = False`) |
| `GPIO 27` | `STEP1` | DRV8825 #1 (`STEP`) | Xung bước `Timer(0) 4000 Hz` 1-tick |
| `GPIO 25` | `DIR2` | DRV8825 #2 (`DIR`) | Chiều quay động cơ 2 (`INVERT_M2 = True`) |
| `GPIO 26` | `STEP2` | DRV8825 #2 (`STEP`) | Chung bộ cộng pha với `STEP1` |
| `GPIO 18` | `LED_STATUS` | Công tắc `Ø22 mm` (`LED+`) | Nối trực tiếp (LED `3–6 V` có sẵn trở trong), `LED− → GND` |
| `3V3 / GND` | `M1 / M0, M2` | 2× DRV8825 | Vi bước `1/4` (`800` xung/vòng); `RST = SLP = 3V3`, `ENBL` hở |
| `VIN / GND` | Nguồn `5 V` | Buck LM2596 (`OUT+ / OUT−`) | Nguồn chính Pin 3S 18650 + BMS (`11,1–12,6 V`) qua công tắc `COM–NO` |

---

## 3. Cấu trúc mã nguồn

```text
baymax-self-balancing-robot/
├── main.py          # 407 dòng — Cấu hình, Timer ISR 1-tick (@native), MPU6050, LED GPIO 18, vòng lặp 200 Hz (KV/KPOS + PID)
├── web_pid.py       # 244 dòng — Wi-Fi AP & Web Server 8 thanh trượt (non-blocking), lưu pid_cfg.json
├── docs/            # Bộ sơ đồ kỹ thuật 300 dpi & ảnh mạch thực tế
├── .gitignore
└── README.md
```

---

## 4. Hướng dẫn nạp & vận hành nhanh

1. **Nạp firmware MicroPython** lên ESP32 DevKit V1 (khuyến nghị MicroPython ESP32 v1.20+).
2. **Chép 2 tệp mã nguồn** vào bộ nhớ Flash của ESP32 bằng **Thonny IDE** hoặc **`mpremote`**:
   ```bash
   mpremote connect auto fs cp main.py web_pid.py :
   mpremote connect auto reset
   ```
3. **Hiệu chuẩn & theo dõi đèn LED công tắc (`GPIO 18`):**
   - **Nháy nhanh (`~5–6 Hz` — `CALIB`):** Giữ xe nằm yên `~1,2 giây` để hiệu chuẩn `gyro_offset`. Nếu chưa có góc gốc lưu trong Flash, dựng xe thẳng đứng thêm `~3 giây` để lấy `base_target` và `norm_base`.
   - **Sáng liên tục (`BALANCE`):** Xe đã sẵn sàng tự cân bằng.
   - **Nháy chậm (`1 Hz` — `FAIL / STOP`):** Xe ngã quá `±35°` hoặc đã bấm tắt motor trên Web.
4. **Tinh chỉnh PID & khóa góc cân bằng qua Wi-Fi:**
   - Kết nối Wi-Fi **`Baymax-PID`** (mật khẩu **`12345678`**) và mở trình duyệt tại **`http://192.168.4.1`**.
   - Bấm **`MOTOR: TẮT`** $\rightarrow$ giữ xe đúng điểm cân bằng $\rightarrow$ bấm **`ĐẶT GÓC 0`** $\rightarrow$ **`MOTOR: BẬT`** $\rightarrow$ vi chỉnh `Offset` rồi bấm **`LƯU FLASH`** để lưu cứng góc cân bằng cho các lần bật sau.

---

## 5. Hình ảnh mạch thực tế & lưu đồ điều khiển

| Lưu đồ vòng lặp 200 Hz | Mạch PCB đục lỗ thực tế |
| :---: | :---: |
| ![Lưu đồ thuật toán](docs/control_flowchart.png) | ![Mạch thực tế](docs/pcb_hardware.jpg) |
